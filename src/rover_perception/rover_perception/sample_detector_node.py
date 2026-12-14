"""
Coloured samples seen by a camera of the rover, one sample per message.

Same logic for the eye-in-hand camera of Armando (RGB only) and the D435 of Fra2mo (RGB-D):
  image (+ depth when use_depth) + camera_info, synchronized (message_filters)
    -> HSV segmentation of each colour (inRange, opening/closing, contours with min/max area,
       not touching the image border: samples cut by the border and parts of the robot)
    -> per colour only the largest blob: one pose per sample, never two for the same sample
    -> ray of the blob centroid (image_geometry.PinholeCameraModel), in target_frame (TF2)
    -> without depth: intersection of the ray with the horizontal plane z = sample_centre_height
       of target_frame (flat ground, z = 0 in target_frame)
       with depth (D435 only): median depth of the blob along the ray + half sample (the depth is
       the one of the visible faces, not of the centre)
    -> ~/sample (vision_msgs/Detection3D: class_id = colour, pose in target_frame), one message
       per sample, + ~/debug_image (contours)
The D435 RGB and depth images share the optical frame and the resolution (aligned pixels).
"""

import cv2
from cv_bridge import CvBridge
from image_geometry import PinholeCameraModel
import message_filters
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import tf_transformations
from vision_msgs.msg import Detection3D, ObjectHypothesisWithPose

# BGR colour of the contours of each sample colour in the debug image
DEBUG_COLORS = {'red': (0, 0, 255), 'green': (0, 255, 0), 'blue': (255, 0, 0),
                'yellow': (0, 255, 255)}


class SampleDetector(Node):
    """Samples of one camera: segmentation, largest blob per colour, position in target_frame."""

    def __init__(self):
        """Read the parameters and connect the synchronized camera topics."""
        super().__init__('sample_detector')
        p = self.declare_parameter
        self.colors = p('colors', ['red', 'green', 'blue', 'yellow']).value
        # OpenCV HSV ranges, 6 values per range: [h_min, s_min, v_min, h_max, s_max, v_max]
        self.hsv_ranges = {
            color: np.array(p('hsv.' + color, [0] * 6).value, dtype=np.uint8).reshape(-1, 2, 3)
            for color in self.colors}
        kernel = p('morphology_kernel', 3).value
        self.kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (kernel, kernel))
        self.min_area = p('min_area', 4.0).value
        self.max_area = p('max_area', 60000.0).value
        self.target_frame = p('target_frame', 'fra2mo_base_footprint').value
        self.use_depth = p('use_depth', False).value
        self.sample_size = p('sample_size', 0.03).value
        self.max_depth = p('max_depth', 4.0).value
        self.tf_timeout = Duration(seconds=p('tf_timeout', 1.0).value)

        self.bridge = CvBridge()
        self.camera_model = PinholeCameraModel()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.sample_pub = self.create_publisher(Detection3D, '~/sample', 10)
        self.debug_pub = self.create_publisher(Image, '~/debug_image', 1)

        topics = [(Image, 'image_raw'), (CameraInfo, 'camera_info')]
        if self.use_depth:
            topics.append((Image, 'depth/image_raw'))
        # reliable, as the ros_gz_bridge publishers (best effort lost most large images)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [message_filters.Subscriber(self, msg_type, topic, qos_profile=5)
             for msg_type, topic in topics],
            queue_size=10, slop=p('sync_slop', 0.05).value)
        self.sync.registerCallback(self.camera_callback)
        self.get_logger().info(
            f'Ready: colours {self.colors}, samples in {self.target_frame}, '
            f'depth {"on" if self.use_depth else "off"}')

    def camera_callback(self, image_msg, info_msg, depth_msg=None):
        """Publish the largest blob of each colour of one frame as a sample."""
        self.camera_model.fromCameraInfo(info_msg)
        bgr = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding='bgr8')
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        depth = None if depth_msg is None else self.bridge.imgmsg_to_cv2(depth_msg, '32FC1')
        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame, image_msg.header.frame_id, image_msg.header.stamp,
                self.tf_timeout).transform
        except TransformException as e:
            self.get_logger().warn(f'No TF to {self.target_frame}: {e}', throttle_duration_sec=5.0)
            return
        t, q = transform.translation, transform.rotation
        rotation = tf_transformations.quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3]
        origin = np.array([t.x, t.y, t.z])

        for color in self.colors:
            contour = self.largest_blob(hsv, color)
            if contour is None:
                continue
            position = self.sample_position(contour, depth, rotation, origin)
            if position is None:
                continue
            self.publish_sample(image_msg.header.stamp, color, position)
            cv2.drawContours(bgr, [contour], -1, DEBUG_COLORS.get(color, (255, 255, 255)), 2)
        self.debug_pub.publish(
            self.bridge.cv2_to_imgmsg(bgr, encoding='bgr8', header=image_msg.header))

    def largest_blob(self, hsv, color):
        """Return the largest contour of a colour not touching the image border, or None."""
        # union of the ranges of the colour (red wraps around h = 0: two ranges)
        mask = np.bitwise_or.reduce([cv2.inRange(hsv, lower, upper)
                                     for lower, upper in self.hsv_ranges[color]])
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        height, width = mask.shape

        def inside(contour):
            x, y, w, h = cv2.boundingRect(contour)
            return x > 0 and y > 0 and x + w < width and y + h < height

        blobs = [c for c in contours
                 if self.min_area <= cv2.contourArea(c) <= self.max_area and inside(c)]
        return max(blobs, key=cv2.contourArea, default=None)

    def sample_position(self, contour, depth, rotation, origin):
        """Return the centre of the sample of a blob in target_frame, or None."""
        moments = cv2.moments(contour)
        pixel = (moments['m10'] / moments['m00'], moments['m01'] / moments['m00'])
        ray = np.array(self.camera_model.projectPixelTo3dRay(pixel))
        ray /= np.linalg.norm(ray)
        if depth is None:
            # ray in target_frame intersected with the plane of the sample centres
            direction = rotation @ ray
            if direction[2] >= -1e-6:
                return None
            distance = (self.sample_size / 2 - origin[2]) / direction[2]
            return origin + distance * direction
        mask = np.zeros(depth.shape, dtype=np.uint8)
        cv2.drawContours(mask, [contour], -1, 255, cv2.FILLED)
        values = depth[(mask > 0) & np.isfinite(depth) & (depth > 0.0) & (depth < self.max_depth)]
        if values.size == 0:
            return None
        centre = ray * float(np.median(values)) / ray[2] + ray * self.sample_size / 2
        return origin + rotation @ centre

    def publish_sample(self, stamp, color, position):
        """Publish one sample as a Detection3D in target_frame."""
        detection = Detection3D()
        detection.header.stamp = stamp
        detection.header.frame_id = self.target_frame
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = color
        hypothesis.hypothesis.score = 1.0
        p = hypothesis.pose.pose.position
        p.x, p.y, p.z = (float(v) for v in position)
        hypothesis.pose.pose.orientation.w = 1.0
        detection.results.append(hypothesis)
        detection.bbox.center = hypothesis.pose.pose
        detection.bbox.size.x = detection.bbox.size.y = detection.bbox.size.z = self.sample_size
        self.sample_pub.publish(detection)


def main(args=None):
    """Run the detector (multi-threaded: the TF lookup waits for TF messages)."""
    rclpy.init(args=args)
    node = SampleDetector()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
