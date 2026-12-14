"""Helpers shared by the nodes of the mission: service call, poses in other frames, detections."""

import copy
import math
import threading

from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import TransformException
import tf2_geometry_msgs  # noqa: F401  registers PoseStamped for Buffer.transform
import tf_transformations
from vision_msgs.msg import Detection3D


def call(client, request, timeout):
    """Service call from a thread other than the executor's; None on timeout."""
    if not client.wait_for_service(timeout_sec=timeout):
        return None
    done = threading.Event()
    future = client.call_async(request)
    future.add_done_callback(lambda _: done.set())
    return future.result() if done.wait(timeout) else None


def transform_pose(node, tf_buffer, pose, frame, timeout, latest=False):
    """
    `pose` in `frame`, None if the TF is not available.

    latest: with the latest transform (stamp 0), for poses whose own stamp is older than the TF
    the caller cares about (the rover has moved since the detection).
    """
    if latest:
        pose = copy.deepcopy(pose)
        pose.header.stamp = Time().to_msg()
    try:
        return tf_buffer.transform(pose, frame, Duration(seconds=timeout))
    except TransformException as error:
        node.get_logger().error(str(error), throttle_duration_sec=5.0)
        return None


def frame_pose(node, tf_buffer, frame, frame_id):
    """Pose of `frame_id` in `frame` with the latest TF, None if not available."""
    origin = PoseStamped()
    origin.header.frame_id = frame_id
    origin.pose.orientation.w = 1.0
    return transform_pose(node, tf_buffer, origin, frame, 0.0)


def planar_pose(frame, x, y, yaw):
    """Planar pose, stamp 0: Nav2 and tf2 use the latest transform."""
    pose = PoseStamped()
    pose.header.frame_id = frame
    pose.pose.position.x = x
    pose.pose.position.y = y
    q = tf_transformations.quaternion_from_euler(0.0, 0.0, yaw)
    pose.pose.orientation.x, pose.pose.orientation.y = q[0], q[1]
    pose.pose.orientation.z, pose.pose.orientation.w = q[2], q[3]
    return pose


def yaw_of(orientation):
    """Yaw of a geometry_msgs/Quaternion."""
    return tf_transformations.euler_from_quaternion(
        [orientation.x, orientation.y, orientation.z, orientation.w])[2]


def distance(a, b):
    """Horizontal distance between two PoseStamped."""
    return math.hypot(a.pose.position.x - b.pose.position.x,
                      a.pose.position.y - b.pose.position.y)


def path_length(path):
    """Horizontal length of a nav_msgs/Path."""
    return sum(distance(a, b) for a, b in zip(path.poses, path.poses[1:]))


class ArmandoTracker:
    """
    Eye-in-hand detections of one colour stamped after start(); latest estimate in `frame`.

    rover_perception armando_sample_detector, largest blob of the colour; the pose is transformed
    with the TF at the stamp of the image.
    """

    def __init__(self, node, tf_buffer, frame, callback_group=None):
        """Subscription to the detector of Armando."""
        self.node, self.tf_buffer, self.frame = node, tf_buffer, frame
        self.color, self.since, self.latest = '', None, None
        node.create_subscription(Detection3D, '/armando_sample_detector/sample', self.detection,
                                 50, callback_group=callback_group)

    def start(self, color):
        """Track `color` from now on."""
        self.latest = None
        self.since = self.node.get_clock().now()
        self.color = color

    def detection(self, msg):
        """Pose of the sample in `frame` when it was seen."""
        color, since = self.color, self.since
        if (not color or not msg.results or msg.results[0].hypothesis.class_id != color
                or Time.from_msg(msg.header.stamp) < since):
            return
        pose = transform_pose(self.node, self.tf_buffer,
                              PoseStamped(header=msg.header, pose=msg.results[0].pose.pose),
                              self.frame, 0.2)
        if pose is not None:
            self.latest = pose
