"""
sample_registry_node: registry of the samples seen by the two cameras of the rover.

  /armando_sample_detector/sample, /fra2mo_sample_detector/sample (vision_msgs/Detection3D,
  rover_perception samples.launch.py: class_id = colour)
       |  tf2 -> odom (stamp of the image); dropped: inside the rover box (samples in the
       |  container) and, for the camera of Armando, while the arm is out of HOME
       |  (ArmAtHome: the ground-plane estimate of its detector holds in HOME only)
       v
  deduplication: same colour within dedup_radius -> mean of the estimates of that sample;
  samples EXTRACTED are ignored, NOT_EXTRACTED for exclusion_cooldown (then DETECTED again)
       v
  ~/samples (rover_interfaces/Sample, odom): one message per new sample (after min_estimates
  estimates) and per status change
  ~/set_status (rover_interfaces/SetSampleStatus): EXTRACTED | NOT_EXTRACTED
  ~/sample_map (visualization_msgs/MarkerArray, odom, transient local): RViz shows it in map
  through TF
"""

import copy
from dataclasses import dataclass

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.clock import Clock
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rover_interfaces.msg import Sample
from rover_interfaces.srv import ArmAtHome, SetSampleStatus
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from vision_msgs.msg import Detection3D
from visualization_msgs.msg import Marker, MarkerArray

from rover_mission.ros_utils import distance

STATUS_NAMES = {Sample.DETECTED: 'detected', Sample.EXTRACTED: 'extracted',
                Sample.NOT_EXTRACTED: 'not extracted'}


@dataclass
class Entry:
    """Sample of the registry."""

    sample: Sample                                    # pose: mean of the estimates in odom
    status_time: Time                                 # last status change (cooldown)
    estimates: int = 0
    published: bool = False                           # after min_estimates estimates


class SampleRegistryNode(Node):
    """Deduplicated samples of both cameras, their status and the sample map."""

    def __init__(self):
        """Parameters, TF, publishers, service and one subscription per camera."""
        super().__init__('sample_registry')
        p = self.declare_parameter
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'fra2mo_base_footprint').value
        self.dedup_radius = p('dedup_radius', 0.5).value
        self.min_estimates = p('min_estimates', 5).value
        self.exclusion_cooldown = p('exclusion_cooldown', 300.0).value
        self.rover_box = p('rover_box', [-0.6, 0.17, -0.17, 0.17]).value
        home_camera = p('home_only_camera', 'armando').value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.entries = []
        self.arm_at_home = False

        self.samples_pub = self.create_publisher(
            Sample, '~/samples', QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.map_pub = self.create_publisher(
            MarkerArray, '~/sample_map',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(SetSampleStatus, '~/set_status', self.set_status)
        for camera in ('armando', 'fra2mo'):
            self.create_subscription(
                Detection3D, f'/{camera}_sample_detector/sample',
                lambda msg, camera=camera: self.detection(msg)
                if camera != home_camera or self.arm_at_home else None, 50)

        # Arm in HOME (ArmAtHome of armando_pick_place_server), polled on a wall timer
        self.arm_at_home_client = self.create_client(
            ArmAtHome, p('arm_at_home_service', '/armando_pick_place/arm_at_home').value)
        self.create_timer(0.5, self.poll_arm_at_home, clock=Clock())

    def poll_arm_at_home(self):
        """ArmAtHome polled asynchronously: the subscriptions only read the latest answer."""
        if not self.arm_at_home_client.service_is_ready():
            self.arm_at_home = False
            return
        self.arm_at_home_client.call_async(ArmAtHome.Request()).add_done_callback(
            lambda future: setattr(self, 'arm_at_home', future.result().at_home))

    def detection(self, msg):
        """New estimate of a sample: deduplication, running mean, publication."""
        if not msg.results:
            return
        pose = PoseStamped(header=msg.header, pose=msg.results[0].pose.pose)
        try:
            odom = self.tf_buffer.transform(pose, self.odom_frame, Duration(seconds=0.2))
            base = self.tf_buffer.transform(pose, self.base_frame, Duration(seconds=0.2))
        except TransformException as error:
            self.get_logger().warn(str(error), throttle_duration_sec=10.0)
            return
        x_min, x_max, y_min, y_max = self.rover_box
        b = base.pose.position
        if x_min < b.x < x_max and y_min < b.y < y_max:
            return  # sample in the container of the rover
        color = msg.results[0].hypothesis.class_id
        entry = self.nearest(odom, color)
        if entry is None:
            entry = Entry(Sample(id=len(self.entries), color=color, pose=odom,
                                 status=Sample.DETECTED), self.get_clock().now())
            self.entries.append(entry)
        s = entry.sample
        if (s.status == Sample.NOT_EXTRACTED and self.exclusion_cooldown > 0.0
                and self.get_clock().now() - entry.status_time
                > Duration(seconds=self.exclusion_cooldown)):
            entry.estimates = 0
            self.update(entry, Sample.DETECTED)
        if s.status != Sample.DETECTED:
            return
        # running mean of the estimates in odom
        entry.estimates += 1
        p, q = s.pose.pose.position, odom.pose.position
        p.x += (q.x - p.x) / entry.estimates
        p.y += (q.y - p.y) / entry.estimates
        p.z += (q.z - p.z) / entry.estimates
        s.pose.header.stamp = odom.header.stamp
        if not entry.published and entry.estimates >= self.min_estimates:
            entry.published = True
            self.get_logger().info(f'New sample {s.id}: {color} at ({p.x:.3f}, {p.y:.3f})')
            self.update(entry, Sample.DETECTED)

    def nearest(self, pose, color):
        """Sample within dedup_radius of `pose` (odom), of `color` ('' = any), nearest first."""
        candidates = [(distance(e.sample.pose, pose), i) for i, e in enumerate(self.entries)
                      if not color or e.sample.color == color]
        best = min((c for c in candidates if c[0] <= self.dedup_radius), default=None)
        return self.entries[best[1]] if best else None

    def set_status(self, request, response):
        """Status of the sample nearest to the pose of the request (any colour)."""
        try:
            odom = self.tf_buffer.transform(request.pose, self.odom_frame, Duration(seconds=0.5))
        except TransformException as error:
            self.get_logger().error(f'set_status: {error}')
            return response
        entry = self.nearest(odom, '')
        response.success = entry is not None
        if entry is not None:
            entry.status_time = self.get_clock().now()
            self.update(entry, request.status)
        return response

    def update(self, entry, status):
        """New status of a sample: log, ~/samples and the sample map."""
        entry.sample.status = status
        self.get_logger().info(
            f'Sample {entry.sample.id} ({entry.sample.color}): {STATUS_NAMES[status]}')
        self.samples_pub.publish(entry.sample)
        markers = MarkerArray()
        for s in (e.sample for e in self.entries if e.published):
            cube = Marker(header=s.pose.header, ns='samples', id=s.id, type=Marker.CUBE)
            cube.header.stamp = Time().to_msg()  # latest TF, updated by RViz (frame_locked)
            cube.frame_locked = True
            cube.pose = s.pose.pose
            cube.scale.x = cube.scale.y = cube.scale.z = 0.06
            cube.color.a = 0.5 if s.status == Sample.DETECTED else 1.0
            cube.color.r = float(s.color in ('red', 'yellow'))
            cube.color.g = float(s.color in ('green', 'yellow'))
            cube.color.b = float(s.color == 'blue')
            text = Marker(header=cube.header, ns='labels', id=s.id, type=Marker.TEXT_VIEW_FACING,
                          text=f'{s.id} {s.color}: {STATUS_NAMES[s.status]}', frame_locked=True)
            text.pose.position = copy.deepcopy(s.pose.pose.position)
            text.pose.position.z += 0.12
            text.scale.z = 0.08
            text.color.r = text.color.g = text.color.b = text.color.a = 1.0
            markers.markers += [cube, text]
        self.map_pub.publish(markers)


def main(args=None):
    """Run the registry (single-threaded: its callbacks never run in parallel)."""
    rclpy.init(args=args)
    try:
        rclpy.spin(SampleRegistryNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
