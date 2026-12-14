"""
armando_pick_place_server: pick and place of a sample by Armando, action server of the mission.

  ~/pick_place_sample (rover_interfaces/PickPlaceSample), goal from the mission of Fra2mo:
    leaving HOME      BaseStopped of Fra2mo (mutual exclusion), gripper open
    locating sample   eye-in-hand detection (arm in HOME) of the colour near the goal sample
    locating marker   marker_view (SRDF), gripper empty: the held sample would cover the
                      markers of the near compartments -> ArUco marker of the colour ->
                      compartment centre (base frame: the rover stands still)
    grasping          above the sample -> grasp height, gripper closed -> attach of gripper_node
                      (DetachableJoint on contact) -> lift
    depositing        above the compartment, gripper open (detach), sample EXTRACTED in the
                      registry
    returning HOME    arm and gripper in HOME
  any failure after leaving HOME: a held sample goes back where it was grasped (outside the
  container) and is released -> gripper and arm in HOME -> result false
  ~/arm_at_home (rover_interfaces/ArmAtHome): arm joints within home_tolerance of the SRDF
  group state `home` (mutual exclusion: Fra2mo moves only with the arm in HOME)

As in the Robotics Lab class reference: arm motions through arm_goal (MoveIt), gripper through
armando_gripper_controller, attach/detach by gripper_node.
"""

import copy
import math
import time

from aruco_msgs.msg import MarkerArray
from geometry_msgs.msg import Point, PointStamped, PoseStamped, TransformStamped, Vector3
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rover_interfaces.action import PickPlaceSample
from rover_interfaces.msg import Sample
from rover_interfaces.srv import ArmAtHome, BaseStopped, SetSampleStatus
from sensor_msgs.msg import JointState
from srdfdom.srdf import SRDF
from std_msgs.msg import Bool, Float64MultiArray, String
from tf2_geometry_msgs import do_transform_point
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import tf_transformations

from rover_mission.ros_utils import ArmandoTracker, call, distance, transform_pose

Feedback = PickPlaceSample.Feedback


class PickPlaceFailure(Exception):
    """Reason of a failure of the nominal sequence."""


class ArmandoPickPlaceServer(Node):
    """Action server PickPlaceSample and service ArmAtHome of Armando."""

    def __init__(self):
        """Parameters, HOME of the SRDF, topics, services and action server."""
        super().__init__('armando_pick_place')
        p = self.declare_parameter
        self.base_frame = p('base_frame', 'fra2mo_base_footprint').value
        self.arm_base_frame = p('arm_base_frame', 'armando_base_link').value
        self.home_tolerance = p('home_tolerance', 0.05).value
        self.approach_height = p('approach_height', 0.06).value
        self.grasp_height = p('grasp_height', 0.005).value
        self.deposit_height = p('deposit_height', 0.06).value
        self.release_height = p('release_height', 0.02).value
        self.sample_match_radius = p('sample_match_radius', 0.10).value
        self.marker_view = p('marker_view', 'marker_view').value
        self.compartment_offset = p('compartment_offset', [0.0, -0.0875, -0.027]).value
        self.gripper_positions = {name: p(f'gripper.{name}', 0.0).value
                                  for name in ('open', 'grasp', 'home')}
        self.gripper_time = p('gripper.motion_time', 1.0).value
        self.rest_velocity = p('rest.velocity', 0.01).value
        self.rest_window = p('rest.window', 0.3).value
        self.marker_ids = {color: p(f'marker_ids.{color}', 0).value
                           for color in p('colors', ['red', 'green', 'blue', 'yellow']).value}
        self.timeouts = {name: p(f'timeouts.{name}', 60.0).value
                         for name in ('service', 'perception', 'gripper', 'motion')}
        srdf = SRDF.from_xml_string(p('robot_description_semantic', '').value)
        arm_group = p('arm_group', 'armando_arm_position_first').value
        home_state = p('home_state', 'home').value
        self.home = {joint.name: joint.value[0] for s in srdf.group_states
                     if s.group == arm_group and s.name == home_state for joint in s.joints}

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # reentrant: callbacks keep running while execute() waits
        group = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goal_reached, self.goal_count = False, 0
        self.joint_state = JointState()
        self.attached_model = ''
        self.markers = MarkerArray()
        self.busy = False
        self.feedback = Feedback()
        self.sample = None
        self.tracker = ArmandoTracker(self, self.tf_buffer, self.base_frame, group)

        self.target_pub = self.create_publisher(PoseStamped, '/arm_goal/target_pose', 10)
        self.named_pub = self.create_publisher(String, '/arm_goal/named_target', 10)
        self.gripper_pub = self.create_publisher(
            Float64MultiArray, '/armando_gripper_controller/commands', 10)
        self.create_subscription(Bool, '/arm_goal/goal_reached', self.arm_goal_reached, latched,
                                 callback_group=group)
        self.create_subscription(String, '/gripper/attached',
                                 lambda msg: setattr(self, 'attached_model', msg.data), latched,
                                 callback_group=group)
        self.create_subscription(JointState, '/joint_states',
                                 lambda msg: setattr(self, 'joint_state', msg), 10,
                                 callback_group=group)
        self.create_subscription(MarkerArray, '/aruco_marker_publisher/markers',
                                 lambda msg: setattr(self, 'markers', msg), 10,
                                 callback_group=group)
        self.base_stopped_client = self.create_client(
            BaseStopped, p('base_stopped_service', '/fra2mo_mission/base_stopped').value,
            callback_group=group)
        self.set_status_client = self.create_client(
            SetSampleStatus, p('set_status_service', '/sample_registry/set_status').value,
            callback_group=group)
        self.create_service(ArmAtHome, '~/arm_at_home', self.arm_at_home, callback_group=group)
        ActionServer(self, PickPlaceSample, '~/pick_place_sample', self.execute,
                     goal_callback=self.accept_goal,
                     cancel_callback=lambda _: CancelResponse.REJECT, callback_group=group)
        self.get_logger().info('Armando pick and place server ready')

    # ---------- arm state and services ----------

    def arm_values(self, values):
        """Values of the arm joints (those of HOME) in a JointState field; None if missing."""
        state = dict(zip(self.joint_state.name, values))
        return None if not all(j in state for j in self.home) else {j: state[j] for j in self.home}

    def home_error(self):
        """Largest |q - q_home| of the arm joints [rad] (inf without joint states)."""
        q = self.arm_values(self.joint_state.position)
        return max(abs(q[j] - self.home[j]) for j in self.home) if q else math.inf

    def arm_speed(self):
        """Largest |joint speed| of the arm joints [rad/s] (inf without joint states)."""
        qd = self.arm_values(self.joint_state.velocity)
        return max(abs(v) for v in qd.values()) if qd else math.inf

    def arm_goal_reached(self, msg):
        """Result of an arm_goal motion."""
        self.goal_reached = msg.data
        self.goal_count += 1

    def arm_at_home(self, request, response):
        """Arm joints within home_tolerance of HOME."""
        response.at_home = self.home_error() <= self.home_tolerance
        return response

    # ---------- action ----------

    def accept_goal(self, goal):
        """One goal at a time, with the initialization message."""
        if self.busy or goal.message != PickPlaceSample.Goal.INITIALIZATION_MESSAGE:
            self.get_logger().warn('Goal rejected')
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def execute(self, handle):
        """Nominal sequence; on failure the recovery to HOME."""
        self.goal_handle = handle
        self.sample = None
        result = PickPlaceSample.Result(success=True,
                                        message=PickPlaceSample.Result.SUCCESS_MESSAGE)
        try:
            self.pick_place(handle.request)
            handle.succeed()
        except PickPlaceFailure as error:
            self.get_logger().error(f'Pick and place failed: {error}')
            self.return_home()
            result = PickPlaceSample.Result(success=False,
                                            message=PickPlaceSample.Result.FAILURE_MESSAGE)
            handle.abort()
        self.get_logger().info(f'Result: {result.message}')
        self.busy = False
        return result

    def pick_place(self, goal):
        """Nominal sequence; raises PickPlaceFailure with the reason of a failure."""
        self.phase(Feedback.PHASE_LEAVING_HOME)
        if not self.base_stopped():
            raise PickPlaceFailure('Fra2mo is not standing still: the arm does not leave HOME')
        self.gripper('open')

        self.phase(Feedback.PHASE_LOCATING_SAMPLE)
        expected = transform_pose(self, self.tf_buffer, goal.sample_pose, self.base_frame, 1.0)
        if expected is None:
            raise PickPlaceFailure(f'goal sample pose not in {self.base_frame}')
        self.sample = self.locate_sample(goal.color, expected)
        if self.sample is None:
            raise PickPlaceFailure('sample not seen by the camera of Armando')
        s = self.sample.pose.position

        # marker before the grasp: with the sample in the gripper the markers of the near
        # compartments are out of sight
        self.phase(Feedback.PHASE_LOCATING_MARKER)
        if not self.move(self.marker_view, 'marker view'):
            raise PickPlaceFailure('marker view not reached')
        compartment = self.locate_compartment(goal.color)
        if compartment is None:
            raise PickPlaceFailure(f'marker {self.marker_ids[goal.color]} not seen')

        # no HOME in between: marker_view -> sample -> compartment
        self.phase(Feedback.PHASE_GRASPING)
        if (not self.move(self.tcp_down(s, self.approach_height), 'above the sample')
                or not self.move(self.tcp_down(s, self.grasp_height), 'grasp height')):
            raise PickPlaceFailure('grasp motion failed')
        self.gripper('grasp')
        if not self.wait_for(lambda: not self.attached_model, self.timeouts['gripper'], 'attach'):
            raise PickPlaceFailure('no contact with the sample: not attached')
        self.get_logger().info(f'Attached: {self.attached_model}')
        if not self.move(self.tcp_down(s, self.approach_height), 'lift'):
            raise PickPlaceFailure('lift failed')

        self.phase(Feedback.PHASE_DEPOSITING)
        if not self.move(self.tcp_down(compartment, self.deposit_height), 'above the compartment'):
            raise PickPlaceFailure('compartment not reached')
        self.gripper('open')
        if not self.wait_for(lambda: self.attached_model, self.timeouts['gripper'], 'detach'):
            raise PickPlaceFailure('sample not released')
        self.get_logger().info(
            f'Sample released in the compartment of marker {self.marker_ids[goal.color]}')
        self.set_extracted()

        self.phase(Feedback.PHASE_RETURNING_HOME)
        self.gripper('home')
        if not self.move('home', 'HOME'):
            raise PickPlaceFailure('HOME not reached')

    def return_home(self):
        """Recovery: a held sample released where it was grasped, then gripper and arm in HOME."""
        self.phase(Feedback.PHASE_RETURNING_HOME)
        if self.attached_model:
            # arm_goal runs its targets in order: the release pose follows any running motion
            if self.sample is None or not self.move(
                    self.tcp_down(self.sample.pose.position, self.release_height), 'release pose'):
                self.get_logger().error('Recovery: releasing at the current pose')
            self.gripper('open')
            self.wait_for(lambda: self.attached_model, self.timeouts['gripper'], 'detach')
        self.gripper('home')
        self.named_pub.publish(String(data='home'))
        self.wait_for(lambda: self.home_error() > self.home_tolerance, self.timeouts['motion'],
                      'HOME')
        self.get_logger().info(f'Recovery: max joint error from HOME {self.home_error():.3f} rad')

    # ---------- feedback and waiting ----------

    def phase(self, name):
        """Log and publish a new phase."""
        self.get_logger().info(f'Phase: {name}')
        self.feedback.phase = name
        self.goal_handle.publish_feedback(self.feedback)

    def wait_for(self, busy, timeout, label):
        """Wait while `busy()` holds, up to `timeout` [s] of simulated time."""
        deadline = self.get_clock().now() + Duration(seconds=timeout)
        while busy():
            if self.get_clock().now() > deadline:
                self.get_logger().error(f'Timeout: {label} ({timeout:.0f} s)')
                return False
            time.sleep(0.02)
        return True

    # ---------- arm and gripper ----------

    def move(self, target, label):
        """Arm motion with arm_goal (SRDF group state or TCP pose), result on goal_reached."""
        self.get_logger().info(f'Arm: {label}')
        count = self.goal_count
        if isinstance(target, PoseStamped):
            self.target_pub.publish(target)
        else:
            self.named_pub.publish(String(data=target))
        done = self.wait_for(lambda: self.goal_count == count, self.timeouts['motion'], label)
        if done and not self.goal_reached:
            self.get_logger().error(f'Arm: {label} not reached (arm_goal)')
        return done and self.goal_reached

    def gripper(self, name):
        """
        Gripper command, then the arm at rest for rest.window (simulated time).

        Closing or opening on the effort-controlled arm shakes the wrist, and MoveIt rejects a
        trajectory whose start deviates from the joint states by more than
        allowed_start_tolerance: the next motion is planned from the settled pose.
        """
        self.gripper_pub.publish(Float64MultiArray(data=[self.gripper_positions[name]]))
        clock = self.get_clock()
        clock.sleep_for(Duration(seconds=self.gripper_time))
        moving = [clock.now()]  # last time the arm moved

        def settling():
            if self.arm_speed() > self.rest_velocity:
                moving[0] = clock.now()
            return clock.now() - moving[0] < Duration(seconds=self.rest_window)

        self.wait_for(settling, self.timeouts['gripper'], 'arm at rest after the gripper')

    def tcp_down(self, point, height):
        """TCP pose `height` above `point` (base frame), z down, closing axis across the arm."""
        base = self.tf_buffer.lookup_transform(
            self.base_frame, self.arm_base_frame, Time()).transform.translation
        # 4 joints: the vertical plane of the arm contains the TCP, the closing axis (x) is
        # perpendicular to it. Two IK branches reach a TCP pointing down: azimuth + pi/2 is the
        # branch of the SRDF HOME and marker_view (camera on top of the wrist, image upright);
        # azimuth - pi/2 folds the arm the other way (camera below the wrist, image upside down)
        yaw = math.atan2(point.y - base.y, point.x - base.x) + math.pi / 2
        q = tf_transformations.quaternion_from_euler(math.pi, 0.0, yaw)  # heading * down
        pose = PoseStamped()
        pose.header.frame_id = self.base_frame
        pose.pose.position = Point(x=point.x, y=point.y, z=point.z + height)
        pose.pose.orientation.x, pose.pose.orientation.y = q[0], q[1]
        pose.pose.orientation.z, pose.pose.orientation.w = q[2], q[3]
        return pose

    # ---------- perception ----------

    def locate_sample(self, color, expected):
        """Eye-in-hand detection of `color` within sample_match_radius of `expected`."""
        self.tracker.start(color)

        def searching():
            latest = self.tracker.latest
            return latest is None or distance(latest, expected) > self.sample_match_radius

        found = self.wait_for(searching, self.timeouts['perception'], 'locating the sample')
        return self.tracker.latest if found else None

    def locate_compartment(self, color):
        """Compartment centre of `color` (base frame): ArUco marker pose + compartment_offset."""
        marker_id = self.marker_ids[color]
        since = self.get_clock().now()

        def marker():
            return next((m for m in self.markers.markers if m.id == marker_id
                         and Time.from_msg(m.header.stamp) >= since), None)

        if not self.wait_for(lambda: marker() is None, self.timeouts['perception'],
                             'locating the marker'):
            return None
        m = marker()
        pose = transform_pose(self, self.tf_buffer, PoseStamped(header=m.header, pose=m.pose.pose),
                              self.base_frame, 0.2)
        if pose is None:
            return None
        marker_tf = TransformStamped(header=pose.header)
        p = pose.pose.position
        marker_tf.transform.translation = Vector3(x=p.x, y=p.y, z=p.z)
        marker_tf.transform.rotation = pose.pose.orientation
        x, y, z = self.compartment_offset
        return do_transform_point(PointStamped(point=Point(x=x, y=y, z=z)), marker_tf).point

    # ---------- services of the mission ----------

    def base_stopped(self):
        """Mutual exclusion seen from Armando: BaseStopped of Fra2mo."""
        response = call(self.base_stopped_client, BaseStopped.Request(), self.timeouts['service'])
        return response is not None and response.stopped

    def set_extracted(self):
        """Sample EXTRACTED in the registry, at the pose estimated before the grasp."""
        request = SetSampleStatus.Request(status=Sample.EXTRACTED)
        request.pose = copy.deepcopy(self.sample)
        request.pose.header.stamp = Time().to_msg()  # latest TF: the rover has not moved since
        response = call(self.set_status_client, request, self.timeouts['service'])
        if response is None or not response.success:
            self.get_logger().warn('Sample not marked as extracted in the registry')


def main(args=None):
    """Run the pick and place server (multi-threaded: execute() waits for the callbacks)."""
    rclpy.init(args=args)
    executor = MultiThreadedExecutor()
    executor.add_node(ArmandoPickPlaceServer())
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
