"""
Behavior Tree nodes of the mission of Fra2mo (py_trees), as in the Robotics Lab class reference.

One ROS action or service per node, the ROS node and the TF buffer in the MissionContext,
parameters of the ROS node; ports from the attributes of behavior_trees/mission.xml.

  ActionCall         non-blocking ROS action goal, shared by the action nodes
  ArmAtHome          condition: Armando in HOME (mutual exclusion)
  SetExploration     explore_lite resume / pause, or Patrol with AMCL
  WaitForSample      next DETECTED sample of the registry
  ComputeApproachGoal, NavigateToGoal                 approach (estimate of Fra2mo)
  SpinToSample, BackUpToSample                        final approach (estimate of Armando)
  PickPlaceSample, MarkSample                         goal to Armando, registry status
"""

import copy
from dataclasses import dataclass, field
import math
import time
from types import SimpleNamespace
from typing import Optional

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PolygonStamped, Pose2D, Twist, Vector3
from nav2_msgs.action import (BackUp, ComputePathToPose, DriveOnHeading, FollowWaypoints,
                              NavigateToPose, Spin)
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import GetCostmap
from nav2_simple_commander.costmap_2d import PyCostmap2D
from nav2_simple_commander.footprint_collision_checker import (
    FootprintCollisionChecker, LETHAL_OBSTACLE)
import py_trees
from py_trees.common import Access, Status
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rover_interfaces.action import PickPlaceSample as PickPlaceSampleAction
from rover_interfaces.msg import Sample
from rover_interfaces.srv import ArmAtHome as ArmAtHomeSrv
from rover_interfaces.srv import BaseStopped, SetSampleStatus
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_geometry_msgs import do_transform_polygon_stamped
from tf2_ros import TransformException

from rover_mission.ros_utils import (ArmandoTracker, call, distance, frame_pose, path_length,
                                     planar_pose, transform_pose, yaw_of)


@dataclass
class MissionContext:
    """ROS node, TF buffer and exploration of the mission (fra2mo_mission_node)."""

    node: Node
    tf_buffer: object
    patrol: Optional['Patrol'] = field(default=None)  # localization amcl; None with slam


# ---------- helpers ----------

def send_straight(action, distance_m, speed):
    """Straight motion of the behaviors of Nav2 (BackUp, DriveOnHeading): `distance` at `speed`."""
    goal = action.action_type.Goal(speed=speed)
    goal.target.x = distance_m
    goal.time_allowance = Duration(seconds=distance_m / speed + 60.0).to_msg()
    return action.send(goal)


def py_costmap(costmap: Costmap):
    """nav2_msgs/Costmap as the PyCostmap2D of nav2_simple_commander (OccupancyGrid fields)."""
    m = costmap.metadata
    return PyCostmap2D(SimpleNamespace(
        header=costmap.header, data=costmap.data,
        info=SimpleNamespace(width=m.size_x, height=m.size_y, resolution=m.resolution,
                             origin=m.origin)))


def in_costmap(costmap, x, y):
    """(x, y) inside the costmap."""
    mx, my = costmap.worldToMap(x, y)
    return 0 <= mx < costmap.getSizeInCellsX() and 0 <= my < costmap.getSizeInCellsY()


def robot_footprint(node, tf_buffer, footprint):
    """Published (padded) footprint of a Nav2 costmap in base_frame (getFootprintInRobotFrame)."""
    if footprint is None:
        return None
    try:
        transform = tf_buffer.lookup_transform(
            node.get_parameter('base_frame').value, footprint.header.frame_id,
            Time.from_msg(footprint.header.stamp), Duration(seconds=0.1))
    except TransformException as error:
        node.get_logger().error(str(error), throttle_duration_sec=5.0)
        return None
    return do_transform_polygon_stamped(footprint, transform).polygon


class CollisionChecker(FootprintCollisionChecker):
    """
    FootprintCollisionChecker of nav2_simple_commander, zero-length edges included.

    Two footprint points in the same cell (the bevelled front of the rover) make the
    LineIterator of the library raise: that edge costs its single cell, as in nav2_costmap_2d.
    """

    def lineCost(self, x0, x1, y0, y1, step_size=0.5):  # noqa: N802  name of the library
        """Cost of the cell for a zero-length edge, else the cost along the edge."""
        if (x0, y0) == (x1, y1):
            return self.pointCost(x0, y0)
        return super().lineCost(x0, x1, y0, y1, step_size)


class Pid:
    """PID with integral clamp and antiwindup, as control_toolbox::Pid."""

    def __init__(self, p, i, d, i_max, i_min):
        """Gains and integral limits; errors reset."""
        self.p, self.i, self.d, self.i_max, self.i_min = p, i, d, i_max, i_min
        self.i_error = 0.0
        self.p_error_last = 0.0

    def compute_command(self, error, dt):
        """Command for `error` after `dt` seconds (0 if dt is not positive)."""
        if dt <= 0.0 or not math.isfinite(error):
            return 0.0
        self.i_error += dt * error
        if self.i != 0.0:  # antiwindup: i_error within i_min / i, i_max / i
            low, high = sorted((self.i_min / self.i, self.i_max / self.i))
            self.i_error = min(max(self.i_error, low), high)
        d_error = (error - self.p_error_last) / dt
        self.p_error_last = error
        return self.p * error + self.i * self.i_error + self.d * d_error


class ActionCall:
    """Goal of a ROS action sent from a tree node: state from the futures of rclpy."""

    def __init__(self, node, action_type, name):
        """Action client of `name`."""
        self.node, self.action_type, self.name = node, action_type, name
        self.client = ActionClient(node, action_type, name)
        self.goal_future = self.result_future = None
        self.cancelled = False

    def send(self, goal, feedback=None):
        """Send the goal; False if the server is not available."""
        if not self.client.wait_for_server(timeout_sec=5.0):
            self.node.get_logger().error(f'Action server {self.name} not available')
            return False
        self.result_future, self.cancelled = None, False
        self.goal_future = self.client.send_goal_async(goal, feedback_callback=feedback)
        self.goal_future.add_done_callback(self.goal_response)
        return True

    def goal_response(self, future):
        """Accepted: wait for the result (cancel if requested before)."""
        handle = future.result()
        if handle.accepted:
            if self.cancelled:
                handle.cancel_goal_async()
            self.result_future = handle.get_result_async()

    def accepted(self):
        """Goal answered and accepted."""
        return self.goal_future.done() and self.goal_future.result().accepted

    def ready(self):
        """Action server available."""
        return self.client.server_is_ready()

    def done(self):
        """Goal over (or rejected)."""
        if self.goal_future is None or not self.goal_future.done():
            return False
        return not self.accepted() or (self.result_future is not None
                                       and self.result_future.done())

    def wait(self):
        """Block until the goal is over (from the thread of the tree)."""
        while not self.done():
            time.sleep(0.01)

    def succeeded(self):
        """Goal over with success."""
        return (self.done() and self.accepted()
                and self.result_future.result().status == GoalStatus.STATUS_SUCCEEDED)

    def result(self):
        """Result of the goal, None if rejected."""
        return self.result_future.result().result if self.done() and self.accepted() else None

    def cancel(self):
        """Cancel the running goal, or the next accepted one."""
        self.cancelled = True
        if self.goal_future is not None and self.accepted() and not self.done():
            self.goal_future.result().cancel_goal_async()


# ---------- tree nodes ----------

class Leaf(py_trees.behaviour.Behaviour):
    """Tree node of mission.xml: ports from its XML attributes ("{key}" = blackboard key)."""

    def __init__(self, name, ports, context):
        """Ports and ROS context; blackboard keys of the ports."""
        super().__init__(name)
        self.ports = ports
        self.context = context
        self.node = context.node
        self.tf_buffer = context.tf_buffer
        self.blackboard = self.attach_blackboard_client(name)
        for value in ports.values():
            if value.startswith('{'):
                self.blackboard.register_key(value[1:-1], access=Access.WRITE)

    def get_input(self, port):
        """Value of an input port: blackboard entry or literal string."""
        value = self.ports[port]
        return self.blackboard.get(value[1:-1]) if value.startswith('{') else value

    def set_output(self, port, value):
        """Blackboard entry of an output port."""
        self.blackboard.set(self.ports[port][1:-1], value)

    def param(self, name):
        """Parameter of the ROS node."""
        return self.node.get_parameter(name).value

    def deadline_in(self, seconds_param):
        """Time `seconds_param` [s] from now."""
        return self.node.get_clock().now() + Duration(seconds=self.param(seconds_param))

    def log(self, message):
        """Info log of the ROS node."""
        self.node.get_logger().info(message)


class StatefulAction(Leaf):
    """StatefulActionNode: on_start at the first tick, then on_running; on_halted if halted."""

    def initialise(self):
        """Next tick starts the node."""
        self.started = False

    def update(self):
        """on_start the first time, then on_running."""
        if not self.started:
            self.started = True
            return self.on_start()
        return self.on_running()

    def terminate(self, new_status):
        """Halted while running (higher-priority branch or shutdown)."""
        if new_status == Status.INVALID and self.status == Status.RUNNING:
            self.on_halted()

    def on_halted(self):
        """Nothing to cancel by default."""


# ---------- exploration and sample selection ----------

class ArmAtHome(Leaf):
    """Mutual exclusion: Armando in HOME (service ArmAtHome of armando_pick_place_server)."""

    def __init__(self, name, ports, context):
        """Client of the ArmAtHome service."""
        super().__init__(name, ports, context)
        self.client = self.node.create_client(ArmAtHomeSrv, self.param('arm_at_home_service'))

    def update(self):
        """SUCCESS with the arm in HOME."""
        response = call(self.client, ArmAtHomeSrv.Request(), 2.0)
        if response is not None and response.at_home:
            return Status.SUCCESS
        self.node.get_logger().warn('ArmAtHome: arm not in HOME, Fra2mo does not move',
                                    throttle_duration_sec=5.0)
        return Status.FAILURE


class Patrol:
    """
    Patrol of the arena with FollowWaypoints of Nav2, the exploration with localization amcl.

    The map is already complete, so explore_lite would find no frontier. patrol.waypoints (x, y,
    yaw triplets in map); resume() starts from the first waypoint not reached yet, pause()
    cancels the goal (and its NavigateToPose); one pass, then it stops, as explore_lite when no
    frontier is left.
    """

    def __init__(self, node):
        """Waypoints from patrol.waypoints."""
        self.node = node
        self.follow = ActionCall(node, FollowWaypoints, 'follow_waypoints')
        self.nav2_active_client = node.create_client(
            Trigger, '/lifecycle_manager_navigation/is_active')
        self.nav2_active = False
        w = node.get_parameter('patrol.waypoints').value
        self.waypoints = [planar_pose('map', *w[i:i + 3]) for i in range(0, len(w), 3)]
        self.first = 0  # first waypoint of the running goal
        self.next = 0   # first waypoint not reached yet

    def ready(self):
        """Nav2 active (is_active of nav2_lifecycle_manager): before, waypoint_follower rejects."""
        if not self.nav2_active:
            response = call(self.nav2_active_client, Trigger.Request(), 1.0)
            self.nav2_active = response is not None and response.success
        return self.nav2_active and self.follow.ready()

    def resume(self):
        """FollowWaypoints from the first waypoint not reached yet."""
        if self.follow.succeeded():  # previous goal ended at the last waypoint
            self.next = len(self.waypoints)
        if self.next >= len(self.waypoints):
            return
        self.first = self.next
        self.node.get_logger().info(f'Patrol from waypoint {self.first + 1}')
        self.follow.send(FollowWaypoints.Goal(poses=self.waypoints[self.first:]), self.feedback)

    def feedback(self, msg):
        """First waypoint not reached yet."""
        self.next = self.first + msg.feedback.current_waypoint

    def pause(self):
        """Cancel the patrol goal."""
        self.follow.cancel()


class SetExploration(StatefulAction):
    """
    Exploration: localization slam, /explore/resume of explore_lite; localization amcl, Patrol.

    /explore/resume is published once explore_lite subscribes to it. On pause, explore_lite or
    Patrol cancel their goals of navigate_to_pose: wait exploration.pause_settle for that cancel,
    then for no active NavigateToPose goal, before any goal of the mission.
    """

    ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
              GoalStatus.STATUS_CANCELING)

    def __init__(self, name, ports, context):
        """Resume publisher (slam) and status of navigate_to_pose."""
        super().__init__(name, ports, context)
        self.patrol = context.patrol
        if self.patrol is None:
            self.resume_pub = self.node.create_publisher(Bool, '/explore/resume', 10)
        self.navigation_active = False
        self.node.create_subscription(
            GoalStatusArray, '/navigate_to_pose/_action/status',
            lambda msg: setattr(self, 'navigation_active',
                                any(s.status in self.ACTIVE for s in msg.status_list)), 10)

    def on_start(self):
        """Resume or pause on the first tick explore_lite / waypoint_follower can take it."""
        self.published = False
        return self.on_running()

    def on_running(self):
        """Publish once, then (pause) wait for the navigation goals to end."""
        enable = self.get_input('enable') == 'true'
        if not self.published:
            if (not self.patrol.ready() if self.patrol
                    else self.resume_pub.get_subscription_count() == 0):
                return Status.RUNNING  # waypoint_follower or explore_lite not started yet
            if self.patrol is None:
                self.resume_pub.publish(Bool(data=enable))
            elif enable:
                self.patrol.resume()
            else:
                self.patrol.pause()
            self.published = True
            self.settle_end = self.deadline_in('exploration.pause_settle')
            self.log(f'Exploration {"resumed" if enable else "paused"}')
            if enable:
                return Status.SUCCESS
        if self.node.get_clock().now() < self.settle_end or self.navigation_active:
            return Status.RUNNING
        return Status.SUCCESS


class WaitForSample(StatefulAction):
    """
    Next sample of the registry still DETECTED (not extracted, not excluded), and its pose (odom).

    Samples never attempted first (publication order), then the one attempted least recently, so a
    sample whose approach or pick failed is retried after the others.
    """

    def __init__(self, name, ports, context):
        """Subscription to the samples of the registry."""
        super().__init__(name, ports, context)
        self.samples = {}    # latest message of each id, in publication order
        self.attempts = {}   # id -> selection order of its latest attempt (1, 2, ...)
        self.selections = 0
        self.node.create_subscription(
            Sample, self.param('samples_topic'), lambda msg: self.samples.update({msg.id: msg}),
            QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_start(self):
        """Same as on_running."""
        return self.on_running()

    def on_running(self):
        """Never attempted (order 0) first, then least recently attempted; ties: first seen."""
        candidates = [s for s in list(self.samples.values()) if s.status == Sample.DETECTED]
        if not candidates:
            return Status.RUNNING
        sample = min(candidates, key=lambda s: self.attempts.get(s.id, 0))
        self.selections += 1
        self.attempts[sample.id] = self.selections
        p = sample.pose.pose.position
        self.log(f'Sample {sample.id} selected: {sample.color} at ({p.x:.3f}, {p.y:.3f})')
        self.set_output('sample', sample)
        self.set_output('sample_pose', sample.pose)
        return Status.SUCCESS


# ---------- approach: estimate of Fra2mo ----------

class ComputeApproachGoal(Leaf):
    """
    Approach goal (odom): container rear toward the sample, approach.distance behind the base.

    The sample is inside the view of the camera of Armando. max_attempts candidates evenly around
    the sample (step 2 pi / max_attempts: 0, +s, -s, +2s, ...), evaluated on the global costmap
    of Nav2 with its published (padded) footprint: footprint not on lethal or unknown cells, and
    a path of ComputePathToPose ending at the goal. Best: the feasible candidate farthest from
    the obstacles (lowest footprint cost, inflation of the global costmap); ties: shortest path.
    Synchronous: the paths are computed within one tick (the tree has no parallel branch).
    """

    def __init__(self, name, ports, context):
        """Clients of the global costmap and ComputePathToPose, published footprint."""
        super().__init__(name, ports, context)
        self.costmap_client = self.node.create_client(GetCostmap, '/global_costmap/get_costmap')
        self.compute_path = ActionCall(self.node, ComputePathToPose, 'compute_path_to_pose')
        self.footprint = None
        self.node.create_subscription(PolygonStamped, '/global_costmap/published_footprint',
                                      lambda msg: setattr(self, 'footprint', msg), 10)
        self.checker = CollisionChecker()

    def update(self):
        """Candidates around the sample, first one on the line sample -> rover, the best one."""
        sample = self.get_input('sample')
        response = call(self.costmap_client, GetCostmap.Request(), 5.0)
        footprint = robot_footprint(self.node, self.tf_buffer, self.footprint)
        frame = sample.pose.header.frame_id
        robot = frame_pose(self.node, self.tf_buffer, frame, self.param('base_frame'))
        if response is None or footprint is None or robot is None:
            self.node.get_logger().error('Global costmap, footprint or rover pose not available')
            return Status.FAILURE
        costmap = py_costmap(response.map)
        self.checker.setCostmap(costmap)
        dist, count = self.param('approach.distance'), self.param('approach.max_attempts')
        p, r = sample.pose.pose.position, robot.pose.position
        away = math.atan2(r.y - p.y, r.x - p.x)  # rover facing away from the sample
        feasible = []
        for attempt in range(count):
            k = (attempt + 1) // 2
            yaw = away + (k if attempt % 2 else -k) * 2.0 * math.pi / count
            goal = planar_pose(frame, p.x + dist * math.cos(yaw), p.y + dist * math.sin(yaw), yaw)
            cost = self.footprint_cost(goal, costmap, response.map.header.frame_id, footprint)
            length = self.path_length(goal) if cost is not None else None
            self.log(f'Approach goal {attempt + 1}: footprint cost {cost}, path {length}')
            if length is not None:
                feasible.append((cost, length, attempt + 1, goal))
        if not feasible:
            self.node.get_logger().error(f'No feasible approach goal for sample {sample.id}')
            return Status.FAILURE
        cost, length, index, goal = min(feasible, key=lambda c: c[:2])
        self.log(f'Approach goal {index} chosen: footprint cost {cost:.0f}, path {length:.2f} m')
        self.set_output('goal', goal)
        return Status.SUCCESS

    def footprint_cost(self, goal, costmap, costmap_frame, footprint):
        """Footprint cost of the goal on the global costmap, None if lethal, unknown or outside."""
        in_map = transform_pose(self.node, self.tf_buffer, goal, costmap_frame, 0.5)
        if in_map is None or not in_costmap(costmap, in_map.pose.position.x,
                                            in_map.pose.position.y):
            return None
        cost = self.checker.footprintCostAtPose(in_map.pose.position.x, in_map.pose.position.y,
                                                yaw_of(in_map.pose.orientation), footprint)
        return cost if cost < LETHAL_OBSTACLE else None

    def path_length(self, goal):
        """Length of the ComputePathToPose path to `goal`, None if none ends at the goal."""
        if not self.compute_path.send(ComputePathToPose.Goal(goal=goal)):
            return None
        self.compute_path.wait()
        result = self.compute_path.result()
        if not self.compute_path.succeeded() or not result.path.poses:
            return None
        in_path_frame = transform_pose(self.node, self.tf_buffer, goal,
                                       result.path.header.frame_id, 0.5)
        if (in_path_frame is None or distance(result.path.poses[-1], in_path_frame)
                > self.param('approach.path_tolerance')):
            return None
        return path_length(result.path)


class NavigateToGoal(StatefulAction):
    """NavigateToPose (Nav2) to the approach goal."""

    def __init__(self, name, ports, context):
        """Client of navigate_to_pose."""
        super().__init__(name, ports, context)
        self.navigate = ActionCall(self.node, NavigateToPose, 'navigate_to_pose')

    def on_start(self):
        """Send the goal."""
        sent = self.navigate.send(NavigateToPose.Goal(pose=self.get_input('goal')))
        return Status.RUNNING if sent else Status.FAILURE

    def on_running(self):
        """Result of NavigateToPose."""
        if not self.navigate.done():
            return Status.RUNNING
        succeeded = self.navigate.succeeded()
        self.log(f'NavigateToPose: {"succeeded" if succeeded else "failed"}')
        return Status.SUCCESS if succeeded else Status.FAILURE

    def on_halted(self):
        """Cancel the navigation."""
        self.navigate.cancel()


# ---------- final approach: estimate of Armando ----------

class SpinToSample(StatefulAction):
    """
    Rotation in place of the container rear toward the sample, in two phases.

      open loop: Spin (Nav2) toward the estimate of Fra2mo (sample_pose, registry), until the
      camera of Armando sees the sample;
      closed loop: angular speed from a PID on the horizontal angle of the sample from the
      optical axis of Armando (estimate of Armando), at most spin.max_angular_speed, on /cmd_vel
      like the behaviors of Nav2 (through collision_monitor); before each command the footprint
      is checked on the local costmap (CollisionChecker on costmap_raw and published_footprint,
      as the Spin of Nav2) over the rotation of the next spin.simulate_ahead_time. Stop when the
      sample is within spin.centering_tolerance.
    sample_pose: estimate of Fra2mo in, estimate of Armando out (odom).
    """

    def __init__(self, name, ports, context):
        """Spin client, tracker, /cmd_vel, local costmap and footprint."""
        super().__init__(name, ports, context)
        self.spin = ActionCall(self.node, Spin, 'spin')
        self.tracker = ArmandoTracker(self.node, self.tf_buffer, self.param('odom_frame'))
        self.cmd_vel_pub = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.costmap = None
        self.footprint = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(Costmap, '/local_costmap/costmap_raw',
                                      lambda msg: setattr(self, 'costmap', msg), latched)
        self.node.create_subscription(PolygonStamped, '/local_costmap/published_footprint',
                                      lambda msg: setattr(self, 'footprint', msg), 10)
        self.checker = CollisionChecker()

    def on_start(self):
        """Open loop: Spin toward the estimate of Fra2mo."""
        self.tracker.start(self.get_input('sample').color)
        self.closed_loop = False
        self.cancelling = False
        self.deadline = None
        angle = self.bearing(self.get_input('sample_pose'))
        if angle is None:
            return Status.FAILURE
        self.log(f'Spin of the rear toward the sample: {angle:.3f} rad')
        goal = Spin.Goal(target_yaw=angle, time_allowance=Duration(seconds=30.0).to_msg())
        return Status.RUNNING if self.spin.send(goal) else Status.FAILURE

    def on_halted(self):
        """Cancel the Spin, stop the closed loop."""
        self.spin.cancel()
        if self.closed_loop:
            self.stop_rotation()

    def on_running(self):
        """Spin until the camera of Armando sees the sample, then centre it in closed loop."""
        now = self.node.get_clock().now()
        # latest estimate of the camera of Armando, only if recent (the rover is turning)
        estimate = self.tracker.latest
        if estimate is not None and (now - Time.from_msg(estimate.header.stamp)
                                     > Duration(seconds=self.param('spin.estimate_age'))):
            estimate = None
        image = self.image_angle(estimate) if estimate is not None else None

        # open loop: Spin until the camera of Armando sees the sample
        if not self.closed_loop:
            if not self.spin.done():
                if image is not None and not self.cancelling:
                    self.log(f'Camera of Armando: sample at {image:.3f} rad, closed-loop centring')
                    self.spin.cancel()
                    self.cancelling = True
                return Status.RUNNING
            self.closed_loop = True
            # integral term within +- max_angular_speed, with antiwindup
            max_speed = self.param('spin.max_angular_speed')
            self.pid = Pid(self.param('spin.pid.p'), self.param('spin.pid.i'),
                           self.param('spin.pid.d'), max_speed, -max_speed)
            self.last_command = now

        # closed loop on the image of Armando
        if image is None:
            self.stop_rotation()
            if self.deadline is None:
                self.deadline = self.deadline_in('backup.detection_timeout')
            if now < self.deadline:
                return Status.RUNNING
            self.node.get_logger().error('The camera of Armando does not see the sample')
            return Status.FAILURE
        self.deadline = None
        if abs(image) <= self.param('spin.centering_tolerance'):
            self.stop_rotation()
            self.log(f'Spin done: sample centred in the camera of Armando ({image:.3f} rad)')
            self.set_output('sample_pose', estimate)
            return Status.SUCCESS
        return self.centre(image, now)

    def centre(self, image_angle, now):
        """
        One command of the closed loop.

        A positive image angle (sample right of the optical axis, camera looking backwards) needs
        a clockwise rotation.
        """
        max_speed = self.param('spin.max_angular_speed')
        dt = (now - self.last_command).nanoseconds * 1e-9
        speed = min(max(self.pid.compute_command(-image_angle, dt), -max_speed), max_speed)
        self.last_command = now
        current = self.pose()
        footprint = robot_footprint(self.node, self.tf_buffer, self.footprint)
        if current is None or footprint is None or self.costmap is None:
            self.stop_rotation()
            return Status.FAILURE
        self.checker.setCostmap(py_costmap(self.costmap))
        # footprint along the rotation of the next simulate_ahead_time, every spin.rotation_step
        ahead = speed * self.param('spin.simulate_ahead_time')
        steps = max(1, math.ceil(abs(ahead) / self.param('spin.rotation_step')))
        for i in range(1, steps + 1):
            theta = current.theta + ahead * i / steps
            if not self.collision_free(current.x, current.y, theta, footprint):
                self.stop_rotation()
                self.node.get_logger().error(
                    f'Closed-loop centring: collision ahead at {ahead * i / steps:.3f} rad')
                return Status.FAILURE
        self.cmd_vel_pub.publish(Twist(angular=Vector3(z=speed)))
        return Status.RUNNING

    def collision_free(self, x, y, theta, footprint):
        """Pose on the local costmap with the footprint below lethal (isCollisionFree of Nav2)."""
        if not in_costmap(self.checker.costmap_, x, y):
            self.node.get_logger().error('Closed-loop centring: pose off the local costmap')
            return False
        return self.checker.footprintCostAtPose(x, y, theta, footprint) < LETHAL_OBSTACLE

    def stop_rotation(self):
        """Zero velocity."""
        self.cmd_vel_pub.publish(Twist())

    def pose(self):
        """Pose of the rover in odom, the frame of the local costmap."""
        robot = frame_pose(self.node, self.tf_buffer, self.param('odom_frame'),
                           self.param('base_frame'))
        if robot is None:
            return None
        return Pose2D(x=robot.pose.position.x, y=robot.pose.position.y,
                      theta=yaw_of(robot.pose.orientation))

    def bearing(self, sample):
        """Rotation that turns the rear of the rover (-x) toward the sample (latest TF)."""
        in_base = transform_pose(self.node, self.tf_buffer, sample, self.param('base_frame'), 0.5,
                                 latest=True)
        if in_base is None:
            return None
        return math.atan2(-in_base.pose.position.y, -in_base.pose.position.x)

    def image_angle(self, sample):
        """Horizontal angle of the sample from the optical axis of Armando (x right, z forward)."""
        in_camera = transform_pose(self.node, self.tf_buffer, sample,
                                   self.param('spin.camera_frame'), 0.5, latest=True)
        if in_camera is None:
            return None
        return math.atan2(in_camera.pose.position.x, in_camera.pose.position.z)


class BackUpToSample(StatefulAction):
    """
    Sample at the pick distance from the base of Armando (TF, horizontal, eye-in-hand estimate).

    Accepted from backup.pick_distance to pick_distance + pick_tolerance. Farther: BackUp (Nav2)
    cancelled as soon as a new detection puts the sample within pick_distance + pick_tolerance
    (fine stop). Nearer (the sample reaches the lower border of the image of Armando and is no
    longer detected): DriveOnHeading (Nav2) forward, cancelled as soon as the sample is
    pick_distance + pick_tolerance / 2 away. At most one motion per direction (no oscillation);
    sample_pose: estimate of Armando out (odom), for the goal to Armando.
    """

    def __init__(self, name, ports, context):
        """Clients of backup and drive_on_heading, tracker."""
        super().__init__(name, ports, context)
        self.backup = ActionCall(self.node, BackUp, 'backup')
        self.forward = ActionCall(self.node, DriveOnHeading, 'drive_on_heading')
        self.tracker = ArmandoTracker(self.node, self.tf_buffer, self.param('odom_frame'))

    def on_start(self):
        """Track the sample with the camera of Armando."""
        self.tracker.start(self.get_input('sample').color)
        self.motion = None        # running motion: self.backup | self.forward
        self.backed = False       # BackUp already sent
        self.forwarded = False    # DriveOnHeading already sent
        self.cancelled = False    # fine stop of the running motion
        self.deadline = self.deadline_in('backup.detection_timeout')
        return Status.RUNNING

    def on_halted(self):
        """Cancel both motions."""
        self.backup.cancel()
        self.forward.cancel()

    def on_running(self):
        """Fine stop of the running motion, then window check or one more motion."""
        log = self.node.get_logger()
        target = self.param('backup.pick_distance')
        tolerance = self.param('backup.pick_tolerance')
        speed = self.param('backup.speed')
        estimate = self.tracker.latest
        if estimate is None:
            if self.motion is None and self.node.get_clock().now() >= self.deadline:
                log.error('The camera of Armando does not see the sample')
                return Status.FAILURE
            if self.motion is None or not self.motion.done():
                return Status.RUNNING
            # motion over and sample lost (e.g. at the lower border of the image)
            log.error('The camera of Armando lost the sample')
            return Status.FAILURE
        dist = self.arm_distance(estimate)
        if dist is None:
            self.on_halted()
            return Status.FAILURE

        # fine stop of the running motion on the eye-in-hand estimate
        if self.motion is not None:
            backing = self.motion is self.backup
            if not self.motion.done():
                if not self.cancelled and backing and dist <= target + tolerance:
                    self.backup.cancel()
                    self.cancelled = True
                elif not self.cancelled and not backing and dist >= target + tolerance / 2.0:
                    self.forward.cancel()
                    self.cancelled = True
                return Status.RUNNING
            self.motion = None
            self.cancelled = False

        # sample within the pick window
        if target <= dist <= target + tolerance:
            self.log(f'Sample {dist:.3f} m from the base of Armando')
            self.set_output('sample_pose', estimate)
            return Status.SUCCESS
        # too far: one BackUp of the distance left
        if dist > target + tolerance and not self.backed:
            self.log(f'Sample {dist:.3f} m from the base of Armando: back up '
                     f'{dist - target:.3f} m')
            if not send_straight(self.backup, dist - target, speed):
                return Status.FAILURE
            self.backed = True
            self.motion = self.backup
            return Status.RUNNING
        # too near: one DriveOnHeading forward to the middle of the window
        if dist < target and not self.forwarded:
            forward = target + tolerance / 2.0 - dist
            self.log(f'Sample {dist:.3f} m from the base of Armando: forward {forward:.3f} m')
            if not send_straight(self.forward, forward, speed):
                return Status.FAILURE
            self.forwarded = True
            self.motion = self.forward
            return Status.RUNNING
        log.error(f'Sample {dist:.3f} m from the base of Armando, outside the pick window')
        return Status.FAILURE

    def arm_distance(self, sample):
        """Horizontal distance base of Armando - sample estimate (latest TF)."""
        arm = frame_pose(self.node, self.tf_buffer, sample.header.frame_id,
                         self.param('arm_base_frame'))
        return distance(sample, arm) if arm is not None else None


# ---------- Armando and registry ----------

class PickPlaceSample(StatefulAction):
    """
    Goal "Sample pickup initialization" to Armando once Fra2mo stands still.

    BaseStopped within stop_timeout; Armando's phases logged.
    """

    def __init__(self, name, ports, context):
        """Clients of BaseStopped and of the pick and place action."""
        super().__init__(name, ports, context)
        self.base_stopped_client = self.node.create_client(BaseStopped, '~/base_stopped')
        self.pick_place = ActionCall(self.node, PickPlaceSampleAction,
                                     self.param('pick_place_action'))

    def on_start(self):
        """Wait for Fra2mo to stand still."""
        self.sent = False
        self.deadline = self.deadline_in('stop_timeout')
        return self.on_running()

    def on_running(self):
        """Goal once Fra2mo stands still, then its result."""
        if self.sent:
            if not self.pick_place.done():
                return Status.RUNNING
            result = self.pick_place.result()
            self.log(f'Armando result: {result.message if result else "goal rejected"}')
            return Status.SUCCESS if result and result.success else Status.FAILURE
        # the goal leaves only once Fra2mo stands still (the arm leaves HOME right after)
        response = call(self.base_stopped_client, BaseStopped.Request(), 2.0)
        if response is None or not response.stopped:
            if self.node.get_clock().now() < self.deadline:
                return Status.RUNNING
            self.node.get_logger().error('Fra2mo does not stand still: no goal to Armando')
            return Status.FAILURE
        goal = PickPlaceSampleAction.Goal(
            message=PickPlaceSampleAction.Goal.INITIALIZATION_MESSAGE,
            color=self.get_input('sample').color,
            sample_pose=copy.deepcopy(self.get_input('sample_pose')))
        goal.sample_pose.header.stamp = Time().to_msg()
        self.log(f'Fra2mo stopped: goal "{goal.message}" to Armando')
        self.sent = self.pick_place.send(
            goal, lambda msg: self.log(f'Armando: {msg.feedback.phase}'))
        return Status.RUNNING if self.sent else Status.FAILURE


class MarkSample(Leaf):
    """Sample NOT_EXTRACTED in the registry (no feasible approach goal)."""

    def __init__(self, name, ports, context):
        """Client of SetSampleStatus."""
        super().__init__(name, ports, context)
        self.client = self.node.create_client(SetSampleStatus, self.param('set_status_service'))

    def update(self):
        """Set the status; SUCCESS even if the registry does not answer."""
        sample = self.get_input('sample')
        request = SetSampleStatus.Request(pose=copy.deepcopy(sample.pose),
                                          status=Sample.NOT_EXTRACTED)
        request.pose.header.stamp = Time().to_msg()
        call(self.client, request, 5.0)
        self.log(f'Sample {sample.id} marked as not extracted')
        return Status.SUCCESS


# tree nodes, by their name in behavior_trees/mission.xml
LEAVES = {cls.__name__: cls for cls in (
    ArmAtHome, SetExploration, WaitForSample, ComputeApproachGoal, NavigateToGoal, SpinToSample,
    BackUpToSample, PickPlaceSample, MarkSample)}
