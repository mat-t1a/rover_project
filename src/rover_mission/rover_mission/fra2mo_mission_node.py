"""
fra2mo_mission_node: mission of Fra2mo as a Behavior Tree (py_trees).

  behavior_trees/mission.xml: explore (explore_lite with localization slam, Patrol of the saved
  map with amcl) -> sample of the registry -> pause the exploration ->
  approach goal checked on Nav2 -> NavigateToPose, Spin toward the estimate of Fra2mo until the
  camera of Armando sees the sample, then closed-loop rotation on its image, BackUp with it ->
  PickPlaceSample to Armando -> resume the exploration. Only a sample without a feasible
  approach goal is marked NOT_EXTRACTED; after any other failure it stays DETECTED and is
  retried after the other samples. Before each motion of Fra2mo: ArmAtHome of Armando.
  ~/base_stopped (rover_interfaces/BaseStopped): Fra2mo stands still, odometry speeds below
  linear_speed_threshold / angular_speed_threshold (mutual exclusion: Armando leaves HOME only
  then)

As in the Robotics Lab class reference: the executor on its own thread, the tree ticked on the
main thread. mission.xml keeps the BehaviorTree.CPP v4 format; its control nodes map to py_trees
(Sequence, Fallback = Selector, both with memory; Repeat; ForceFailure = SuccessIsFailure;
Sleep = Timer).
"""

import math
import os
import threading
import time
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import py_trees
from py_trees.common import Status
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rover_interfaces.srv import BaseStopped
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from rover_mission.mission_nodes import LEAVES, MissionContext, Patrol


def build(element, context):
    """py_trees behaviour of an element of mission.xml, with its children."""
    children = [build(child, context) for child in element]
    name = element.get('name', element.tag)
    if element.tag == 'Sequence':
        return py_trees.composites.Sequence(name, memory=True, children=children)
    if element.tag == 'Fallback':
        return py_trees.composites.Selector(name, memory=True, children=children)
    if element.tag == 'Repeat':  # num_cycles -1: forever
        return py_trees.decorators.Repeat(name, children[0], int(element.get('num_cycles')))
    if element.tag == 'ForceFailure':
        return py_trees.decorators.SuccessIsFailure(name, children[0])
    if element.tag == 'Sleep':
        return py_trees.timers.Timer(name, float(element.get('msec')) / 1000.0)
    ports = {port: value for port, value in element.attrib.items() if port != 'name'}
    return LEAVES[element.tag](name, ports, context)


def load_tree(tree_file, context):
    """Tree main_tree_to_execute of a BehaviorTree.CPP v4 XML file."""
    root = ElementTree.parse(tree_file).getroot()
    main = root.find(f"BehaviorTree[@ID='{root.get('main_tree_to_execute')}']")
    return py_trees.trees.BehaviourTree(build(main[0], context))


class BaseStoppedServer:
    """
    Mutual exclusion: BaseStopped from the odometry of Fra2mo.

    Own callback group: answered while the other callbacks are busy.
    """

    def __init__(self, node):
        """Odometry subscription and ~/base_stopped service."""
        self.linear_threshold = node.get_parameter('linear_speed_threshold').value
        self.angular_threshold = node.get_parameter('angular_speed_threshold').value
        self.linear_speed = self.angular_speed = math.inf
        group = ReentrantCallbackGroup()
        node.create_subscription(Odometry, node.get_parameter('odom_topic').value, self.odometry,
                                 10, callback_group=group)
        node.create_service(BaseStopped, '~/base_stopped', self.base_stopped,
                            callback_group=group)

    def odometry(self, msg):
        """Latest speeds of Fra2mo."""
        self.linear_speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        self.angular_speed = abs(msg.twist.twist.angular.z)

    def base_stopped(self, request, response):
        """Fra2mo stands still: both speeds below their thresholds."""
        response.stopped = (self.linear_speed <= self.linear_threshold
                            and self.angular_speed <= self.angular_threshold)
        return response


def main(args=None):
    """Tick the mission tree until shutdown."""
    # Ctrl-C stops the loop below (KeyboardInterrupt), then the tree is halted with ROS still up
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    # parameters of the tree nodes: all in config/mission.yaml
    node = Node('fra2mo_mission', automatically_declare_parameters_from_overrides=True)
    tree_file = node.declare_parameter('tree_file', os.path.join(
        get_package_share_directory('rover_mission'), 'behavior_trees', 'mission.xml')).value
    BaseStoppedServer(node)

    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin)
    spinner.start()

    # exploration of SetExploration: explore_lite with slam, patrol of the saved map with amcl
    patrol = Patrol(node) if node.get_parameter('localization').value == 'amcl' else None
    tree = load_tree(tree_file, MissionContext(node, tf_buffer, patrol))
    node.get_logger().info(f'Mission tree loaded: {tree_file}')

    # the root Repeat keeps the mission running: the loop ends only on shutdown
    try:
        while rclpy.ok():
            tree.tick()
            if tree.root.status != Status.RUNNING:
                break
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        tree.interrupt()
        executor.shutdown()
        spinner.join()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
