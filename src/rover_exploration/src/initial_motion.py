#!/usr/bin/env python3
# Initial motion of the frontier exploration (launch/explore.launch.py starts explore_lite when
# this node exits). Waits for Nav2 active, then moves the rover with two behaviors of Nav2
# (behavior_server, collision-checked on the local costmap):
#   Spin by initial_spin_yaw, then DriveOnHeading of initial_drive_distance straight ahead.
# slam_toolbox processes a new scan only after a TRANSLATION, and with min_pass_through 2 a single
# scan leaves only a known disc of ~2.5 m around the rover: its rim is one ring-shaped frontier
# centred on the rover, which explore_lite would send again forever (verified in Gazebo after a
# pure spin). The short drive gives slam_toolbox a second scan from another pose and heading (the
# spin also turns the 7.5 deg rear blind sector of the LiDAR away).
import time

from nav2_msgs.action import DriveOnHeading
from nav2_simple_commander.robot_navigator import BasicNavigator
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger


def main():
    # Ctrl-C raises KeyboardInterrupt wherever the node is waiting (caught below)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    navigator = BasicNavigator('initial_motion')
    spin_yaw = navigator.declare_parameter('initial_spin_yaw', 1.57).value
    drive_distance = navigator.declare_parameter('initial_drive_distance', 0.3).value

    # Nav2 active: is_active of its lifecycle manager (BasicNavigator.waitUntilNav2Active also
    # waits for a lifecycle localizer, and slam_toolbox is not a lifecycle node in Humble)
    is_active = navigator.create_client(Trigger, '/lifecycle_manager_navigation/is_active')
    while True:
        is_active.wait_for_service()
        future = is_active.call_async(Trigger.Request())
        # timeout: a response lost right after the service discovery would block forever, so the
        # request is sent again
        rclpy.spin_until_future_complete(navigator, future, timeout_sec=1.0)
        if future.done() and future.result().success:
            break
        time.sleep(1.0)
    navigator.info('Nav2 active: initial spin and drive')

    navigator.spin(spin_dist=spin_yaw, time_allowance=60)
    while not navigator.isTaskComplete():
        pass

    # DriveOnHeading: not in the BasicNavigator of Humble
    drive = ActionClient(navigator, DriveOnHeading, 'drive_on_heading')
    drive.wait_for_server()
    goal = DriveOnHeading.Goal(speed=0.15, time_allowance=Duration(seconds=20).to_msg())
    goal.target.x = drive_distance
    future = drive.send_goal_async(goal)
    rclpy.spin_until_future_complete(navigator, future)
    if future.result().accepted:
        rclpy.spin_until_future_complete(navigator, future.result().get_result_async())
    rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:  # Ctrl+C on the launch before the initial motion is over
        pass
