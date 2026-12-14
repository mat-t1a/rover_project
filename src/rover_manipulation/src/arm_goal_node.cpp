// arm_goal_node: TCP pose goals of Armando, solved and planned by MoveIt.
//
//   ~/target_pose (geometry_msgs/PoseStamped, any TF frame) + parameter task_priority
//   (POSITION_FIRST | ORIENTATION_FIRST)
//        v
//   MoveIt approximate IK (LMA plugin, kinematics.yaml) of the planning group of the priority,
//   seeded with the current configuration. The IK validity callback rejects configurations in
//   collision, outside the tolerance of the primary task (POSITION_FIRST also rejects an
//   upside-down TCP) and with a link of the arm nearer than ik.min_self_distance to another
//   link of the robot; the plugin then restarts from random seeds until its timeout
//        v
//   one collision-free joint-space plan (move_group), executed by the FollowJointTrajectory
//   action of armando_controller
//        v
//   ~/goal_reached (std_msgs/Bool)
//
//   ~/named_target (std_msgs/String): group_state of the SRDF (e.g. "home"), same execution.
//
// Armando has 4 joints for the 6 components of the pose: the weight orientation_vs_position of
// the group decides which task wins. The IK runs here on the planning scene monitor (the
// validity callback needs the planning scene) and its solution is given to MoveGroupInterface as
// a joint target.
#include <cmath>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "Eigen/Geometry"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "moveit/collision_detection/collision_common.h"
#include "moveit/kinematics_base/kinematics_base.h"
#include "moveit/move_group_interface/move_group_interface.h"
#include "moveit/planning_scene_interface/planning_scene_interface.h"
#include "moveit/planning_scene_monitor/planning_scene_monitor.h"
#include "moveit/robot_state/robot_state.h"
#include "moveit_msgs/msg/collision_object.hpp"
#include "rclcpp/rclcpp.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using moveit::planning_interface::MoveGroupInterface;

class ArmGoalNode : public rclcpp::Node
{
public:
  // robot_description, robot_description_semantic and the MoveIt parameters come from the
  // launch file and are read by MoveGroupInterface and the planning scene monitor
  ArmGoalNode()
  : Node("arm_goal", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
  {
    planning_groups_["POSITION_FIRST"] =
      param<std::string>("planning_groups.position_first", "armando_arm_position_first");
    planning_groups_["ORIENTATION_FIRST"] =
      param<std::string>("planning_groups.orientation_first", "armando_arm_orientation_first");
    end_effector_link_ = param<std::string>("end_effector_link", "armando_tcp_link");
    // read at every target: changeable at runtime
    param<std::string>("task_priority", "POSITION_FIRST");
    param<double>("position_first.position_tolerance", 0.002);
    param<double>("position_first.max_orientation_error", 1.57);
    param<double>("orientation_first.orientation_tolerance", 0.02);
    param<double>("ik.min_self_distance", 0.005);
  }

  // Needs the node spinning (MoveGroupInterface waits for move_group)
  void init()
  {
    for (const auto & [priority, group] : planning_groups_) {
      auto & move_group = move_groups_[priority] =
        std::make_unique<MoveGroupInterface>(shared_from_this(), group);
      move_group->setEndEffectorLink(end_effector_link_);
      move_group->setPlanningTime(param<double>("planning.time", 5.0));
      move_group->setNumPlanningAttempts(param<int64_t>("planning.attempts", 3));
      move_group->setMaxVelocityScalingFactor(param<double>("planning.velocity_scaling", 0.5));
      move_group->setMaxAccelerationScalingFactor(
        param<double>("planning.acceleration_scaling", 0.5));
    }
    planning_frame_ = move_groups_.at("POSITION_FIRST")->getPlanningFrame();
    addGround(param<double>("ground.height", -0.002), param<double>("ground.size", 4.0));

    // Planning scene of move_group and current joint states, for the IK validity callback
    scene_monitor_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(
      shared_from_this(), "robot_description", "arm_goal_scene_monitor");
    scene_monitor_->startSceneMonitor();
    scene_monitor_->startStateMonitor();
    scene_monitor_->requestPlanningSceneState();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    goal_reached_pub_ = create_publisher<std_msgs::msg::Bool>(
      "~/goal_reached", rclcpp::QoS(1).transient_local());

    // IK, planning and execution block: own callback group, so that the other callbacks (joint
    // states of MoveIt, TF) keep running on the other executor threads
    rclcpp::SubscriptionOptions options;
    options.callback_group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    target_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "~/target_pose", 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        publishResult(moveTo(*msg));
      }, options);
    named_target_sub_ = create_subscription<std_msgs::msg::String>(
      "~/named_target", 10, [this](const std_msgs::msg::String::SharedPtr msg) {
        // joint-space goal: both groups have the same chain
        MoveGroupInterface & move_group = *move_groups_.at("POSITION_FIRST");
        publishResult(move_group.setNamedTarget(msg->data) && planAndExecute(move_group));
      }, options);
    RCLCPP_INFO(get_logger(), "Ready, planning frame %s", planning_frame_.c_str());
  }

private:
  template<typename T>
  T param(const std::string & name, const T & default_value)
  {
    if (!has_parameter(name)) {
      declare_parameter<T>(name, default_value);
    }
    return get_parameter(name).get_value<T>();
  }

  void publishResult(bool reached)
  {
    goal_reached_pub_->publish(std_msgs::msg::Bool().set__data(reached));
  }

  // Ground plane (box with its top face at `height`) as a collision object of the planning scene
  void addGround(double height, double size)
  {
    moveit_msgs::msg::CollisionObject ground;
    ground.id = "ground";
    ground.header.frame_id = planning_frame_;
    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    box.dimensions = {size, size, 0.1};
    geometry_msgs::msg::Pose pose;
    pose.position.z = height - 0.05;
    pose.orientation.w = 1.0;
    ground.primitives.push_back(box);
    ground.primitive_poses.push_back(pose);
    ground.operation = moveit_msgs::msg::CollisionObject::ADD;
    moveit::planning_interface::PlanningSceneInterface().applyCollisionObject(ground);
  }

  bool moveTo(const geometry_msgs::msg::PoseStamped & msg)
  {
    const std::string priority = get_parameter("task_priority").as_string();
    if (!move_groups_.count(priority)) {
      RCLCPP_WARN(get_logger(), "Unknown task_priority '%s'", priority.c_str());
      return false;
    }
    Eigen::Isometry3d target;
    try {  // target in the planning frame (the frame of the IK poses)
      tf2::fromMsg(
        tf_buffer_->transform(msg, planning_frame_, tf2::durationFromSec(0.5)).pose,
        target);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(get_logger(), "Target ignored: %s", e.what());
      return false;
    }
    std::vector<double> goal;
    if (!solveIk(priority, target, goal)) {
      RCLCPP_WARN(get_logger(), "%s: no valid IK solution", priority.c_str());
      return false;
    }
    MoveGroupInterface & move_group = *move_groups_.at(priority);
    move_group.setJointValueTarget(goal);
    return planAndExecute(move_group);
  }

  // One collision-free plan from the current state to the target of move_group, executed with
  // the FollowJointTrajectory action of armando_controller
  bool planAndExecute(MoveGroupInterface & move_group)
  {
    move_group.setStartStateToCurrentState();
    MoveGroupInterface::Plan plan;
    if (move_group.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_WARN(get_logger(), "No collision-free plan");
      return false;
    }
    const auto executed = move_group.execute(plan);
    if (executed != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_WARN(get_logger(), "Execution failed (MoveIt error %d)", executed.val);
    }
    return executed == moveit::core::MoveItErrorCode::SUCCESS;
  }

  // Approximate IK of the TCP pose with the solver of the group of the priority, seeded with the
  // current configuration. The validity callback rejects the solutions in collision, outside the
  // tolerance of the primary task, with POSITION_FIRST those with the TCP upside down (the local
  // minimum of LMA keeps the branch of the seed), and those with a link of the arm nearer than
  // ik.min_self_distance to another link: collision checking is binary, and a configuration
  // valid by a fraction of a millimetre (the elbow folded the other way above a sample near the
  // base of Armando) leaves no collision-free path to the next target nor back to HOME.
  bool solveIk(
    const std::string & priority, const Eigen::Isometry3d & target, std::vector<double> & goal)
  {
    const bool position_first = priority == "POSITION_FIRST";
    const double tolerance = get_parameter(
      position_first ?
      "position_first.position_tolerance" : "orientation_first.orientation_tolerance").as_double();
    const double max_orientation_error = position_first ?
      get_parameter("position_first.max_orientation_error").as_double() : M_PI;
    const double min_self_distance = get_parameter("ik.min_self_distance").as_double();

    if (!scene_monitor_->waitForCurrentRobotState(now(), 1.0)) {
      return false;
    }
    planning_scene_monitor::LockedPlanningSceneRO scene(scene_monitor_);
    moveit::core::RobotState state = scene->getCurrentState();
    const moveit::core::JointModelGroup * jmg =
      state.getJointModelGroup(planning_groups_.at(priority));
    state.enforceBounds(jmg);

    // smallest distance between the links of the group and the rest of the robot (pairs allowed
    // by the ACM of the SRDF ignored)
    collision_detection::DistanceRequest distance_request;
    distance_request.group_name = jmg->getName();
    distance_request.enableGroup(scene->getRobotModel());
    distance_request.acm = &scene->getAllowedCollisionMatrix();
    const moveit::core::GroupStateValidityCallbackFn valid =
      [&](moveit::core::RobotState * candidate, const moveit::core::JointModelGroup * group,
        const double * values) {
        candidate->setJointGroupPositions(group, values);
        candidate->update();
        const Eigen::Isometry3d & tcp = candidate->getGlobalLinkTransform(end_effector_link_);
        const double position_error = (tcp.translation() - target.translation()).norm();
        const double orientation_error =
          Eigen::AngleAxisd(tcp.linear().transpose() * target.linear()).angle();
        if ((position_first ? position_error : orientation_error) > tolerance ||
          orientation_error > max_orientation_error || scene->isStateColliding(*candidate))
        {
          return false;
        }
        collision_detection::DistanceResult distance;
        scene->getCollisionEnvUnpadded()->distanceSelf(distance_request, distance, *candidate);
        return distance.minimum_distance.distance >= min_self_distance;
      };
    kinematics::KinematicsQueryOptions options;
    options.return_approximate_solution = true;
    if (!state.setFromIK(jmg, target, end_effector_link_, 0.0, valid, options)) {
      return false;
    }
    state.copyJointGroupPositions(jmg, goal);
    return true;
  }

  std::map<std::string, std::string> planning_groups_;   // task priority -> planning group
  std::map<std::string, std::unique_ptr<MoveGroupInterface>> move_groups_;
  std::string end_effector_link_, planning_frame_;
  std::shared_ptr<planning_scene_monitor::PlanningSceneMonitor> scene_monitor_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr goal_reached_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr named_target_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ArmGoalNode>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin();});
  node->init();
  spinner.join();
  rclcpp::shutdown();
  return 0;
}
