// armando_controller_node: effort control of the Armando arm of the rover.
//
//   ~/follow_joint_trajectory (control_msgs/action/FollowJointTrajectory, e.g. from MoveIt)
//        |  waypoints (t, q, qd, qdd) -> quintic interpolation q_d(t), qd_d(t), qdd_d(t)
//        v
//   joint-space feedback linearization on every /joint_states message (KDLController):
//        |  tau = M(q) a + C(q, qd) qd + g(q) + D qd, dynamic model of armando_kdl (KDL)
//        |  tau saturated at the URDF effort limits
//        v
//   /armando_effort_controller/commands (std_msgs/Float64MultiArray, JointGroupEffortController)
//
// At start-up the arm moves from the measured configuration to the home configuration. After
// each goal the arm holds its configuration: the last waypoint of a completed trajectory, the
// measured configuration after a cancel or a tolerance violation. A new goal preempts the
// active one.
#include <algorithm>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "armando_controller/joint_trajectory.hpp"
#include "armando_controller/kdl_control.hpp"
#include "armando_kdl/kdl_robot.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

using namespace armando_controller;
using armando_kdl::KDLRobot;
using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using GoalHandle = rclcpp_action::ServerGoalHandle<FollowJointTrajectory>;
using Result = FollowJointTrajectory::Result;

class ArmandoController : public rclcpp::Node
{
public:
  ArmandoController()
  : Node("armando_controller")
  {
    base_link_ = declare_parameter<std::string>("base_link", "armando_base_link");
    tip_link_ = declare_parameter<std::string>("tip_link", "armando_tcp_link");
    gravity_ = declare_parameter<std::vector<double>>("gravity", {0.0, 0.0, -9.81});
    gains_ = {declare_parameter<double>("joint.kp", 400.0),
      declare_parameter<double>("joint.kd", 40.0),
      declare_parameter<double>("joint.ki", 2000.0)};
    integral_limit_ = declare_parameter<double>("joint.integral_limit", 0.01);
    home_positions_ =
      declare_parameter<std::vector<double>>("home.positions", {0.0, 0.0, 0.0, 0.0});
    home_duration_ = declare_parameter<double>("home.duration", 2.0);
    position_tolerance_ = declare_parameter<double>("goal.position_tolerance", 0.01);
    velocity_tolerance_ = declare_parameter<double>("goal.velocity_tolerance", 0.05);
    time_tolerance_ = declare_parameter<double>("goal.time_tolerance", 1.0);

    command_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/armando_effort_controller/commands", 10);
    robot_description_sub_ = create_subscription<std_msgs::msg::String>(
      "/robot_description", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::String::SharedPtr msg) {loadModel(msg->data);});
    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {control(*msg);});
    action_server_ = rclcpp_action::create_server<FollowJointTrajectory>(
      this, "~/follow_joint_trajectory",
      [this](const rclcpp_action::GoalUUID &,
      std::shared_ptr<const FollowJointTrajectory::Goal> goal) {
        const auto & trajectory = goal->trajectory;
        const bool valid = robot_ && have_state_ && !trajectory.points.empty() &&
        jointIndices(trajectory.joint_names) &&
        std::all_of(
          trajectory.points.begin(), trajectory.points.end(), [&](const auto & p) {
            return p.positions.size() == trajectory.joint_names.size();
          });
        if (!valid) {
          RCLCPP_WARN(get_logger(), "Trajectory rejected: no model, no state or wrong joints");
        }
        return valid ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
        rclcpp_action::GoalResponse::REJECT;
      },
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<GoalHandle> goal_handle) {execute(goal_handle);});
  }

private:
  // KDL model from the robot_description published by robot_state_publisher
  void loadModel(const std::string & urdf)
  {
    if (robot_) {
      return;
    }
    robot_ = std::make_unique<KDLRobot>(
      urdf, base_link_, tip_link_, KDL::Vector(gravity_[0], gravity_[1], gravity_[2]));
    controller_ = std::make_unique<KDLController>(*robot_);
    const unsigned int n = robot_->getNrJnts();
    if (home_positions_.size() != n) {
      throw std::invalid_argument("home.positions must have one value per joint of the chain");
    }
    q_ = qd_ = error_integral_ = Eigen::VectorXd::Zero(n);
    RCLCPP_INFO(
      get_logger(), "KDL chain %s -> %s, %u joints", base_link_.c_str(),
      tip_link_.c_str(), n);
  }

  // Control loop, at the /joint_states rate
  void control(const sensor_msgs::msg::JointState & msg)
  {
    if (!robot_ || !readArmState(msg)) {
      return;
    }
    const rclcpp::Time now = get_clock()->now();
    if (!trajectory_) {  // start-up: measured configuration -> home configuration
      const Eigen::VectorXd zero = Eigen::VectorXd::Zero(q_.size());
      const Eigen::VectorXd home =
        Eigen::Map<const Eigen::VectorXd>(home_positions_.data(), q_.size());
      trajectory_.emplace(
        std::vector<TrajectoryPoint>{
        {0.0, {q_, zero, zero}}, {home_duration_, {home, zero, zero}}});
      trajectory_start_ = now;
    }
    const JointReference ref = trajectory_->sample((now - trajectory_start_).seconds());

    // Integral of the joint error, saturated (anti-windup)
    const double dt =
      last_control_time_ ? std::clamp((now - *last_control_time_).seconds(), 0.0, 0.02) : 0.0;
    error_integral_ = (error_integral_ + (ref.q - q_) * dt)
      .cwiseMax(-integral_limit_).cwiseMin(integral_limit_);
    last_control_time_ = now;

    const Eigen::VectorXd & tau_max = robot_->getJntEffortLimits();
    const Eigen::VectorXd tau = controller_->idCntr(q_, qd_, ref, error_integral_, gains_)
      .cwiseMax(-tau_max).cwiseMin(tau_max);
    std_msgs::msg::Float64MultiArray cmd;
    cmd.data.assign(tau.data(), tau.data() + tau.size());
    command_pub_->publish(cmd);

    if (active_goal_) {
      updateActiveGoal(now);
    }
  }

  // q, qd of the chain joints, by name (/joint_states also contains wheels, gripper, ...)
  bool readArmState(const sensor_msgs::msg::JointState & msg)
  {
    const auto & names = robot_->getJntNames();
    for (size_t j = 0; j < names.size(); ++j) {
      const size_t i = std::find(msg.name.begin(), msg.name.end(), names[j]) - msg.name.begin();
      if (i >= msg.position.size() || i >= msg.velocity.size()) {
        return false;
      }
      q_(j) = msg.position[i];
      qd_(j) = msg.velocity[i];
    }
    return have_state_ = true;
  }

  // Constant reference at the measured configuration
  void hold(const rclcpp::Time & now)
  {
    trajectory_.emplace(q_);
    trajectory_start_ = now;
  }

  // Index of each chain joint in `joint_names`; nullopt if they are not exactly the chain joints
  std::optional<std::vector<size_t>> jointIndices(const std::vector<std::string> & joint_names)
  const
  {
    const auto & names = robot_->getJntNames();
    std::vector<size_t> indices;
    for (const auto & name : names) {
      const auto it = std::find(joint_names.begin(), joint_names.end(), name);
      if (it == joint_names.end()) {
        return std::nullopt;
      }
      indices.push_back(it - joint_names.begin());
    }
    if (joint_names.size() != names.size()) {
      return std::nullopt;
    }
    return indices;
  }

  // Waypoints in chain order (missing velocities / accelerations are zero). The measured state
  // is prepended when the trajectory starts later than t = 0.
  void execute(const std::shared_ptr<GoalHandle> goal_handle)
  {
    const auto & trajectory = goal_handle->get_goal()->trajectory;
    const std::vector<size_t> index = *jointIndices(trajectory.joint_names);
    const Eigen::Index n = q_.size();
    auto select = [&](const std::vector<double> & values) {
        Eigen::VectorXd v = Eigen::VectorXd::Zero(n);
        for (Eigen::Index j = 0; j < n && values.size() == index.size(); ++j) {
          v(j) = values[index[j]];
        }
        return v;
      };
    std::vector<TrajectoryPoint> points;
    if (rclcpp::Duration(trajectory.points.front().time_from_start).seconds() > 0.0) {
      points.push_back({0.0, {q_, qd_, Eigen::VectorXd::Zero(n)}});
    }
    for (const auto & p : trajectory.points) {
      points.push_back(
        {rclcpp::Duration(p.time_from_start).seconds(),
          {select(p.positions), select(p.velocities), select(p.accelerations)}});
    }
    auto result = std::make_shared<Result>();
    try {
      trajectory_.emplace(points);
    } catch (const std::invalid_argument & e) {
      result->error_code = Result::INVALID_GOAL;
      result->error_string = e.what();
      goal_handle->abort(result);
      return;
    }
    if (active_goal_) {
      result->error_string = "preempted by a new trajectory";
      active_goal_->abort(result);
    }
    trajectory_start_ = get_clock()->now();
    active_goal_ = goal_handle;
    RCLCPP_INFO(get_logger(), "Executing a trajectory of %.2f s", trajectory_->getDuration());
  }

  // Cancel and completion of the active goal (called by the control loop)
  void updateActiveGoal(const rclcpp::Time & now)
  {
    auto result = std::make_shared<Result>();
    const double t = (now - trajectory_start_).seconds();
    const double error = (trajectory_->getGoal() - q_).cwiseAbs().maxCoeff();
    if (active_goal_->is_canceling()) {
      hold(now);
      active_goal_->canceled(result);
    } else if (t >= trajectory_->getDuration() && error <= position_tolerance_ &&
      qd_.cwiseAbs().maxCoeff() <= velocity_tolerance_)
    {
      active_goal_->succeed(result);
      RCLCPP_INFO(get_logger(), "Trajectory completed (max joint error %.4f rad)", error);
    } else if (t > trajectory_->getDuration() + time_tolerance_) {
      hold(now);
      result->error_code = Result::GOAL_TOLERANCE_VIOLATED;
      active_goal_->abort(result);
      RCLCPP_WARN(get_logger(), "Trajectory aborted: max joint error %.4f rad", error);
    } else {
      return;
    }
    active_goal_.reset();
  }

  // Parameters
  std::string base_link_, tip_link_;
  std::vector<double> gravity_, home_positions_;
  JointGains gains_;
  double integral_limit_, home_duration_;
  double position_tolerance_, velocity_tolerance_, time_tolerance_;

  // Model, controller, state, reference
  std::unique_ptr<KDLRobot> robot_;
  std::unique_ptr<KDLController> controller_;
  Eigen::VectorXd q_, qd_, error_integral_;       // error_integral_ = int(q_d - q) dt
  std::optional<rclcpp::Time> last_control_time_;
  bool have_state_ = false;
  std::optional<JointTrajectory> trajectory_;
  rclcpp::Time trajectory_start_;
  std::shared_ptr<GoalHandle> active_goal_;

  // ROS interfaces
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr command_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp_action::Server<FollowJointTrajectory>::SharedPtr action_server_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArmandoController>());
  rclcpp::shutdown();
  return 0;
}
