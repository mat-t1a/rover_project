// Joint-space reference q_d(t), qd_d(t), qdd_d(t) of the feedback linearization, built from the
// waypoints of a trajectory_msgs/JointTrajectory (e.g. the collision-free trajectory planned and
// time-parameterized by MoveIt).
//
// Between two waypoints (t_k, q_k, qd_k, qdd_k) and (t_k+1, ...) each joint follows the quintic
// polynomial that matches position, velocity and acceleration at both ends (the same
// interpolation as the "spline" of joint_trajectory_controller): the reference is continuous up
// to the acceleration, so the feedforward term M(q) qdd_d of the controller has no steps.
// Before the first waypoint the reference is the first waypoint; after the last one it holds the
// last position with zero velocity and acceleration.
#ifndef ARMANDO_CONTROLLER__JOINT_TRAJECTORY_HPP_
#define ARMANDO_CONTROLLER__JOINT_TRAJECTORY_HPP_

#include <vector>

#include <Eigen/Dense>

namespace armando_controller
{

struct JointReference
{
  Eigen::VectorXd q;    // q_d
  Eigen::VectorXd qd;   // qdot_d
  Eigen::VectorXd qdd;  // qddot_d
};

struct TrajectoryPoint
{
  double time;          // from the start of the trajectory [s]
  JointReference reference;
};

class JointTrajectory
{
public:
  // Constant reference (hold q)
  explicit JointTrajectory(const Eigen::VectorXd & q);

  // Waypoints with strictly increasing times and the same number of joints (throws
  // std::invalid_argument otherwise)
  explicit JointTrajectory(std::vector<TrajectoryPoint> points);

  // Time of the last waypoint
  double getDuration() const {return points_.back().time;}
  // Last waypoint position
  const Eigen::VectorXd & getGoal() const {return points_.back().reference.q;}

  JointReference sample(double t) const;

private:
  std::vector<TrajectoryPoint> points_;
};

}  // namespace armando_controller

#endif  // ARMANDO_CONTROLLER__JOINT_TRAJECTORY_HPP_
