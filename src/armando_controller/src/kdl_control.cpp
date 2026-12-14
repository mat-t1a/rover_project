#include "armando_controller/kdl_control.hpp"

namespace armando_controller
{

KDLController::KDLController(armando_kdl::KDLRobot & robot)
: robot_(robot)
{
}

Eigen::VectorXd KDLController::idCntr(
  const Eigen::VectorXd & q, const Eigen::VectorXd & qd, const JointReference & ref,
  const Eigen::VectorXd & error_integral, const JointGains & gains)
{
  const armando_kdl::Dynamics dyn = robot_.getDynamics(q, qd);
  const Eigen::VectorXd a = ref.qdd + gains.kd * (ref.qd - qd) + gains.kp * (ref.q - q) +
    gains.ki * error_integral;
  return dyn.inertia * a + dyn.coriolis + dyn.gravity + dyn.friction;
}

}  // namespace armando_controller
