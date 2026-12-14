// Torque (effort) controller of Armando: feedback linearization (inverse dynamics control) in
// joint space, Siciliano Sect. 6.4.2-6.4.3. The nonlinear dynamics computed by KDL
// (armando_kdl::KDLRobot, KDL::ChainDynParam) is cancelled with
//   tau = M(q) a + C(q, qd) qd + g(q) + D qd                              (eq. 6.42)
// so that qdd = a, and the new input a tracks the joint reference (q_d, qd_d, qdd_d) with
// position and velocity feedback (eq. 6.44-6.46) plus an integral term:
//   a = qdd_d + Kd (qd_d - qd) + Kp (q_d - q) + Ki int(q_d - q) dt
// The integral term removes the steady-state error left by unmodelled torques: the stiffness
// they see is M(q) Kp, very small on the wrist (tiny inertia). Error dynamics
//   s^3 + Kd s^2 + Kp s + Ki: stable for 0 <= Ki < Kd Kp (Ki = 0: plain PD feedback).
#ifndef ARMANDO_CONTROLLER__KDL_CONTROL_HPP_
#define ARMANDO_CONTROLLER__KDL_CONTROL_HPP_

#include <Eigen/Dense>

#include "armando_controller/joint_trajectory.hpp"
#include "armando_kdl/kdl_robot.hpp"

namespace armando_controller
{

struct JointGains
{
  double kp;
  double kd;
  double ki;
};

class KDLController
{
public:
  explicit KDLController(armando_kdl::KDLRobot & robot);

  // Joint torques tau; error_integral = int(q_d - q) dt
  Eigen::VectorXd idCntr(
    const Eigen::VectorXd & q, const Eigen::VectorXd & qd, const JointReference & ref,
    const Eigen::VectorXd & error_integral, const JointGains & gains);

private:
  armando_kdl::KDLRobot & robot_;
};

}  // namespace armando_controller

#endif  // ARMANDO_CONTROLLER__KDL_CONTROL_HPP_
