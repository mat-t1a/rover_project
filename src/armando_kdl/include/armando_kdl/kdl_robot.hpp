// KDL model of the Armando arm: kinematic chain from the arm base to the end-effector (TCP) and
// joint-space dynamic model, used by the feedback linearization of armando_controller.
// Built from the robot_description of the complete rover (the arm is one branch of the tree).
//
// Dynamic model (Siciliano eq. 6.40-6.41, D = viscous joint damping of the URDF)
//   M(q) qdd + C(q, qd) qd + g(q) + D qd = tau
// M, C qd and g are computed by KDL::ChainDynParam (JntToMass, JntToCoriolis, JntToGravity).
#ifndef ARMANDO_KDL__KDL_ROBOT_HPP_
#define ARMANDO_KDL__KDL_ROBOT_HPP_

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/frames.hpp>

namespace armando_kdl
{

// Joint-space dynamic model at (q, qd), in chain order
struct Dynamics
{
  Eigen::MatrixXd inertia;   // M(q)
  Eigen::VectorXd coriolis;  // C(q, qd) qd
  Eigen::VectorXd gravity;   // g(q)
  Eigen::VectorXd friction;  // D qd (viscous joint damping of the URDF)
};

class KDLRobot
{
public:
  // gravity: gravity acceleration expressed in base_link
  KDLRobot(
    const std::string & robot_description, const std::string & base_link,
    const std::string & tip_link, const KDL::Vector & gravity = KDL::Vector(0.0, 0.0, -9.81));

  unsigned int getNrJnts() const {return n_;}
  const std::vector<std::string> & getJntNames() const {return joint_names_;}
  const Eigen::VectorXd & getJntEffortLimits() const {return effort_limits_;}

  Dynamics getDynamics(const Eigen::VectorXd & q, const Eigen::VectorXd & qd);

private:
  unsigned int n_;
  KDL::Chain chain_;
  std::vector<std::string> joint_names_;
  Eigen::VectorXd effort_limits_, damping_;
  std::unique_ptr<KDL::ChainDynParam> dyn_param_;
};

}  // namespace armando_kdl

#endif  // ARMANDO_KDL__KDL_ROBOT_HPP_
