#include "armando_kdl/kdl_robot.hpp"

#include <algorithm>
#include <stdexcept>

#include <kdl/jntarray.hpp>
#include <kdl/jntspaceinertiamatrix.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf/model.h>

namespace armando_kdl
{

namespace
{

// Inertia of the subtree rooted at `element`, expressed in the frame of its parent segment tip,
// with every joint of the subtree at zero (rigid body).
KDL::RigidBodyInertia subtreeInertia(const KDL::TreeElementType & element)
{
  const KDL::Segment & segment = GetTreeElementSegment(element);
  KDL::RigidBodyInertia inertia = segment.getInertia();  // in the segment tip frame
  for (const auto & child : GetTreeElementChildren(element)) {
    inertia = inertia + subtreeInertia(child->second);
  }
  return segment.pose(0.0) * inertia;
}

// Chain base_link -> tip_link where every segment also carries the inertia of the tree branches
// that leave the chain at its tip (e.g. the gripper fingers, which are not on the path to the TCP):
// the dynamic model then includes the whole arm, not only the links between base and TCP.
KDL::Chain chainWithLumpedBranches(
  const KDL::Tree & tree, const std::string & base_link, const std::string & tip_link)
{
  KDL::Chain chain;
  if (!tree.getChain(base_link, tip_link, chain)) {
    throw std::runtime_error("no KDL chain from '" + base_link + "' to '" + tip_link + "'");
  }

  std::vector<std::string> chain_links;
  for (const KDL::Segment & segment : chain.segments) {
    chain_links.push_back(segment.getName());
  }
  auto on_chain = [&chain_links](const std::string & name) {
      return std::find(chain_links.begin(), chain_links.end(), name) != chain_links.end();
    };

  KDL::Chain lumped;
  for (KDL::Segment segment : chain.segments) {
    KDL::RigidBodyInertia inertia = segment.getInertia();
    const auto element = tree.getSegment(segment.getName());
    for (const auto & child : GetTreeElementChildren(element->second)) {
      if (!on_chain(child->first)) {
        inertia = inertia + subtreeInertia(child->second);
      }
    }
    segment.setInertia(inertia);
    lumped.addSegment(segment);
  }
  return lumped;
}

// Converts an Eigen vector into a KDL joint array.
KDL::JntArray toJntArray(const Eigen::VectorXd & v)
{
  KDL::JntArray a(static_cast<unsigned int>(v.size()));
  a.data = v;
  return a;
}

}  // namespace

// Builds a lumped KDL chain from URDF, extracts joint limits/damping, and initializes dynamics.
KDLRobot::KDLRobot(
  const std::string & robot_description, const std::string & base_link,
  const std::string & tip_link, const KDL::Vector & gravity)
{
  KDL::Tree tree;
  if (!kdl_parser::treeFromString(robot_description, tree)) {
    throw std::runtime_error("failed to build a KDL tree from robot_description");
  }
  chain_ = chainWithLumpedBranches(tree, base_link, tip_link);
  n_ = chain_.getNrOfJoints();

  // Joint names, effort limits and damping from the URDF, in chain order
  urdf::Model model;
  if (!model.initString(robot_description)) {
    throw std::runtime_error("failed to parse robot_description");
  }
  effort_limits_.resize(n_);
  damping_.resize(n_);
  for (const KDL::Segment & segment : chain_.segments) {
    const KDL::Joint & joint = segment.getJoint();
    if (joint.getType() == KDL::Joint::None) {
      continue;
    }
    const auto urdf_joint = model.getJoint(joint.getName());
    if (!urdf_joint || !urdf_joint->limits) {
      throw std::runtime_error("joint '" + joint.getName() + "' has no URDF limits");
    }
    const unsigned int i = static_cast<unsigned int>(joint_names_.size());
    joint_names_.push_back(joint.getName());
    effort_limits_(i) = urdf_joint->limits->effort;
    damping_(i) = urdf_joint->dynamics ? urdf_joint->dynamics->damping : 0.0;
  }

  dyn_param_ = std::make_unique<KDL::ChainDynParam>(chain_, gravity);
}

// Computes mass matrix, Coriolis, gravity, and damping torques for joint state (q, qd).
Dynamics KDLRobot::getDynamics(const Eigen::VectorXd & q, const Eigen::VectorXd & qd)
{
  const KDL::JntArray q_kdl = toJntArray(q);
  KDL::JntSpaceInertiaMatrix M(n_);
  KDL::JntArray c(n_), g(n_);
  if (dyn_param_->JntToMass(q_kdl, M) < 0 ||
    dyn_param_->JntToCoriolis(q_kdl, toJntArray(qd), c) < 0 ||
    dyn_param_->JntToGravity(q_kdl, g) < 0)
  {
    throw std::runtime_error("KDL dynamic solver failed");
  }
  return Dynamics{M.data, c.data, g.data, damping_.cwiseProduct(qd)};
}

}  // namespace armando_kdl
