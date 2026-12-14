#include "armando_controller/joint_trajectory.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace armando_controller
{

namespace
{

// Quintic polynomial between (p0, v0, a0) at time 0 and (p1, v1, a1) at time T, evaluated at
// t in [0, T] (all joints at once)
JointReference quintic(const JointReference & start, const JointReference & end, double T, double t)
{
  const Eigen::VectorXd & p0 = start.q, & v0 = start.qd, & a0 = start.qdd;
  const Eigen::VectorXd & p1 = end.q, & v1 = end.qd, & a1 = end.qdd;
  const double T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;

  const Eigen::VectorXd c3 =
    (20.0 * (p1 - p0) - (8.0 * v1 + 12.0 * v0) * T - (3.0 * a0 - a1) * T2) / (2.0 * T3);
  const Eigen::VectorXd c4 =
    (30.0 * (p0 - p1) + (14.0 * v1 + 16.0 * v0) * T + (3.0 * a0 - 2.0 * a1) * T2) / (2.0 * T4);
  const Eigen::VectorXd c5 =
    (12.0 * (p1 - p0) - 6.0 * (v1 + v0) * T - (a0 - a1) * T2) / (2.0 * T5);

  const double t2 = t * t, t3 = t2 * t, t4 = t3 * t, t5 = t4 * t;
  return {
    p0 + v0 * t + 0.5 * a0 * t2 + c3 * t3 + c4 * t4 + c5 * t5,
    v0 + a0 * t + 3.0 * c3 * t2 + 4.0 * c4 * t3 + 5.0 * c5 * t4,
    a0 + 6.0 * c3 * t + 12.0 * c4 * t2 + 20.0 * c5 * t3};
}

}  // namespace

JointTrajectory::JointTrajectory(const Eigen::VectorXd & q)
: points_{{0.0, {q, Eigen::VectorXd::Zero(q.size()), Eigen::VectorXd::Zero(q.size())}}}
{
}

JointTrajectory::JointTrajectory(std::vector<TrajectoryPoint> points)
: points_(std::move(points))
{
  if (points_.empty()) {
    throw std::invalid_argument("empty trajectory");
  }
  const Eigen::Index n = points_.front().reference.q.size();
  for (size_t k = 0; k < points_.size(); ++k) {
    const JointReference & r = points_[k].reference;
    if (r.q.size() != n || r.qd.size() != n || r.qdd.size() != n) {
      throw std::invalid_argument("trajectory points with different numbers of joints");
    }
    if (k > 0 && points_[k].time <= points_[k - 1].time) {
      throw std::invalid_argument("trajectory times must be strictly increasing");
    }
  }
}

JointReference JointTrajectory::sample(double t) const
{
  if (t <= points_.front().time) {
    return points_.front().reference;
  }
  if (t >= points_.back().time) {
    const Eigen::VectorXd & q = points_.back().reference.q;
    return {q, Eigen::VectorXd::Zero(q.size()), Eigen::VectorXd::Zero(q.size())};
  }
  // First waypoint after t (exists: t < last time)
  const auto next = std::upper_bound(
    points_.begin(), points_.end(), t,
    [](double time, const TrajectoryPoint & p) {return time < p.time;});
  const auto prev = std::prev(next);
  return quintic(prev->reference, next->reference, next->time - prev->time, t - prev->time);
}

}  // namespace armando_controller
