#include "urbt/grasp_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace urbt {

Eigen::Matrix3d topDownRotation(const Eigen::Vector3d& closing_dir) {
  Eigen::Vector3d y(closing_dir.x(), closing_dir.y(), 0.0);
  y.normalize();
  const Eigen::Vector3d z(0.0, 0.0, -1.0);
  Eigen::Matrix3d r;
  r.col(0) = y.cross(z);
  r.col(1) = y;
  r.col(2) = z;
  return r;
}

std::vector<GraspCandidate> TopDownGraspPlanner::plan(const Detection& d) {
  const Eigen::Matrix3d obj = d.pose.linear();
  const Eigen::Vector3d center = d.pose.translation();
  const double top = center.z() + 0.5 * d.size.z();
  const double depth = std::min(p_.max_finger_depth, 0.5 * d.size.z());

  // (closing axis in object frame, width the fingers have to span)
  struct Axis {
    Eigen::Vector3d dir;
    double width;
    const char* name;
  };
  const Axis axes[] = {
      {obj.col(1), d.size.y(), "across-width"},
      {obj.col(0), d.size.x(), "across-length"},
  };

  std::vector<GraspCandidate> out;
  for (const Axis& axis : axes) {
    if (axis.width + p_.finger_clearance > p_.max_opening) continue;
    for (double sign : {1.0, -1.0}) {
      GraspCandidate c;
      Pose grasp = Pose::Identity();
      grasp.linear() = topDownRotation(sign * axis.dir);
      grasp.translation() =
          Eigen::Vector3d(center.x(), center.y(), std::max(top - depth, p_.min_tcp_height));
      c.grasp = grasp;
      c.pregrasp = grasp;
      c.pregrasp.translation().z() += p_.pregrasp_height;
      c.lift = grasp;
      c.lift.translation().z() += p_.lift_height;
      const Eigen::Vector3d y = c.grasp.linear().col(1);
      const double yaw_deg = std::atan2(y.y(), y.x()) * 180.0 / M_PI;
      char label[64];
      std::snprintf(label, sizeof(label), "%s yaw=%.0f", axis.name, yaw_deg);
      c.label = label;
      out.push_back(c);
    }
  }
  return out;
}

std::string_view toString(FailureCode code) {
  switch (code) {
    case FailureCode::kNone: return "none";
    case FailureCode::kNotDetected: return "not_detected";
    case FailureCode::kNoPlan: return "no_plan";
    case FailureCode::kExecution: return "execution";
    case FailureCode::kGripper: return "gripper";
    case FailureCode::kEmptyGrasp: return "empty_grasp";
    case FailureCode::kNoCandidates: return "no_candidates";
    case FailureCode::kNotPlaced: return "not_placed";
    case FailureCode::kCancelled: return "cancelled";
  }
  return "unknown";
}

}  // namespace urbt
