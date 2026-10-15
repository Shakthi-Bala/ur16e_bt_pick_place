#pragma once

#include "urbt/interfaces.hpp"

namespace urbt {

// Top-down parallel-jaw grasps for box-like objects.
//
// TCP convention used everywhere in this repo: +z is the approach direction
// (pointing down for a top-down grasp), +y is the finger closing direction.
struct TopDownGraspParams {
  double max_opening = 0.085;      // Robotiq 2F-85 stroke
  double finger_clearance = 0.012; // opening must exceed object width by this much
  double pregrasp_height = 0.12;   // above the grasp pose
  double lift_height = 0.15;
  double max_finger_depth = 0.03;  // how far the TCP goes below the object top
  double min_tcp_height = 0.022;   // closed fingertips reach ~18 mm past the TCP
};

class TopDownGraspPlanner final : public GraspPlanner {
 public:
  explicit TopDownGraspPlanner(TopDownGraspParams params = {}) : p_(params) {}

  // Candidates: close across the short side first (both wrist directions),
  // then across the long side if it still fits in the gripper.
  std::vector<GraspCandidate> plan(const Detection& detection) override;

 private:
  TopDownGraspParams p_;
};

// TCP orientation for a top-down grasp whose fingers close along `closing_dir`
// (projected to the table plane).
Eigen::Matrix3d topDownRotation(const Eigen::Vector3d& closing_dir);

}  // namespace urbt
