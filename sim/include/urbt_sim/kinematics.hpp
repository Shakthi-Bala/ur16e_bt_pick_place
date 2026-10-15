// Closed-form kinematics for the UR e-Series (DH convention, UR16e parameters).
//
// Frames: "base" and "tool0" exactly as in ur_description, i.e. the frames the
// UR controller reports. The MuJoCo world <-> base and tool0 <-> TCP transforms
// are applied by the caller.
#pragma once

#include <Eigen/Geometry>

#include <array>
#include <vector>

namespace urbt::sim {

using Vec6 = Eigen::Matrix<double, 6, 1>;

struct DhParams {
  // UR16e, from ur_description/config/ur16e/default_kinematics.yaml
  double d1 = 0.1807, a2 = -0.4784, a3 = -0.36, d4 = 0.17415, d5 = 0.11985, d6 = 0.11655;
};

class UrKinematics {
 public:
  explicit UrKinematics(DhParams p = {}) : p_(p) {}

  Eigen::Isometry3d forward(const Vec6& q) const;

  // All solutions (up to 8) for base->tool0, each angle in (-pi, pi], each
  // polished with Newton steps and verified against forward().
  std::vector<Vec6> inverse(const Eigen::Isometry3d& base_T_tool0) const;

 private:
  DhParams p_;
};

}  // namespace urbt::sim
