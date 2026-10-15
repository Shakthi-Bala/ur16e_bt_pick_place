// Randomized pick-and-place scenes. One seed fully determines a scene, so
// both trees can be run on exactly the same set of problems.
#pragma once

#include "urbt_sim/world.hpp"

#include <cstdint>
#include <string>

namespace urbt::sim {

struct ScenarioMix {
  double p_occluder = 0.35;  // tall panel between the home camera and the object
  double p_wall = 0.35;      // wall right next to the object's long side
  double calib_trans_sigma = 0.002;   // m, hand-eye calibration error
  double calib_rot_sigma_deg = 0.3;
};

struct Scenario {
  uint32_t seed = 0;
  Eigen::Vector3d target_half = Eigen::Vector3d(0.03, 0.02, 0.025);
  Eigen::Vector3d target_pos = Eigen::Vector3d::Zero();
  double target_yaw = 0.0;
  double target_friction = 0.9;
  Eigen::Vector3d distractor_a = Eigen::Vector3d::Zero(), distractor_b = Eigen::Vector3d::Zero();
  double distractor_a_yaw = 0.0, distractor_b_yaw = 0.0;
  bool occluded = false;
  Eigen::Vector3d occluder_pos = Eigen::Vector3d(3, 0, 0.10);
  double occluder_yaw = 0.0;
  bool walled = false;
  Eigen::Vector3d wall_pos = Eigen::Vector3d(3, 1, 0.04);
  double wall_yaw = 0.0;
  Eigen::Isometry3d camera_error = Eigen::Isometry3d::Identity();

  std::string tags() const;  // e.g. "occluded+wall", "nominal"
  std::string json() const;
};

Scenario sampleScenario(uint32_t seed, const ScenarioMix& mix = {});

// Resets the world with the arm at `home`, builds the scene, and lets objects settle.
void applyScenario(World& world, const Scenario& s, const Vec6& home);

// Ground truth: object resting inside the place zone (any face down), gripper open.
bool objectPlaced(const World& world, const Scenario& s, const Eigen::Vector3d& place_target);

}  // namespace urbt::sim
