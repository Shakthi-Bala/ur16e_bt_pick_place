// Motion planning against the MuJoCo scene: collision checking, RRT-Connect,
// shortcutting, and straight-line Cartesian paths.
#pragma once

#include "urbt_sim/kinematics.hpp"
#include "urbt_sim/world.hpp"

#include <optional>
#include <random>
#include <string>
#include <vector>

namespace urbt::sim {

// Collision checks on a private copy of the model, so planning never touches
// the physics state. Robot geoms get a margin so paths keep some clearance.
class CollisionChecker {
 public:
  explicit CollisionChecker(const World& world, double clearance = 0.005);
  ~CollisionChecker();
  CollisionChecker(const CollisionChecker&) = delete;
  CollisionChecker& operator=(const CollisionChecker&) = delete;

  // Copies object and obstacle poses from the live simulation.
  void syncFrom(const mjData* live);
  // Carry `body` with the gripper: its pose follows the TCP during checks.
  void attach(int body, const Eigen::Isometry3d& tcp_T_body);
  void detach() { attached_ = -1; }
  // Contacts between the robot and this body are allowed (approach / grasp).
  void allowTouching(int body) { touch_ok_ = body; }
  // Contacts between the attached body and the table are allowed (lift / set down).
  void allowAttachedOnSupport(bool ok) { attached_support_ok_ = ok; }

  bool isFree(const Vec6& q);
  bool segmentFree(const Vec6& a, const Vec6& b, double resolution = 0.02);
  // Names of the last colliding pair, for logs.
  const std::string& lastCollision() const { return last_; }

 private:
  bool robotGeom(int g) const;
  bool gripperGeom(int g) const;

  const World& world_;
  mjModel* m_ = nullptr;
  mjData* d_ = nullptr;
  double clearance_;
  std::vector<char> robot_geom_, gripper_geom_;
  int table_geom_ = -1;
  int attached_ = -1;
  int attached_qpos_ = -1;
  Eigen::Isometry3d tcp_T_attached_ = Eigen::Isometry3d::Identity();
  int touch_ok_ = -1;
  bool attached_support_ok_ = false;
  std::string last_;
};

struct JointBounds {
  Vec6 lo, hi;
  static JointBounds ur16e();  // planning bounds, tighter than the hardware limits
};

// Weighted joint-space distance: the big joints move more mass.
double jointDistance(const Vec6& a, const Vec6& b);

// RRT-Connect between two configurations. Tries the straight line first.
std::optional<std::vector<Vec6>> rrtConnect(CollisionChecker& cc, const Vec6& start,
                                            const Vec6& goal, const JointBounds& bounds,
                                            std::mt19937& rng, int max_iterations = 4000);

// Randomized shortcutting, then drops redundant waypoints.
std::vector<Vec6> shortcut(CollisionChecker& cc, std::vector<Vec6> path, std::mt19937& rng,
                           int attempts = 60);

// Straight TCP line from the current configuration to `goal` (world frame),
// solved with the analytic IK every `step` meters and checked for joint jumps
// and collisions.
std::optional<std::vector<Vec6>> cartesianPath(CollisionChecker& cc, const UrKinematics& kin,
                                               const World& world, const Vec6& start,
                                               const Eigen::Isometry3d& goal_tcp,
                                               double step = 0.005);

// IK for a world-frame TCP pose: all solutions inside `bounds`, nearest to
// `reference` first (angles unwrapped toward the reference).
std::vector<Vec6> solveTcp(const UrKinematics& kin, const World& world,
                           const Eigen::Isometry3d& world_T_tcp, const Vec6& reference,
                           const JointBounds& bounds);

}  // namespace urbt::sim
