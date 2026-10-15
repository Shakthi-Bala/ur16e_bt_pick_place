// MuJoCo world: owns model/data, steps physics, and runs the low-level
// controllers (joint trajectory follower, gripper) the way a robot controller
// box would. Everything above this talks to it through SimRobot.
#pragma once

#include "urbt_sim/kinematics.hpp"

#include <mujoco/mujoco.h>

#include <functional>
#include <string>
#include <vector>

namespace urbt::sim {

// Joint-space trajectory through piecewise-linear waypoints, timed with
// quintics (zero velocity and acceleration at the ends).
class ArmTrajectory {
 public:
  ArmTrajectory() = default;
  // Free-space path: each segment gets its own quintic, timed from per-joint
  // velocity/acceleration limits, so the arm briefly stops at every corner.
  ArmTrajectory(std::vector<Vec6> waypoints, const Vec6& vmax, const Vec6& amax,
                double min_segment_time = 0.15);
  // Dense path (Cartesian line): one quintic over the whole path, parameterized
  // by joint-space arc length, so the TCP moves smoothly along the line.
  static ArmTrajectory smooth(std::vector<Vec6> waypoints, double duration);
  Vec6 sample(double t) const;
  double duration() const { return times_.empty() ? 0.0 : times_.back(); }
  const std::vector<Vec6>& waypoints() const { return waypoints_; }
  bool empty() const { return waypoints_.empty(); }

 private:
  std::vector<Vec6> waypoints_;
  std::vector<double> times_;  // arrival time at each waypoint, times_[0] = 0
  std::vector<double> arc_;    // smooth mode: cumulative arc length per waypoint
};

class World {
 public:
  explicit World(const std::string& scene_xml);
  ~World();
  World(const World&) = delete;
  World& operator=(const World&) = delete;

  const mjModel* model() const { return m_; }
  mjModel* model() { return m_; }
  const mjData* data() const { return d_; }
  mjData* data() { return d_; }
  double time() const { return d_->time; }

  // Resets physics and puts the arm at `q` with the gripper open.
  void reset(const Vec6& q);
  // Advances physics by `seconds`, running the controllers every step.
  void step(double seconds);

  // --- arm ---
  Vec6 armQ() const;
  Vec6 armQd() const;
  void follow(ArmTrajectory traj);  // starts now
  bool following() const;           // reference still moving
  void holdCurrent();               // stop: hold the measured position
  const Vec6& reference() const { return ref_; }

  // --- gripper (Robotiq 2F-85) ---
  void commandGripper(double closed01);  // 0 = open, 1 = closed
  double gripperCommand() const { return grip_cmd_; }
  double fingerPosition() const;  // driver joint, 0 (open) .. 0.8 (closed)
  double fingerVelocity() const;

  // --- frames ---
  Eigen::Isometry3d tcpPose() const;
  Eigen::Isometry3d bodyPose(int body) const;
  Eigen::Isometry3d cameraPose(int cam) const;
  // ur_description frames, for the analytic IK
  const Eigen::Isometry3d& worldToBase() const { return world_T_base_; }
  const Eigen::Isometry3d& tool0ToTcp() const { return tool0_T_tcp_; }

  // --- ids ---
  int body(const char* name) const;
  int geom(const char* name) const;
  int arm_qpos[6]{}, arm_dof[6]{};
  int tcp_site = -1, robot_root = -1, gripper_root = -1, tool_root = -1;
  int left_pad_body = -1, right_pad_body = -1;

  // Called whenever the sim time crosses a multiple of frame_period (video capture).
  std::function<void()> on_frame;
  double frame_period = 1.0 / 30.0;

 private:
  void control();

  mjModel* m_ = nullptr;
  mjData* d_ = nullptr;
  int finger_qpos_ = -1, finger_dof_ = -1, finger_act_ = -1;
  ArmTrajectory traj_;
  double traj_start_ = 0.0;
  bool following_ = false;
  Vec6 ref_ = Vec6::Zero();
  double grip_cmd_ = 0.0;
  double next_frame_ = 0.0;
  Eigen::Isometry3d world_T_base_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d tool0_T_tcp_ = Eigen::Isometry3d::Identity();
};

Eigen::Isometry3d poseFrom(const double* pos, const double* xmat);

}  // namespace urbt::sim
