// The MuJoCo implementation of the robot interfaces the behavior tree uses.
//
//   Perception    wrist RGB-D render -> color segmentation -> back-projected
//                 points -> box pose (a stand-in for a learned detector)
//   MotionPlanner analytic IK + RRT-Connect (free space) or a straight
//                 Cartesian line (approach / lift / place), executed by the
//                 joint trajectory follower in World
//   Gripper       Robotiq 2F-85; "holding" = fingers stopped before closing,
//                 which is how the real gripper reports object detection
#pragma once

#include "urbt/grasp_planner.hpp"
#include "urbt/interfaces.hpp"
#include "urbt_sim/camera.hpp"
#include "urbt_sim/planner.hpp"
#include "urbt_sim/world.hpp"

#include <functional>
#include <map>
#include <memory>
#include <random>
#include <string>

namespace urbt::sim {

struct SimRobotOptions {
  Vec6 home = (Vec6() << -0.28, -2.46, 2.24, -1.93, -1.39, 1.30).finished();
  Vec6 scan = (Vec6() << -0.10, -1.203, 0.374, -0.742, -1.571, 1.471).finished();
  // Looking straight down over the place zone; solved with the IK at startup.
  Eigen::Vector3d scan_place_tcp = Eigen::Vector3d(0.47, -0.30, 0.55);
  // Half of the UR16e joint speed limits (120/120/180/180/180/180 deg/s).
  Vec6 vmax = (Vec6() << 1.0, 1.0, 1.5, 1.6, 1.6, 1.6).finished();
  Vec6 amax = (Vec6() << 2.5, 2.5, 3.0, 4.0, 4.0, 4.0).finished();
  double linear_speed = 0.12;  // m/s, approach / lift / place
  int planner_iterations = 4000;

  int image_width = 320, image_height = 240;
  int min_pixels = 60;       // fewer visible object pixels -> "not detected"
  int min_top_pixels = 25;   // need part of the top face to estimate the pose
  double depth_noise = 0.0015;

  double holding_threshold = 0.70;  // driver joint (rad); empty close ends at ~0.78
  double settle_tolerance = 0.012;  // rad, max joint error to call a move done
  double settle_timeout = 1.0;      // s after the trajectory ends
  double tracking_abort = 0.25;     // rad, something is blocking the arm
};

struct DetectionDebug {
  double time = 0.0;
  RgbdFrame frame;
  std::vector<uint8_t> mask;  // 1 = object pixel
  std::optional<Detection> result;
};

class SimRobot final : public Perception, public MotionPlanner, public Gripper {
 public:
  SimRobot(World& world, SimRobotOptions options, uint32_t seed);
  ~SimRobot() override;

  Robot robot() { return Robot{this, this, this, &grasps_}; }
  const SimRobotOptions& options() const { return opt_; }
  // Hand-eye calibration error: the robot believes the camera is at
  // true_pose * error.
  void setCameraCalibrationError(const Eigen::Isometry3d& error) { cam_error_ = error; }

  std::optional<Detection> detect(const std::string& object) override;
  JobPtr moveTo(const Pose& goal, MotionType type) override;
  JobPtr moveToNamed(const std::string& name) override;
  JobPtr open() override;
  JobPtr close() override;
  bool holdingObject() override;

  std::function<void(const DetectionDebug&)> on_detection;
  std::function<void(const std::string&)> on_log;

 private:
  friend class MotionJob;
  friend class GripperJob;

  JobPtr startMotion(std::optional<ArmTrajectory> traj, const std::string& why);
  // Sets up the collision checker for the next plan: live object poses, the
  // carried object (if any), and which contacts a linear move may make.
  void prepareChecker(bool linear, const Eigen::Vector3d& goal);
  int heldObject() const;
  void log(const std::string& msg);

  World& world_;
  SimRobotOptions opt_;
  UrKinematics kin_;
  CollisionChecker cc_;
  std::unique_ptr<RgbdCamera> camera_;
  TopDownGraspPlanner grasps_;
  std::mt19937 rng_;
  Eigen::Isometry3d cam_error_ = Eigen::Isometry3d::Identity();
  std::vector<int> objects_;  // free bodies
  std::map<std::string, Vec6> named_;
};

}  // namespace urbt::sim
