// The four interfaces the behavior tree is allowed to talk to.
//
// Nothing in the tree knows whether it is driving MuJoCo, a scripted fake, or
// hardware. Every long-running command returns a Job that the tree polls once
// per tick, so a halted branch can cancel motion instead of blocking on it.
#pragma once

#include <Eigen/Geometry>

#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace urbt {

// Tool-center-point pose in the robot base frame.
using Pose = Eigen::Isometry3d;

enum class JobState { kRunning, kSucceeded, kFailed };

// Why something failed. Logged per trial and used to bucket failures.
enum class FailureCode {
  kNone,
  kNotDetected,     // perception did not find the object
  kNoPlan,          // no IK solution or no collision-free path
  kExecution,       // motion started but did not reach the goal
  kGripper,         // gripper command did not complete
  kEmptyGrasp,      // gripper closed on nothing / object slipped out
  kNoCandidates,    // grasp planner ran out of candidates
  kNotPlaced,       // after release, the object is not where it should be
  kCancelled,
};

std::string_view toString(FailureCode code);

// A command that is executing on the robot. poll() must never block.
class Job {
 public:
  virtual ~Job() = default;
  virtual JobState poll() = 0;
  // Called when the tree halts the node that owns this job.
  virtual void cancel() = 0;
  virtual FailureCode failure() const = 0;
};
using JobPtr = std::unique_ptr<Job>;

struct Detection {
  std::string object;
  Pose pose = Pose::Identity();  // object center, z up, x along the long side
  Eigen::Vector3d size = Eigen::Vector3d::Zero();
  double confidence = 0.0;
};

class Perception {
 public:
  virtual ~Perception() = default;
  // Returns nullopt when the object is not visible from the current camera pose.
  virtual std::optional<Detection> detect(const std::string& object) = 0;
  // Is the object visible within `tolerance` (in the table plane) of `target`?
  // Used to check a place with the camera instead of trusting the motion.
  virtual bool objectNear(const std::string& object, const Eigen::Vector3d& target,
                          double tolerance) {
    const auto d = detect(object);
    return d && (d->pose.translation() - target).head<2>().norm() < tolerance;
  }
};

enum class MotionType { kFreeSpace, kLinear };

class MotionPlanner {
 public:
  virtual ~MotionPlanner() = default;
  // Plans to a TCP pose and starts executing. A planning failure comes back
  // as a job that is already kFailed with kNoPlan, so the tree handles
  // "could not plan" and "could not execute" through one path.
  virtual JobPtr moveTo(const Pose& tcp_goal, MotionType type) = 0;
  // Joint-space move to a named configuration ("home", "scan").
  virtual JobPtr moveToNamed(const std::string& name) = 0;
};

class Gripper {
 public:
  virtual ~Gripper() = default;
  virtual JobPtr open() = 0;
  virtual JobPtr close() = 0;
  // True when the fingers stopped on something (Robotiq-style object detection).
  virtual bool holdingObject() = 0;
};

struct GraspCandidate {
  Pose pregrasp;
  Pose grasp;
  Pose lift;
  std::string label;  // e.g. "top-down yaw=90"
};

class GraspPlanner {
 public:
  virtual ~GraspPlanner() = default;
  // Ranked best-first. The tree walks down the list when a candidate cannot be reached.
  virtual std::vector<GraspCandidate> plan(const Detection& detection) = 0;
};

// What the tree nodes get access to. Non-owning.
struct Robot {
  Perception* perception = nullptr;
  MotionPlanner* motion = nullptr;
  Gripper* gripper = nullptr;
  GraspPlanner* grasps = nullptr;
};

}  // namespace urbt
