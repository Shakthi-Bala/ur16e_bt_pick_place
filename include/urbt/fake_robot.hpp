// A robot that does exactly what an OutcomeScript tells it to.
//
// Used by the regression tests and by failure replay. It has no physics; jobs
// simply take a few ticks and then report the scripted outcome. It keeps a
// trace of every call so tests can assert on what the robot was asked to do,
// not just on the final status.
#pragma once

#include "urbt/grasp_planner.hpp"
#include "urbt/interfaces.hpp"
#include "urbt/outcome_script.hpp"

#include <string>
#include <vector>

namespace urbt {

struct FakeRobotOptions {
  int ticks_per_job = 3;  // so the tree actually sees RUNNING
  Detection object = defaultObject();

  static Detection defaultObject();
};

class FakeRobot final : public Perception, public MotionPlanner, public Gripper,
                        public GraspPlanner {
 public:
  explicit FakeRobot(OutcomeScript script = {}, FakeRobotOptions options = {});

  Robot robot();

  // e.g. {"detect:miss", "move_named:scan:ok", "detect:hit", "open:ok", ...}
  const std::vector<std::string>& trace() const { return trace_; }
  // Jobs that were started and neither finished nor cancelled.
  int activeJobs() const { return active_jobs_; }

  std::optional<Detection> detect(const std::string& object) override;
  bool objectNear(const std::string& object, const Eigen::Vector3d& target,
                  double tolerance) override;
  JobPtr moveTo(const Pose& goal, MotionType type) override;
  JobPtr moveToNamed(const std::string& name) override;
  JobPtr open() override;
  JobPtr close() override;
  bool holdingObject() override;
  // Real top-down candidates for the fake object, cut to the scripted count.
  std::vector<GraspCandidate> plan(const Detection& detection) override;

 private:
  class FakeJob;
  JobPtr makeJob(const std::string& channel, const std::string& label);

  OutcomeScript script_;
  FakeRobotOptions options_;
  TopDownGraspPlanner grasps_;
  std::vector<std::string> trace_;
  int active_jobs_ = 0;
};

}  // namespace urbt
