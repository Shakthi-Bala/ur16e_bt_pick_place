#include "urbt/fake_robot.hpp"

#include <algorithm>

namespace urbt {

Detection FakeRobotOptions::defaultObject() {
  Detection d;
  d.object = "red_box";
  d.pose.translation() = Eigen::Vector3d(0.55, 0.15, 0.025);
  d.size = Eigen::Vector3d(0.06, 0.04, 0.05);
  d.confidence = 1.0;
  return d;
}

class FakeRobot::FakeJob final : public Job {
 public:
  FakeJob(FakeRobot* robot, std::string label, std::string token, int ticks)
      : robot_(robot), label_(std::move(label)), token_(std::move(token)), ticks_left_(ticks) {
    ++robot_->active_jobs_;
    // A planner that cannot plan says so before anything moves.
    if (token_ == "noplan") finish(FailureCode::kNoPlan);
  }

  JobState poll() override {
    if (state_ != JobState::kRunning) return state_;
    if (--ticks_left_ > 0) return state_;
    if (token_ == "ok") {
      finish(FailureCode::kNone);
    } else {
      finish(label_.rfind("move", 0) == 0 ? FailureCode::kExecution : FailureCode::kGripper);
    }
    return state_;
  }

  void cancel() override {
    if (state_ != JobState::kRunning) return;
    robot_->trace_.push_back("cancel:" + label_);
    finish(FailureCode::kCancelled);
  }

  FailureCode failure() const override { return failure_; }

 private:
  void finish(FailureCode code) {
    state_ = code == FailureCode::kNone ? JobState::kSucceeded : JobState::kFailed;
    failure_ = code;
    --robot_->active_jobs_;
  }

  FakeRobot* robot_;
  std::string label_;
  std::string token_;
  int ticks_left_;
  JobState state_ = JobState::kRunning;
  FailureCode failure_ = FailureCode::kNone;
};

FakeRobot::FakeRobot(OutcomeScript script, FakeRobotOptions options)
    : script_(std::move(script)), options_(std::move(options)) {}

Robot FakeRobot::robot() { return Robot{this, this, this, this}; }

std::vector<GraspCandidate> FakeRobot::plan(const Detection& detection) {
  const std::string token = script_.pop("grasps");
  trace_.push_back("grasps:" + token);
  auto candidates = grasps_.plan(detection);
  candidates.resize(std::min(candidates.size(), static_cast<size_t>(std::stoi(token))));
  return candidates;
}

std::optional<Detection> FakeRobot::detect(const std::string& object) {
  const std::string token = script_.pop("detect");
  trace_.push_back("detect:" + token);
  if (token == "miss") return std::nullopt;
  Detection d = options_.object;
  d.object = object;
  return d;
}

JobPtr FakeRobot::makeJob(const std::string& channel, const std::string& label) {
  const std::string token = script_.pop(channel);
  trace_.push_back(label + ":" + token);
  return std::make_unique<FakeJob>(this, label, token, options_.ticks_per_job);
}

JobPtr FakeRobot::moveTo(const Pose&, MotionType type) {
  const char* ch = type == MotionType::kLinear ? "move_linear" : "move_free";
  return makeJob(ch, ch);
}

JobPtr FakeRobot::moveToNamed(const std::string& name) {
  return makeJob("move_named", "move_named:" + name);
}

JobPtr FakeRobot::open() { return makeJob("open", "open"); }
JobPtr FakeRobot::close() { return makeJob("close", "close"); }

bool FakeRobot::objectNear(const std::string&, const Eigen::Vector3d&, double) {
  const std::string token = script_.pop("placed");
  trace_.push_back("placed:" + token);
  return token == "yes";
}

bool FakeRobot::holdingObject() {
  const std::string token = script_.pop("holding");
  trace_.push_back("holding:" + token);
  return token == "yes";
}

}  // namespace urbt
