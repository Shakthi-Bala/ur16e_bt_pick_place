#include "urbt/outcome_script.hpp"

#include <algorithm>
#include <sstream>
#include <stdexcept>

namespace urbt {
namespace {

const std::map<std::string, std::vector<std::string>>& tokenTable() {
  static const std::map<std::string, std::vector<std::string>> table = {
      {"detect", {"hit", "miss"}},
      // How many grasp candidates the planner produced. It depends on the
      // perceived object size, so replay must not recompute it.
      {"grasps", {"4", "3", "2", "1", "0"}},
      {"move_free", {"ok", "noplan", "fail"}},
      {"move_linear", {"ok", "noplan", "fail"}},
      {"move_named", {"ok", "noplan", "fail"}},
      {"open", {"ok", "fail"}},
      {"close", {"ok", "fail"}},
      {"holding", {"yes", "no"}},
      {"placed", {"yes", "no"}},
  };
  return table;
}

void checkToken(const std::string& channel, const std::string& token) {
  const auto it = tokenTable().find(channel);
  if (it == tokenTable().end()) {
    throw std::invalid_argument("unknown outcome channel '" + channel + "'");
  }
  const auto& allowed = it->second;
  if (std::find(allowed.begin(), allowed.end(), token) == allowed.end()) {
    throw std::invalid_argument("bad token '" + token + "' for channel '" + channel + "'");
  }
}

std::string trim(const std::string& s) {
  const auto b = s.find_first_not_of(" \t");
  if (b == std::string::npos) return "";
  return s.substr(b, s.find_last_not_of(" \t") - b + 1);
}

}  // namespace

const std::vector<std::string>& OutcomeScript::channelNames() {
  static const std::vector<std::string> names = {"detect", "grasps", "move_named", "move_free", "move_linear",
                                                 "open", "close", "holding", "placed"};
  return names;
}

const std::string& OutcomeScript::nominal(const std::string& channel) {
  return tokenTable().at(channel).front();
}

OutcomeScript OutcomeScript::parse(const std::string& text) {
  OutcomeScript script;
  std::stringstream groups(text);
  std::string group;
  while (std::getline(groups, group, ';')) {
    group = trim(group);
    if (group.empty()) continue;
    const auto eq = group.find('=');
    if (eq == std::string::npos) throw std::invalid_argument("expected channel=tokens in '" + group + "'");
    const std::string channel = trim(group.substr(0, eq));
    std::stringstream tokens(group.substr(eq + 1));
    std::string token;
    while (std::getline(tokens, token, ',')) {
      token = trim(token);
      checkToken(channel, token);
      script.channels_[channel].push_back(token);
    }
  }
  return script;
}

std::string OutcomeScript::str() const {
  std::string out;
  for (const auto& name : channelNames()) {
    const auto it = channels_.find(name);
    if (it == channels_.end() || it->second.empty()) continue;
    if (!out.empty()) out += ';';
    out += name + '=';
    for (size_t i = 0; i < it->second.size(); ++i) {
      if (i) out += ',';
      out += it->second[i];
    }
  }
  return out;
}

size_t OutcomeScript::push(const std::string& channel, const std::string& token) {
  checkToken(channel, token);
  auto& q = channels_[channel];
  q.push_back(token);
  return q.size() - 1;
}

void OutcomeScript::set(const std::string& channel, size_t index, const std::string& token) {
  checkToken(channel, token);
  channels_.at(channel).at(index) = token;
}

std::string OutcomeScript::pop(const std::string& channel) {
  auto it = channels_.find(channel);
  if (it == channels_.end() || it->second.empty()) return nominal(channel);
  std::string token = it->second.front();
  it->second.pop_front();
  return token;
}

// ---------------------------------------------------------------------------
// Recording decorators

namespace {

// Wraps a job and writes its final outcome into a reserved slot of the script.
class RecordingJob final : public Job {
 public:
  RecordingJob(JobPtr inner, OutcomeScript* script, std::string channel, bool motion)
      : inner_(std::move(inner)), script_(script), channel_(std::move(channel)), motion_(motion) {
    slot_ = script_->push(channel_, OutcomeScript::nominal(channel_));
  }

  JobState poll() override {
    const JobState s = inner_->poll();
    if (s == JobState::kFailed && !recorded_) {
      const bool no_plan = motion_ && inner_->failure() == FailureCode::kNoPlan;
      script_->set(channel_, slot_, no_plan ? "noplan" : "fail");
    }
    if (s != JobState::kRunning) recorded_ = true;
    return s;
  }
  void cancel() override { inner_->cancel(); }
  FailureCode failure() const override { return inner_->failure(); }

 private:
  JobPtr inner_;
  OutcomeScript* script_;
  std::string channel_;
  bool motion_;
  size_t slot_ = 0;
  bool recorded_ = false;
};

}  // namespace

class RecordingRobot::RecPerception final : public Perception {
 public:
  RecPerception(Perception* inner, OutcomeScript* s) : inner_(inner), s_(s) {}
  std::optional<Detection> detect(const std::string& object) override {
    auto d = inner_->detect(object);
    s_->push("detect", d ? "hit" : "miss");
    return d;
  }
  bool objectNear(const std::string& object, const Eigen::Vector3d& target,
                  double tolerance) override {
    const bool near = inner_->objectNear(object, target, tolerance);
    s_->push("placed", near ? "yes" : "no");
    return near;
  }

 private:
  Perception* inner_;
  OutcomeScript* s_;
};

class RecordingRobot::RecMotion final : public MotionPlanner {
 public:
  RecMotion(MotionPlanner* inner, OutcomeScript* s) : inner_(inner), s_(s) {}
  JobPtr moveTo(const Pose& goal, MotionType type) override {
    const char* ch = type == MotionType::kLinear ? "move_linear" : "move_free";
    return std::make_unique<RecordingJob>(inner_->moveTo(goal, type), s_, ch, true);
  }
  JobPtr moveToNamed(const std::string& name) override {
    return std::make_unique<RecordingJob>(inner_->moveToNamed(name), s_, "move_named", true);
  }

 private:
  MotionPlanner* inner_;
  OutcomeScript* s_;
};

class RecordingRobot::RecGrasps final : public GraspPlanner {
 public:
  RecGrasps(GraspPlanner* inner, OutcomeScript* s) : inner_(inner), s_(s) {}
  std::vector<GraspCandidate> plan(const Detection& d) override {
    auto c = inner_->plan(d);
    if (c.size() > 4) c.resize(4);
    s_->push("grasps", std::to_string(c.size()));
    return c;
  }

 private:
  GraspPlanner* inner_;
  OutcomeScript* s_;
};

class RecordingRobot::RecGripper final : public Gripper {
 public:
  RecGripper(Gripper* inner, OutcomeScript* s) : inner_(inner), s_(s) {}
  JobPtr open() override { return std::make_unique<RecordingJob>(inner_->open(), s_, "open", false); }
  JobPtr close() override { return std::make_unique<RecordingJob>(inner_->close(), s_, "close", false); }
  bool holdingObject() override {
    const bool h = inner_->holdingObject();
    s_->push("holding", h ? "yes" : "no");
    return h;
  }

 private:
  Gripper* inner_;
  OutcomeScript* s_;
};

RecordingRobot::RecordingRobot(const Robot& inner) : inner_(inner) {
  perception_ = std::make_unique<RecPerception>(inner.perception, &script_);
  motion_ = std::make_unique<RecMotion>(inner.motion, &script_);
  gripper_ = std::make_unique<RecGripper>(inner.gripper, &script_);
  grasps_ = std::make_unique<RecGrasps>(inner.grasps, &script_);
  wrapped_ = Robot{perception_.get(), motion_.get(), gripper_.get(), grasps_.get()};
}

RecordingRobot::~RecordingRobot() = default;

}  // namespace urbt
