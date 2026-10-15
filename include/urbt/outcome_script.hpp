// Record / replay of backend outcomes.
//
// A trial is summarized by what every backend call returned, per channel, in
// order:  "detect=miss,hit;move_free=ok,noplan,ok;holding=no,yes"
//
// RecordingRobot wraps any backend (MuJoCo, hardware) and writes this string.
// FakeRobot reads it back. Because the tree is deterministic given those
// outcomes, replaying the string reproduces the exact decision path of the
// original trial -- which is how a failure seen in simulation becomes a unit test.
#pragma once

#include "urbt/interfaces.hpp"

#include <deque>
#include <map>
#include <string>
#include <vector>

namespace urbt {

// Channels and their tokens. Anything not listed for a channel replays as the
// first (nominal) token.
//   detect                          hit | miss
//   grasps                          4 | 3 | 2 | 1 | 0   (candidates planned)
//   move_free, move_linear,
//   move_named                      ok | noplan | fail
//   open, close                     ok | fail
//   holding                         yes | no
//   placed                          yes | no   (place check with the camera)
class OutcomeScript {
 public:
  OutcomeScript() = default;
  static OutcomeScript parse(const std::string& text);  // throws std::invalid_argument
  std::string str() const;

  // Appends a token and returns its index, so a job can fill it in later.
  size_t push(const std::string& channel, const std::string& token);
  void set(const std::string& channel, size_t index, const std::string& token);
  // Next token for the channel, or the nominal token when exhausted.
  std::string pop(const std::string& channel);

  bool empty() const { return channels_.empty(); }

  static const std::vector<std::string>& channelNames();
  static const std::string& nominal(const std::string& channel);

 private:
  std::map<std::string, std::deque<std::string>> channels_;
};

// Decorator that records every outcome the wrapped backend produced.
class RecordingRobot {
 public:
  explicit RecordingRobot(const Robot& inner);
  ~RecordingRobot();
  RecordingRobot(const RecordingRobot&) = delete;
  RecordingRobot& operator=(const RecordingRobot&) = delete;

  // The robot to hand to the tree. Points into this object.
  const Robot& robot() const { return wrapped_; }
  const OutcomeScript& script() const { return script_; }

 private:
  class RecPerception;
  class RecMotion;
  class RecGripper;
  class RecGrasps;

  Robot inner_;
  Robot wrapped_;
  OutcomeScript script_;
  std::unique_ptr<RecPerception> perception_;
  std::unique_ptr<RecMotion> motion_;
  std::unique_ptr<RecGripper> gripper_;
  std::unique_ptr<RecGrasps> grasps_;
};

}  // namespace urbt
