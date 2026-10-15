// BehaviorTree.CPP leaf nodes for pick-and-place.
//
// Leaves are deliberately small: each one is a single robot command or a
// single check. All recovery logic (retries, fallbacks, safe stop) lives in
// the XML trees under trees/, where it can be read and changed without
// recompiling.
#pragma once

#include "urbt/interfaces.hpp"

#include <behaviortree_cpp/bt_factory.h>

#include <deque>
#include <memory>
#include <string>
#include <vector>

namespace urbt {

struct FailureEvent {
  int tick = 0;
  std::string node;
  FailureCode code = FailureCode::kNone;
};

// Everything a single run of the tree reports back.
struct TrialLog {
  std::vector<FailureEvent> failures;
  std::vector<std::string> grasps_tried;
  bool safe_stopped = false;
  int tick = 0;  // advanced by the runner
};

struct SkillContext {
  Robot robot;
  TrialLog* log = nullptr;
};

using GraspQueue = std::shared_ptr<std::deque<GraspCandidate>>;

// Registers every leaf node used by the trees in trees/.
void registerSkillNodes(BT::BehaviorTreeFactory& factory, SkillContext ctx);

// Base for nodes that start a Job and poll it each tick. Halting the node
// cancels the job, so a parent that gives up never leaves the arm moving.
class JobNode : public BT::StatefulActionNode {
 public:
  JobNode(const std::string& name, const BT::NodeConfig& config, SkillContext ctx)
      : BT::StatefulActionNode(name, config), ctx_(ctx) {}

 protected:
  // Returns nullptr when inputs are missing; the node then fails.
  virtual JobPtr startJob() = 0;
  void recordFailure(FailureCode code);
  SkillContext ctx_;

 private:
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;
  JobPtr job_;
};

}  // namespace urbt
