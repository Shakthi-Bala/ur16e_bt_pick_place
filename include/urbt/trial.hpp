#pragma once

#include "urbt/skill_nodes.hpp"

#include <behaviortree_cpp/loggers/abstract_logger.h>

#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace urbt {

struct TrialConfig {
  std::string tree_file;
  std::string object = "red_box";
  Eigen::Vector3d place_target{0.45, -0.40, 0.0};
  int max_ticks = 100000;
  // Called after every tick. Simulated backends advance physics here.
  std::function<void()> after_tick;
  // Called once the tree exists, before the first tick. The returned loggers
  // are owned by runTrial and destroyed before the tree they observe.
  std::function<std::vector<std::unique_ptr<BT::StatusChangeLogger>>(BT::Tree&)> make_loggers;
};

struct TrialResult {
  BT::NodeStatus status = BT::NodeStatus::IDLE;
  bool timed_out = false;
  int ticks = 0;
  TrialLog log;
  std::string outcomes;  // OutcomeScript recorded from the backend
};

// Builds the tree from XML, runs it to completion against `robot`, and records
// every backend outcome so the run can be replayed with FakeRobot.
TrialResult runTrial(const Robot& robot, const TrialConfig& config);

// One JSON object per line: first the tree structure, then every status change
// with a timestamp from `clock`. tools/render_demo.py turns this into the tree
// panel of the demo videos.
class JsonlTransitionLogger final : public BT::StatusChangeLogger {
 public:
  JsonlTransitionLogger(const BT::Tree& tree, const std::string& path,
                        std::function<double()> clock);
  void callback(BT::Duration timestamp, const BT::TreeNode& node, BT::NodeStatus prev,
                BT::NodeStatus status) override;
  void flush() override { out_.flush(); }

 private:
  std::ofstream out_;
  std::function<double()> clock_;
};

}  // namespace urbt
