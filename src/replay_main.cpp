// Run a tree against the scripted fake robot and print what happens.
//
//   urbt_replay                                    # happy path, recovery tree
//   urbt_replay --outcomes "detect=miss,hit"       # inject an occlusion
//   urbt_replay --tree baseline --outcomes "holding=no"
//   urbt_replay --outcomes "..." --btlog run.btlog # open in Groot2

#include "urbt/fake_robot.hpp"
#include "urbt/trial.hpp"

#include <behaviortree_cpp/loggers/bt_cout_logger.h>
#include <behaviortree_cpp/loggers/bt_file_logger_v2.h>

#include <cstring>
#include <iostream>

namespace {

void usage() {
  std::cerr << "usage: urbt_replay [--tree recovery|baseline|<file.xml>] [--outcomes SCRIPT]\n"
               "                   [--btlog FILE] [--quiet]\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string tree = "recovery";
  std::string outcomes;
  std::string btlog;
  bool quiet = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    const bool has_value = i + 1 < argc;
    if (arg == "--tree" && has_value) {
      tree = argv[++i];
    } else if (arg == "--outcomes" && has_value) {
      outcomes = argv[++i];
    } else if (arg == "--btlog" && has_value) {
      btlog = argv[++i];
    } else if (arg == "--quiet") {
      quiet = true;
    } else {
      usage();
      return 2;
    }
  }
  if (tree == "recovery" || tree == "baseline") {
    tree = std::string(URBT_TREES_DIR) + "/pick_place_" + tree + ".xml";
  }

  urbt::OutcomeScript script;
  try {
    script = urbt::OutcomeScript::parse(outcomes);
  } catch (const std::exception& e) {
    std::cerr << e.what() << "\n";
    return 2;
  }
  urbt::FakeRobot fake(script);

  urbt::TrialConfig cfg;
  cfg.tree_file = tree;
  cfg.max_ticks = 10000;
  cfg.make_loggers = [&](BT::Tree& t) {
    std::vector<std::unique_ptr<BT::StatusChangeLogger>> loggers;
    if (!quiet) loggers.push_back(std::make_unique<BT::StdCoutLogger>(t));
    if (!btlog.empty()) loggers.push_back(std::make_unique<BT::FileLogger2>(t, btlog));
    return loggers;
  };
  const urbt::TrialResult r = urbt::runTrial(fake.robot(), cfg);

  std::cout << "\nrobot calls:\n";
  for (const auto& call : fake.trace()) std::cout << "  " << call << "\n";
  std::cout << "\nfailures:\n";
  for (const auto& f : r.log.failures) {
    std::cout << "  tick " << f.tick << "  " << f.node << "  " << urbt::toString(f.code) << "\n";
  }
  std::cout << "\nresult: " << BT::toStr(r.status) << (r.log.safe_stopped ? " (safe stop)" : "")
            << " after " << r.ticks << " ticks\n";
  return r.status == BT::NodeStatus::SUCCESS ? 0 : 1;
}
