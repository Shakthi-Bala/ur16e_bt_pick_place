#include "urbt/trial.hpp"

#include "urbt/outcome_script.hpp"

#include <behaviortree_cpp/control_node.h>
#include <behaviortree_cpp/decorator_node.h>

#include <stdexcept>

namespace urbt {

TrialResult runTrial(const Robot& robot, const TrialConfig& config) {
  TrialResult result;
  RecordingRobot recorder(robot);

  BT::BehaviorTreeFactory factory;
  registerSkillNodes(factory, SkillContext{recorder.robot(), &result.log});
  BT::Tree tree = factory.createTreeFromFile(config.tree_file);
  tree.rootBlackboard()->set("object", config.object);
  tree.rootBlackboard()->set("place_target", config.place_target);
  std::vector<std::unique_ptr<BT::StatusChangeLogger>> loggers;
  if (config.make_loggers) loggers = config.make_loggers(tree);

  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  while (status == BT::NodeStatus::RUNNING || status == BT::NodeStatus::IDLE) {
    if (result.ticks >= config.max_ticks) {
      tree.haltTree();
      result.timed_out = true;
      break;
    }
    result.log.tick = result.ticks;
    status = tree.tickOnce();
    ++result.ticks;
    if (config.after_tick) config.after_tick();
  }

  for (auto& logger : loggers) logger->flush();
  loggers.clear();
  result.status = result.timed_out ? BT::NodeStatus::FAILURE : status;
  result.outcomes = recorder.script().str();
  return result;
}

// ---------------------------------------------------------------------------

namespace {

std::string jsonEscape(const std::string& s) {
  std::string out;
  for (char c : s) {
    if (c == '"' || c == '\\') out += '\\';
    out += c;
  }
  return out;
}

}  // namespace

JsonlTransitionLogger::JsonlTransitionLogger(const BT::Tree& tree, const std::string& path,
                                             std::function<double()> clock)
    : StatusChangeLogger(tree.rootNode()), out_(path), clock_(std::move(clock)) {
  if (!out_) throw std::runtime_error("cannot open " + path);
  // Structure first, so a reader can lay out the tree without parsing XML.
  BT::applyRecursiveVisitor(tree.rootNode(), [this](const BT::TreeNode* node) {
    out_ << R"({"node":)" << node->UID() << R"(,"name":")" << jsonEscape(node->name())
         << R"(","kind":")" << jsonEscape(node->registrationName()) << R"(","children":[)";
    std::vector<const BT::TreeNode*> children;
    if (auto ctrl = dynamic_cast<const BT::ControlNode*>(node)) {
      for (const auto* c : ctrl->children()) children.push_back(c);
    } else if (auto dec = dynamic_cast<const BT::DecoratorNode*>(node)) {
      if (dec->child()) children.push_back(dec->child());
    }
    for (size_t i = 0; i < children.size(); ++i) out_ << (i ? "," : "") << children[i]->UID();
    out_ << "]}\n";
  });
}

void JsonlTransitionLogger::callback(BT::Duration, const BT::TreeNode& node, BT::NodeStatus prev,
                                     BT::NodeStatus status) {
  out_ << R"({"t":)" << clock_() << R"(,"uid":)" << node.UID() << R"(,"from":")"
       << BT::toStr(prev) << R"(","to":")" << BT::toStr(status) << "\"}\n";
}

}  // namespace urbt
