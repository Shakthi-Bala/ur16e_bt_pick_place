#include "urbt/skill_nodes.hpp"

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/condition_node.h>

namespace BT {

// "x;y;z" in XML, e.g. <ComputePlace target="0.45;-0.35;0.0" .../>
template <>
inline Eigen::Vector3d convertFromString(StringView str) {
  const auto parts = splitString(str, ';');
  if (parts.size() != 3) throw RuntimeError("expected \"x;y;z\", got: ", str);
  return {convertFromString<double>(parts[0]), convertFromString<double>(parts[1]),
          convertFromString<double>(parts[2])};
}

}  // namespace BT

namespace urbt {
namespace {

using BT::InputPort;
using BT::NodeStatus;
using BT::OutputPort;

void record(const SkillContext& ctx, const BT::TreeNode& node, FailureCode code) {
  if (ctx.log) ctx.log->failures.push_back({ctx.log->tick, node.fullPath(), code});
}

// --- perception ---------------------------------------------------------------

class DetectObject final : public BT::SyncActionNode {
 public:
  DetectObject(const std::string& name, const BT::NodeConfig& cfg, SkillContext ctx)
      : SyncActionNode(name, cfg), ctx_(ctx) {}

  static BT::PortsList providedPorts() {
    return {InputPort<std::string>("object"), OutputPort<Detection>("detection")};
  }

  NodeStatus tick() override {
    const auto object = getInput<std::string>("object");
    if (!object) throw BT::RuntimeError(name(), ": ", object.error());
    auto d = ctx_.robot.perception->detect(*object);
    if (!d) {
      record(ctx_, *this, FailureCode::kNotDetected);
      return NodeStatus::FAILURE;
    }
    setOutput("detection", *d);
    return NodeStatus::SUCCESS;
  }

 private:
  SkillContext ctx_;
};

// --- grasp selection ----------------------------------------------------------

class PlanGrasps final : public BT::SyncActionNode {
 public:
  PlanGrasps(const std::string& name, const BT::NodeConfig& cfg, SkillContext ctx)
      : SyncActionNode(name, cfg), ctx_(ctx) {}

  static BT::PortsList providedPorts() {
    return {InputPort<Detection>("detection"), OutputPort<GraspQueue>("candidates")};
  }

  NodeStatus tick() override {
    const auto d = getInput<Detection>("detection");
    if (!d) throw BT::RuntimeError(name(), ": ", d.error());
    auto list = ctx_.robot.grasps->plan(*d);
    if (list.empty()) {
      record(ctx_, *this, FailureCode::kNoCandidates);
      return NodeStatus::FAILURE;
    }
    setOutput("candidates", std::make_shared<std::deque<GraspCandidate>>(list.begin(), list.end()));
    return NodeStatus::SUCCESS;
  }

 private:
  SkillContext ctx_;
};

// Takes the next candidate off the queue. Fails when the queue is empty, which
// is what ends a RetryUntilSuccessful loop over candidates.
class PopGrasp final : public BT::SyncActionNode {
 public:
  PopGrasp(const std::string& name, const BT::NodeConfig& cfg, SkillContext ctx)
      : SyncActionNode(name, cfg), ctx_(ctx) {}

  static BT::PortsList providedPorts() {
    return {InputPort<GraspQueue>("candidates"), OutputPort<Pose>("pregrasp"),
            OutputPort<Pose>("grasp"), OutputPort<Pose>("lift")};
  }

  NodeStatus tick() override {
    const auto q = getInput<GraspQueue>("candidates");
    if (!q || !*q || (*q)->empty()) {
      record(ctx_, *this, FailureCode::kNoCandidates);
      return NodeStatus::FAILURE;
    }
    const GraspCandidate c = (*q)->front();
    (*q)->pop_front();
    if (ctx_.log) ctx_.log->grasps_tried.push_back(c.label);
    setOutput("pregrasp", c.pregrasp);
    setOutput("grasp", c.grasp);
    setOutput("lift", c.lift);
    return NodeStatus::SUCCESS;
  }

 private:
  SkillContext ctx_;
};

// Place poses keep the grasp orientation and the grasp height above the
// object's bottom face, so the object is set down flat instead of dropped.
class ComputePlace final : public BT::SyncActionNode {
 public:
  ComputePlace(const std::string& name, const BT::NodeConfig& cfg)
      : SyncActionNode(name, cfg) {}

  static BT::PortsList providedPorts() {
    return {InputPort<Eigen::Vector3d>("target", "object bottom-center on the table, x;y;z"),
            InputPort<Detection>("detection"), InputPort<Pose>("grasp"),
            InputPort<double>("approach_height", 0.15, "release pose to above pose"),
            OutputPort<Pose>("above"), OutputPort<Pose>("release")};
  }

  NodeStatus tick() override {
    const auto target = getInput<Eigen::Vector3d>("target");
    const auto d = getInput<Detection>("detection");
    const auto grasp = getInput<Pose>("grasp");
    const auto approach = getInput<double>("approach_height");
    if (!target || !d || !grasp || !approach) throw BT::RuntimeError(name(), ": missing input");

    const double bottom = d->pose.translation().z() - 0.5 * d->size.z();
    const double tcp_above_bottom = grasp->translation().z() - bottom;
    constexpr double kDropClearance = 0.004;

    Pose release = *grasp;
    release.translation() = *target + Eigen::Vector3d(0, 0, tcp_above_bottom + kDropClearance);
    Pose above = release;
    above.translation().z() += *approach;
    setOutput("release", release);
    setOutput("above", above);
    return NodeStatus::SUCCESS;
  }
};

// --- motion -------------------------------------------------------------------

class MoveToPose final : public JobNode {
 public:
  using JobNode::JobNode;

  static BT::PortsList providedPorts() {
    return {InputPort<Pose>("goal"), InputPort<std::string>("type", "free", "free | linear")};
  }

 protected:
  JobPtr startJob() override {
    const auto goal = getInput<Pose>("goal");
    const auto type = getInput<std::string>("type");
    if (!goal || !type) throw BT::RuntimeError(name(), ": missing input");
    if (*type != "free" && *type != "linear") {
      throw BT::RuntimeError(name(), ": type must be free or linear, got ", *type);
    }
    return ctx_.robot.motion->moveTo(*goal, *type == "linear" ? MotionType::kLinear
                                                             : MotionType::kFreeSpace);
  }
};

class MoveToNamed final : public JobNode {
 public:
  using JobNode::JobNode;

  static BT::PortsList providedPorts() { return {InputPort<std::string>("target")}; }

 protected:
  JobPtr startJob() override {
    const auto target = getInput<std::string>("target");
    if (!target) throw BT::RuntimeError(name(), ": ", target.error());
    return ctx_.robot.motion->moveToNamed(*target);
  }
};

// --- gripper ------------------------------------------------------------------

class GripperOpen final : public JobNode {
 public:
  using JobNode::JobNode;
  static BT::PortsList providedPorts() { return {}; }

 protected:
  JobPtr startJob() override { return ctx_.robot.gripper->open(); }
};

class GripperClose final : public JobNode {
 public:
  using JobNode::JobNode;
  static BT::PortsList providedPorts() { return {}; }

 protected:
  JobPtr startJob() override { return ctx_.robot.gripper->close(); }
};

class VerifyGrasp final : public BT::ConditionNode {
 public:
  VerifyGrasp(const std::string& name, const BT::NodeConfig& cfg, SkillContext ctx)
      : ConditionNode(name, cfg), ctx_(ctx) {}
  static BT::PortsList providedPorts() { return {}; }

  NodeStatus tick() override {
    if (ctx_.robot.gripper->holdingObject()) return NodeStatus::SUCCESS;
    record(ctx_, *this, FailureCode::kEmptyGrasp);
    return NodeStatus::FAILURE;
  }

 private:
  SkillContext ctx_;
};

// Looks at the place zone after releasing. A drop during the lowering move
// would otherwise be reported as success.
class VerifyPlaced final : public BT::ConditionNode {
 public:
  VerifyPlaced(const std::string& name, const BT::NodeConfig& cfg, SkillContext ctx)
      : ConditionNode(name, cfg), ctx_(ctx) {}

  static BT::PortsList providedPorts() {
    return {InputPort<std::string>("object"), InputPort<Eigen::Vector3d>("target"),
            InputPort<double>("tolerance", 0.04, "m, in the table plane")};
  }

  NodeStatus tick() override {
    const auto object = getInput<std::string>("object");
    const auto target = getInput<Eigen::Vector3d>("target");
    const auto tol = getInput<double>("tolerance");
    if (!object || !target || !tol) throw BT::RuntimeError(name(), ": missing input");
    if (ctx_.robot.perception->objectNear(*object, *target, *tol)) return NodeStatus::SUCCESS;
    record(ctx_, *this, FailureCode::kNotPlaced);
    return NodeStatus::FAILURE;
  }

 private:
  SkillContext ctx_;
};

// --- bookkeeping --------------------------------------------------------------

class ReportSafeStop final : public BT::SyncActionNode {
 public:
  ReportSafeStop(const std::string& name, const BT::NodeConfig& cfg, SkillContext ctx)
      : SyncActionNode(name, cfg), ctx_(ctx) {}
  static BT::PortsList providedPorts() { return {}; }

  NodeStatus tick() override {
    if (ctx_.log) ctx_.log->safe_stopped = true;
    return NodeStatus::SUCCESS;
  }

 private:
  SkillContext ctx_;
};

}  // namespace

// --- JobNode ------------------------------------------------------------------

void JobNode::recordFailure(FailureCode code) { record(ctx_, *this, code); }

BT::NodeStatus JobNode::onStart() {
  job_ = startJob();
  if (!job_) {
    recordFailure(FailureCode::kExecution);
    return NodeStatus::FAILURE;
  }
  // Poll right away: a planning failure is known immediately and should not
  // cost a tick.
  return onRunning();
}

BT::NodeStatus JobNode::onRunning() {
  switch (job_->poll()) {
    case JobState::kRunning:
      return NodeStatus::RUNNING;
    case JobState::kSucceeded:
      job_.reset();
      return NodeStatus::SUCCESS;
    case JobState::kFailed:
      recordFailure(job_->failure());
      job_.reset();
      return NodeStatus::FAILURE;
  }
  return NodeStatus::FAILURE;
}

void JobNode::onHalted() {
  if (job_) job_->cancel();
  job_.reset();
}

void registerSkillNodes(BT::BehaviorTreeFactory& factory, SkillContext ctx) {
  factory.registerNodeType<DetectObject>("DetectObject", ctx);
  factory.registerNodeType<PlanGrasps>("PlanGrasps", ctx);
  factory.registerNodeType<PopGrasp>("PopGrasp", ctx);
  factory.registerNodeType<ComputePlace>("ComputePlace");
  factory.registerNodeType<MoveToPose>("MoveToPose", ctx);
  factory.registerNodeType<MoveToNamed>("MoveToNamed", ctx);
  factory.registerNodeType<GripperOpen>("GripperOpen", ctx);
  factory.registerNodeType<GripperClose>("GripperClose", ctx);
  factory.registerNodeType<VerifyGrasp>("VerifyGrasp", ctx);
  factory.registerNodeType<VerifyPlaced>("VerifyPlaced", ctx);
  factory.registerNodeType<ReportSafeStop>("ReportSafeStop", ctx);
}

}  // namespace urbt
