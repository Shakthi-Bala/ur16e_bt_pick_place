// Recovery behavior of the pick-and-place trees, driven by the scripted fake robot.
//
// Each test names a failure, injects it through an OutcomeScript, and checks
// both the final status and what the robot was actually asked to do.

#include "urbt/fake_robot.hpp"
#include "urbt/trial.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <random>

namespace urbt {
namespace {

const std::string kRecovery = std::string(URBT_TREES_DIR) + "/pick_place_recovery.xml";
const std::string kBaseline = std::string(URBT_TREES_DIR) + "/pick_place_baseline.xml";

struct TrialRun {
  TrialResult result;
  std::vector<std::string> trace;
  bool success() const { return result.status == BT::NodeStatus::SUCCESS; }
};

TrialRun run(const std::string& tree, const std::string& script, int max_ticks = 5000) {
  FakeRobot fake(OutcomeScript::parse(script));
  TrialConfig cfg;
  cfg.tree_file = tree;
  cfg.max_ticks = max_ticks;
  TrialResult r = runTrial(fake.robot(), cfg);
  EXPECT_EQ(fake.activeJobs(), 0) << "a job was left running";
  return {r, fake.trace()};
}

int count(const std::vector<std::string>& trace, const std::string& entry) {
  return static_cast<int>(std::count(trace.begin(), trace.end(), entry));
}

// Index of the first occurrence of `entry`, or -1.
int find(const std::vector<std::string>& trace, const std::string& entry, int from = 0) {
  for (int i = from; i < static_cast<int>(trace.size()); ++i) {
    if (trace[i] == entry) return i;
  }
  return -1;
}

const std::vector<std::string> kHappyPath = {
    "detect:hit",      "grasps:4",        "open:ok",       "move_free:ok",  // to pregrasp
    "move_linear:ok",  "close:ok",        "move_linear:ok", "holding:yes",
    "move_free:ok",    "holding:yes",     "move_linear:ok", "open:ok",
    "move_linear:ok",  "placed:yes",      "move_named:home:ok",
};

TEST(PickPlace, HappyPathIsTheSameForBothTrees) {
  for (const auto& tree : {kRecovery, kBaseline}) {
    TrialRun r = run(tree, "");
    EXPECT_TRUE(r.success()) << tree;
    EXPECT_EQ(r.trace, kHappyPath) << tree;
    EXPECT_TRUE(r.result.log.failures.empty());
  }
}

TEST(PickPlace, OccludedObjectIsFoundFromScanPose) {
  TrialRun r = run(kRecovery, "detect=miss,hit");
  ASSERT_TRUE(r.success());
  const int scan = find(r.trace, "move_named:scan:ok");
  ASSERT_GE(scan, 0);
  EXPECT_EQ(find(r.trace, "detect:miss"), 0);
  EXPECT_EQ(find(r.trace, "detect:hit"), scan + 1);
  EXPECT_EQ(count(r.trace, "close:ok"), 1);

  TrialRun b = run(kBaseline, "detect=miss,hit");
  EXPECT_FALSE(b.success());
  EXPECT_TRUE(b.result.log.safe_stopped);
  EXPECT_EQ(count(b.trace, "close:ok"), 0) << "baseline must not grasp blind";
}

TEST(PickPlace, UnreachableGraspTriesNextCandidate) {
  TrialRun r = run(kRecovery, "move_free=noplan");
  ASSERT_TRUE(r.success());
  ASSERT_EQ(r.result.log.grasps_tried.size(), 2u);
  EXPECT_NE(r.result.log.grasps_tried[0], r.result.log.grasps_tried[1]);
  EXPECT_EQ(count(r.trace, "detect:hit"), 1) << "no need to re-detect for a planning failure";

  EXPECT_FALSE(run(kBaseline, "move_free=noplan").success());
}

// Found in simulation (seed 1): next to a wall the pregrasp is reachable but
// the straight-down approach is not. That must count against the candidate,
// not end the attempt.
TEST(PickPlace, BlockedApproachTriesNextCandidate) {
  TrialRun r = run(kRecovery, "move_linear=noplan,noplan");
  ASSERT_TRUE(r.success());
  EXPECT_EQ(r.result.log.grasps_tried.size(), 3u);
  EXPECT_EQ(count(r.trace, "detect:hit"), 1) << "no reset between candidates";
  EXPECT_EQ(count(r.trace, "move_named:home:ok"), 1) << "only the final return home";
}

TEST(PickPlace, EmptyGraspAfterLiftRetriesWholePick) {
  TrialRun r = run(kRecovery, "holding=no,yes,yes");
  ASSERT_TRUE(r.success());
  EXPECT_EQ(count(r.trace, "close:ok"), 2);
  // Between the two attempts: release, go home, look again.
  const int first_check = find(r.trace, "holding:no");
  const int home = find(r.trace, "move_named:home:ok", first_check);
  const int redetect = find(r.trace, "detect:hit", first_check);
  EXPECT_LT(first_check, home);
  EXPECT_LT(home, redetect);
}

TEST(PickPlace, DropDuringTransportIsRecovered) {
  TrialRun r = run(kRecovery, "holding=yes,no,yes,yes");
  ASSERT_TRUE(r.success());
  EXPECT_EQ(count(r.trace, "detect:hit"), 2);
  EXPECT_FALSE(run(kBaseline, "holding=yes,no").success());
}

// Found in simulation (seed 28): the box slid out of the fingers while being
// lowered, after the last grasp check. Without a look at the place zone the
// tree reported success.
TEST(PickPlace, DropWhileLoweringIsCaughtAndRetried) {
  TrialRun r = run(kRecovery, "placed=no,yes");
  ASSERT_TRUE(r.success());
  EXPECT_EQ(count(r.trace, "close:ok"), 2);
  EXPECT_EQ(r.result.log.failures.front().code, FailureCode::kNotPlaced);

  TrialRun b = run(kBaseline, "placed=no");
  EXPECT_FALSE(b.success()) << "a drop must never be reported as success";
  EXPECT_TRUE(b.result.log.safe_stopped);
}

TEST(PickPlace, ApproachFaultIsRetried) {
  TrialRun r = run(kRecovery, "move_linear=fail");
  ASSERT_TRUE(r.success());
  EXPECT_EQ(r.result.log.failures.front().code, FailureCode::kExecution);
}

TEST(PickPlace, ThreeEmptyGraspsEndInSafeStop) {
  TrialRun r = run(kRecovery, "holding=no,no,no");
  EXPECT_FALSE(r.success());
  EXPECT_TRUE(r.result.log.safe_stopped);
  EXPECT_EQ(count(r.trace, "close:ok"), 3) << "exactly 3 attempts";
  // Safe stop leaves the gripper open and the arm at home.
  ASSERT_GE(r.trace.size(), 2u);
  EXPECT_EQ(r.trace[r.trace.size() - 2], "open:ok");
  EXPECT_EQ(r.trace.back(), "move_named:home:ok");
}

TEST(PickPlace, NeverClosesOnAnObjectItCannotSee) {
  TrialRun r = run(kRecovery, "detect=miss,miss,miss,miss,miss,miss,miss,miss,miss");
  EXPECT_FALSE(r.success());
  EXPECT_TRUE(r.result.log.safe_stopped);
  EXPECT_EQ(count(r.trace, "close:ok"), 0);
  EXPECT_EQ(count(r.trace, "move_free:ok"), 0);
}

TEST(PickPlace, HaltingTheTreeCancelsMotion) {
  FakeRobot fake({}, FakeRobotOptions{/*ticks_per_job=*/50});
  TrialLog log;
  BT::BehaviorTreeFactory factory;
  registerSkillNodes(factory, SkillContext{fake.robot(), &log});
  BT::Tree tree = factory.createTreeFromFile(kRecovery);
  tree.rootBlackboard()->set("object", std::string("red_box"));
  tree.rootBlackboard()->set("place_target", Eigen::Vector3d(0.4, -0.4, 0.0));

  for (int i = 0; i < 60; ++i) tree.tickOnce();  // open done, now moving to pregrasp
  ASSERT_EQ(fake.activeJobs(), 1);
  tree.haltTree();
  EXPECT_EQ(fake.activeJobs(), 0);
  EXPECT_EQ(fake.trace().back(), "cancel:move_free");
}

TEST(PickPlace, RecordedOutcomesReplayToTheSameDecisions) {
  const std::string injected = "detect=miss,hit;move_free=ok,noplan;holding=no,yes,yes";
  TrialRun first = run(kRecovery, injected);
  // Replaying what the backend actually returned must reproduce the same run.
  TrialRun replay = run(kRecovery, first.result.outcomes);
  EXPECT_EQ(replay.trace, first.trace);
  EXPECT_EQ(replay.result.status, first.result.status);
  EXPECT_EQ(replay.result.outcomes, first.result.outcomes);
}

// Random fault scripts must never hang, never grasp more than 3 times, and
// always leave the arm at home.
TEST(PickPlace, RandomFaultsAlwaysTerminateSafely) {
  std::mt19937 rng(7);
  const std::vector<std::pair<std::string, std::vector<std::string>>> menu = {
      {"detect", {"hit", "miss"}},          {"move_free", {"ok", "noplan", "fail"}},
      {"move_linear", {"ok", "fail"}},      {"move_named", {"ok", "fail"}},
      {"close", {"ok", "fail"}},            {"holding", {"yes", "no"}},
      {"placed", {"yes", "no"}},        {"grasps", {"4", "2", "0"}},
  };
  for (int trial = 0; trial < 2000; ++trial) {
    std::string script;
    for (const auto& [channel, tokens] : menu) {
      script += channel + "=";
      const int n = 1 + static_cast<int>(rng() % 8);
      for (int i = 0; i < n; ++i) {
        // Mostly nominal, so runs get deep into the tree.
        const bool fault = rng() % 4 == 0;
        script += (i ? "," : "") + tokens[fault ? 1 + rng() % (tokens.size() - 1) : 0];
      }
      script += ";";
    }
    SCOPED_TRACE(script);
    for (const auto& tree : {kRecovery, kBaseline}) {
      TrialRun r = run(tree, script);
      ASSERT_FALSE(r.result.timed_out);
      EXPECT_LE(count(r.trace, "close:ok") + count(r.trace, "close:fail"), 3);
      EXPECT_EQ(r.success(), !r.result.log.safe_stopped);
      const bool home_last = r.trace.back().rfind("move_named:home", 0) == 0;
      EXPECT_TRUE(home_last) << "ended with " << r.trace.back();
    }
  }
}

TEST(OutcomeScript, RejectsUnknownChannelsAndTokens) {
  EXPECT_THROW(OutcomeScript::parse("detect=maybe"), std::invalid_argument);
  EXPECT_THROW(OutcomeScript::parse("teleport=ok"), std::invalid_argument);
  EXPECT_THROW(OutcomeScript::parse("detect"), std::invalid_argument);
  EXPECT_EQ(OutcomeScript::parse(" detect = miss , hit ;").str(), "detect=miss,hit");
}

}  // namespace
}  // namespace urbt
