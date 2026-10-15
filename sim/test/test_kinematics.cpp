// The analytic IK must agree with MuJoCo's forward kinematics of the model
// generated from ur_description -- otherwise every planned grasp is off.

#include "urbt_sim/kinematics.hpp"
#include "urbt_sim/world.hpp"

#include <gtest/gtest.h>

#include <random>

namespace urbt::sim {
namespace {

const std::string kScene = std::string(URBT_MODELS_DIR) + "/scene.xml";

Vec6 randomQ(std::mt19937& rng) {
  std::uniform_real_distribution<double> u(-M_PI, M_PI);
  Vec6 q;
  for (int j = 0; j < 6; ++j) q[j] = u(rng);
  return q;
}

TEST(Kinematics, ForwardMatchesMuJoCo) {
  World world(kScene);
  UrKinematics kin;
  std::mt19937 rng(1);
  const int tool0 = world.body("tool0");
  for (int i = 0; i < 200; ++i) {
    const Vec6 q = randomQ(rng);
    for (int j = 0; j < 6; ++j) world.data()->qpos[world.arm_qpos[j]] = q[j];
    mj_kinematics(world.model(), world.data());
    const Eigen::Isometry3d mj = world.worldToBase().inverse() * world.bodyPose(tool0);
    const Eigen::Isometry3d dh = kin.forward(q);
    ASSERT_LT((mj.translation() - dh.translation()).norm(), 1e-6) << "q=" << q.transpose();
    ASSERT_LT((mj.linear() - dh.linear()).norm(), 1e-6) << "q=" << q.transpose();
  }
}

TEST(Kinematics, InverseRecoversEveryBranch) {
  UrKinematics kin;
  std::mt19937 rng(2);
  for (int i = 0; i < 500; ++i) {
    const Vec6 q = randomQ(rng);
    const Eigen::Isometry3d target = kin.forward(q);
    const auto sols = kin.inverse(target);
    ASSERT_FALSE(sols.empty()) << "q=" << q.transpose();
    bool found = false;
    for (const Vec6& s : sols) {
      const Eigen::Isometry3d t = kin.forward(s);
      EXPECT_LT((t.translation() - target.translation()).norm(), 1e-6);
      EXPECT_LT((t.linear() - target.linear()).norm(), 1e-6);
      Vec6 diff = s - q;
      for (int j = 0; j < 6; ++j) diff[j] = std::remainder(diff[j], 2 * M_PI);
      found |= diff.cwiseAbs().maxCoeff() < 1e-5;
    }
    EXPECT_TRUE(found) << "original configuration not among the solutions, q=" << q.transpose();
  }
}

// Newton from many random seeds finds every solution that exists; the
// closed form must not miss any of them.
TEST(Kinematics, FindsAsManySolutionsAsBruteForce) {
  UrKinematics kin;
  std::mt19937 rng(3);
  auto err = [](const Eigen::Isometry3d& w, const Eigen::Isometry3d& h) {
    Vec6 e;
    e.head<3>() = w.translation() - h.translation();
    const Eigen::AngleAxisd aa(w.linear() * h.linear().transpose());
    e.tail<3>() = aa.angle() * aa.axis();
    return e;
  };
  for (int t = 0; t < 12; ++t) {
    const Eigen::Isometry3d target = kin.forward(randomQ(rng));
    std::vector<Vec6> found;
    for (int s = 0; s < 150; ++s) {
      Vec6 x = randomQ(rng);
      for (int it = 0; it < 60; ++it) {
        const Vec6 e = err(target, kin.forward(x));
        if (e.norm() < 1e-11) break;
        Eigen::Matrix<double, 6, 6> J;
        for (int j = 0; j < 6; ++j) {
          Vec6 d = x;
          d[j] += 1e-7;
          J.col(j) = -err(kin.forward(d), kin.forward(x)) / 1e-7;
        }
        x += 0.7 * J.completeOrthogonalDecomposition().solve(e);
      }
      if (err(target, kin.forward(x)).norm() > 1e-8) continue;
      bool duplicate = false;
      for (const Vec6& o : found) {
        Vec6 d = o - x;
        for (int j = 0; j < 6; ++j) d[j] = std::remainder(d[j], 2 * M_PI);
        duplicate |= d.cwiseAbs().maxCoeff() < 1e-4;
      }
      if (!duplicate) found.push_back(x);
    }
    EXPECT_GE(kin.inverse(target).size(), found.size());
  }
}

TEST(Kinematics, UnreachablePoseHasNoSolution) {
  UrKinematics kin;
  Eigen::Isometry3d far = Eigen::Isometry3d::Identity();
  far.translation() = Eigen::Vector3d(2.0, 0.0, 0.3);
  EXPECT_TRUE(kin.inverse(far).empty());
}

}  // namespace
}  // namespace urbt::sim
