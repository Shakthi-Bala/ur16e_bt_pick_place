#include "urbt_sim/planner.hpp"

#include <algorithm>
#include <cmath>

namespace urbt::sim {

// ---------------------------------------------------------------------------
// Collision checking

CollisionChecker::CollisionChecker(const World& world, double clearance)
    : world_(world), clearance_(clearance) {
  m_ = mj_copyModel(nullptr, world.model());
  d_ = mj_makeData(m_);
  robot_geom_.assign(m_->ngeom, 0);
  gripper_geom_.assign(m_->ngeom, 0);
  auto in_subtree = [&](int body, int root) {
    for (int b = body; b > 0; b = m_->body_parentid[b]) {
      if (b == root) return true;
    }
    return false;
  };
  for (int g = 0; g < m_->ngeom; ++g) {
    const int b = m_->geom_bodyid[g];
    robot_geom_[g] = in_subtree(b, world.robot_root);
    // End effector: gripper and the wrist camera on the same flange.
    gripper_geom_[g] = in_subtree(b, world.tool_root);
    // Report contacts out to 2x the clearance; anything closer than the
    // clearance counts as a collision.
    if (robot_geom_[g] && (m_->geom_contype[g] || m_->geom_conaffinity[g])) {
      m_->geom_margin[g] = 2 * clearance_;
    }
  }
  table_geom_ = world.geom("table_top");
}

CollisionChecker::~CollisionChecker() {
  mj_deleteData(d_);
  mj_deleteModel(m_);
}

void CollisionChecker::syncFrom(const mjData* live) {
  mju_copy(d_->qpos, live->qpos, m_->nq);
  mju_copy(d_->mocap_pos, live->mocap_pos, 3 * m_->nmocap);
  mju_copy(d_->mocap_quat, live->mocap_quat, 4 * m_->nmocap);
}

void CollisionChecker::attach(int body, const Eigen::Isometry3d& tcp_T_body) {
  attached_ = body;
  tcp_T_attached_ = tcp_T_body;
  const int jnt = m_->body_jntadr[body];
  attached_qpos_ = jnt >= 0 ? m_->jnt_qposadr[jnt] : -1;
}

bool CollisionChecker::robotGeom(int g) const { return robot_geom_[g]; }
bool CollisionChecker::gripperGeom(int g) const { return gripper_geom_[g]; }

bool CollisionChecker::isFree(const Vec6& q) {
  for (int i = 0; i < 6; ++i) d_->qpos[world_.arm_qpos[i]] = q[i];
  if (attached_ >= 0 && attached_qpos_ >= 0) {
    // Place the carried object relative to the TCP.
    mj_kinematics(m_, d_);
    const int s = world_.tcp_site;
    const Eigen::Isometry3d obj =
        poseFrom(d_->site_xpos + 3 * s, d_->site_xmat + 9 * s) * tcp_T_attached_;
    const Eigen::Quaterniond quat(obj.linear());
    double* qp = d_->qpos + attached_qpos_;
    qp[0] = obj.translation().x();
    qp[1] = obj.translation().y();
    qp[2] = obj.translation().z();
    qp[3] = quat.w();
    qp[4] = quat.x();
    qp[5] = quat.y();
    qp[6] = quat.z();
  }
  mj_kinematics(m_, d_);
  mj_collision(m_, d_);

  for (int i = 0; i < d_->ncon; ++i) {
    const mjContact& c = d_->contact[i];
    const int g1 = c.geom[0], g2 = c.geom[1];
    const int b1 = m_->geom_bodyid[g1], b2 = m_->geom_bodyid[g2];
    const bool r1 = robotGeom(g1), r2 = robotGeom(g2);
    const bool a1 = b1 == attached_ && attached_ >= 0, a2 = b2 == attached_ && attached_ >= 0;
    if (!r1 && !r2 && !a1 && !a2) continue;  // e.g. object resting on the table
    if (r1 && r2) {
      if (gripperGeom(g1) && gripperGeom(g2)) continue;  // finger linkage
    }
    // Gripper holding / touching the object it is meant to touch.
    if ((a1 && gripperGeom(g2)) || (a2 && gripperGeom(g1))) continue;
    if (touch_ok_ >= 0 && ((r1 && b2 == touch_ok_) || (r2 && b1 == touch_ok_))) continue;
    if (attached_support_ok_ && ((a1 && g2 == table_geom_) || (a2 && g1 == table_geom_))) continue;
    // Robot geoms have a margin; only count real intrusions into the clearance.
    const double limit = (r1 || r2) ? clearance_ : 0.0;
    if (c.dist >= limit) continue;
    const char* n1 = mj_id2name(m_, mjOBJ_BODY, b1);
    const char* n2 = mj_id2name(m_, mjOBJ_BODY, b2);
    last_ = std::string(n1 ? n1 : "?") + " <-> " + (n2 ? n2 : "?");
    return false;
  }
  return true;
}

bool CollisionChecker::segmentFree(const Vec6& a, const Vec6& b, double resolution) {
  const double len = (b - a).cwiseAbs().maxCoeff();
  const int n = std::max(1, static_cast<int>(std::ceil(len / resolution)));
  for (int i = 1; i <= n; ++i) {
    if (!isFree(a + (b - a) * (static_cast<double>(i) / n))) return false;
  }
  return true;
}

// ---------------------------------------------------------------------------
// Planning

JointBounds JointBounds::ur16e() {
  JointBounds b;
  // Shoulder lift kept above the table plane, elbow on one side of its range
  // to avoid the singular fully-stretched arm, wrists within one turn.
  b.lo << -M_PI, -M_PI, -2.9, -2 * M_PI, -2 * M_PI, -2 * M_PI;
  b.hi << M_PI, 0.0, 2.9, 2 * M_PI, 2 * M_PI, 2 * M_PI;
  return b;
}

double jointDistance(const Vec6& a, const Vec6& b) {
  static const Vec6 w = (Vec6() << 1.0, 1.0, 0.8, 0.5, 0.5, 0.35).finished();
  return (a - b).cwiseProduct(w).norm();
}

namespace {

struct Tree {
  std::vector<Vec6> nodes;
  std::vector<int> parent;

  int nearest(const Vec6& q) const {
    int best = 0;
    double best_d = jointDistance(nodes[0], q);
    for (size_t i = 1; i < nodes.size(); ++i) {
      const double d = jointDistance(nodes[i], q);
      if (d < best_d) {
        best_d = d;
        best = static_cast<int>(i);
      }
    }
    return best;
  }

  int add(const Vec6& q, int p) {
    nodes.push_back(q);
    parent.push_back(p);
    return static_cast<int>(nodes.size()) - 1;
  }

  std::vector<Vec6> pathTo(int i) const {
    std::vector<Vec6> out;
    for (; i >= 0; i = parent[i]) out.push_back(nodes[i]);
    return out;  // node i first, root last
  }
};

enum class Extend { kTrapped, kAdvanced, kReached };

constexpr double kStep = 0.25;  // rad, weighted

Extend extend(Tree& tree, const Vec6& target, CollisionChecker& cc, int* new_index) {
  const int near = tree.nearest(target);
  const Vec6& from = tree.nodes[near];
  const double d = jointDistance(from, target);
  const bool reach = d <= kStep;
  const Vec6 to = reach ? target : Vec6(from + (target - from) * (kStep / d));
  if (!cc.segmentFree(from, to)) return Extend::kTrapped;
  *new_index = tree.add(to, near);
  return reach ? Extend::kReached : Extend::kAdvanced;
}

Extend connect(Tree& tree, const Vec6& target, CollisionChecker& cc, int* new_index) {
  Extend r;
  do {
    r = extend(tree, target, cc, new_index);
  } while (r == Extend::kAdvanced);
  return r;
}

}  // namespace

std::optional<std::vector<Vec6>> rrtConnect(CollisionChecker& cc, const Vec6& start,
                                            const Vec6& goal, const JointBounds& bounds,
                                            std::mt19937& rng, int max_iterations) {
  if (!cc.isFree(start) || !cc.isFree(goal)) return std::nullopt;
  if (cc.segmentFree(start, goal)) return std::vector<Vec6>{start, goal};

  Tree a, b;
  a.add(start, -1);
  b.add(goal, -1);
  bool a_is_start = true;
  std::uniform_real_distribution<double> u(0.0, 1.0);

  for (int it = 0; it < max_iterations; ++it) {
    Vec6 sample;
    for (int j = 0; j < 6; ++j) sample[j] = bounds.lo[j] + u(rng) * (bounds.hi[j] - bounds.lo[j]);
    int ia = -1;
    if (extend(a, sample, cc, &ia) != Extend::kTrapped) {
      int ib = -1;
      if (connect(b, a.nodes[ia], cc, &ib) == Extend::kReached) {
        std::vector<Vec6> pa = a.pathTo(ia), pb = b.pathTo(ib);
        std::reverse(pa.begin(), pa.end());
        std::vector<Vec6> path = pa;
        path.insert(path.end(), pb.begin() + 1, pb.end());
        if (!a_is_start) std::reverse(path.begin(), path.end());
        return path;
      }
    }
    std::swap(a, b);
    a_is_start = !a_is_start;
  }
  return std::nullopt;
}

std::vector<Vec6> shortcut(CollisionChecker& cc, std::vector<Vec6> path, std::mt19937& rng,
                           int attempts) {
  for (int k = 0; k < attempts && path.size() > 2; ++k) {
    std::uniform_int_distribution<size_t> pick(0, path.size() - 1);
    size_t i = pick(rng), j = pick(rng);
    if (i > j) std::swap(i, j);
    if (j - i < 2) continue;
    if (cc.segmentFree(path[i], path[j])) path.erase(path.begin() + i + 1, path.begin() + j);
  }
  return path;
}

std::vector<Vec6> solveTcp(const UrKinematics& kin, const World& world,
                           const Eigen::Isometry3d& world_T_tcp, const Vec6& reference,
                           const JointBounds& bounds) {
  const Eigen::Isometry3d base_T_tool0 =
      world.worldToBase().inverse() * world_T_tcp * world.tool0ToTcp().inverse();
  std::vector<Vec6> out;
  for (Vec6 q : kin.inverse(base_T_tool0)) {
    // Each joint angle is only known mod 2*pi; take the copy nearest the reference.
    bool ok = true;
    for (int j = 0; j < 6; ++j) {
      q[j] += 2 * M_PI * std::round((reference[j] - q[j]) / (2 * M_PI));
      if (q[j] < bounds.lo[j]) q[j] += 2 * M_PI;
      if (q[j] > bounds.hi[j]) q[j] -= 2 * M_PI;
      ok &= q[j] >= bounds.lo[j] && q[j] <= bounds.hi[j];
    }
    if (ok) out.push_back(q);
  }
  std::sort(out.begin(), out.end(), [&](const Vec6& x, const Vec6& y) {
    return jointDistance(x, reference) < jointDistance(y, reference);
  });
  return out;
}

std::optional<std::vector<Vec6>> cartesianPath(CollisionChecker& cc, const UrKinematics& kin,
                                               const World& world, const Vec6& start,
                                               const Eigen::Isometry3d& goal, double step) {
  const JointBounds bounds = JointBounds::ur16e();
  // Start from where the planner thinks the TCP is for `start`.
  const Eigen::Isometry3d from = world.worldToBase() * kin.forward(start) * world.tool0ToTcp();
  const Eigen::Quaterniond qa(from.linear()), qb(goal.linear());
  const double dist = (goal.translation() - from.translation()).norm();
  const double ang = qa.angularDistance(qb);
  const int n = std::max(2, static_cast<int>(std::ceil(std::max(dist / step, ang / 0.02))));

  std::vector<Vec6> path{start};
  for (int i = 1; i <= n; ++i) {
    const double s = static_cast<double>(i) / n;
    Eigen::Isometry3d p = Eigen::Isometry3d::Identity();
    p.translation() = from.translation() + s * (goal.translation() - from.translation());
    p.linear() = qa.slerp(s, qb).toRotationMatrix();
    const auto sols = solveTcp(kin, world, p, path.back(), bounds);
    if (sols.empty()) return std::nullopt;
    const Vec6& q = sols.front();
    // Same IK branch all the way: a large jump means we crossed a singularity.
    if ((q - path.back()).cwiseAbs().maxCoeff() > 0.15) return std::nullopt;
    if (!cc.segmentFree(path.back(), q, 0.01)) return std::nullopt;
    path.push_back(q);
  }
  return path;
}

}  // namespace urbt::sim
