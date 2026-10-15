#include "urbt_sim/world.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace urbt::sim {

Eigen::Isometry3d poseFrom(const double* pos, const double* xmat) {
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() = Eigen::Vector3d(pos[0], pos[1], pos[2]);
  t.linear() = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(xmat);
  return t;
}

// ---------------------------------------------------------------------------

namespace {

// Quintic time scaling s(tau), tau in [0, 1].
double quintic(double tau) {
  tau = std::clamp(tau, 0.0, 1.0);
  return tau * tau * tau * (10 + tau * (-15 + 6 * tau));
}

}  // namespace

ArmTrajectory::ArmTrajectory(std::vector<Vec6> waypoints, const Vec6& vmax, const Vec6& amax,
                             double min_segment_time)
    : waypoints_(std::move(waypoints)) {
  times_.push_back(0.0);
  for (size_t i = 1; i < waypoints_.size(); ++i) {
    const Vec6 delta = (waypoints_[i] - waypoints_[i - 1]).cwiseAbs();
    // Quintic peaks: v = 1.875 D / T, a = 5.774 D / T^2.
    double t = 0.0;
    for (int j = 0; j < 6; ++j) {
      t = std::max(t, 1.875 * delta[j] / vmax[j]);
      t = std::max(t, std::sqrt(5.774 * delta[j] / amax[j]));
    }
    times_.push_back(times_.back() + std::max(t, min_segment_time));
  }
}

ArmTrajectory ArmTrajectory::smooth(std::vector<Vec6> waypoints, double duration) {
  ArmTrajectory traj;
  traj.waypoints_ = std::move(waypoints);
  traj.arc_.push_back(0.0);
  for (size_t i = 1; i < traj.waypoints_.size(); ++i) {
    traj.arc_.push_back(traj.arc_.back() + (traj.waypoints_[i] - traj.waypoints_[i - 1]).norm());
  }
  traj.times_ = {0.0, duration};
  return traj;
}

Vec6 ArmTrajectory::sample(double t) const {
  if (waypoints_.empty()) return Vec6::Zero();
  if (t <= 0.0) return waypoints_.front();
  if (!arc_.empty()) {
    const double total = arc_.back();
    if (t >= times_.back() || total <= 0.0) return waypoints_.back();
    const double s = quintic(t / times_.back()) * total;
    const size_t i = std::upper_bound(arc_.begin(), arc_.end(), s) - arc_.begin();
    if (i >= arc_.size()) return waypoints_.back();
    const double seg = arc_[i] - arc_[i - 1];
    const double f = seg > 0 ? (s - arc_[i - 1]) / seg : 1.0;
    return waypoints_[i - 1] + f * (waypoints_[i] - waypoints_[i - 1]);
  }
  for (size_t i = 1; i < times_.size(); ++i) {
    if (t < times_[i]) {
      const double tau = (t - times_[i - 1]) / (times_[i] - times_[i - 1]);
      return waypoints_[i - 1] + quintic(tau) * (waypoints_[i] - waypoints_[i - 1]);
    }
  }
  return waypoints_.back();
}

// ---------------------------------------------------------------------------

World::World(const std::string& scene_xml) {
  char error[1024] = "";
  m_ = mj_loadXML(scene_xml.c_str(), nullptr, error, sizeof(error));
  if (!m_) throw std::runtime_error("mj_loadXML(" + scene_xml + "): " + error);
  d_ = mj_makeData(m_);

  const char* joints[6] = {"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                           "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};
  for (int i = 0; i < 6; ++i) {
    const int j = mj_name2id(m_, mjOBJ_JOINT, joints[i]);
    if (j < 0) throw std::runtime_error(std::string("missing joint ") + joints[i]);
    arm_qpos[i] = m_->jnt_qposadr[j];
    arm_dof[i] = m_->jnt_dofadr[j];
  }
  const int finger = mj_name2id(m_, mjOBJ_JOINT, "rq_right_driver_joint");
  finger_qpos_ = m_->jnt_qposadr[finger];
  finger_dof_ = m_->jnt_dofadr[finger];
  finger_act_ = mj_name2id(m_, mjOBJ_ACTUATOR, "rq_fingers_actuator");
  tcp_site = mj_name2id(m_, mjOBJ_SITE, "tcp");
  robot_root = body("base_link");
  gripper_root = body("rq_base_mount");
  tool_root = body("tool0");
  left_pad_body = body("rq_left_pad");
  right_pad_body = body("rq_right_pad");

  // Static frames for the IK: ur_description "base" in world, TCP in "tool0".
  mj_forward(m_, d_);
  const int base = body("base");
  const int tool0 = body("tool0");
  world_T_base_ = bodyPose(base);
  tool0_T_tcp_ = bodyPose(tool0).inverse() * tcpPose();
}

World::~World() {
  mj_deleteData(d_);
  mj_deleteModel(m_);
}

int World::body(const char* name) const {
  const int id = mj_name2id(m_, mjOBJ_BODY, name);
  if (id < 0) throw std::runtime_error(std::string("missing body ") + name);
  return id;
}

int World::geom(const char* name) const {
  const int id = mj_name2id(m_, mjOBJ_GEOM, name);
  if (id < 0) throw std::runtime_error(std::string("missing geom ") + name);
  return id;
}

void World::reset(const Vec6& q) {
  mj_resetData(m_, d_);
  for (int i = 0; i < 6; ++i) d_->qpos[arm_qpos[i]] = q[i];
  ref_ = q;
  following_ = false;
  grip_cmd_ = 0.0;
  next_frame_ = 0.0;
  control();
  mj_forward(m_, d_);
}

void World::control() {
  if (following_) {
    const double t = d_->time - traj_start_;
    ref_ = traj_.sample(t);
    if (t >= traj_.duration()) following_ = false;
  }
  // Arm actuators are position servos ordered like the joints.
  for (int i = 0; i < 6; ++i) d_->ctrl[i] = ref_[i];
  d_->ctrl[finger_act_] = 255.0 * grip_cmd_;
}

void World::step(double seconds) {
  const int n = std::max(1, static_cast<int>(std::lround(seconds / m_->opt.timestep)));
  for (int i = 0; i < n; ++i) {
    control();
    mj_step(m_, d_);
    if (on_frame && d_->time + 1e-9 >= next_frame_) {
      on_frame();
      next_frame_ += frame_period;
    }
  }
}

Vec6 World::armQ() const {
  Vec6 q;
  for (int i = 0; i < 6; ++i) q[i] = d_->qpos[arm_qpos[i]];
  return q;
}

Vec6 World::armQd() const {
  Vec6 qd;
  for (int i = 0; i < 6; ++i) qd[i] = d_->qvel[arm_dof[i]];
  return qd;
}

void World::follow(ArmTrajectory traj) {
  traj_ = std::move(traj);
  traj_start_ = d_->time;
  following_ = !traj_.empty();
}

bool World::following() const { return following_; }

void World::holdCurrent() {
  following_ = false;
  ref_ = armQ();
}

void World::commandGripper(double closed01) { grip_cmd_ = std::clamp(closed01, 0.0, 1.0); }

double World::fingerPosition() const { return d_->qpos[finger_qpos_]; }
double World::fingerVelocity() const { return d_->qvel[finger_dof_]; }

Eigen::Isometry3d World::tcpPose() const {
  return poseFrom(d_->site_xpos + 3 * tcp_site, d_->site_xmat + 9 * tcp_site);
}

Eigen::Isometry3d World::bodyPose(int b) const {
  return poseFrom(d_->xpos + 3 * b, d_->xmat + 9 * b);
}

Eigen::Isometry3d World::cameraPose(int cam) const {
  return poseFrom(d_->cam_xpos + 3 * cam, d_->cam_xmat + 9 * cam);
}

}  // namespace urbt::sim
