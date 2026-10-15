#include "urbt_sim/sim_robot.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace urbt::sim {

// ---------------------------------------------------------------------------
// Jobs

class MotionJob final : public Job {
 public:
  MotionJob(SimRobot* robot, std::optional<ArmTrajectory> traj) : r_(robot) {
    if (!traj) {
      state_ = JobState::kFailed;
      failure_ = FailureCode::kNoPlan;
      return;
    }
    goal_ = traj->waypoints().back();
    end_time_ = r_->world_.time() + traj->duration();
    r_->world_.follow(std::move(*traj));
  }

  JobState poll() override {
    if (state_ != JobState::kRunning) return state_;
    World& w = r_->world_;
    const double err = (w.armQ() - w.reference()).cwiseAbs().maxCoeff();
    if (w.following()) {
      if (err > r_->opt_.tracking_abort) fail("arm blocked while moving");
      return state_;
    }
    if ((w.armQ() - goal_).cwiseAbs().maxCoeff() < r_->opt_.settle_tolerance &&
        w.armQd().cwiseAbs().maxCoeff() < 0.05) {
      state_ = JobState::kSucceeded;
    } else if (w.time() > end_time_ + r_->opt_.settle_timeout) {
      fail("did not settle at the goal");
    }
    return state_;
  }

  void cancel() override {
    if (state_ != JobState::kRunning) return;
    r_->world_.holdCurrent();
    state_ = JobState::kFailed;
    failure_ = FailureCode::kCancelled;
  }

  FailureCode failure() const override { return failure_; }

 private:
  void fail(const std::string& why) {
    r_->world_.holdCurrent();
    r_->log("motion: " + why);
    state_ = JobState::kFailed;
    failure_ = FailureCode::kExecution;
  }

  SimRobot* r_;
  Vec6 goal_ = Vec6::Zero();
  double end_time_ = 0.0;
  JobState state_ = JobState::kRunning;
  FailureCode failure_ = FailureCode::kNone;
};

class GripperJob final : public Job {
 public:
  GripperJob(World& world, double command) : w_(world), start_(world.time()) {
    w_.commandGripper(command);
  }

  JobState poll() override {
    if (state_ != JobState::kRunning) return state_;
    const double t = w_.time() - start_;
    // Done once the fingers stop moving (on the object, or fully open/closed).
    if ((t > 0.3 && std::abs(w_.fingerVelocity()) < 0.05) || t > 1.5) state_ = JobState::kSucceeded;
    return state_;
  }
  void cancel() override { state_ = JobState::kFailed; }
  FailureCode failure() const override {
    return state_ == JobState::kFailed ? FailureCode::kCancelled : FailureCode::kNone;
  }

 private:
  World& w_;
  double start_;
  JobState state_ = JobState::kRunning;
};

// ---------------------------------------------------------------------------

SimRobot::SimRobot(World& world, SimRobotOptions options, uint32_t seed)
    : world_(world), opt_(options), cc_(world), rng_(seed) {
  camera_ = std::make_unique<RgbdCamera>(world.model(), "wrist_rgbd", opt_.image_width,
                                         opt_.image_height);
  named_["home"] = opt_.home;
  named_["scan"] = opt_.scan;
  {
    Eigen::Isometry3d tcp = Eigen::Isometry3d::Identity();
    tcp.translation() = opt_.scan_place_tcp;
    tcp.linear() = topDownRotation(Eigen::Vector3d(1, 0, 0));
    const auto sols = solveTcp(kin_, world, tcp, opt_.scan, JointBounds::ur16e());
    if (sols.empty()) throw std::runtime_error("scan_place pose is not reachable");
    named_["scan_place"] = sols.front();
  }
  const mjModel* m = world.model();
  for (int b = 1; b < m->nbody; ++b) {
    const int j = m->body_jntadr[b];
    if (j >= 0 && m->jnt_type[j] == mjJNT_FREE) objects_.push_back(b);
  }
}

SimRobot::~SimRobot() = default;

void SimRobot::log(const std::string& msg) {
  if (on_log) on_log(msg);
}

// --- perception -------------------------------------------------------------

namespace {

// Known object colors. A real cell would run a detector here; the rest of the
// pipeline (depth back-projection, partial views, calibration error) is real.
bool isObjectColor(const std::string& object, uint8_t r, uint8_t g, uint8_t b) {
  if (object == "red_box") return r > 90 && r > 1.7 * g && r > 1.7 * b;
  return false;
}

double percentile(std::vector<double> v, double p) {
  if (v.empty()) return 0.0;
  const size_t k = std::min(v.size() - 1, static_cast<size_t>(p * (v.size() - 1)));
  std::nth_element(v.begin(), v.begin() + k, v.end());
  return v[k];
}

}  // namespace

std::optional<Detection> SimRobot::detect(const std::string& object) {
  mjModel* m = world_.model();
  mjData* d = world_.data();
  mj_forward(m, d);
  DetectionDebug dbg;
  dbg.time = world_.time();
  dbg.frame = camera_->capture(m, d);
  const RgbdFrame& f = dbg.frame;
  dbg.mask.assign(f.width * f.height, 0);

  const Eigen::Isometry3d cam = f.world_T_camera * cam_error_;
  std::normal_distribution<double> noise(0.0, opt_.depth_noise);
  std::vector<Eigen::Vector3d> pts;
  for (int v = 0; v < f.height; ++v) {
    for (int u = 0; u < f.width; ++u) {
      const int i = v * f.width + u;
      const uint8_t* px = &f.rgb[3 * i];
      if (f.depth[i] <= 0.0f || !isObjectColor(object, px[0], px[1], px[2])) continue;
      dbg.mask[i] = 1;
      const double z = f.depth[i] + noise(rng_);
      // MuJoCo cameras look down -z with +y up; image v grows downward.
      const Eigen::Vector3d p_cam((u + 0.5 - 0.5 * f.width) * z / f.focal_px,
                                  -(v + 0.5 - 0.5 * f.height) * z / f.focal_px, -z);
      pts.push_back(cam * p_cam);
    }
  }

  auto finish = [&](std::optional<Detection> result, const std::string& why) {
    dbg.result = result;
    if (on_detection) on_detection(dbg);
    log("detect " + object + ": " + why);
    return result;
  };
  if (static_cast<int>(pts.size()) < opt_.min_pixels) {
    return finish(std::nullopt, std::to_string(pts.size()) + " px visible, not enough");
  }

  // Top face: the highest points. Its outline gives position, yaw and footprint.
  std::vector<double> zs;
  for (const auto& p : pts) zs.push_back(p.z());
  const double top = percentile(zs, 0.9);
  std::vector<Eigen::Vector2d> face;
  for (const auto& p : pts) {
    if (p.z() > top - 0.006) face.push_back(p.head<2>());
  }
  if (static_cast<int>(face.size()) < opt_.min_top_pixels) {
    return finish(std::nullopt, "top face not visible");
  }
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  for (const auto& p : face) mean += p;
  mean /= face.size();
  Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
  for (const auto& p : face) cov += (p - mean) * (p - mean).transpose();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(cov);
  Eigen::Vector2d ax = es.eigenvectors().col(1);  // major axis
  Eigen::Vector2d ay(-ax.y(), ax.x());
  std::vector<double> sx, sy;
  for (const auto& p : face) {
    sx.push_back((p - mean).dot(ax));
    sy.push_back((p - mean).dot(ay));
  }
  const double x0 = percentile(sx, 0.02), x1 = percentile(sx, 0.98);
  const double y0 = percentile(sy, 0.02), y1 = percentile(sy, 0.98);
  const Eigen::Vector2d center = mean + 0.5 * (x0 + x1) * ax + 0.5 * (y0 + y1) * ay;

  Detection det;
  det.object = object;
  det.size = Eigen::Vector3d(x1 - x0, y1 - y0, top);
  det.pose.translation() = Eigen::Vector3d(center.x(), center.y(), 0.5 * top);
  det.pose.linear() = Eigen::AngleAxisd(std::atan2(ax.y(), ax.x()), Eigen::Vector3d::UnitZ())
                          .toRotationMatrix();
  det.confidence = std::min(1.0, face.size() / 200.0);
  std::ostringstream why;
  why.precision(3);
  why << pts.size() << " px, at (" << center.x() << ", " << center.y() << "), size "
      << det.size.transpose();
  return finish(det, why.str());
}

// --- motion -------------------------------------------------------------------

int SimRobot::heldObject() const {
  // Same signal the real gripper gives: the fingers stopped on something. The
  // carried object is then the free body closest to the TCP.
  const double q = world_.fingerPosition();
  if (world_.gripperCommand() < 0.5 || q < 0.05 || q > opt_.holding_threshold) return -1;
  int best = -1;
  double best_d = 0.08;
  for (int body : objects_) {
    const double d = (world_.bodyPose(body).translation() - world_.tcpPose().translation()).norm();
    if (d < best_d) {
      best_d = d;
      best = body;
    }
  }
  return best;
}

void SimRobot::prepareChecker(bool linear, const Eigen::Vector3d& goal) {
  cc_.syncFrom(world_.data());
  cc_.detach();
  cc_.allowTouching(-1);
  cc_.allowAttachedOnSupport(false);
  const int held = heldObject();
  if (held >= 0) {
    cc_.attach(held, world_.tcpPose().inverse() * world_.bodyPose(held));
    cc_.allowAttachedOnSupport(linear);
  }
  if (linear) {
    // A guarded approach may touch the object right under the gripper
    // (MoveIt's pick stage does the same with its allowed-collision matrix).
    double best = 0.04;
    for (int body : objects_) {
      const double dxy = (world_.bodyPose(body).translation() - goal).head<2>().norm();
      if (body != held && dxy < best) {
        best = dxy;
        cc_.allowTouching(body);
      }
    }
  }
}

JobPtr SimRobot::startMotion(std::optional<ArmTrajectory> traj, const std::string& why) {
  log(why);
  return std::make_unique<MotionJob>(this, std::move(traj));
}

JobPtr SimRobot::moveTo(const Pose& goal, MotionType type) {
  const Vec6 q = world_.armQ();
  const JointBounds bounds = JointBounds::ur16e();

  if (type == MotionType::kLinear) {
    prepareChecker(true, goal.translation());
    auto path = cartesianPath(cc_, kin_, world_, q, goal);
    if (!path) return startMotion(std::nullopt, "linear: no straight-line path (" + cc_.lastCollision() + ")");
    const double dist = (goal.translation() - world_.tcpPose().translation()).norm();
    double duration = std::max(0.4, 1.875 * dist / opt_.linear_speed);
    Vec6 travel = Vec6::Zero();
    for (size_t i = 1; i < path->size(); ++i) travel += ((*path)[i] - (*path)[i - 1]).cwiseAbs();
    for (int j = 0; j < 6; ++j) duration = std::max(duration, 1.875 * travel[j] / opt_.vmax[j]);
    return startMotion(ArmTrajectory::smooth(std::move(*path), duration), "linear: ok");
  }

  prepareChecker(false, goal.translation());
  const auto goals = solveTcp(kin_, world_, goal, q, bounds);
  if (goals.empty()) return startMotion(std::nullopt, "free: no IK solution");
  if (!cc_.isFree(q)) return startMotion(std::nullopt, "free: start in collision: " + cc_.lastCollision());
  int tried = 0;
  std::string last;
  for (const Vec6& g : goals) {
    if (!cc_.isFree(g)) {
      last = "goal in collision: " + cc_.lastCollision();
      continue;
    }
    if (++tried > 3) break;
    auto path = rrtConnect(cc_, q, g, bounds, rng_, opt_.planner_iterations);
    if (!path) {
      last = "RRT-Connect found no path";
      continue;
    }
    auto smooth = shortcut(cc_, std::move(*path), rng_);
    const size_t n = smooth.size();
    return startMotion(ArmTrajectory(std::move(smooth), opt_.vmax, opt_.amax),
                       "free: ok, " + std::to_string(n) + " waypoints");
  }
  return startMotion(std::nullopt, "free: " + last);
}

JobPtr SimRobot::moveToNamed(const std::string& name) {
  const auto it = named_.find(name);
  if (it == named_.end()) return startMotion(std::nullopt, "unknown named pose " + name);
  prepareChecker(false, world_.tcpPose().translation());
  if (!cc_.isFree(world_.armQ())) {
    return startMotion(std::nullopt, name + ": start in collision: " + cc_.lastCollision());
  }
  auto path = rrtConnect(cc_, world_.armQ(), it->second, JointBounds::ur16e(), rng_,
                         opt_.planner_iterations);
  if (!path) return startMotion(std::nullopt, name + ": no path (" + cc_.lastCollision() + ")");
  auto smooth = shortcut(cc_, std::move(*path), rng_);
  return startMotion(ArmTrajectory(std::move(smooth), opt_.vmax, opt_.amax), name + ": ok");
}

// --- gripper ------------------------------------------------------------------

JobPtr SimRobot::open() { return std::make_unique<GripperJob>(world_, 0.0); }
JobPtr SimRobot::close() { return std::make_unique<GripperJob>(world_, 1.0); }

bool SimRobot::holdingObject() {
  const double q = world_.fingerPosition();
  const bool holding = world_.gripperCommand() > 0.5 && q > 0.05 && q < opt_.holding_threshold;
  log("gripper: fingers at " + std::to_string(q).substr(0, 5) + " rad -> " +
      (holding ? "holding" : "empty"));
  return holding;
}

}  // namespace urbt::sim
