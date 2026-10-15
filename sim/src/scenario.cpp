#include "urbt_sim/scenario.hpp"

#include <cmath>
#include <random>
#include <sstream>

namespace urbt::sim {
namespace {

constexpr double kDeg = M_PI / 180.0;
const Eigen::Vector2d kHomeCameraXY(0.22, 0.06);  // where the home camera looks from

void setFreeBody(World& w, const char* joint, const Eigen::Vector3d& pos, double yaw) {
  const mjModel* m = w.model();
  const int j = mj_name2id(m, mjOBJ_JOINT, joint);
  double* q = w.data()->qpos + m->jnt_qposadr[j];
  q[0] = pos.x();
  q[1] = pos.y();
  q[2] = pos.z();
  q[3] = std::cos(yaw / 2);
  q[4] = 0;
  q[5] = 0;
  q[6] = std::sin(yaw / 2);
}

void setMocap(World& w, const char* body, const Eigen::Vector3d& pos, double yaw) {
  const mjModel* m = w.model();
  const int id = m->body_mocapid[w.body(body)];
  mjData* d = w.data();
  for (int k = 0; k < 3; ++k) d->mocap_pos[3 * id + k] = pos[k];
  d->mocap_quat[4 * id + 0] = std::cos(yaw / 2);
  d->mocap_quat[4 * id + 1] = 0;
  d->mocap_quat[4 * id + 2] = 0;
  d->mocap_quat[4 * id + 3] = std::sin(yaw / 2);
}

}  // namespace

Scenario sampleScenario(uint32_t seed, const ScenarioMix& mix) {
  std::mt19937 rng(seed * 2654435761u + 17);
  auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
  auto N = [&](double s) { return std::normal_distribution<double>(0.0, s)(rng); };

  Scenario s;
  s.seed = seed;
  // Long side along x; widths the 2F-85 can take across at least one side.
  const double length = U(0.045, 0.07), width = U(0.032, 0.05), height = U(0.04, 0.07);
  s.target_half = Eigen::Vector3d(length, width, height) / 2;
  s.target_pos = Eigen::Vector3d(U(0.45, 0.66), U(0.0, 0.30), s.target_half.z());
  s.target_yaw = U(-M_PI, M_PI);
  s.target_friction = U(0.5, 1.0);

  s.occluded = U(0, 1) < mix.p_occluder;
  s.walled = U(0, 1) < mix.p_wall;
  const Eigen::Vector2d t = s.target_pos.head<2>();

  if (s.walled) {
    // Parallel to the long side, just too close for a finger to fit between.
    const double side = U(0, 1) < 0.5 ? 1.0 : -1.0;
    const Eigen::Vector2d ox(std::cos(s.target_yaw), std::sin(s.target_yaw));
    const Eigen::Vector2d oy(-ox.y(), ox.x());
    const double gap = U(0.006, 0.014);
    const Eigen::Vector2d c = t + side * (s.target_half.y() + gap + 0.008) * oy;
    s.wall_pos = Eigen::Vector3d(c.x(), c.y(), 0.04);
    s.wall_yaw = s.target_yaw;
  }
  if (s.occluded) {
    // Between the object and the home camera, facing the camera.
    Eigen::Vector2d u = (kHomeCameraXY - t).normalized();
    const double dist = s.target_half.head<2>().norm() + U(0.06, 0.09);
    Eigen::Vector2d c = t + dist * u + U(-0.02, 0.02) * Eigen::Vector2d(-u.y(), u.x());
    // Keep clear of the wall.
    if (s.walled && (c - s.wall_pos.head<2>()).norm() < 0.12) c += 0.05 * u;
    s.occluder_pos = Eigen::Vector3d(c.x(), c.y(), 0.10);
    s.occluder_yaw = std::atan2(u.y(), u.x()) + M_PI / 2;
  }

  // Distractors: somewhere in the work area, clear of everything else.
  auto clear = [&](const Eigen::Vector2d& p) {
    if ((p - t).norm() < 0.13) return false;
    if (s.occluded && (p - s.occluder_pos.head<2>()).norm() < 0.12) return false;
    if (s.walled && (p - s.wall_pos.head<2>()).norm() < 0.14) return false;
    return true;
  };
  Eigen::Vector2d a(0.40, 0.42), b(0.70, 0.42);
  for (int i = 0; i < 200; ++i) {
    Eigen::Vector2d p(U(0.38, 0.72), U(-0.08, 0.40));
    if (clear(p)) {
      a = p;
      break;
    }
  }
  for (int i = 0; i < 200; ++i) {
    Eigen::Vector2d p(U(0.38, 0.72), U(-0.08, 0.40));
    if (clear(p) && (p - a).norm() > 0.11) {
      b = p;
      break;
    }
  }
  s.distractor_a = Eigen::Vector3d(a.x(), a.y(), 0.02);
  s.distractor_b = Eigen::Vector3d(b.x(), b.y(), 0.03);
  s.distractor_a_yaw = U(-M_PI, M_PI);
  s.distractor_b_yaw = U(-M_PI, M_PI);

  s.camera_error.translation() = Eigen::Vector3d(N(mix.calib_trans_sigma), N(mix.calib_trans_sigma),
                                                 N(mix.calib_trans_sigma));
  s.camera_error.linear() =
      (Eigen::AngleAxisd(N(mix.calib_rot_sigma_deg) * kDeg, Eigen::Vector3d::UnitX()) *
       Eigen::AngleAxisd(N(mix.calib_rot_sigma_deg) * kDeg, Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(N(mix.calib_rot_sigma_deg) * kDeg, Eigen::Vector3d::UnitZ()))
          .toRotationMatrix();
  return s;
}

void applyScenario(World& world, const Scenario& s, const Vec6& home) {
  world.reset(home);
  mjModel* m = world.model();
  // Size and friction only: changing mass/inertia at runtime would leave
  // MuJoCo's derived solver constants stale.
  const int g = world.geom("target_geom");
  for (int k = 0; k < 3; ++k) {
    m->geom_size[3 * g + k] = s.target_half[k];
    m->geom_aabb[6 * g + 3 + k] = s.target_half[k];
  }
  m->geom_rbound[g] = s.target_half.norm();
  m->geom_friction[3 * g] = s.target_friction;

  setFreeBody(world, "target_free", s.target_pos, s.target_yaw);
  setFreeBody(world, "distractor_a_free", s.distractor_a, s.distractor_a_yaw);
  setFreeBody(world, "distractor_b_free", s.distractor_b, s.distractor_b_yaw);
  setMocap(world, "occluder", s.occluder_pos, s.occluder_yaw);
  setMocap(world, "wall", s.wall_pos, s.wall_yaw);
  mj_forward(m, world.data());
  world.step(0.3);  // let everything settle on the table
}

bool objectPlaced(const World& world, const Scenario& s, const Eigen::Vector3d& place_target) {
  const Eigen::Isometry3d obj = world.bodyPose(world.body("target"));
  // Any face down counts; the task is "put it in the zone", not "keep it upright".
  const bool in_zone = (obj.translation() - place_target).head<2>().norm() < 0.04;
  const bool resting = obj.translation().z() < s.target_half.maxCoeff() + 0.01;
  const bool released = world.gripperCommand() < 0.5;
  return in_zone && resting && released;
}

std::string Scenario::tags() const {
  std::string t;
  if (occluded) t += "occluded";
  if (walled) t += t.empty() ? "wall" : "+wall";
  return t.empty() ? "nominal" : t;
}

std::string Scenario::json() const {
  std::ostringstream o;
  o.precision(6);
  auto v3 = [&](const Eigen::Vector3d& v) {
    std::ostringstream x;
    x.precision(6);
    x << "[" << v.x() << ", " << v.y() << ", " << v.z() << "]";
    return x.str();
  };
  o << "{\"seed\": " << seed << ", \"tags\": \"" << tags() << "\", \"target_half\": "
    << v3(target_half) << ", \"target_pos\": " << v3(target_pos) << ", \"target_yaw\": "
    << target_yaw << ", \"target_friction\": " << target_friction << ", \"occluded\": "
    << (occluded ? "true" : "false") << ", \"walled\": " << (walled ? "true" : "false") << "}";
  return o.str();
}

}  // namespace urbt::sim
