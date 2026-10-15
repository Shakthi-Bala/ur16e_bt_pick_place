#include "urbt_sim/kinematics.hpp"

#include <cmath>

namespace urbt::sim {
namespace {

constexpr double kPi = M_PI;

double wrap(double a) {
  a = std::fmod(a + kPi, 2 * kPi);
  if (a <= 0) a += 2 * kPi;
  return a - kPi;
}

Eigen::Matrix4d dh(double theta, double d, double a, double alpha) {
  const double ct = std::cos(theta), st = std::sin(theta);
  const double ca = std::cos(alpha), sa = std::sin(alpha);
  Eigen::Matrix4d t;
  t << ct, -st * ca, st * sa, a * ct,
       st, ct * ca, -ct * sa, a * st,
       0, sa, ca, d,
       0, 0, 0, 1;
  return t;
}

// 6-vector pose error (position, rotation vector) of `have` relative to `want`.
Vec6 poseError(const Eigen::Isometry3d& want, const Eigen::Isometry3d& have) {
  Vec6 e;
  e.head<3>() = want.translation() - have.translation();
  const Eigen::AngleAxisd aa(want.linear() * have.linear().transpose());
  e.tail<3>() = aa.angle() * aa.axis();
  return e;
}

}  // namespace

Eigen::Isometry3d UrKinematics::forward(const Vec6& q) const {
  const double d[6] = {p_.d1, 0, 0, p_.d4, p_.d5, p_.d6};
  const double a[6] = {0, p_.a2, p_.a3, 0, 0, 0};
  const double alpha[6] = {kPi / 2, 0, 0, kPi / 2, -kPi / 2, 0};
  Eigen::Matrix4d t = Eigen::Matrix4d::Identity();
  for (int i = 0; i < 6; ++i) t = t * dh(q[i], d[i], a[i], alpha[i]);
  Eigen::Isometry3d out;
  out.matrix() = t;
  return out;
}

// Follows the derivation in K. Hawkins, "Analytic Inverse Kinematics for the
// Universal Robots UR-5/UR-10 Arms" (2013), as used in ur_kinematics.
std::vector<Vec6> UrKinematics::inverse(const Eigen::Isometry3d& target) const {
  const Eigen::Matrix4d& T = target.matrix();
  const double d1 = p_.d1, a2 = p_.a2, a3 = p_.a3, d4 = p_.d4, d5 = p_.d5, d6 = p_.d6;
  std::vector<Vec6> seeds;

  // Shoulder pan: wrist center must lie on a circle of radius d4 around the base axis.
  const double A = d6 * T(1, 2) - T(1, 3);
  const double B = d6 * T(0, 2) - T(0, 3);
  const double R = A * A + B * B;
  if (R < d4 * d4) return {};  // target inside the unreachable cylinder
  const double phi = std::acos(d4 / std::sqrt(R));
  const double psi = std::atan2(-B, A);
  const double q1s[2] = {psi + phi, psi - phi};

  for (double q1 : q1s) {
    const double c1 = std::cos(q1), s1 = std::sin(q1);
    // Wrist 2
    double c5 = (T(0, 3) * s1 - T(1, 3) * c1 - d4) / d6;
    if (std::abs(c5) > 1.0 + 1e-9) continue;
    c5 = std::clamp(c5, -1.0, 1.0);
    const double q5a = std::acos(c5);
    for (double q5 : {q5a, -q5a}) {
      const double s5 = std::sin(q5);
      // Wrist 3 (free when s5 ~ 0; pick 0 and let Newton sort it out)
      double q6 = 0.0;
      if (std::abs(s5) > 1e-8) {
        q6 = std::atan2((-T(0, 1) * s1 + T(1, 1) * c1) / s5, (T(0, 0) * s1 - T(1, 0) * c1) / s5);
      }
      // Remaining planar 3R chain (joints 2, 3, 4): strip off joints 1, 5, 6.
      Eigen::Matrix4d t01 = dh(q1, d1, 0, kPi / 2);
      Eigen::Matrix4d t45 = dh(q5, d5, 0, -kPi / 2);
      Eigen::Matrix4d t56 = dh(q6, d6, 0, 0);
      const Eigen::Matrix4d t14 = t01.inverse() * T * (t45 * t56).inverse();
      const double px = t14(0, 3), py = t14(1, 3);
      double c3 = (px * px + py * py - a2 * a2 - a3 * a3) / (2 * a2 * a3);
      if (std::abs(c3) > 1.0 + 1e-9) continue;
      c3 = std::clamp(c3, -1.0, 1.0);
      const double q3a = std::acos(c3);
      for (double q3 : {q3a, -q3a}) {
        const double q2 = std::atan2(py, px) - std::atan2(a3 * std::sin(q3), a2 + a3 * std::cos(q3));
        const double q4 = std::atan2(t14(1, 0), t14(0, 0)) - q2 - q3;
        Vec6 q;
        q << q1, q2, q3, q4, q5, q6;
        seeds.push_back(q);
      }
    }
  }

  // Polish each seed (numerical Jacobian, a few Newton steps) and keep only
  // ones that actually reach the target.
  std::vector<Vec6> out;
  for (Vec6 q : seeds) {
    for (int it = 0; it < 8; ++it) {
      const Vec6 err = poseError(target, forward(q));
      if (err.norm() < 1e-10) break;
      Eigen::Matrix<double, 6, 6> J;
      for (int j = 0; j < 6; ++j) {
        Vec6 dq = q;
        dq[j] += 1e-7;
        J.col(j) = -poseError(forward(dq), forward(q)) / 1e-7;
      }
      q += J.completeOrthogonalDecomposition().solve(err);
    }
    if (poseError(target, forward(q)).norm() > 1e-6) continue;
    for (int j = 0; j < 6; ++j) q[j] = wrap(q[j]);
    bool duplicate = false;
    for (const Vec6& o : out) duplicate |= (o - q).cwiseAbs().maxCoeff() < 1e-5;
    if (!duplicate) out.push_back(q);
  }
  return out;
}

}  // namespace urbt::sim
