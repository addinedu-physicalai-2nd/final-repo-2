#include "assembly_robot_arm/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace arm_core
{

const std::array<std::string, 5> kArmJoints = {"joint1", "joint2", "joint3", "joint4", "joint5"};
const std::string kGripJoint = "gripper_joint_1";
const Vec3 kTRight(0.0, -0.226, 0.0);

const std::array<Link, 5> & chain()
{
  static const std::array<Link, 5> c = {{
    {Vec3(-0.01125, 0.0, 0.034), 'z'},
    {Vec3(0.0, 0.0, 0.0635), 'y'},
    {Vec3(0.0415, 0.0, 0.11315), 'y'},
    {Vec3(0.162, 0.0, 0.0), 'y'},
    {Vec3(0.0287, 0.0, 0.0), 'x'},
  }};
  return c;
}

const Vec3 & tip_offset()
{
  static const Vec3 t(0.088, -0.0016, 0.0);
  return t;
}

const Vec2 & j1_axis()
{
  static const Vec2 a(-0.01125, 0.0);
  return a;
}

static std::array<std::array<double, 2>, 5> g_limits;
static bool g_limits_init = false;

void reset_limits()
{
  g_limits = {{{-2.83, 2.83}, {-1.87, 1.66}, {-1.57, 1.68}, {-1.9, 2.0}, {-1.57, 1.57}}};
  g_limits_init = true;
}

std::array<std::array<double, 2>, 5> & limits()
{
  if (!g_limits_init) {
    reset_limits();
  }
  return g_limits;
}

Mat3 rot(char axis, double a)
{
  const double c = std::cos(a), s = std::sin(a);
  Mat3 R;
  if (axis == 'x') {
    R << 1, 0, 0, 0, c, -s, 0, s, c;
  } else if (axis == 'y') {
    R << c, 0, s, 0, 1, 0, -s, 0, c;
  } else {
    R << c, -s, 0, s, c, 0, 0, 0, 1;
  }
  return R;
}

void link5_frame(const Vec5 & q, Mat3 & R, Vec3 & p)
{
  R.setIdentity();
  p.setZero();
  const auto & c = chain();
  for (int i = 0; i < 5; ++i) {
    p = p + R * c[i].xyz;
    R = R * rot(c[i].axis, q(i));
  }
}

Fk fk(const Vec5 & q)
{
  Mat3 R;
  Vec3 p;
  link5_frame(q, R, p);
  return {p + R * tip_offset(), R.col(0)};
}

static Vec5 clip(const Vec5 & q)
{
  Vec5 out = q;
  const auto & L = limits();
  for (int i = 0; i < 5; ++i) {
    out(i) = std::min(std::max(out(i), L[i][0]), L[i][1]);
  }
  return out;
}

static Eigen::Matrix<double, 7, 1> ik_res(const Vec5 & q, const Vec3 & pt, const Vec3 & d, double roll)
{
  const Fk f = fk(q);
  Eigen::Matrix<double, 7, 1> r;
  r.segment<3>(0) = f.tip - pt;
  r.segment<3>(3) = 0.05 * (f.x - d);
  r(6) = 0.02 * (q(4) - roll);
  return r;
}

IkResult ik(const Vec3 & pt, const Vec3 & d, const Vec5 & q0, double roll, int iters)
{
  Vec5 q = q0;
  for (int it = 0; it < iters; ++it) {
    const Fk f = fk(q);
    const auto r = ik_res(q, pt, d, roll);
    if (r.segment<3>(0).norm() < 2e-5 && (f.x - d).norm() < 2e-3) {
      break;
    }
    Eigen::Matrix<double, 7, 5> J;
    for (int k = 0; k < 5; ++k) {
      Vec5 dq = Vec5::Zero();
      dq(k) = 1e-5;
      J.col(k) = (ik_res(q + dq, pt, d, roll) - r) / 1e-5;
    }
    const Eigen::Matrix<double, 5, 5> A = J.transpose() * J + 1e-6 * Eigen::Matrix<double, 5, 5>::Identity();
    const Vec5 step = A.partialPivLu().solve(J.transpose() * r);
    q = clip(q - step);
    if (step.norm() < 1e-7) {
      break;
    }
  }
  const Fk f = fk(q);
  const double c = std::max(-1.0, std::min(1.0, f.x.dot(d)));
  return {q, (f.tip - pt).norm(), std::acos(c) * 180.0 / kPi};
}

static Eigen::Vector4d ikp_res(const Vec5 & q, const Vec3 & pt, double roll)
{
  const Fk f = fk(q);
  Eigen::Vector4d r;
  r.segment<3>(0) = f.tip - pt;
  r(3) = 0.02 * (q(4) - roll);
  return r;
}

std::pair<Vec5, double> ik_pos(const Vec3 & pt, const Vec5 & q0, double roll, int iters)
{
  Vec5 q = q0;
  for (int it = 0; it < iters; ++it) {
    const auto r = ikp_res(q, pt, roll);
    if (r.segment<3>(0).norm() < 2e-5) {
      break;
    }
    Eigen::Matrix<double, 4, 5> J;
    for (int k = 0; k < 5; ++k) {
      Vec5 dq = Vec5::Zero();
      dq(k) = 1e-5;
      J.col(k) = (ikp_res(q + dq, pt, roll) - r) / 1e-5;
    }
    const Eigen::Matrix<double, 5, 5> A = J.transpose() * J + 1e-4 * Eigen::Matrix<double, 5, 5>::Identity();
    const Vec5 step = A.partialPivLu().solve(J.transpose() * r);
    q = clip(q - step);
  }
  return {q, (fk(q).tip - pt).norm()};
}

double minjerk(double u)
{
  return 10 * std::pow(u, 3) - 15 * std::pow(u, 4) + 6 * std::pow(u, 5);
}

Vec3 unit(const Vec3 & v)
{
  return v / v.norm();
}

Vec3 d_mix(const Vec3 & d0, const Vec3 & d1, double u)
{
  return unit(d0 * (1 - u) + d1 * u);
}

Vec3 radial(const Vec3 & p)
{
  Vec2 v = p.head<2>() - j1_axis();
  v /= v.norm();
  return Vec3(v(0), v(1), 0.0);
}

std::pair<double, double> polar(const Vec3 & p)
{
  const double dx = p(0) - j1_axis()(0), dy = p(1) - j1_axis()(1);
  return {std::hypot(dx, dy), std::atan2(dy, dx)};
}

Vec3 xyz(double r, double th, double z)
{
  return Vec3(j1_axis()(0) + r * std::cos(th), j1_axis()(1) + r * std::sin(th), z);
}

Vec3 dvec(double th, double pitch)
{
  return Vec3(std::cos(pitch) * std::cos(th), std::cos(pitch) * std::sin(th), -std::sin(pitch));
}

double wrap_pi(double a)
{
  // Python: (a + pi) % (2 pi) - pi  (나머지 부호는 양수)
  double m = std::fmod(a + kPi, 2 * kPi);
  if (m < 0) {
    m += 2 * kPi;
  }
  return m - kPi;
}

std::vector<Vec3> chain_points(const Vec5 & q, const Vec3 & base)
{
  std::vector<Vec3> pts;
  Mat3 R = Mat3::Identity();
  Vec3 p = Vec3::Zero(), prev = Vec3::Zero();
  const auto & c = chain();
  for (int i = 0; i < 5; ++i) {
    p = p + R * c[i].xyz;
    R = R * rot(c[i].axis, q(i));
    for (int k = 0; k < 6; ++k) {
      const double u = k / 5.0;
      pts.push_back(prev + (p - prev) * u + base);
    }
    prev = p;
  }
  return pts;
}

double arm_distance(const Vec5 & q_left, const Vec5 & q_right_model)
{
  const auto A = chain_points(q_left);
  const auto B = chain_points(q_right_model, kTRight);
  double best = 1e9;
  for (const auto & a : A) {
    for (const auto & b : B) {
      best = std::min(best, (a - b).norm());
    }
  }
  return best;
}

}  // namespace arm_core
