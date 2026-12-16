#include "assembly_robot_arm/paths.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace arm_core
{

double norm3(const Vec3 & v)
{
  return std::sqrt(v(0) * v(0) + v(1) * v(1) + v(2) * v(2));   // numpy 와 같은 순서 (경계값에서 점 개수가 같게)
}

int py_round(double x)
{
  return static_cast<int>(std::nearbyint(x));   // 기본 반올림 모드 = 짝수 쪽 (Python round 와 같음)
}

static std::string fmt(const char * f, double a, double b)
{
  char buf[160];
  std::snprintf(buf, sizeof(buf), f, a, b);
  return buf;
}

Traj line_points(const Vec5 & q_from, const Vec3 & p_from, const Vec3 & p_to, const Vec3 & d0, double roll,
  double speed, std::optional<Vec3> d1, double step_t)
{
  const double dist = norm3(p_to - p_from);
  const double T = std::max(0.4, 1.875 * dist / speed);
  const int n = std::max(3, py_round(T / step_t));
  Traj pts;
  Vec5 q = q_from;
  for (int i = 1; i <= n; ++i) {
    const double u = minjerk(static_cast<double>(i) / n);
    const Vec3 p = p_from + (p_to - p_from) * u;
    const Vec3 d = d1 ? d_mix(d0, *d1, u) : d0;
    const IkResult r = ik(p, d, q, roll);
    q = r.q;
    if (r.err > 1e-3 || r.ang > 2.0) {
      throw PathError(fmt("직선 경로 IK 실패 (오차 %.1f mm, %.1f°)", r.err * 1000, r.ang));
    }
    pts.push_back({q, T / n});
  }
  return pts;
}

Traj arc_points(const Vec5 & q_from, double th0, double th1, double r, double z, double roll, double ang_speed,
  double step_t)
{
  const double T = std::max(0.5, 1.875 * std::abs(th1 - th0) / ang_speed);
  const int n = std::max(3, py_round(T / step_t));
  Traj pts;
  Vec5 q = q_from;
  for (int i = 1; i <= n; ++i) {
    const double th = th0 + (th1 - th0) * minjerk(static_cast<double>(i) / n);
    const Vec3 p = xyz(r, th, z);
    const IkResult res = ik(p, radial(p), q, roll);
    q = res.q;
    if (res.err > 1e-3 || res.ang > 2.0) {
      throw PathError(fmt("원호 경로 IK 실패 (오차 %.1f mm, %.1f°)", res.err * 1000, res.ang));
    }
    pts.push_back({q, T / n});
  }
  return pts;
}

Traj route_points(const Vec5 & q_from, const Vec3 & a, const Vec3 & b, double r_in, double roll0, double roll1,
  double lin_speed, double ang_speed, std::vector<Vec3> * cart, std::optional<Vec3> d_end,
  std::optional<double> z_arc, double step_t)
{
  const Vec3 de = d_end ? *d_end : down();
  const auto [ra, tha] = polar(a);
  const auto [rb, thb] = polar(b);
  (void)ra;
  (void)rb;
  const double za = z_arc ? *z_arc : std::min(a(2), b(2));
  const Vec3 a_in = xyz(r_in, tha, za), b_in = xyz(r_in, thb, za);
  Traj out;
  Vec5 q = q_from;

  auto seg = [&](double rl0, double rl1, double T, const std::function<Vec3(double)> & f, const Vec3 & d0,
      const Vec3 & d1) {
      const int n = std::max(3, py_round(T / step_t));
      for (int i = 1; i <= n; ++i) {
        const double u = minjerk(static_cast<double>(i) / n);
        const Vec3 p = f(u);
        const IkResult r = ik(p, d_mix(d0, d1, u), q, rl0 + (rl1 - rl0) * u);
        q = r.q;
        if (r.err > 1e-3 || r.ang > 2.0) {
          throw PathError(fmt("돌아가는 경로 IK 실패 (r %.0f, z %.0f mm)", polar(p).first * 1000, p(2) * 1000));
        }
        out.push_back({q, T / n});
        if (cart) {
          cart->push_back(p);
        }
      }
    };
  auto tlin = [&](const Vec3 & p0, const Vec3 & p1) {
      return std::max(0.4, 1.875 * norm3(p1 - p0) / lin_speed);
    };

  if (norm3(a - a_in) > 0.003) {
    seg(roll0, roll0, tlin(a, a_in), [&](double u) {return Vec3(a + (a_in - a) * u);}, down(), down());
  }
  const double dth = wrap_pi(thb - tha);
  const double Ta = std::max(0.6, 1.875 * std::abs(dth) / ang_speed);
  seg(roll0, roll1, Ta, [&](double u) {return xyz(r_in, tha + dth * u, za);}, down(), down());
  if (norm3(b - b_in) > 0.003) {
    seg(roll1, roll1, tlin(b_in, b), [&](double u) {return Vec3(b_in + (b - b_in) * u);}, down(), de);
  }
  return out;
}

Traj joint_minjerk(const Vec5 & q0, const Vec5 & q1, double vel, double t_min, double step_t)
{
  const double T = std::max(t_min, 1.875 * (q1 - q0).cwiseAbs().maxCoeff() / vel);
  const int n = std::max(3, py_round(T / step_t));
  Traj out;
  for (int k = 1; k <= n; ++k) {
    out.push_back({q0 + (q1 - q0) * minjerk(static_cast<double>(k) / n), T / n});
  }
  return out;
}

}  // namespace arm_core
