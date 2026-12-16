#include "assembly_robot_arm/zones.hpp"

#include <algorithm>
#include <cmath>

namespace arm_core
{

static double lin(int k, int n)    // np.linspace(0, 1, n)[k]
{
  return k == n - 1 ? 1.0 : k * (1.0 / (n - 1));
}

void StandZone::configure(const std::vector<Vec3> & g)
{
  double rmin = 1e9, rmax = -1e9, tmin = 1e9, tmax = -1e9, gz = -1e9;
  for (const auto & p : g) {
    const auto [r, th] = polar(p);
    rmin = std::min(rmin, r);
    rmax = std::max(rmax, r);
    tmin = std::min(tmin, th);
    tmax = std::max(tmax, th);
    gz = std::max(gz, p(2));
  }
  th0 = tmin - 12.0 * kPi / 180.0;
  th1 = tmax + 12.0 * kPi / 180.0;
  r0 = rmin - 0.022;
  r1 = rmax + 0.026;
  top = gz + kSockAboveGrip + 0.007;
  z_safe = gz + kSockAboveGrip + kSockBelowGrip + 0.030;
}

std::vector<Vec3> StandZone::check_points(const Vec5 & q, bool carrying) const
{
  Mat3 R;
  Vec3 p;
  link5_frame(q, R, p);
  const Vec3 tip = p + R * tip_offset();
  const Vec3 x = R.col(0), y = R.col(1);
  std::vector<Vec3> pts = {p, tip, tip + 0.007 * x};
  for (int sgn : {1, -1}) {
    pts.push_back(tip + sgn * 0.026 * y);
    pts.push_back(tip + sgn * 0.026 * y - 0.02 * x);
  }
  if (carrying) {
    for (double dz : {-kSockBelowGrip, kSockAboveGrip}) {
      for (int k = 0; k < 8; ++k) {
        const double ang = 2 * kPi * k / 8.0;
        pts.push_back(tip + Vec3(0.0125 * std::cos(ang), 0.0125 * std::sin(ang), dz));
      }
    }
  }
  return pts;
}

bool StandZone::joint_path_ok(const Vec5 & q_from, const Vec5 & q_to, bool carrying,
  const std::vector<Vec3> & allow, Vec3 * bad) const
{
  for (int k = 0; k < 41; ++k) {
    const Vec5 q = q_from + (q_to - q_from) * lin(k, 41);
    for (const auto & pt : check_points(q, carrying)) {
      const auto [r, th] = polar(pt);
      if (r0 < r && r < r1 && pt(2) < top && th0 < th && th < th1) {
        bool allowed = false;
        for (const auto & g : allow) {
          if ((pt.head<2>() - g.head<2>()).norm() < 0.045) {
            allowed = true;
          }
        }
        if (!allowed) {
          if (bad) {
            *bad = pt;
          }
          return false;
        }
      }
    }
  }
  return true;
}

bool TrayZone::hit(const Vec3 & p, const std::set<int> & skip) const
{
  const Vec2 xy = p.head<2>();
  for (size_t k = 0; k < pts.size(); ++k) {
    if (skip.count(static_cast<int>(k))) {
      continue;
    }
    const double t = occ[k] ? top_full : top_empty;
    if (p(2) < t && (xy - pts[k]).norm() < r_buf) {
      return true;
    }
  }
  return false;
}

std::optional<std::string> hit_any(const Vec3 & p, const std::vector<TrayZone> & zones, const SkipMap & skip)
{
  static const std::set<int> none;
  for (const auto & z : zones) {
    const auto it = skip.find(z.name);
    if (z.hit(p, it == skip.end() ? none : it->second)) {
      return z.name;
    }
  }
  return std::nullopt;
}

std::vector<Vec3> tray_check_pts(const Vec5 & q, double below)
{
  const Vec3 tip = fk(q).tip;
  std::vector<Vec3> out = {tip};
  if (below > 0) {
    out.push_back(tip - Vec3(0, 0, below));
  }
  return out;
}

ZoneHit tray_joint_path_ok(const Vec5 & q0, const Vec5 & q1, double below, const std::vector<TrayZone> & zones,
  const SkipMap & skip)
{
  for (int k = 0; k < 41; ++k) {
    const Vec5 q = q0 + (q1 - q0) * lin(k, 41);
    for (const auto & p : tray_check_pts(q, below)) {
      if (auto zn = hit_any(p, zones, skip)) {
        return {false, *zn, p};
      }
    }
  }
  return {};
}

ZoneHit tray_cart_path_ok(const std::vector<Vec3> & cart, double below, const std::vector<TrayZone> & zones,
  const SkipMap & skip)
{
  for (const auto & c : cart) {
    std::vector<Vec3> ps = {c};
    if (below > 0) {
      ps.push_back(c - Vec3(0, 0, below));
    }
    for (const auto & p : ps) {
      if (auto zn = hit_any(p, zones, skip)) {
        return {false, *zn, p};
      }
    }
  }
  return {};
}

}  // namespace arm_core
