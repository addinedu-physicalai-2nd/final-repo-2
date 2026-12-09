// 충돌 검사 영역. 왼팔: 소켓 받침대 (부채꼴 링), 오른팔: 트레이 칸마다 원기둥
#pragma once

#include "assembly_robot_arm/kinematics.hpp"

#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace arm_core
{

// ---------------------------------------------------------------- 왼팔 받침대 (omx_left_pickplace configure_zone)
constexpr double kSockAboveGrip = 0.028;   // 쥐는 점 위로 소켓 윗면까지
constexpr double kSockBelowGrip = 0.022;   // 쥐는 점 아래로 소켓 바닥까지

struct StandZone
{
  double r0 = 0.168, r1 = 0.216, top = 0.092;
  double th0 = -kPi, th1 = kPi;
  double z_safe = 0.0;

  // 칸 쥐는 점들로 다시 계산 (Python configure_zone, z_safe 가 None 일 때 같이 정함)
  void configure(const std::vector<Vec3> & grip_pts);
  std::vector<Vec3> check_points(const Vec5 & q, bool carrying) const;
  // 관절 보간 경로가 영역(허용 칸 주변 제외)을 침범하면 false, bad 에 점
  bool joint_path_ok(const Vec5 & q_from, const Vec5 & q_to, bool carrying,
    const std::vector<Vec3> & allow_slots = {}, Vec3 * bad = nullptr) const;
};

// ---------------------------------------------------------------- 오른팔 트레이 (omx_right_pickplace Zone)
struct TrayZone
{
  std::string name;
  std::vector<Vec2> pts;
  double top_full = 0, top_empty = 0, r_buf = 0.025;
  std::vector<bool> occ;

  bool hit(const Vec3 & p, const std::set<int> & skip = {}) const;
};

using SkipMap = std::map<std::string, std::set<int>>;

struct ZoneHit
{
  bool ok = true;
  std::string zone;
  Vec3 p = Vec3::Zero();
};

std::optional<std::string> hit_any(const Vec3 & p, const std::vector<TrayZone> & zones, const SkipMap & skip);
std::vector<Vec3> tray_check_pts(const Vec5 & q, double below);
ZoneHit tray_joint_path_ok(const Vec5 & q0, const Vec5 & q1, double below, const std::vector<TrayZone> & zones,
  const SkipMap & skip = {});
ZoneHit tray_cart_path_ok(const std::vector<Vec3> & cart, double below, const std::vector<TrayZone> & zones,
  const SkipMap & skip = {});

}  // namespace arm_core
