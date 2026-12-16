// 카테시안 경로 생성 (omx_left_pickplace / omx_right_pickplace 이식). 모두 [(q, dt)] 반환, 실패하면 PathError
#pragma once

#include "assembly_robot_arm/kinematics.hpp"

#include <functional>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace arm_core
{

struct Pt
{
  Vec5 q;
  double dt;
};
using Traj = std::vector<Pt>;

struct PathError : std::runtime_error
{
  using std::runtime_error::runtime_error;
};

int py_round(double x);
double norm3(const Vec3 & v);    // Python round() (짝수 쪽으로)

// 직선 (min-jerk). d1 을 주면 공구 방향을 d0 → d1 로 서서히 (오른팔 line_points), 없으면 d0 그대로 (왼팔)
Traj line_points(const Vec5 & q_from, const Vec3 & p_from, const Vec3 & p_to, const Vec3 & d0, double roll,
  double speed, std::optional<Vec3> d1 = std::nullopt, double step_t = 0.1);

// 1축 중심 반지름 r, 높이 z 원호 th0→th1, 공구는 바깥(반지름) 방향
Traj arc_points(const Vec5 & q_from, double th0, double th1, double r, double z, double roll, double ang_speed,
  double step_t = 0.1);

// 오른팔: a → (a 각도, r_in) → 원호 → (b 각도, r_in) → b. cart 에 검사용 점
Traj route_points(const Vec5 & q_from, const Vec3 & a, const Vec3 & b, double r_in, double roll0, double roll1,
  double lin_speed, double ang_speed, std::vector<Vec3> * cart, std::optional<Vec3> d_end = std::nullopt,
  std::optional<double> z_arc = std::nullopt, double step_t = 0.1);

// 관절 직선 min-jerk (SagArm.move 와 같은 시간 규칙)
Traj joint_minjerk(const Vec5 & q0, const Vec5 & q1, double vel, double t_min, double step_t = 0.1);

inline Traj concat(Traj a, const Traj & b)
{
  a.insert(a.end(), b.begin(), b.end());
  return a;
}

}  // namespace arm_core
