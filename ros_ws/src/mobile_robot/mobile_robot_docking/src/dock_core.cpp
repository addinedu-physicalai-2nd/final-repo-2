// 도킹 계산 (ROS 없음) — 파이썬 dock_core.py 를 한 줄씩 옮김 (12-15 D107). 정답 비교: test/test_dock_core.cpp
#include "mobile_robot_docking/dock_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace mobile_robot_docking
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
double rad(double deg) {return deg * kPi / 180.0;}
double clamp(double v, double lo, double hi) {return std::max(lo, std::min(hi, v));}

// numpy.median 과 같음 (짝수면 가운데 둘 평균)
double median(std::vector<double> v)
{
  std::sort(v.begin(), v.end());
  const size_t n = v.size();
  if (n == 0) {return 0.0;}
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

// numpy.std(ddof=1)
double stdev(const std::vector<double> & v)
{
  if (v.size() < 2) {return 0.0;}
  double m = 0;
  for (double x : v) {m += x;}
  m /= static_cast<double>(v.size());
  double s = 0;
  for (double x : v) {s += (x - m) * (x - m);}
  return std::sqrt(s / static_cast<double>(v.size() - 1));
}

// 각도를 첫 값 기준으로 펼침 (파이썬 round = 짝수 쪽 반올림 → nearbyint 기본 모드와 같음)
std::vector<double> unwrap_to_first(std::vector<double> col)
{
  if (col.empty()) {return col;}
  const double c0 = col[0];
  for (double & c : col) {
    c = c - 2 * kPi * std::nearbyint((c - c0) / (2 * kPi));
  }
  return col;
}

std::vector<double> column(const std::vector<Rec> & recs, int k)
{
  std::vector<double> out;
  out.reserve(recs.size());
  for (const auto & r : recs) {
    const double v[6] = {r.x, r.y, r.z, r.roll, r.pitch, r.yaw};
    out.push_back(v[k]);
  }
  return k >= 3 ? unwrap_to_first(out) : out;
}
}  // namespace

double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

// ---------- 회전 ----------
Quat q_mul(const Quat & a, const Quat & b)
{
  return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

Quat q_inv(const Quat & q)
{
  const double d = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return {-q.x / d, -q.y / d, -q.z / d, q.w / d};
}

Quat q_axis(char axis, double ang)
{
  const double s = std::sin(ang / 2), c = std::cos(ang / 2);
  if (axis == 'x') {return {s, 0, 0, c};}
  if (axis == 'y') {return {0, s, 0, c};}
  return {0, 0, s, c};
}

Quat q_rpy(double roll, double pitch, double yaw)
{
  return q_mul(q_axis('z', yaw), q_mul(q_axis('y', pitch), q_axis('x', roll)));
}

Vec3 q_rot(const Quat & q, const Vec3 & v)
{
  const Quat p{v[0], v[1], v[2], 0.0};
  const Quat r = q_mul(q_mul(q, p), q_inv(q));
  return {r.x, r.y, r.z};
}

double q_yaw(const Quat & q)
{
  return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

std::array<double, 3> quat_to_rpy(const Quat & q)
{
  const double roll = std::atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
  const double pitch = std::asin(clamp(2 * (q.w * q.y - q.z * q.x), -1.0, 1.0));
  return {roll, pitch, q_yaw(q)};
}

// ---------- 카메라 ----------
Quat camera_quat(double pitch_up_deg, bool upside_down)
{
  const Quat q_body = q_axis('y', -rad(pitch_up_deg));
  const Quat q_opt = q_rpy(-kPi / 2, 0.0, -kPi / 2);
  Quat q = q_mul(q_body, q_opt);
  if (upside_down) {q = q_mul(q, q_axis('z', kPi));}
  return q;
}

Pose3 marker_in_base(const Rec & rec, const Vec3 & cam_xyz, const Quat & cam_q)
{
  const Quat qm = q_rpy(rec.roll, rec.pitch, rec.yaw);
  const Vec3 r = q_rot(cam_q, {rec.x, rec.y, rec.z});
  return {{r[0] + cam_xyz[0], r[1] + cam_xyz[1], r[2] + cam_xyz[2]}, q_mul(cam_q, qm)};
}

std::array<double, 3> dock_error(const Pose3 & now, const Pose3 & taught)
{
  const double dyaw = wrap(q_yaw(now.q) - q_yaw(taught.q));
  const double c = std::cos(dyaw), s = std::sin(dyaw);
  return {now.p[0] - (c * taught.p[0] - s * taught.p[1]), now.p[1] - (s * taught.p[0] + c * taught.p[1]), dyaw};
}

// ---------- 평면 ----------
SE2 se2(double x, double y, double th) {return {x, y, wrap(th)};}

SE2 se2_compose(const SE2 & a, const SE2 & b)
{
  const double c = std::cos(a.th), s = std::sin(a.th);
  return se2(a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, a.th + b.th);
}

SE2 se2_inv(const SE2 & a)
{
  const double c = std::cos(a.th), s = std::sin(a.th);
  return se2(-(c * a.x + s * a.y), -(-s * a.x + c * a.y), -a.th);
}

std::array<double, 3> lane_offset(const SE2 & pose, const SE2 & goal)
{
  const double c = std::cos(-goal.th), s = std::sin(-goal.th);
  const double dx = pose.x - goal.x, dy = pose.y - goal.y;
  const double rx = c * dx - s * dy, ry = s * dx + c * dy;
  return {-rx, ry, wrap(pose.th - goal.th)};
}

std::array<double, 2> lane_cmd(const SE2 & pose, const SE2 & goal, double v, double steer_max_deg, double k_lat,
  double k_head, double w_max)
{
  const auto o = lane_offset(pose, goal);
  const double lim = rad(steer_max_deg);
  double want = clamp(-std::atan(k_lat * o[1]), -lim, lim);
  if (v < 0) {want = -want;}
  const double err = wrap(want - o[2]);
  return {v, clamp(k_head * err, -w_max, w_max)};
}

double ramp_speed(double v_prev, double left, double v_max, double dt, double accel, double v_min, double k_dec)
{
  const double v = std::min({v_max, v_min + k_dec * std::max(0.0, left), std::fabs(v_prev) + accel * dt});
  return std::max(std::min(v_min, v_max), v);
}

std::array<double, 2> ramp_speed_j(double v_prev, double a_prev, double left, double v_max, double dt, double accel,
  double jerk, double v_min, double k_dec)
{
  const double stop_cap = v_min + k_dec * std::max(0.0, left);   // 멈출 자리 한도는 바로 지킴
  const double v0 = std::fabs(v_prev);
  // 최고 속도가 낮아져도 가속·jerk 제한으로 서서히 (D122: 예전엔 한 틱에 0.15 → 0.075 '뚝')
  // 목표 가속 = 부호(차)·√(2·jerk·|차|): 차가 줄면 가속도도 미리 줄여 넘치지 않음 (jerk 제한 S자의 표준식)
  const double e = std::min(v_max, stop_cap) - v0;
  const double a_want = std::copysign(std::min(accel, std::sqrt(2.0 * jerk * std::fabs(e))), e);
  double a = std::max(a_prev - jerk * dt, std::min(a_prev + jerk * dt, a_want));
  a = std::max(-accel, std::min(a, accel));
  double v = std::min(stop_cap, v0 + a * dt);
  if (v0 <= v_max) {v = std::min(v, v_max);}                     // 밑에서 올라올 땐 최고 속도를 안 넘음
  v = std::max(std::min(v_min, v_max), v);
  return {v, (v - v0) / std::max(dt, 1e-9)};
}

double ramp_turn(double w_prev, double err, double w_max, double dt, double alpha, double w_min, double k)
{
  const double prev = w_prev * err > 0 ? std::fabs(w_prev) : 0.0;
  const double w = std::min({w_max, k * std::fabs(err), prev + alpha * dt});
  return std::copysign(std::max(w_min, w), err);
}

// ---------- 여러 장 ----------
Rec median_pose(const std::vector<Rec> & recs)
{
  Rec out;
  double * dst[6] = {&out.x, &out.y, &out.z, &out.roll, &out.pitch, &out.yaw};
  for (int k = 0; k < 6; ++k) {*dst[k] = median(column(recs, k));}
  out.n = static_cast<int>(recs.size());
  return out;
}

Rec rec_stats(const std::vector<Rec> & recs)
{
  Rec out = median_pose(recs);
  double * dst[6] = {&out.x_std, &out.y_std, &out.z_std, &out.roll_std, &out.pitch_std, &out.yaw_std};
  for (int k = 0; k < 6; ++k) {*dst[k] = stdev(column(recs, k));}
  return out;
}

// ---------- 중간점 도킹 ----------
SE2 goal_from_marker(const SE2 & odom, const Rec & now_rec, const Rec & taught_rec, const Vec3 & cam_xyz,
  const Quat & cam_q)
{
  const auto rel = dock_error(marker_in_base(now_rec, cam_xyz, cam_q), marker_in_base(taught_rec, cam_xyz, cam_q));
  return se2_compose(odom, SE2{rel[0], rel[1], rel[2]});
}

SE2 goal_from_marker_th(const SE2 & odom, const Rec & now_rec, const Rec & taught_rec, const Vec3 & cam_xyz,
  const Quat & cam_q, double th)
{
  const auto pn = marker_in_base(now_rec, cam_xyz, cam_q).p;
  const auto pt = marker_in_base(taught_rec, cam_xyz, cam_q).p;
  const double d = std::atan2(std::sin(th - odom.th), std::cos(th - odom.th));
  const double c = std::cos(d), s = std::sin(d);
  return se2_compose(odom, se2(pn[0] - (c * pt[0] - s * pt[1]), pn[1] - (s * pt[0] + c * pt[1]), d));
}

SE2 final_from_mid(const SE2 & mid_goal, double s_mid)
{
  return se2_compose(mid_goal, se2(s_mid, 0.0, 0.0));
}

MidCheck mid_check(const SE2 & pose, const SE2 & mid_goal, double tol_lat, double tol_along, double tol_yaw_deg)
{
  const auto o = lane_offset(pose, mid_goal);
  MidCheck m{"ok", o[0], o[1], o[2]};
  if (std::fabs(o[1]) > tol_lat) {
    m.kind = "side";
  } else if (std::fabs(o[2]) > rad(tol_yaw_deg)) {
    m.kind = "turn";
  } else if (std::fabs(o[0]) > tol_along) {
    m.kind = "along";
  }
  return m;
}

std::array<double, 2> plan_teach(double s_lost, double mid_margin, double start_extra, double min_mid)
{
  const double s_mid = s_lost - mid_margin;
  if (s_mid < min_mid) {
    char buf[200];
    std::snprintf(buf, sizeof(buf), "id10 이 %.0f cm 만 빠져도 안 보임 → 중간점을 둘 곳이 없음 (마커·카메라 확인)",
      s_lost * 100);
    throw std::runtime_error(buf);
  }
  return {s_mid, s_lost + start_extra};
}

std::string BackGate::update(double now, std::optional<double> det_t, double s)
{
  if (det_t && (!last_t_ || *det_t != *last_t_)) {
    last_t_ = det_t;
    last_s_ = s;
    ++n_;
  }
  if (!last_t_) {return s > 0.03 ? "no_marker" : "go";}
  if (now - *last_t_ > lost_gap_) {return "lost";}
  if (s >= max_back_) {return "too_far";}
  return "go";
}

std::string ForwardGate::update(double now, std::optional<double> det_t, double travelled)
{
  if (det_t && (!last_t_ || *det_t != *last_t_)) {
    run_ = (last_t_ && *det_t - *last_t_ <= gap_) ? run_ + 1 : 1;
    last_t_ = det_t;
  } else if (last_t_ && now - *last_t_ > gap_) {
    run_ = 0;
  }
  if (run_ >= n_) {return "found";}
  if (travelled >= max_dist_) {return "too_far";}
  return "go";
}

}  // namespace mobile_robot_docking
