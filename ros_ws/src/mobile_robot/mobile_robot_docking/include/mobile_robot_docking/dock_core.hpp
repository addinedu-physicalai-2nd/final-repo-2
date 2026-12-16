// 도킹 계산 (ROS 없음) — 12-15 D107 C++ 전환. 정답 = 파이썬 mobile_robot_docking/dock_core.py (tests/dock_golden.py → test/dock_golden.json).
// 쿼터니언은 (x, y, z, w). 각도는 rad, 길이는 m.
#pragma once

#include <array>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace mobile_robot_docking
{

using Vec3 = std::array<double, 3>;

struct Quat
{
  double x{0}, y{0}, z{0}, w{1};
};

// 마커 기록 (카메라 기준: 위치 + ROS roll·pitch·yaw). 통계가 붙으면 *_std·n 도.
struct Rec
{
  double x{0}, y{0}, z{0}, roll{0}, pitch{0}, yaw{0};
  double x_std{0}, y_std{0}, z_std{0}, roll_std{0}, pitch_std{0}, yaw_std{0};
  int n{0};
};

struct SE2
{
  double x{0}, y{0}, th{0};
};

struct Pose3
{
  Vec3 p{};
  Quat q{};
};

double wrap(double a);

// ---------- 회전 ----------
Quat q_mul(const Quat & a, const Quat & b);
Quat q_inv(const Quat & q);
Quat q_axis(char axis, double ang);
Quat q_rpy(double roll, double pitch, double yaw);
Vec3 q_rot(const Quat & q, const Vec3 & v);
double q_yaw(const Quat & q);
std::array<double, 3> quat_to_rpy(const Quat & q);

// ---------- 카메라 ----------
Quat camera_quat(double pitch_up_deg, bool upside_down = true);
Pose3 marker_in_base(const Rec & rec, const Vec3 & cam_xyz, const Quat & cam_q);
// 지금·가르친 때의 '로봇 기준 마커' → 가르친 자리가 지금 로봇에서 (앞, 왼쪽, 각도)
std::array<double, 3> dock_error(const Pose3 & now, const Pose3 & taught);

// ---------- 평면 자세·줄 ----------
SE2 se2(double x, double y, double th);
SE2 se2_compose(const SE2 & a, const SE2 & b);
SE2 se2_inv(const SE2 & a);
// goal 을 지나 goal 방향인 줄에서: (남은 거리 + 앞, 옆 + 왼쪽, 방향 오차 = pose − goal)
std::array<double, 3> lane_offset(const SE2 & pose, const SE2 & goal);
// 줄 따라 곧게: 옆으로 벗어난 만큼만 살짝 기울임 → (v, w)
std::array<double, 2> lane_cmd(const SE2 & pose, const SE2 & goal, double v, double steer_max_deg = 6.0,
  double k_lat = 3.0, double k_head = 2.5, double w_max = 0.25);
// 부드러운 직진 속도 크기 (부호는 부르는 쪽, D111) — 핑키 ros-repo-2 corridor 식: 가속 제한 + 남은 거리 비례 감속
double ramp_speed(double v_prev, double left, double v_max, double dt, double accel = 0.15, double v_min = 0.012,
  double k_dec = 1.2);
// S자 직진 (D117): ramp_speed + 가속도 변화(jerk) 제한 → {속도, 이번 가속도}
std::array<double, 2> ramp_speed_j(double v_prev, double a_prev, double left, double v_max, double dt, double accel = 0.25,
  double jerk = 1.0, double v_min = 0.012, double k_dec = 1.2);
// 부드러운 제자리 회전 (부호 있음, D111): 각가속 제한·남은 각 비례·최저 w_min. 방향이 바뀌면 0 에서 다시
double ramp_turn(double w_prev, double err, double w_max, double dt, double alpha = 0.8, double w_min = 0.05,
  double k = 1.5);

// ---------- 여러 장 ----------
Rec median_pose(const std::vector<Rec> & recs);    // 중앙값 (각도는 첫 값 기준으로 펼침), n
Rec rec_stats(const std::vector<Rec> & recs);      // 중앙값 + 흔들림(표준편차, ddof 1)

// ---------- 중간점 도킹 (D104) ----------
SE2 goal_from_marker(const SE2 & odom, const Rec & now_rec, const Rec & taught_rec, const Vec3 & cam_xyz,
  const Quat & cam_q);
// 방향 th 를 주고 위치만 마커 위치로 (D114, 핑키 phi_fixed): 마커 방향 오차 × 거리 만큼 튀지 않음
SE2 goal_from_marker_th(const SE2 & odom, const Rec & now_rec, const Rec & taught_rec, const Vec3 & cam_xyz,
  const Quat & cam_q, double th);
SE2 final_from_mid(const SE2 & mid_goal, double s_mid);

struct MidCheck
{
  std::string kind;     // side / turn / along / ok
  double remain{0}, lat{0}, dth{0};
};
MidCheck mid_check(const SE2 & pose, const SE2 & mid_goal, double tol_lat = 0.005, double tol_along = 0.01,
  double tol_yaw_deg = 0.5);

// 마지막으로 id10 이 보인 후진 거리 → (중간점, 시작점). 둘 곳이 없으면 std::runtime_error
std::array<double, 2> plan_teach(double s_lost, double mid_margin = 0.10, double start_extra = 0.20,
  double min_mid = 0.10);

class BackGate
{
public:
  explicit BackGate(double max_back = 1.2, double lost_gap = 0.5)
  : max_back_(max_back), lost_gap_(lost_gap) {}
  // now = 지금 시각, det_t = 마지막으로 잡힌 시각(없으면 nullopt), s = 후진한 거리 → go / lost / no_marker / too_far
  std::string update(double now, std::optional<double> det_t, double s);
  double last_s() const {return last_s_;}
  int n() const {return n_;}

private:
  double max_back_, lost_gap_;
  std::optional<double> last_t_;
  double last_s_{0};
  int n_{0};
};

class ForwardGate
{
public:
  explicit ForwardGate(int n_consec = 5, double max_dist = 0.8, double gap = 0.25)
  : n_(n_consec), max_dist_(max_dist), gap_(gap) {}
  std::string update(double now, std::optional<double> det_t, double travelled);   // go / found / too_far
  int run() const {return run_;}

private:
  int n_;
  double max_dist_, gap_;
  int run_{0};
  std::optional<double> last_t_;
};

}  // namespace mobile_robot_docking
