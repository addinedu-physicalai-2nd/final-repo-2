// 이리 와 다가가기 판단 (ROS 없음) — 파이썬 smooth.py (SmoothFollower) + mobile_robot_common/geometry.py
// (scan_to_points·find_person·front_clearance) 를 그대로 옮김 (12-10, C++ 전환 ③).
// 파이썬과 같은지는 test/approach_golden.json (tests/approach_golden.py 가 만든 정답) 으로 gtest 가 확인.
#pragma once

#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace mobile_robot_approach
{

using Pt = std::pair<double, double>;
constexpr double kInf = std::numeric_limits<double>::infinity();

struct XYYaw { double x{0}, y{0}, yaw{0}; };

std::vector<Pt> scan_to_points(const std::vector<float> & ranges, double angle_min, double angle_inc,
  double range_min, double range_max, const XYYaw & tf);
std::vector<Pt> scan_to_points(const std::vector<double> & ranges, double angle_min, double angle_inc,
  double range_min, double range_max, const XYYaw & tf);
std::optional<Pt> find_person(const std::vector<Pt> & pts, Pt cam, double ray, double tol = 6.0 * (M_PI / 180.0),
  double max_dist = 4.0, double depth = 0.3);
double front_clearance(const std::vector<Pt> & pts, double half_width = 0.30, double front_x = 0.35,
  const std::optional<Pt> & exclude = std::nullopt, double exclude_r = 0.35);

class LowPass
{
public:
  LowPass(double tau, bool angle) : tau_(tau), angle_(angle) {}
  void reset() {has_ = false;}
  double update(double x, double dt);
  bool has() const {return has_;}
  double y() const {return y_;}

private:
  double tau_;
  bool angle_;
  bool has_{false};
  double y_{0};
};

class RateLimiter
{
public:
  RateLimiter(double up, double down) : up_(up), down_(down) {}
  void reset(double y = 0.0) {y_ = y;}
  double update(double target, double dt);

private:
  double up_, down_, y_{0};
};

struct FollowerParams
{
  double stop_dist{0.5}, restart_margin{0.15}, slow_dist{1.0};
  double max_lin{0.15}, min_lin{0.05}, max_ang{0.4}, k_ang{1.2};
  double deadband_deg{4.0}, full_stop_heading_deg{45.0};
  double tau_dist{0.25}, tau_heading{0.3}, hold{0.8};
  double lin_acc{0.25}, lin_dec{0.5}, ang_acc{1.0}, ang_dec{2.0};
  double block_dist{-1};   // < 0 = stop_dist 와 같음 (파이썬 None)
};

struct Cmd
{
  double lin{0}, ang{0};
  std::string state;
};

class SmoothFollower
{
public:
  explicit SmoothFollower(const FollowerParams & p);
  void reset();
  // dist·heading: 이번 측정 (없으면 nullopt). clear = 앞 통로 빈 거리 (대상 사람 뺌)
  Cmd step(double now, double dt, std::optional<double> dist, std::optional<double> heading, double clear = kInf);
  double stop_dist{0.5};   // 켤 때마다 건넴 거리 D 로 바뀜 (파이썬 ctrl.stop_dist)

private:
  Cmd out(double lin, double ang, double dt, const std::string & state, bool hard = false);
  FollowerParams p_;
  double block_dist_, deadband_, full_stop_heading_;
  LowPass f_dist_, f_head_;
  RateLimiter lin_, ang_;
  std::optional<double> last_meas_t_, last_dist_t_;
  bool arrived_{false};
};

// 이리 와 한 번 = 한 번만 오기 (12-10 D78). 파이썬 smooth.ApproachSession 과 같음.
// update → "" (계속) / "arrived" / "not_found" / "lost"
class ApproachSession
{
public:
  ApproachSession(double search_timeout = 10.0, double lost_timeout = 3.0, double align_max = 2.0)
  : search_timeout_(search_timeout), lost_timeout_(lost_timeout), align_max_(align_max) {}
  void start(double now) {t_enable_ = now; t_seen_.reset(); t_arrive_.reset();}
  std::string update(double now, const std::string & kind, double ang);

private:
  double search_timeout_, lost_timeout_, align_max_;
  double t_enable_{0};
  std::optional<double> t_seen_, t_arrive_;
};

}  // namespace mobile_robot_approach
