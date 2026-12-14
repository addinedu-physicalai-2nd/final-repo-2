// 파이썬과 한 줄씩 같은 순서 (주석의 '파이썬' = smooth.py·geometry.py)
#include "mobile_robot_approach/approach_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace mobile_robot_approach
{

namespace
{
double clamp(double x, double lo, double hi) {return std::max(lo, std::min(hi, x));}

double np_mod(double a, double b)   // numpy % (나머지 부호 = b 부호)
{
  double m = std::fmod(a, b);
  if (m != 0.0 && ((b < 0) != (m < 0))) {
    m += b;
  }
  return m;
}

double median(std::vector<double> v)   // numpy median (짝수면 가운데 둘 평균)
{
  std::sort(v.begin(), v.end());
  const size_t n = v.size();
  return n % 2 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2.0;
}

double deg(double r) {return r * (180.0 / M_PI);}   // math.degrees

std::string f(const char * fmt, double a, double b = 0)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), fmt, a, b);
  return buf;
}

template<typename T>
std::vector<Pt> to_points(const std::vector<T> & ranges, double amin, double ainc, double rmin, double rmax,
  const XYYaw & tf)
{
  std::vector<Pt> out;
  out.reserve(ranges.size());
  for (size_t i = 0; i < ranges.size(); ++i) {
    const double r = static_cast<double>(ranges[i]);
    if (!std::isfinite(r) || !(r > rmin) || !(r < rmax)) {
      continue;
    }
    const double a = (amin + ainc * static_cast<double>(i)) + tf.yaw;
    out.emplace_back(tf.x + r * std::cos(a), tf.y + r * std::sin(a));
  }
  return out;
}
}  // namespace

std::vector<Pt> scan_to_points(const std::vector<float> & r, double amin, double ainc, double rmin, double rmax,
  const XYYaw & tf) {return to_points(r, amin, ainc, rmin, rmax, tf);}
std::vector<Pt> scan_to_points(const std::vector<double> & r, double amin, double ainc, double rmin, double rmax,
  const XYYaw & tf) {return to_points(r, amin, ainc, rmin, rmax, tf);}

std::optional<Pt> find_person(const std::vector<Pt> & pts, Pt cam, double ray, double tol, double max_dist, double depth)
{
  std::vector<Pt> cand;
  std::vector<double> cd;
  for (const auto & p : pts) {
    const double dx = p.first - cam.first, dy = p.second - cam.second;
    const double ang = std::atan2(dy, dx);
    const double diff = std::fabs(np_mod(ang - ray + M_PI, 2 * M_PI) - M_PI);
    const double dist = std::hypot(dx, dy);
    if (diff < tol && dist < max_dist) {
      cand.push_back(p);
      cd.push_back(dist);
    }
  }
  if (cand.empty()) {
    return std::nullopt;
  }
  const double lim = *std::min_element(cd.begin(), cd.end()) + depth;   // 가장 가까운 덩어리만 (뒤쪽 벽 제외)
  std::vector<double> xs, ys;
  for (size_t i = 0; i < cand.size(); ++i) {
    if (cd[i] < lim) {
      xs.push_back(cand[i].first);
      ys.push_back(cand[i].second);
    }
  }
  return Pt{median(xs), median(ys)};
}

double front_clearance(const std::vector<Pt> & pts, double half_width, double front_x,
  const std::optional<Pt> & exclude, double exclude_r)
{
  double best = kInf;
  for (const auto & p : pts) {
    if (!(p.first > front_x) || !(std::fabs(p.second) < half_width)) {
      continue;
    }
    if (exclude && !(std::hypot(p.first - exclude->first, p.second - exclude->second) > exclude_r)) {
      continue;
    }
    best = std::min(best, p.first);
  }
  return std::isinf(best) ? kInf : best - front_x;
}

double LowPass::update(double x, double dt)
{
  if (!has_) {
    has_ = true;
    y_ = x;
    return x;
  }
  const double a = dt / (tau_ + dt);
  double d = x - y_;
  if (angle_) {
    d = std::atan2(std::sin(d), std::cos(d));
  }
  y_ += a * d;
  return y_;
}

double RateLimiter::update(double target, double dt)
{
  const bool speeding_up = std::fabs(target) > std::fabs(y_) && target * y_ >= 0;   // 0 쪽 = 감속
  const double lim = (speeding_up ? up_ : down_) * dt;
  y_ += clamp(target - y_, -lim, lim);
  return y_;
}

SmoothFollower::SmoothFollower(const FollowerParams & p)
: stop_dist(p.stop_dist), p_(p),
  block_dist_(p.block_dist < 0 ? p.stop_dist : p.block_dist),
  deadband_(p.deadband_deg * (M_PI / 180.0)), full_stop_heading_(p.full_stop_heading_deg * (M_PI / 180.0)),
  f_dist_(p.tau_dist, false), f_head_(p.tau_heading, true),
  lin_(p.lin_acc, p.lin_dec), ang_(p.ang_acc, p.ang_dec) {}

void SmoothFollower::reset()
{
  f_dist_.reset();
  f_head_.reset();
  lin_.reset();
  ang_.reset();
  last_meas_t_.reset();
  last_dist_t_.reset();
  arrived_ = false;
}

Cmd SmoothFollower::out(double lin, double ang, double dt, const std::string & state, bool hard)
{
  Cmd c;
  c.lin = hard ? 0.0 : lin_.update(lin, dt);
  c.ang = ang_.update(ang, dt);
  c.state = state;
  return c;
}

Cmd SmoothFollower::step(double now, double dt, std::optional<double> dist, std::optional<double> heading, double clear)
{
  if (dist) {
    last_dist_t_ = now;
  } else if (last_dist_t_ && now - *last_dist_t_ >= p_.hold) {
    f_dist_.reset();                                  // 라이다로 거리를 오래 못 잼: 거리 모름
    last_dist_t_.reset();
  }
  double h;
  std::optional<double> d;
  if (heading) {
    last_meas_t_ = now;
    h = f_head_.update(*heading, dt);
    if (dist) {
      d = f_dist_.update(*dist, dt);
    } else if (f_dist_.has()) {
      d = f_dist_.y();
    }
  } else if (last_meas_t_ && now - *last_meas_t_ < p_.hold) {
    h = f_head_.y();                                  // 잠깐 놓침: 마지막 추정값으로 계속
    if (f_dist_.has()) {d = f_dist_.y();}
  } else {
    return out(0.0, 0.0, dt, "NO_TARGET");
  }
  const bool coast = !heading;

  // 회전: 데드밴드 안이면 0, 밖이면 넘친 만큼만
  const double h_eff = std::copysign(std::max(0.0, std::fabs(h) - deadband_), h);
  const double ang = clamp(p_.k_ang * h_eff, -p_.max_ang, p_.max_ang);
  if (!d) {
    return out(0.0, ang, dt, f("TURN_ONLY %+.0f°", deg(h)));
  }
  // 정지 거리 히스테리시스
  const double gap = *d - stop_dist;
  if (arrived_ && gap > p_.restart_margin) {arrived_ = false;}
  if (!arrived_ && gap <= 0.0) {arrived_ = true;}
  if (arrived_) {
    return out(0.0, ang, dt, f("ARRIVED %.2fm", *d));
  }
  // 전진: 거리에 따라 감속 × 틀어진 정도에 따라 연속 감속 (45° 이상이면 0)
  const double slow_zone = std::max(p_.slow_dist - stop_dist, 1e-3);
  double lin = p_.min_lin + (p_.max_lin - p_.min_lin) * clamp(gap / slow_zone, 0.0, 1.0);
  lin *= clamp(1.0 - std::fabs(h) / full_stop_heading_, 0.0, 1.0);
  if (coast) {
    lin *= 0.5;                                       // 놓친 동안은 조심스럽게
  }
  if (clear < block_dist_) {
    lin_.reset(0.0);                                  // 앞에 물체: 가속도 제한 무시하고 즉시 정지
    return out(0.0, ang, dt, f("BLOCKED %.2fm", *d), true);
  }
  return out(lin, ang, dt, f("APPROACH %.2fm ", *d) + f("%+.0f°", deg(h)) + (coast ? " (hold)" : ""));
}

std::string ApproachSession::update(double now, const std::string & kind, double ang)
{
  if (kind == "APPROACH" || kind == "TURN_ONLY" || kind == "ARRIVED" || kind == "BLOCKED") {
    t_seen_ = now;
  }
  if (kind == "ARRIVED") {
    if (!t_arrive_) {t_arrive_ = now;}
    if (ang == 0.0 || now - *t_arrive_ >= align_max_) {
      return "arrived";   // 방향 맞음 또는 2초: 끝 (그동안 전진 없음)
    }
  } else {
    t_arrive_.reset();
  }
  if (kind == "NO_TARGET") {
    if (!t_seen_ && now - t_enable_ > search_timeout_) {return "not_found";}
    if (t_seen_ && now - *t_seen_ > lost_timeout_) {return "lost";}
  }
  return "";
}

}  // namespace mobile_robot_approach
