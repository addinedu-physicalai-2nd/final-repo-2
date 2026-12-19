// 가르치기·도킹 상태 머신 (ROS 없음) — 파이썬 dock_base/dock_teach/dock_assembly 와 같은 순서·숫자·로그 (12-15 D107)
#include "mobile_robot_docking/dock_machine.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <stdexcept>

namespace mobile_robot_docking
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
double deg(double r) {return r * 180.0 / kPi;}
double rad(double d) {return d * kPi / 180.0;}

std::string fmt(const char * f, ...)
{
  char buf[512];
  va_list ap;
  va_start(ap, f);
  std::vsnprintf(buf, sizeof(buf), f, ap);
  va_end(ap);
  return buf;
}

double hyp(const SE2 & a, const SE2 & b) {return std::hypot(a.x - b.x, a.y - b.y);}
}  // namespace

// ================= 공통 =================
MachineBase::MachineBase(Common c, LogFn log)
: c_(c), cam_q_(camera_quat(c.cam_pitch)), log_(std::move(log)) {}

Output MachineBase::step(const Input & in)
{
  out_ = Output{};
  now_ = in.now;
  if (in.odom_rx != last_odom_rx_) {            // 받은 개수·가장 긴 간격 (끊겨 멈출 때 원인 보기)
    if (odom_n_ > 0) {odom_gap_ = std::max(odom_gap_, in.odom_rx - last_odom_rx_);}
    last_odom_rx_ = in.odom_rx;
    ++odom_n_;
  }
  // 회전 보정 (D113): 새 odom 이 오면 지난 odom 에서 '로봇 기준으로 얼마나 움직였나' 를 구해 각만 yaw_scale 배로 다시 쌓음
  if (in.odom) {
    if (!raw_odom_ || !odom_ || c_.yaw_scale == 1.0) {
      odom_ = in.odom;
    } else if (in.odom->x != raw_odom_->x || in.odom->y != raw_odom_->y || in.odom->th != raw_odom_->th) {
      SE2 d = se2_compose(se2_inv(*raw_odom_), *in.odom);
      d.th *= c_.yaw_scale;
      odom_ = se2_compose(*odom_, d);
    }
    raw_odom_ = in.odom;
    pose_hist_.push_back({now_, *odom_});
    while (!pose_hist_.empty() && pose_hist_.front().first < now_ - 3.0) {pose_hist_.erase(pose_hist_.begin());}
  } else {
    odom_.reset();
    raw_odom_.reset();
  }
  odom_rx_ = in.odom_rx;
  if (!in.table.empty()) {last_table_t_ = in.table.back().t;}
  arm_ok_now_ = arm_ok(in);
  arm_text_ = in.arm ? *in.arm : "None";
  if (!finished_) {
    try {
      // 카메라가 느려지거나 끊김 (D111): 마커가 '안 보임'으로 잘못 나오기 전에 원인을 말하고 멈춤
      if (c_.cam_min_hz > 0 && in.cam_hz >= 0 && in.cam_hz < c_.cam_min_hz) {
        if (!cam_low_since_) {cam_low_since_ = now_;}
        if (now_ - *cam_low_since_ > 1.0) {
          throw std::runtime_error(fmt("📷 아래 카메라 영상이 %.1f 장/초 (보통 15) → 멈춤. USB 연결 확인 (sudo dmesg | tail)",
            in.cam_hz));
        }
      } else {
        cam_low_since_.reset();
      }
      if (meas_.active) {
        run_measure(in);
      } else if (lane_.active) {
        run_lane(in);
      } else if (turn_.active) {
        run_turn(in);
      } else if (scan_.active) {
        run_scans(in);
      } else {
        tick(in);
      }
    } catch (const std::exception & e) {
      say("⛔", e.what());
      abort(e.what());
    }
  }
  if (!out_.send && stop_ticks_ > 0) {          // 멈출 때 0 을 5번 (0.1초)
    out_.send = true;
    out_.v = out_.w = 0.0;
    --stop_ticks_;
  }
  cmd_hist_.push_back({now_, out_.send ? out_.v : 0.0, out_.send ? out_.w : 0.0});
  while (!cmd_hist_.empty() && cmd_hist_.front().t < now_ - 2 * c_.lead - 0.1) {cmd_hist_.erase(cmd_hist_.begin());}
  return out_;
}

std::optional<SE2> MachineBase::pose_at(double t) const
{
  if (pose_hist_.empty() || t < pose_hist_.front().first) {return std::nullopt;}
  for (auto it = pose_hist_.rbegin(); it != pose_hist_.rend(); ++it) {
    if (it->first <= t) {return it->second;}
  }
  return std::nullopt;
}

std::pair<double, double> MachineBase::unseen_motion() const
{
  // 명령 i 는 다음 명령까지 유지됨 → [t_i, t_{i+1}) 중 (now − lead, now] 와 겹치는 만큼
  double d = 0, a = 0;
  const double from = now_ - c_.lead;
  for (size_t i = 0; i < cmd_hist_.size(); ++i) {
    const double t0 = std::max(cmd_hist_[i].t, from);
    const double t1 = i + 1 < cmd_hist_.size() ? cmd_hist_[i + 1].t : now_;
    if (t1 > t0) {
      d += cmd_hist_[i].v * (t1 - t0);
      a += cmd_hist_[i].w * (t1 - t0) * c_.yaw_scale;     // 명령한 회전도 실제론 yaw_scale 배 (D113)
    }
  }
  return {d, a};
}

void MachineBase::abort(const std::string & why)
{
  if (finished_) {return;}
  on_abort(why);
  if (stage_ == "ceiling") {out_.cancel_align = true;}
  stage_.clear();
  finish(false, why);
}

void MachineBase::finish(bool ok, const std::string & why)
{
  finished_ = true;
  ok_ = ok;
  why_ = why;
  meas_.active = lane_.active = turn_.active = scan_.active = false;
  stop_wheels();
}

// ---- 라이다 모으기: 멈춘 채 secs 초 동안 온 스캔을 전부 합침 (여러 장 → 점이 촘촘, trim 이 1 cm 칸 평균) ----
void MachineBase::start_scans(double secs)
{
  stop_wheels();
  scan_ = Scans{};
  scan_.active = true;
  scan_.t_end = now_ + secs;
}

void MachineBase::run_scans(const Input & in)
{
  for (const auto & sc : in.scans) {
    scan_.acc.insert(scan_.acc.end(), sc.begin(), sc.end());
    ++scan_.n;
  }
  if (now_ >= scan_.t_end) {scan_.active = false;}
}

SE2 MachineBase::pose() const
{
  if (!odom_) {throw std::runtime_error("/odom 이 안 옴 (빅핑키 bringup 확인)");}
  const double age = now_ - odom_rx_;
  if (age > c_.odom_stale) {
    throw std::runtime_error(fmt("/odom 이 %.2f초 끊김 (한도 %.1f초) → 멈춤. 지금까지 %d개 받음, 그 전 가장 긴 간격 %.2f초",
      age, c_.odom_stale, odom_n_, odom_gap_));
  }
  return *odom_;
}

bool MachineBase::arm_ok(const Input & in) const
{
  if (!in.arm) {return !c_.need_arm;}
  return *in.arm == "idle";
}

bool MachineBase::ready_check(const Input & in)
{
  if (!ready_t0_) {ready_t0_ = now_;}
  if ((!in.arm || !in.odom) && now_ - *ready_t0_ < 3.0) {return false;}    // 최대 3초 기다림
  if (!in.odom) {
    say("⛔", "/odom 이 안 옴 (빅핑키 bringup 확인)");
    finish(false, "/odom 없음");
    return false;
  }
  if (!arm_ok(in)) {
    say("⛔", fmt("팔이 idle 이 아님 (%s) → \"핑키야, 제자리로 가\" 뒤 다시%s", in.arm ? in.arm->c_str() : "None",
      in.arm ? "" : " (팔 없이 시험이면 -p need_arm:=false)"));
    finish(false, "팔이 idle 이 아님");
    return false;
  }
  if (!in.arm) {say("🦾", "팔 상태 없음 → 팔 없이 도킹 (need_arm:=false). 멈춤은 Ctrl+C");}
  return true;
}

// ---- 멈춰 재기: 멈추고 settle 초 뒤부터 새 사진 frames 장 → 중앙값 + 흔들림. 절반도 못 모으면 없음 ----
void MachineBase::start_measure(const std::string & which, int frames, double timeout, double settle)
{
  stop_wheels();
  meas_ = Meas{};
  meas_.active = true;
  meas_.which = which;
  meas_.frames = frames;
  meas_.t_collect = now_ + settle;
  meas_.t_end = now_ + settle + timeout;
}

void MachineBase::run_measure(const Input & in)
{
  for (const auto & f : (meas_.which == "table" ? in.table : in.ceiling)) {
    const double cap = f.t_cap >= 0 ? f.t_cap : f.t;     // 멈춘 뒤 '찍은' 사진만 (D114)
    meas_.lag = std::max(meas_.lag, std::min(2.0, f.t - cap));
    if (cap >= meas_.t_collect && static_cast<int>(meas_.recs.size()) < meas_.frames) {
      meas_.recs.push_back(f.rec);
      meas_.ages.push_back(f.t - cap);
    }
  }
  const bool full = static_cast<int>(meas_.recs.size()) >= meas_.frames;
  // 사진이 늦게 오면 그만큼 더 기다림 (D115, 12-15 19:00 실기: 카메라 늦음 0.90초 → 3초 한도에 장수가 모자라 'id10 안 보임')
  if (!full && now_ < meas_.t_end + meas_.lag) {return;}
  meas_.active = false;
  if (!meas_.ages.empty()) {
    std::vector<double> a = meas_.ages;
    std::nth_element(a.begin(), a.begin() + a.size() / 2, a.end());
    const double lag = a[a.size() / 2];
    if (lag > 0.3 && std::fabs(lag - told_lag_) > 0.3) {
      told_lag_ = lag;
      say("📷", fmt("사진이 %.2f초 늦게 옴 (가운데 값) → 멈춘 뒤 찍은 사진만 세고 그만큼 더 기다림", lag));
    }
  }
  if (static_cast<int>(meas_.recs.size()) < std::max(3, meas_.frames / 2)) {
    meas_.result.reset();
  } else {
    meas_.result = rec_stats(meas_.recs);
  }
}

// ---- 줄 따라 곧게 (파이썬 drive_lane) ----
void MachineBase::start_lane(const SE2 & goal, bool forward, double stop_at, double max_dist, double steer_deg,
  std::optional<Rec> live, double v_max, double k_lat)
{
  lane_ = Lane{};
  lane_.active = true;
  lane_.goal = goal;
  lane_.p0 = pose();
  lane_.forward = forward;
  lane_.stop_at = stop_at;
  lane_.max_dist = max_dist;
  lane_.steer = steer_deg;
  lane_.live = live;
  lane_.v_max = v_max > 0 ? v_max : c_.speed;
  lane_.v_prev = 0.0;
  lane_.a_prev = 0.0;
  lane_.k_lat = k_lat;
  lane_.w_prev = 0.0;
}

void MachineBase::run_lane(const Input & in)
{
  const SE2 p = pose();
  if (lane_.until_frames > 0) {                // 가다가 id10 이 보이면 (D120): 사진을 찍을 때 자세와 모으고, 다 모이면 안 서고 넘김
    for (const auto & f : in.table) {
      if (auto pc = pose_at(f.t_cap >= 0 ? f.t_cap : f.t)) {lane_.seen.push_back({f.rec, *pc});}
    }
    if (static_cast<int>(lane_.seen.size()) >= lane_.until_frames) {
      lane_.active = false;
      return;
    }
  }
  if (hyp(p, lane_.p0) > lane_.max_dist) {
    lane_.active = false;
    stop_wheels();
    throw std::runtime_error(fmt("%.0f cm 넘게 감 → 멈춤", lane_.max_dist * 100));
  }
  if (lane_.smooth) {                        // 한 번에 들어가기 (D121)
    for (const auto & f : in.table) {
      const auto pc = pose_at(f.t_cap >= 0 ? f.t_cap : f.t);
      if (!pc || !lane_.live) {continue;}
      const SE2 gf = goal_from_marker(*pc, f.rec, *lane_.live, c_.cam, cam_q_);
      lane_.th_sx += std::cos(gf.th);
      lane_.th_sy += std::sin(gf.th);
      ++lane_.n_seen;
      SE2 g = lane_.goal;
      if (lane_.n_seen >= 3) {                 // 방향: 지금까지 본 id10 방향의 평균 쪽으로 천천히 (흔들림 안 쫓음)
        const double dth = wrap(std::atan2(lane_.th_sy, lane_.th_sx) - g.th);
        const double step = rad(lane_.sc.th_rate_deg) / 15.0;
        g.th = wrap(g.th + std::max(-step, std::min(step, dth)));
      }
      const SE2 g2 = goal_from_marker_th(*pc, f.rec, *lane_.live, c_.cam, cam_q_, g.th);   // 위치만 (방향은 위)
      // 사진마다 pos_alpha 만큼, 한 번에 pos_step 넘게는 안 옮김 (목표가 갑자기 당겨지면 멈출 자리 한도로 속도가 툭 줄어듦, D122)
      double dx = lane_.sc.pos_alpha * (g2.x - g.x), dy = lane_.sc.pos_alpha * (g2.y - g.y);
      const double dn = std::hypot(dx, dy);
      if (dn > lane_.sc.pos_step) {dx *= lane_.sc.pos_step / dn; dy *= lane_.sc.pos_step / dn;}
      lane_.goal = se2(g.x + dx, g.y + dy, g.th);
    }
    const double r = lane_offset(p, lane_.goal)[0];
    if (lane_.n_seen == 0 && r < lane_.sc.s_mid) {   // 못 본 채 예전 중간점까지 옴 → 서서 찾기
      lane_.blind = true;
      lane_.active = false;
      stop_wheels();
      return;
    }
    lane_.steer = r > lane_.sc.far ? lane_.sc.steer_far : (r > lane_.sc.near ? lane_.sc.steer_mid : lane_.sc.steer_near);
    if (r < lane_.sc.slow_at) {lane_.v_max = std::min(lane_.v_max, c_.speed_enter);}
  }
  // 사진은 '찍을 때 자세' 와 짝지음 (D115): 실기 카메라 늦음 0.9초 × 7.5 cm/s = 7 cm → 지금 자세와 짝지으면 목표가 그만큼 밀림
  const std::optional<SE2> p_cap = in.table.empty() ? std::nullopt :
    pose_at(in.table.back().t_cap >= 0 ? in.table.back().t_cap : in.table.back().t);
  if (!lane_.smooth && lane_.live && lane_.forward && p_cap && now_ - in.table.back().t <= 0.15) {
    // 위치만, 방향은 줄 그대로 (D118, 핑키 park: phi 고정·마커 위치 D 만 고침). 마커 방향은 보는 자리마다 흔들려
    // 들어가며 따라가면 바퀴가 좌우로 번갈아 움찔하고 끝에서 3~4° 틀어짐 (12-15 19:29 실기 3판). 가까울수록 많이 믿음 (α·(0.25/z)²)
    const SE2 & g = lane_.goal;
    const Rec & r = in.table.back().rec;
    const SE2 g2 = goal_from_marker_th(*p_cap, r, *lane_.live, c_.cam, cam_q_, g.th);
    const double a = 0.15 * std::min(1.0, std::pow(0.25 / std::max(r.z, 0.25), 2));
    lane_.goal = se2(g.x + a * (g2.x - g.x), g.y + a * (g2.y - g.y), g.th);
  }
  const double remain = lane_offset(p, lane_.goal)[0];
  // odom 은 lead 초 전 자세 → 그동안 보낸 명령만큼 더 갔음 (앞으로면 남은 거리가 줄어듦)
  const double remain_now = remain - unseen_motion().first;
  if ((lane_.forward && remain_now <= lane_.stop_at) || (!lane_.forward && remain_now >= lane_.stop_at)) {
    lane_.active = false;
    stop_wheels();
    return;
  }
  // 핑키 식 (D111): 출발은 가속 제한, 끝은 (늦음까지 뺀) 남은 거리에 비례해 줄임
  const double left = std::fabs(remain_now - lane_.stop_at);
  const auto va = ramp_speed_j(lane_.v_prev, lane_.a_prev, left, lane_.v_max, 1.0 / c_.rate, c_.accel, c_.jerk);  // S자 (D117)
  const double mag = va[0];
  lane_.v_prev = mag;
  lane_.a_prev = va[1];
  // 1 mm 안 옆은 안 쫓음 (흔들림만 따라 움찔), 회전 속도 변화 제한 (좌우 번갈아 툭툭 → 한 줄로, D118)
  SE2 g = lane_.goal;
  const double lat = lane_offset(p, g)[1];
  if (std::fabs(lat) < 0.001) {g = se2_compose(g, se2(0.0, lat, 0.0));}
  const auto cmd = lane_cmd(p, g, lane_.forward ? mag : -mag, lane_.steer, lane_.k_lat);
  const double dw = c_.turn_accel / c_.rate;
  double w = std::max(lane_.w_prev - dw, std::min(lane_.w_prev + dw, cmd[1]));
  if (c_.min_radius > 0) {                    // 최소 회전 반경 (D119): 한쪽 바퀴만 도는 휘청거림 없음
    const double w_lim = std::fabs(cmd[0]) / c_.min_radius;
    w = std::max(-w_lim, std::min(w_lim, w));
  }
  lane_.w_prev = w;
  drive(cmd[0], w);
}

// ---- 제자리 돌기 ----
void MachineBase::start_turn(double heading, double tol_deg, double timeout)
{
  turn_ = Turn{true, heading, rad(tol_deg), now_ + timeout, 0.0};
}

void MachineBase::run_turn(const Input &)
{
  // odom 은 lead 초 전 방향 → 그동안 보낸 명령만큼 더 돌았음. 예측한 남은 각으로 멈춤 (D108)
  const double e = wrap(turn_.heading - pose().th) - unseen_motion().second;
  if (std::fabs(e) < turn_.tol || now_ >= turn_.t_end) {
    turn_.active = false;
    stop_wheels();
    return;
  }
  const double w = ramp_turn(turn_.w_prev, e, c_.turn_max, 1.0 / c_.rate, c_.turn_accel);   // 각가속 제한 (D111·D117)
  turn_.w_prev = w;
  drive(0.0, w);
}

// ================= 가르치기 =================
TeachMachine::TeachMachine(Common c, TeachParams p, LogFn log)
: MachineBase(c, std::move(log)), p_(p), gate_(p.max_back, 0.5) {}

void TeachMachine::on_abort(const std::string & why)
{
  if (s_ == S::Back && !path_ready_) {          // 후진 중 끊겨 멈춰도 기록은 남김
    path_ready_ = true;
    path_result_ = "error: " + why;
  }
}

void TeachMachine::back_done(const std::string & st)
{
  path_ready_ = true;
  path_result_ = st;
  std::vector<const PathPoint *> tab;
  for (const auto & x : path_) {if (x.m == "table") {tab.push_back(&x);}}
  if (!tab.empty()) {
    const PathPoint & last = *tab.back();
    double g = 0, gs = 0;
    for (size_t i = 1; i < tab.size(); ++i) {
      if (tab[i]->t - tab[i - 1]->t > g) {g = tab[i]->t - tab[i - 1]->t; gs = tab[i - 1]->s;}
    }
    say("🗂️", fmt("후진 기록: id10 %zu장 (%.1f/s), 가장 긴 끊김 %.2f초 (%.1f cm 에서), 마지막 %.1f cm·%.1f초에 "
      "카메라 기준 x %+.1f·y %+.1f·z %.1f cm (odom 최대 간격 %.2f초)", tab.size(),
      static_cast<double>(tab.size()) / std::max(last.t, 0.1), g, gs * 100, last.s * 100, last.t, last.x * 100,
      last.y * 100, last.z * 100, odom_gap()));
  }
}

void TeachMachine::tick(const Input & in)
{
  switch (s_) {
    case S::Ready:
      if (!ready_check(in)) {return;}
      t0_ = now_;
      say("📏", "1/4 최종 자리: 테이블 아래 id10 30장 (로봇·마커 건드리지 않기)");
      start_measure("table", 30, 5.0);
      s_ = S::Final;
      return;
    case S::Final:
      if (!measure_result()) {
        say("⛔", "최종 자리에서 id10 이 안 보임 → 카메라·마커 확인 (docking.launch 켰는지)");
        finish(false, "최종 자리에서 id10 이 안 보임");
        return;
      }
      res_.final_rec = *measure_result();
      start_measure("ceiling", 30, 4.0, 0.0);
      s_ = S::FinalCeil;
      return;
    case S::FinalCeil: {
      res_.final_ceiling = measure_result();
      const Rec & f = res_.final_rec;
      say("✅", fmt("최종 id10: 거리 %.1f cm, 흔들림 %.2f mm·%.2f°%s", f.z * 100, f.z_std * 1000,
        deg(std::max({f.roll_std, f.pitch_std, f.yaw_std})), res_.final_ceiling ? "" : " (천장은 여기서 안 보임)"));
      start_scans(p_.lidar_secs);                 // 최종 자리 라이다 = 바깥 측정의 정답 (D108)
      s_ = S::FinalLidar;
      return;
    }
    case S::FinalLidar: {
      if (scan_count() == 0) {
        say("🛰️", "라이다 스캔이 안 옴 → 라이다 비교 없이 계속 (/scan·빅핑키 bringup 확인)");
      } else {
        res_.lidar_final = trim(scan_points(), p_.scan.r, p_.scan.max_ref, p_.scan.cell);
        res_.lidar_scans = scan_count();
        say("🛰️", fmt("최종 자리 라이다: 스캔 %d장 → 점 %zu개 (반지름 %.1f m)%s", scan_count(), res_.lidar_final.size(),
          p_.scan.r, res_.lidar_final.size() < 30 ? " — 점이 너무 적어 비교 못 할 수 있음" : ""));
      }
      p0_ = pose();                               // 줄 = 최종 자리의 방향
      say("⬅️", fmt("2/4 곧게 천천히 후진 (%.0f cm/s, 최대 %.0f cm) — id10 이 안 보일 때까지 기록", c_.speed * 100,
        p_.max_back * 100));
      gate_ = BackGate(p_.max_back, 0.5);
      t_back_ = now_;
      s_ = S::Back;
      return;
    }
    case S::Back: {
      const SE2 p = pose();
      const auto o = lane_offset(p, p0_);         // o[0] = 최종에서 뒤로 간 거리
      for (int k = 0; k < 2; ++k) {
        for (const auto & f : (k == 0 ? in.table : in.ceiling)) {
          path_.push_back({f.t - t_back_, o[0], o[1], o[2], k == 0 ? "table" : "ceiling", f.rec.x, f.rec.y, f.rec.z,
              f.rec.yaw});
        }
      }
      const std::string st = gate_.update(now_, last_table_t_, o[0]);
      if (st != "go") {
        stop_wheels();
        back_done(st);
        if (st == "no_marker") {
          say("⛔", "후진을 시작하자마자 id10 이 안 보임 → 멈춤");
          finish(false, "no_marker");
          return;
        }
        if (st == "too_far") {
          say("⛔", fmt("%.0f cm 빠져도 id10 이 계속 보임 → 멈춤 (max_back 을 늘려 다시)", p_.max_back * 100));
          finish(false, "too_far");
          return;
        }
        res_.s_lost = gate_.last_s();
        std::array<double, 2> plan{};
        try {
          plan = plan_teach(res_.s_lost, p_.mid_margin, p_.start_extra, p_.min_mid);
        } catch (const std::exception & e) {
          say("⛔", e.what());
          finish(false, e.what());
          return;
        }
        int n_t = 0, n_c = 0;
        for (const auto & x : path_) {(x.m == "table" ? n_t : n_c)++;}
        say("📍", fmt("id10 은 %.1f cm 까지 보임 (사진 %d장, 천장 %d장) → 중간점 %.1f cm, 시작점 %.1f cm", res_.s_lost * 100,
          n_t, n_c, plan[0] * 100, plan[1] * 100));
        res_.s_mid = plan[0];
        res_.s_start = plan[1];
        say("➡️", fmt("3/4 중간점으로 곧게 앞으로 (%.1f cm)", plan[0] * 100));
        start_lane(p0_, true, plan[0]);
        s_ = S::ToMid;
        return;
      }
      const auto cmd = lane_cmd(p, p0_, -c_.speed);
      drive(cmd[0], cmd[1]);
      return;
    }
    case S::ToMid:
      start_measure("table", 30, 5.0);
      s_ = S::Mid;
      return;
    case S::Mid:
      if (!measure_result()) {
        say("⛔", "중간점에서 id10 이 안 보임 → mid_margin 을 늘려 다시 (예: -p mid_margin:=0.15)");
        finish(false, "중간점에서 id10 이 안 보임");
        return;
      }
      res_.mid = *measure_result();
      start_measure("ceiling", 30, 4.0, 0.0);
      s_ = S::MidCeil;
      return;
    case S::MidCeil: {
      res_.mid_ceiling = measure_result();
      const auto o = lane_offset(pose(), p0_);
      res_.s_mid = o[0];
      res_.mid_lat = o[1];
      res_.mid_dth = o[2];
      const Rec & m = res_.mid;
      say("✅", fmt("중간점 id10: 거리 %.1f cm, 흔들림 %.2f·%.2f mm, %.2f° (최종에서 %.1f cm, 줄에서 옆 %+.1f mm)",
        m.z * 100, m.x_std * 1000, m.y_std * 1000, deg(m.yaw_std), o[0] * 100, o[1] * 1000));
      say("⬅️", fmt("4/4 시작점으로 곧게 후진 (%.1f cm)", res_.s_start * 100));
      start_lane(p0_, false, res_.s_start);
      s_ = S::ToStart;
      return;
    }
    case S::ToStart:
      start_measure("ceiling", 30, 5.0);
      s_ = S::Start;
      return;
    case S::Start: {
      if (!measure_result()) {
        say("⛔", "시작점에서 천장 id0 이 안 보임 → 천장 마커·조명 확인");
        finish(false, "시작점에서 천장 id0 이 안 보임");
        return;
      }
      res_.start_ceiling = *measure_result();
      const auto o = lane_offset(pose(), p0_);
      res_.s_start = o[0];
      res_.start_lat = o[1];
      res_.start_dth = o[2];
      say("✅", fmt("시작점 천장 id0: 거리 %.0f cm, 흔들림 거리 방향 %.1f mm (최종에서 %.1f cm, 줄에서 옆 %+.1f mm, 방향 %+.2f°)",
        res_.start_ceiling.z * 100, res_.start_ceiling.z_std * 1000, o[0] * 100, o[1] * 1000, deg(o[2])));
      s_ = S::Done;
      finish(true);
      return;
    }
    case S::Done:
      return;
  }
}

// ================= 도킹 =================
DockMachine::DockMachine(Common c, DockParams p, LogFn log)
: MachineBase(c, std::move(log)), p_(std::move(p))
{
  bias_ = p_.approach_bias;
  if (p_.lidar_ref.size() >= 30) {
    lidar_ref_ = prep(p_.lidar_ref, p_.scan);
    has_lidar_ref_ = lidar_ref_.B.size() >= 30;
  }
}

std::vector<RunResult> DockMachine::take_results()
{
  auto out = std::move(pending_);
  pending_.clear();
  return out;
}

void DockMachine::on_abort(const std::string & why)
{
  if (run_open_) {                               // 판 도중 에러·Ctrl+C 도 한 줄 남김
    run_open_ = false;
    cur_.ok = false;
    cur_.why = why;
    pending_.push_back(cur_);
    all_.push_back(cur_);
  }
}

// 방향 고정 (D114): 이번에 마커로 잰 방향을 모아 평균 → 그 방향으로, 위치는 마커 위치로만
SE2 DockMachine::held_goal(const SE2 & p, const Rec & now, const Rec & taught, std::vector<double> & ths)
{
  const SE2 full = goal_from_marker(p, now, taught, c_.cam, cam_q_);
  if (!p_.heading_hold) {return full;}
  ths.push_back(full.th);
  double sx = 0, sy = 0;
  for (double a : ths) {sx += std::cos(a); sy += std::sin(a);}
  return goal_from_marker_th(p, now, taught, c_.cam, cam_q_, std::atan2(sy, sx));
}

void DockMachine::begin_run()
{
  ++run_;
  cur_ = RunResult{};
  cur_.run = run_;
  run_open_ = true;
  entry_ = 0;
  t_run0_ = now_;
  ceil_th_.clear();
  mid_th_.clear();
  if (p_.repeat > 1) {say("🔁", fmt("%d/%d번째", run_, p_.repeat));}
  start_goal_.reset();
  if (p_.stop_at_start && run_ == 1) {          // 시작점까지만 (D127): 먼저 최종 자리인지 id10 으로 봄
    say("🔙", "시작점까지만: 최종 자리면 id10 으로 줄을 잡고 똑바로 뒤로 (id10 → 천장 id0)");
    start_measure("table", p_.table_frames, 3.0, p_.table_settle);
    s_ = S::UndockMeasure;
    return;
  }
  if (!p_.skip_align || run_ > 1) {
    if (p_.use_dock_server || !p_.has_start_ceiling) {
      say("🧭", "1/5 천장 마커로 시작점 정렬 (Nav2 도킹 서버)");
      out_.align_request = p_.align_dock_id;
      stage_ = "ceiling";
      s_ = S::Align;
      return;
    }
    const int nf = p_.smooth_approach ? p_.ceil_frames : 15;
    say("🧭", fmt("1/5 천장 마커로 시작점 확인 (멈춘 채 %d장)", nf));
    align_try_ = 0;
    stage_try_ = 0;
    start_measure("ceiling", nf, p_.smooth_approach ? 5.0 : 3.0);
    s_ = S::AlignMeasure;
    return;
  }
  start_to_mid();
}

void DockMachine::start_to_mid()
{
  if (p_.smooth_approach && start_goal_) {
    pred_ = se2_compose(*start_goal_, se2(p_.s_start, bias_, 0.0));     // 배운 옆 치우침만큼 줄을 옮김 (D122)
    ++entry_;
    cur_.entries = entry_;
    say("🎯", fmt("2/5 시작점부터 최종까지 한 번에 %.0f cm (멈춤·제자리 회전·후진 없이, 줄 치우침 %+.1f mm 반영)",
      lane_offset(pose(), pred_)[0] * 100, bias_ * 1000));
    start_lane(pred_, true, 0.0, 1.3, p_.smooth.steer_far, p_.final_rec, c_.speed_far, p_.smooth_k_lat);
    SmoothCfg sc = p_.smooth;
    sc.s_mid = p_.s_mid;
    lane_smooth(sc);
    s_ = S::Enter;
    return;
  }
  if (p_.live_approach && start_goal_) {
    pred_ = se2_compose(*start_goal_, se2(p_.s_start, bias_, 0.0));
    say("➡️", fmt("2/5 곧게 가다 id10 이 보이면 그대로 들어감 (줄 치우침 %+.1f mm 반영)", bias_ * 1000));
    // 멈출 곳 = 예전 중간점 (거기까지 안 보이면 예전처럼 찾기 — 안 보인 채 테이블 밑으로 들어가지 않게)
    start_lane(pred_, true, p_.s_mid, 1.3, 6.0, std::nullopt, c_.speed_far);
    lane_until_frames(p_.live_frames);
    s_ = S::ToMid;
    return;
  }
  const double d = p_.s_start - p_.s_mid;
  say("➡️", fmt("2/5 곧게 중간점까지 %.0f cm", d * 100));
  // 천장으로 잰 시작점이 있으면 그 줄(가르칠 때 곧게 빠진 줄)을 따라, 없으면 지금 방향으로 곧게
  start_lane(se2_compose(start_goal_ ? *start_goal_ : pose(), se2(d, 0, 0)), true, 0.0, 1.3, 6.0, std::nullopt, c_.speed_far);
  s_ = S::ToMid;
}

// 보이면 그대로 들어가기 (D120): 모은 사진으로 줄(최종 자리)을 정하고 → 옆이 작으면 안 서고 절반 속도로 들어감
void DockMachine::approach_decide()
{
  double sx = 0, sy = 0;
  for (const auto & s : lane_seen()) {
    const SE2 g = goal_from_marker(s.second, s.first, p_.final_rec, c_.cam, cam_q_);
    sx += std::cos(g.th);
    sy += std::sin(g.th);
  }
  const double th = std::atan2(sy, sx);           // 방향 = 모은 사진 평균 (들어가는 중엔 고정, D118)
  const auto last = lane_seen().back();
  const SE2 g = goal_from_marker_th(last.second, last.first, p_.final_rec, c_.cam, cam_q_, th);
  const SE2 p = pose();
  const auto o = lane_offset(p, g);
  // 줄 치우침 배우기: 예상한 최종 자리(천장+치우침)와 마커로 본 최종 자리의 옆 차이
  const double d = lane_offset(g, pred_)[1];
  bias_ = std::max(-0.1, std::min(0.1, bias_ + 0.6 * d));
  bias_out_ = bias_;
  if (!cur_.has_mid_first) {
    cur_.has_mid_first = true;
    cur_.mid_along_mm = -(o[0] - p_.s_mid) * 1000;
    cur_.mid_lat_mm = o[1] * 1000;
    cur_.mid_yaw_deg = deg(o[2]);
  }
  const bool go = std::fabs(o[1]) <= p_.live_max_lat && std::fabs(o[2]) <= rad(p_.live_max_yaw_deg);
  say("👀", fmt("3/5 id10 보임 (최종까지 %.0f cm): 옆 %+.1f mm, 방향 %+.2f° (예상 줄과 %+.1f mm → 치우침 %+.1f mm)%s", o[0] * 100,
    o[1] * 1000, deg(o[2]), d * 1000, bias_ * 1000, go ? "" : " → 옆이 커서 서서 고침"));
  if (!go) {
    stop_wheels();
    start_mid();
    return;
  }
  ++entry_;
  cur_.entries = entry_;
  say("🎯", fmt("4/5 멈추지 않고 속도 절반으로 그대로 들어감 %.0f cm (마커 위치를 보며)", o[0] * 100));
  const auto keep = lane_carry();
  start_lane(g, true, 0.0, 1.3, p_.live_steer, p_.final_rec, c_.speed_enter, p_.live_k_lat);
  lane_restore(keep);                            // 이어서 (안 서고 부드럽게 줄임)
  s_ = S::Enter;
}

void DockMachine::start_mid()
{
  ++entry_;
  cur_.entries = entry_;
  k_ = 0;
  mid_next();
}

void DockMachine::mid_next()
{
  ++k_;
  if (k_ <= 4) {
    start_measure("table", p_.table_frames, 3.0, p_.table_settle);
    s_ = S::MidMeasure;
    return;
  }
  // 4번 고쳐도 딱 안 맞음: 옆이 한도 두 배 안이면 그대로 들어감 (파이썬 settle_mid 와 같음)
  const auto m = mid_check(pose(), final_from_mid(final_, -p_.s_mid));
  if (std::fabs(m.lat) <= 2 * p_.mid_tol_lat) {
    say("⚠️", fmt("중간점이 4번에도 딱 안 맞음 (옆 %+.1f mm) → 그대로 들어감", m.lat * 1000));
    start_enter();
    return;
  }
  say("⚠️", "중간점에서 줄을 못 맞춤");
  end_run(false, "중간점에서 줄을 못 맞춤");
}

void DockMachine::calib_next()
{
  const double th = rad(p_.calib_turn_deg);
  const double off[4] = {th, 0.0, -th, 0.0};
  if (calib_step_ <= 4) {
    calib_meas_ = false;
    start_turn(wrap(calib_target_ + off[calib_step_ - 1]));
    s_ = S::Calib;
    return;
  }
  // 최소제곱: 실제 = k × odom
  double so = 0, sr = 0;
  for (const auto & q : calib_pairs_) {so += q[0] * q[0]; sr += q[0] * q[1];}
  const double k = so > 0 ? sr / so : 1.0;
  std::string each;
  for (const auto & q : calib_pairs_) {each += fmt(" %+.2f→%+.2f°", deg(q[0]), deg(q[1]));}
  if (calib_pairs_.size() < 4 || k < 0.6 || k > 1.8) {
    say("⚠️", fmt("회전 보정 이상함 (×%.3f,%s) → 안 씀 (마커·카메라 확인)", k, each.c_str()));
  } else {
    // odom 그대로 대비 비율이라, 이미 보정값을 주고 쟀어도 이 값이 바로 '전체' 보정값
    calib_k_ = k;
    say("🔧", fmt("회전 보정: 실제 = ×%.3f odom (odom→실제:%s) → 이번 판부터 씀, 파일로 남김", k, each.c_str()));
    c_.yaw_scale = k;
  }
  mid_next();
}

void DockMachine::start_enter()
{
  say("🎯", fmt("4/5 줄 따라 거의 직진으로 %.0f cm (최대 %.0f° 기울임)", p_.s_mid * 100, p_.entry_steer));
  start_lane(final_, true, 0.0, 1.3, p_.entry_steer, p_.final_rec, c_.speed_enter);
  s_ = S::Enter;
}

void DockMachine::finish_along()
{
  if (std::fabs(fx_) > p_.tol_along) {         // 앞뒤 넉넉히 (D119): 한도 안이면 안 움직임
    // 몇 mm 앞뒤만: 기울임 0 = 방향 그대로 (D111). 3° 기울임으로 가면 옆 4 mm 를 쫓아 짧은 거리에 몸만 돌아
    // 멈춤 (12-15 17:08 실기: 확인에서 +1.30°, 라이다 +1.50°). 몇 mm 로는 옆을 못 고침
    start_lane(fin_, fx_ > 0, 0.0, 1.3, 0.0);
    s_ = S::FinishAlong;
    return;
  }
  start_verify();
}

void DockMachine::start_verify()
{
  start_measure("table", p_.table_frames, 3.0, p_.table_settle);
  s_ = S::Verify;
}

void DockMachine::end_run(bool ok, const std::string & why)
{
  run_open_ = false;
  cur_.ok = ok;
  cur_.why = why;
  pending_.push_back(cur_);
  all_.push_back(cur_);
  // 목표 밖이지만 위치는 잼 (has_final) → 반복 측정이면 기록만 하고 다음 판 (D111). 마커를 못 봤으면 위치를 몰라 멈춤
  const bool go_on = !ok && p_.keep_going && cur_.has_final && run_ < p_.repeat;
  if (!ok && !go_on) {
    summary();
    finish(false, why.empty() ? "목표 밖" : why);
    return;
  }
  if (go_on) {say("➡️", "목표 밖이지만 자리는 잼 → 기록하고 다음 판 계속 (keep_going)");}
  if (run_ < p_.repeat) {
    if (!arm_ok_now_) {
      say("⛔", fmt("팔이 idle 이 아님 (%s) → 반복 멈춤", arm_text_.c_str()));
      summary();
      finish(false, "팔이 idle 이 아님");
      return;
    }
    s_ = S::Undock;
    say("⬅️", fmt("시작점으로 곧게 빠짐 (%.0f cm)", p_.s_start * 100));
    start_lane(fin_, false, p_.s_start, 1.3, 6.0, std::nullopt, c_.speed_far);
    return;
  }
  summary();
  s_ = S::Done;
  const bool all_ok = std::all_of(all_.begin(), all_.end(), [](const RunResult & r) {return r.ok;});
  finish(all_ok, all_ok ? "" : "목표 밖인 판이 있음");
}

void DockMachine::summary()
{
  std::vector<const RunResult *> f;
  for (const auto & r : all_) {if (r.has_final) {f.push_back(&r);}}
  if (f.size() < 2) {return;}
  auto stat = [&](auto get) {
      double m = 0, mx = 0;
      for (auto * r : f) {m += get(*r); mx = std::max(mx, std::fabs(get(*r)));}
      m /= static_cast<double>(f.size());
      double s = 0;
      for (auto * r : f) {s += (get(*r) - m) * (get(*r) - m);}
      s = std::sqrt(s / static_cast<double>(f.size() - 1));
      return fmt("평균 %+.1f·퍼짐(표준편차) %.1f·최대 %.1f", m, s, mx);
    };
  const auto n_ok = std::count_if(f.begin(), f.end(), [](const RunResult * r) {return r->ok;});
  say("📊", fmt("%zu판 (목표 안 %ld판) — 앞뒤 mm %s / 옆 mm %s / 각도° %s", f.size(), static_cast<long>(n_ok),
    stat([](const RunResult & r) {return r.along_mm;}).c_str(), stat([](const RunResult & r) {return r.lat_mm;}).c_str(),
    stat([](const RunResult & r) {return r.yaw_deg;}).c_str()));
  std::vector<const RunResult *> l;
  for (auto * r : f) {if (r->has_lidar && r->lidar_ok) {l.push_back(r);}}
  if (l.size() >= 2) {
    f = l;
    say("🛰️", fmt("라이다 %zu판 — 앞뒤 mm %s / 옆 mm %s / 각도° %s", l.size(),
      stat([](const RunResult & r) {return r.lidar_along_mm;}).c_str(),
      stat([](const RunResult & r) {return r.lidar_lat_mm;}).c_str(),
      stat([](const RunResult & r) {return r.lidar_yaw_deg;}).c_str()));
    say("🔍", fmt("카메라 − 라이다 — 앞뒤 mm %s / 옆 mm %s / 각도° %s",
      stat([](const RunResult & r) {return r.along_mm - r.lidar_along_mm;}).c_str(),
      stat([](const RunResult & r) {return r.lat_mm - r.lidar_lat_mm;}).c_str(),
      stat([](const RunResult & r) {return r.yaw_deg - r.lidar_yaw_deg;}).c_str()));
  }
}

void DockMachine::tick(const Input & in)
{
  switch (s_) {
    case S::Ready:
      if (!ready_check(in)) {return;}
      begin_run();
      return;
    case S::Align:
      if (!in.align_result) {return;}
      stage_.clear();
      if (!in.align_result->first) {
        const std::string why = fmt("천장 정렬 실패 (error %d)", in.align_result->second);
        say("⚠️", why + ": 천장 마커가 보이는지");
        end_run(false, why);
        return;
      }
      start_to_mid();
      return;
    case S::AlignMeasure: {
      if (!measure_result()) {
        say("⚠️", "천장 마커가 안 보임 (시작점 근처에서 천장 id0 이 보이게)");
        end_run(false, "천장 마커가 안 보임");
        return;
      }
      const SE2 p = pose();
      const SE2 goal = held_goal(p, *measure_result(), p_.start_ceiling, ceil_th_);
      start_goal_ = goal;
      const auto o = lane_offset(p, goal);
      if (p_.smooth_approach) {                  // 한 번에 들어가기 (D121): 방향이 크게 틀렸을 때만 제자리 회전, 나머진 가는 길이 맞춤
        // 먼저 시작점으로 (D127): 시작점에서 멀면 (Nav2 도착 오차) 그 자리에서 바로 들어가지 않음
        const double ahead = -o[0];              // + = 시작점보다 테이블 쪽
        if (std::hypot(o[0], o[1]) > p_.stage_max) {
          say("⛔", fmt("1/5 시작점에서: 앞뒤 %+.1f cm, 옆 %+.1f cm → 시작점에서 너무 멂 (%.1f m 넘음, Nav2 도착 자리 확인)",
            ahead * 100, o[1] * 100, p_.stage_max));
          end_run(false, "시작점에서 너무 멂");
          return;
        }
        const double behind_tol = p_.stop_at_start ? p_.stage_ahead : p_.stage_behind;   // 시작점까지만이면 뒤도 5 cm
        if (ahead > p_.stage_ahead || -ahead > behind_tol || std::fabs(o[1]) > p_.stage_lat) {
          say("📏", fmt("1/5 시작점에서: 앞뒤 %+.1f cm, 옆 %+.1f cm, 방향 %+.1f° → 먼저 시작점으로%s", ahead * 100, o[1] * 100,
            deg(o[2]), ahead > p_.stage_ahead ? " (테이블 쪽이라 똑바로 뒤로 먼저)" : ""));
          if (stage_try_ >= p_.stage_tries) {
            end_run(false, fmt("시작점에 못 맞춤 (%d번)", p_.stage_tries));
            return;
          }
          ++stage_try_;
          stage_step_ = 0;
          s_ = S::Stage;
          return;
        }
        const bool turn = std::fabs(o[2]) > rad(p_.smooth_turn_deg) && align_try_ < 1;
        say("📏", fmt("1/5 시작점에서: 앞뒤 %+.1f cm, 옆 %+.1f cm, 방향 %+.1f°%s", -o[0] * 100, o[1] * 100, deg(o[2]),
          turn ? " → 방향이 커서 한 번 돌고 다시 잼" : ""));
        if (turn) {
          ++align_try_;
          start_turn(goal.th);
          s_ = S::AlignMove;
          align_turn_ = false;
          align_side_ = false;
          align_along_ = false;
          align_step_ = 3;
          return;
        }
        if (p_.stop_at_start) {                  // 시작점에서 서기 (D127): go_area 자리 저장용 — 들어가지 않고 성공으로 끝
          say("🅿", fmt("시작점에 섬 (앞뒤 %+.1f cm, 옆 %+.1f cm, 방향 %+.1f°) → 들어가지 않고 끝 (stop_at_start)",
            ahead * 100, o[1] * 100, deg(o[2])));
          finish(true, "");
          return;
        }
        start_to_mid();
        return;
      }
      // 천장은 방향(과 아주 큰 옆)만 (D119): 앞뒤는 3.7 m 천장 잡음으로 cm 씩 왔다 갔다 하다 3번 실패 (19:46 실기 −7.6 → +7.5 → −8.1 → +14.7 cm).
      // 앞뒤는 중간점까지 가는 줄·id10 찾기·중간점 재기(mm)가 맞춤
      const bool near = std::fabs(o[1]) <= p_.align_tol_lat &&
        std::fabs(o[2]) <= rad(p_.align_tol_yaw_deg);
      say("📏", fmt("1/5 시작점에서: 앞뒤 %+.1f cm, 옆 %+.1f cm, 방향 %+.1f°%s", -o[0] * 100, o[1] * 100, deg(o[2]),
        near ? " → 그대로 (가까움)" : ""));
      if (near) {
        start_to_mid();
        return;
      }
      if (align_try_ >= p_.align_tries) {
        if (std::fabs(o[1]) <= 2 * p_.align_tol_lat && std::fabs(o[2]) <= rad(2 * p_.align_tol_yaw_deg))
        {
          say("⚠️", "천장 정렬이 딱 안 맞음 → 그대로 (중간점에서 다시 맞춤)");
          start_to_mid();
          return;
        }
        end_run(false, fmt("천장 정렬 실패 (%d번)", p_.align_tries));
        return;
      }
      ++align_try_;
      // 할 일: 방향(제자리) → 옆이 크면 줄 따라 빠졌다 다시. 앞뒤는 안 함 (D119) — 중간점까지 가는 줄이 천장으로 잰 시작점 기준
      // 절대 목표라서 멀리 있으면 그만큼 더 감 (−53 cm 면 83 cm)
      align_turn_ = std::fabs(o[2]) > rad(p_.align_tol_yaw_deg);
      align_side_ = std::fabs(o[1]) > p_.align_tol_lat;
      align_along_ = false;
      align_fwd_ = o[0] > 0;
      align_step_ = 0;
      s_ = S::AlignMove;
      return;
    }
    case S::AlignMove: {
      const SE2 & g = *start_goal_;
      if (align_step_ == 0) {
        align_step_ = 1;
        if (align_turn_) {
          start_turn(g.th);
          return;
        }
      }
      if (align_step_ == 1) {
        align_step_ = 2;
        if (align_side_) {
          const double remain = lane_offset(pose(), g)[0];
          if (remain < p_.align_side_back) {
            start_lane(g, false, p_.align_side_back, 1.3, 6.0, std::nullopt, c_.speed_far);
            return;
          }
        } else if (align_along_) {
          start_lane(g, align_fwd_, 0.0, 1.3, 6.0, std::nullopt, c_.speed_far);
          return;
        }
      }
      if (align_step_ == 2) {
        align_step_ = 3;
        if (align_side_) {
          start_lane(g, true, 0.0, 1.3, 6.0, std::nullopt, c_.speed_far);
          return;
        }
      }
      if (p_.smooth_approach) {ceil_th_.clear();}   // 크게 돈 뒤엔 돌기 전 방향을 버림 (D127)
      start_measure("ceiling", p_.smooth_approach ? p_.ceil_frames : 15, p_.smooth_approach ? 5.0 : 3.0);
      s_ = S::AlignMeasure;
      return;
    }
    case S::UndockMeasure: {
      if (!measure_result()) {                  // 최종 자리가 아님 → 천장으로 먼저 시작점으로
        say("🔎", "id10 이 안 보임 (최종 자리 아님) → 천장으로 시작점 찾기");
        align_try_ = 0;
        stage_try_ = 0;
        start_measure("ceiling", p_.ceil_frames, 5.0);
        s_ = S::AlignMeasure;
        return;
      }
      const SE2 p = pose();
      fin_ = goal_from_marker(p, *measure_result(), p_.final_rec, c_.cam, cam_q_);
      const auto o = lane_offset(p, fin_);
      say("📏", fmt("최종 자리에서: 앞뒤 %+.1f mm, 옆 %+.1f mm, 각도 %+.2f° → 이 줄 따라 똑바로 %.1f cm 뒤로 (천천히)",
        -o[0] * 1000, o[1] * 1000, deg(o[2]), p_.s_start * 100));
      start_lane(fin_, false, p_.s_start, 1.3, 6.0, std::nullopt, c_.speed_enter);
      s_ = S::UndockBack;
      return;
    }
    case S::UndockBack:
      start_measure("ceiling", p_.ceil_frames, 5.0);
      s_ = S::UndockCeil;
      return;
    case S::UndockCeil: {
      if (!measure_result()) {
        say("⛔", "시작점에서 천장 id0 이 안 보임 → 저장하지 말 것 (천장 마커·조명 확인)");
        finish(false, "시작점에서 천장 id0 이 안 보임");
        return;
      }
      const SE2 p = pose();
      const auto o = lane_offset(p, held_goal(p, *measure_result(), p_.start_ceiling, ceil_th_));
      say("🅿", fmt("시작점에 섬 (천장 id0 으로 확인: 앞뒤 %+.1f cm, 옆 %+.1f cm, 방향 %+.1f°) → 이 자리를 저장", -o[0] * 100,
        o[1] * 100, deg(o[2])));
      finish(true, "");
      return;
    }
    case S::Stage: {
      // 먼저 시작점으로 (D127): ① 시작점보다 앞(테이블 쪽)이거나 바로 뒤면 몸 방향 그대로 똑바로 stage_back 뒤까지
      // ② 시작점을 향해 돌고 → 곧게 → 줄 방향으로 돎 (D112 go_to 와 같음, 시작점 뒤라 테이블에서 떨어져 돎) ③ 천장 다시 재기
      const SE2 & g = *start_goal_;
      const SE2 p = pose();
      const auto o = lane_offset(p, g);          // o[0] + = 시작점 뒤
      if (stage_step_ == 0) {
        stage_step_ = 1;
        if (o[0] < 0.6 * p_.stage_back) {
          say("↩", fmt("똑바로 뒤로 %.0f cm (시작점 %.0f cm 뒤까지)", (p_.stage_back - o[0]) * 100, p_.stage_back * 100));
          start_lane(p, false, p_.stage_back - o[0], 1.6, 0.0, std::nullopt, c_.speed_enter);   // 테이블 밑일 수 있어 천천히 (들어가는 속도)
          return;
        }
      }
      if (stage_step_ == 1) {
        if (std::fabs(o[1]) > 0.5 * p_.stage_lat || o[0] > (p_.stop_at_start ? p_.stage_ahead : p_.stage_behind)) {
          stage_h_ = std::atan2(g.y - p.y, g.x - p.x);
          stage_step_ = 2;
          start_turn(stage_h_);
          return;
        }
        stage_step_ = 3;
      }
      if (stage_step_ == 2) {
        stage_step_ = 3;
        start_lane(se2(g.x, g.y, stage_h_), true, 0.0, 1.6, 0.0, std::nullopt, c_.speed_far);
        return;
      }
      if (stage_step_ == 3) {
        stage_step_ = 4;
        if (std::fabs(wrap(p.th - g.th)) > rad(0.5)) {
          start_turn(g.th);
          return;
        }
      }
      // 움직이기 전(크게 틀어진 채) 잰 천장 방향은 버림 (D127, 12-16 14:01 실기: +19.6° 틀어진 채 잰 방향이 평균에 섞여
      // 옆 −31.8 → +17.7 cm 로 넘어가고 들어가다 끝에서 id10 놓침). 줄 방향으로 선 뒤 잰 것만으로 방향 고정 + 돈 만큼 쌓인 odom 오차도 끊음
      ceil_th_.clear();
      start_measure("ceiling", p_.ceil_frames, 5.0);
      s_ = S::AlignMeasure;
      return;
    }
    case S::ToMid:
      if (lane_until() > 0 && static_cast<int>(lane_seen().size()) >= lane_until()) {
        approach_decide();
        return;
      }
      if (last_table_t_ && now_ - *last_table_t_ <= 0.5) {
        start_mid();
        return;
      }
      say("🔎", "id10 이 아직 안 보임 → 15 cm 까지 천천히 더");
      seek_ = ForwardGate(5, 0.15);
      seek_p0_ = pose();
      s_ = S::Seek;
      return;
    case S::Seek: {
      const std::string st = seek_.update(now_, last_table_t_, hyp(pose(), seek_p0_));
      if (st == "go") {
        drive(0.02, 0.0);
        return;
      }
      stop_wheels();
      if (st != "found") {
        say("⚠️", "중간점 근처에서 id10 이 안 잡힘");
        end_run(false, "중간점 근처에서 id10 이 안 잡힘");
        return;
      }
      start_mid();
      return;
    }
    case S::MidMeasure: {
      if (!measure_result()) {
        say("⚠️", "중간점에서 id10 이 안 보임");
        say("⚠️", "중간점에서 줄을 못 맞춤");
        end_run(false, "중간점에서 줄을 못 맞춤");
        return;
      }
      const SE2 p = pose();
      const SE2 mid_goal = held_goal(p, *measure_result(), p_.mid_rec, mid_th_);
      final_ = final_from_mid(mid_goal, p_.s_mid);
      const auto mc = mid_check(p, mid_goal, p_.mid_tol_lat, p_.mid_tol_along, p_.mid_tol_yaw_deg);
      if (!cur_.has_mid_first) {
        cur_.has_mid_first = true;
        cur_.mid_along_mm = -mc.remain * 1000;
        cur_.mid_lat_mm = mc.lat * 1000;
        cur_.mid_yaw_deg = deg(mc.dth);
      }
      const char * what = mc.kind == "side" ? (std::fabs(mc.lat) > p_.side_pivot_lat ? " → 옆: 빠졌다가 돌아 곧게 (큼)" : " → 옆: 뒤로 틀며 빠졌다 줄 따라 (이어진 곡선)") : mc.kind == "turn" ? " → 방향만" :
        mc.kind == "along" ? " → 앞뒤만" : "";
      say("📏", fmt("3/5 중간점 재기 (%d): 앞뒤 %+.1f cm, 옆 %+.1f mm, 방향 %+.2f°%s", k_, -mc.remain * 100, mc.lat * 1000,
        deg(mc.dth), what));
      if (p_.calib_turn_deg > 0 && !calib_k_ && calib_step_ == 0) {      // 회전 보정 재기 (D113): 첫 중간점에서 한 번
        calib_raw0_ = raw_pose().th;
        calib_g0_ = goal_from_marker(raw_pose(), *measure_result(), p_.mid_rec, c_.cam, cam_q_).th;
        calib_target_ = pose().th;
        calib_pairs_.clear();
        calib_step_ = 1;
        say("🔧", fmt("회전 보정 재기: 멈춘 채 id10 을 보며 +%.0f° → 0 → −%.0f° → 0 (odom 이 말한 각 vs 마커로 본 실제 각)",
          p_.calib_turn_deg, p_.calib_turn_deg));
        calib_next();
        return;
      }
      if (mc.kind == "ok") {
        start_enter();
        return;
      }
      ++cur_.mid_fixes;
      fix_kind_ = mc.kind;
      fix_step_ = 0;
      s_ = S::MidFix;
      if (mc.kind == "side") {
        // 측정이 크게 나오는 만큼 덜 옮김: 줄을 로봇 쪽으로 (1 − side_gain)·옆 만큼 당김
        side_goal_ = se2_compose(final_, se2(0.0, (1.0 - p_.side_gain) * mc.lat, 0.0));
        side_pivot_ = std::fabs(mc.lat) > p_.side_pivot_lat;
        if (side_pivot_) {
          start_lane(final_, false, p_.s_mid + p_.side_back, 1.3, 6.0, std::nullopt, c_.speed_far);
        } else {     // 뒤로 가며 줄 쪽으로 틀기 (S자 반쪽)
          start_lane(side_goal_, false, p_.s_mid + p_.side_back, 1.3, p_.side_steer, std::nullopt, c_.speed_far, p_.side_k_lat);
        }
      } else if (mc.kind == "turn") {
        start_turn(final_.th);
      } else {
        const double remain = lane_offset(p, final_)[0];
        if (std::fabs(remain - p_.s_mid) > 0.002) {start_lane(final_, remain > p_.s_mid, p_.s_mid);}
      }
      return;
    }
    case S::Calib: {
      if (!calib_meas_) {                         // 다 돌았음 → 멈춘 채 재기
        calib_meas_ = true;
        start_measure("table", 15, 3.0);
        return;
      }
      if (!measure_result()) {
        say("⚠️", "회전 보정 중 id10 이 안 보임 → 보정 없이 계속");
        calib_step_ = 99;
        mid_next();
        return;
      }
      const SE2 rp = raw_pose();
      const double g = goal_from_marker(rp, *measure_result(), p_.mid_rec, c_.cam, cam_q_).th;
      const double d_raw = wrap(rp.th - calib_raw0_);
      const double d_real = d_raw - wrap(g - calib_g0_);      // 마커로 본 실제 회전 (가르친 자리 방향은 그대로라)
      calib_pairs_.push_back({d_raw, d_real});
      calib_raw0_ = rp.th;
      calib_g0_ = g;
      ++calib_step_;
      calib_next();
      return;
    }
    case S::MidFix:
      // 옆 고치기 (D112, 핑키 ros-repo-2 corridor.match 의 go_to): 줄 따라 빠진 자리에서 중간점을 향해 돌고 → 곧게 →
      // 줄 방향으로 돎. 한 번에 다 고침 (예전: 6° 기울여 다시 오기 = 한 번에 절반쯤 → 2~3번 들락날락, 17:40 실기 +45.9 → +6.3 → +3.2 mm).
      // 빠진 뒤라 도는 각이 작음 (옆 5 cm 면 14°). 중간점 측정(mm)은 천장(cm)과 달리 잡음이 작아 쫓아가도 됨
      if (fix_kind_ == "side" && !side_pivot_ && fix_step_ == 0) {   // 앞으로 줄 따라 중간점까지 (S자 나머지 반쪽)
        fix_step_ = 3;
        start_lane(side_goal_, true, p_.s_mid, 1.3, p_.side_steer, std::nullopt, c_.speed_far, p_.side_k_lat);
        return;
      }
      if (fix_kind_ == "side" && side_pivot_ && fix_step_ < 3) {
        const SE2 mid = final_from_mid(side_goal_, -p_.s_mid);
        if (fix_step_ == 0) {
          const SE2 p = pose();
          side_h_ = std::atan2(mid.y - p.y, mid.x - p.x);
          fix_step_ = 1;
          start_turn(side_h_);
          return;
        }
        if (fix_step_ == 1) {
          fix_step_ = 2;
          start_lane(se2(mid.x, mid.y, side_h_), true, 0.0, 1.3, 0.0, std::nullopt, c_.speed_far);
          return;
        }
        fix_step_ = 3;
        start_turn(side_goal_.th);
        return;
      }
      mid_next();
      return;
    case S::Enter:
      if (lane_blind()) {                         // 한 번에 들어가다 id10 을 못 본 채 예전 중간점 → 예전처럼 천천히 찾기
        say("🔎", "id10 이 아직 안 보임 → 서서 찾기 (예전 방식)");
        s_ = S::ToMid;
        return;
      }
      if (p_.smooth_approach && lane_seen_n() > 0) {
        say("👀", fmt("들어가며 id10 %d장 봄", lane_seen_n()));
      }
      final_ = lane_goal();
      start_measure("table", p_.table_frames, 3.0, p_.table_settle);
      s_ = S::FinMeasure;
      return;
    case S::FinMeasure: {
      if (!measure_result()) {
        say("⚠️", "최종에서 id10 이 안 보임");
        end_run(false, "최종에서 id10 이 안 보임");
        return;
      }
      const SE2 p = pose();
      fin_ = goal_from_marker(p, *measure_result(), p_.final_rec, c_.cam, cam_q_);
      const auto o = lane_offset(p, fin_);
      fx_ = o[0];
      if (p_.smooth_approach && start_goal_) {   // 줄 치우침 배우기 (D122): 테이블 밑에선 옆을 안 고치니 최종 옆 = 줄이 어긋난 만큼 → 다음 판 줄을 반대로 bias_gain(30%, D123)
        bias_ = std::max(-0.1, std::min(0.1, bias_ - p_.bias_gain * o[1]));
        bias_out_ = bias_;
      }
      // 옆이 맞으면 각도는 fin_turn_max°(5) 까지 제자리에서 마무리 (D118: 3° 라 3.1~4.1° 에서 중간점까지 다시 나감 — 사용자 '각도 충분한데 다시 나감')
      if ((std::fabs(o[1]) <= p_.tol_xy && std::fabs(o[2]) <= rad(p_.fin_turn_max_deg)) || entry_ == 3) {
        if (std::fabs(o[2]) > rad(p_.smooth_approach ? p_.finish_turn_min_deg : 0.5)) {   // 작은 각만 (D121: 0.7° 넘을 때만)
          start_turn(fin_.th);
          s_ = S::FinishTurn;
          return;
        }
        finish_along();
        return;
      }
      if (p_.smooth_approach) {                  // 실패할 때만: 시작점으로 곧게 빠져 처음부터 (Nav2 재시도)
        if (entry_ >= p_.smooth_tries) {
          say("⚠️", fmt("최종 옆 %+.1f cm·%+.1f° → %d번 해도 안 맞음", o[1] * 100, deg(o[2]), entry_));
          start_verify();
          return;
        }
        say("↩️", fmt("최종 옆 %+.1f cm·%+.1f° → 시작점으로 곧게 빠져 처음부터 다시", o[1] * 100, deg(o[2])));
        start_lane(fin_, false, p_.s_start, 1.3, 6.0, std::nullopt, c_.speed_far);
        s_ = S::RetryBack;
        return;
      }
      say("↩️", fmt("최종 옆 %+.1f cm·%+.1f° → 중간점으로 곧게 빠졌다 다시", o[1] * 100, deg(o[2])));
      start_lane(fin_, false, p_.s_mid, 1.3, 6.0, std::nullopt, c_.speed_far);
      s_ = S::Retreat;
      return;
    }
    case S::Retreat:
      start_mid();
      return;
    case S::RetryBack:
      align_try_ = 0;
      stage_try_ = 0;
      start_measure("ceiling", p_.ceil_frames, 5.0);
      s_ = S::AlignMeasure;
      return;
    case S::FinishTurn:
      finish_along();
      return;
    case S::FinishAlong:
      start_verify();
      return;
    case S::Verify: {
      if (!measure_result()) {
        say("⚠️", "확인 실패: id10 이 안 보임");
        end_run(false, "확인 실패: id10 이 안 보임");
        return;
      }
      const SE2 p = pose();
      fin_ = goal_from_marker(p, *measure_result(), p_.final_rec, c_.cam, cam_q_);
      const auto o = lane_offset(p, fin_);
      const bool good = std::fabs(o[0]) <= p_.tol_along && std::fabs(o[1]) <= p_.tol_xy &&
        std::fabs(o[2]) <= rad(p_.tol_yaw_deg);
      cur_.has_final = true;
      cur_.along_mm = -o[0] * 1000;
      cur_.lat_mm = o[1] * 1000;
      cur_.yaw_deg = deg(o[2]);
      cur_.sec = now_ - t_run0_;
      say(good ? "✅" : "⚠️", fmt("5/5 도킹 끝 %.0f초 · 가르친 자리에서: 앞뒤 %+.1f mm, 옆 %+.1f mm, 각도 %+.2f° "
        "(목표 앞뒤 ±%.0f·옆 ±%.0f mm·±%.0f°, 다시 들어감 %d번)", cur_.sec, cur_.along_mm, cur_.lat_mm, cur_.yaw_deg,
        p_.tol_along * 1000, p_.tol_xy * 1000, p_.tol_yaw_deg, cur_.entries - 1));
      if (!has_lidar_ref_) {
        end_run(good, "");
        return;
      }
      verify_good_ = good;                        // 라이다는 재기만 (도킹 판단은 카메라 그대로)
      start_scans(p_.lidar_secs);
      s_ = S::VerifyLidar;
      return;
    }
    case S::VerifyLidar: {
      const IcpResult r = icp(scan_points(), lidar_ref_, p_.scan);
      cur_.has_lidar = r.has_pose;
      cur_.lidar_ok = r.ok;
      cur_.lidar_why = r.why;
      if (!r.has_pose) {
        say("🛰️", "라이다 비교 못 함: " + r.why);
      } else {
        cur_.lidar_along_mm = r.x * 1000;
        cur_.lidar_lat_mm = r.y * 1000;
        cur_.lidar_yaw_deg = deg(r.th);
        cur_.lidar_inlier = r.inlier;
        cur_.lidar_rms_mm = r.rms * 1000;
        say("🛰️", fmt("라이다(바깥 측정): 앞뒤 %+.1f mm, 옆 %+.1f mm, 각도 %+.2f° (겹침 %.0f%%, 오차 %.1f mm) · "
          "카메라와 차이 앞뒤 %+.1f·옆 %+.1f mm·%+.2f°%s", cur_.lidar_along_mm, cur_.lidar_lat_mm, cur_.lidar_yaw_deg,
          r.inlier * 100, r.rms * 1000, cur_.along_mm - cur_.lidar_along_mm, cur_.lat_mm - cur_.lidar_lat_mm,
          cur_.yaw_deg - cur_.lidar_yaw_deg, r.ok ? "" : (" → 못 믿음: " + r.why).c_str()));
      }
      end_run(verify_good_, "");
      return;
    }
    case S::Undock:
      pause_until_ = now_ + 1.0;
      s_ = S::Pause;
      return;
    case S::Pause:
      if (now_ >= pause_until_) {begin_run();}
      return;
    case S::Done:
      return;
  }
}

}  // namespace mobile_robot_docking
