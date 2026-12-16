#include "assembly_robot_arm/arm_io.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <future>
#include <stdexcept>

namespace arm_core
{

using namespace std::chrono_literals;
using trajectory_msgs::msg::JointTrajectory;
using trajectory_msgs::msg::JointTrajectoryPoint;

static builtin_interfaces::msg::Duration dur(double t)
{
  builtin_interfaces::msg::Duration d;
  d.sec = static_cast<int32_t>(t);
  d.nanosec = static_cast<uint32_t>(std::fmod(t, 1.0) * 1e9);
  return d;
}

static std::string f1(double v)
{
  char b[32];
  std::snprintf(b, sizeof(b), "%.1f", v);
  return b;
}

ArmIO::ArmIO(const ArmIOOptions & o, Logger log)
: o_(o), log_(std::move(log))
{
  ctx_ = std::make_shared<rclcpp::Context>();
  rclcpp::InitOptions io;
  io.auto_initialize_logging(false);
  io.set_domain_id(static_cast<size_t>(o_.domain));
  ctx_->init(0, nullptr, io);
  rclcpp::NodeOptions no;
  no.context(ctx_);
  node_ = std::make_shared<rclcpp::Node>("assembly_arm_" + o_.key, no);   // 노드 이름은 영문만
  js_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(o_.js_topic, 20,
      [this](const sensor_msgs::msg::JointState & msg) {
        Eigen::Matrix<double, 6, 1> v;
        const auto names = joint_names();
        for (int j = 0; j < 6; ++j) {
          const auto it = std::find(msg.name.begin(), msg.name.end(), names[j]);
          if (it == msg.name.end() || msg.position.size() <= static_cast<size_t>(it - msg.name.begin())) {
            return;
          }
          v(j) = msg.position[it - msg.name.begin()];
        }
        std::lock_guard<std::mutex> lk(m_);
        js_ = v;
      });
  // 다른 누군가(정책·텔레옵)가 팔로워로 명령 → 팔 명령 기준은 측정값으로, 그리퍼는 그 명령값으로
  // (그리퍼 하한 g_floor 는 그대로: 다음 정책 단계가 계속 씀. 그리퍼를 다시 열거나 쥘 때 풂)
  cmd_sub_ = node_->create_subscription<JointTrajectory>(o_.cmd_topic, 20,
      [this](const JointTrajectory & msg) {
        if (msg.points.empty()) {
          return;
        }
        const auto it = std::find(msg.joint_names.begin(), msg.joint_names.end(), kGripJoint);
        std::lock_guard<std::mutex> lk(m_);
        arm_cmd_.reset();
        if (it != msg.joint_names.end()) {
          const size_t k = it - msg.joint_names.begin();
          if (msg.points.back().positions.size() > k) {
            grip_cmd_ = msg.points.back().positions[k];
          }
        }
      });
  ac_ = rclcpp_action::create_client<FJT>(node_, o_.action);
  rclcpp::ExecutorOptions eo;
  eo.context = ctx_;
  exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>(eo);
  exec_->add_node(node_);
  spin_ = std::thread([this] {exec_->spin();});
}

ArmIO::~ArmIO()
{
  exec_->cancel();
  if (spin_.joinable()) {
    spin_.join();
  }
  ctx_->shutdown("arm io closed");
}

std::vector<std::string> ArmIO::joint_names() const
{
  std::vector<std::string> n(kArmJoints.begin(), kArmJoints.end());
  n.push_back(kGripJoint);
  return n;
}

bool ArmIO::has_js() const
{
  std::lock_guard<std::mutex> lk(m_);
  return js_.has_value();
}

std::optional<Vec5> ArmIO::arm_cmd() const
{
  std::lock_guard<std::mutex> lk(m_);
  return arm_cmd_;
}

std::optional<double> ArmIO::grip_cmd() const
{
  std::lock_guard<std::mutex> lk(m_);
  return grip_cmd_;
}

std::optional<double> ArmIO::g_floor() const
{
  std::lock_guard<std::mutex> lk(m_);
  return g_floor_;
}

void ArmIO::set_arm_cmd(const Vec5 & q)
{
  std::lock_guard<std::mutex> lk(m_);
  arm_cmd_ = q;
}

Vec5 ArmIO::wait_js()
{
  const auto t0 = std::chrono::steady_clock::now();
  while (true) {
    {
      std::lock_guard<std::mutex> lk(m_);
      if (js_) {
        return js_->head<5>();
      }
    }
    if (std::chrono::steady_clock::now() - t0 > 5s) {
      throw std::runtime_error(o_.name + ": " + o_.js_topic + " 못 받음 (팔로워 launch, 도메인 " +
              std::to_string(o_.domain) + " 확인)");
    }
    std::this_thread::sleep_for(50ms);
  }
}

double ArmIO::grip_js()
{
  wait_js();
  std::lock_guard<std::mutex> lk(m_);
  return (*js_)(5);
}

void ArmIO::sync()
{
  std::lock_guard<std::mutex> lk(m_);
  arm_cmd_.reset();
}

void ArmIO::cancel()
{
  cancelled_ = true;
  rclcpp_action::ClientGoalHandle<FJT>::SharedPtr gh;
  {
    std::lock_guard<std::mutex> lk(m_);
    gh = active_;
  }
  if (gh) {
    ac_->async_cancel_goal(gh);
  }
}

void ArmIO::run_goal(JointTrajectory traj, const std::string & label, double T)
{
  if (cancelled_) {
    throw std::runtime_error(o_.name + " " + label + ": 정지됨");
  }
  if (!ac_->wait_for_action_server(5s)) {
    throw std::runtime_error(o_.name + ": 액션 서버 " + o_.action + " 없음");
  }
  FJT::Goal goal;
  goal.trajectory = std::move(traj);
  auto fgh = ac_->async_send_goal(goal);
  if (fgh.wait_for(5s) != std::future_status::ready || !fgh.get()) {
    throw std::runtime_error(o_.name + " " + label + ": 궤적 거부됨");
  }
  auto gh = fgh.get();
  {
    std::lock_guard<std::mutex> lk(m_);
    active_ = gh;
  }
  auto fr = ac_->async_get_result(gh);
  fr.wait();
  {
    std::lock_guard<std::mutex> lk(m_);
    active_.reset();
  }
  const auto res = fr.get();
  if (res.code != rclcpp_action::ResultCode::SUCCEEDED) {
    throw std::runtime_error(o_.name + " " + label + ": 궤적 " +
            (res.code == rclcpp_action::ResultCode::CANCELED ? "취소됨" : "실패"));
  }
  if (log_) {
    log_("  ✓ " + o_.name + " " + label + " (" + f1(T) + "s)");
  }
}

void ArmIO::send(std::optional<Vec5> q, std::optional<double> grip, double T, const std::string & label)
{
  const Vec5 cur = wait_js();
  const double gcur = grip_js();
  Vec5 q0;
  double g0;
  {
    std::lock_guard<std::mutex> lk(m_);
    q0 = arm_cmd_ ? *arm_cmd_ : cur;
    g0 = grip_cmd_ ? *grip_cmd_ : gcur;
  }
  const Vec5 q1 = q ? *q : q0;
  double g1 = grip ? *grip : g0;
  if (o_.g_min) {
    g1 = std::max(g1, *o_.g_min);
  }
  const int n = std::max(3, py_round(T / 0.1));
  JointTrajectory traj;
  traj.joint_names = joint_names();
  for (int i = 1; i <= n; ++i) {
    const double x = static_cast<double>(i) / n, u = minjerk(x);
    JointTrajectoryPoint pt;
    const Vec5 qq = q0 + (q1 - q0) * u;
    pt.positions.assign(qq.data(), qq.data() + 5);
    pt.positions.push_back(g0 + (g1 - g0) * u);
    if (o_.smooth) {                     // 속도도 같이 → 점 사이를 곡선으로
      const double du = (30 * x * x - 60 * x * x * x + 30 * x * x * x * x) / T;
      const Vec5 v = (q1 - q0) * du;
      pt.velocities.assign(v.data(), v.data() + 5);
      pt.velocities.push_back((g1 - g0) * du);
    }
    pt.time_from_start = dur(T * i / n);
    traj.points.push_back(pt);
  }
  traj.points.back().velocities.assign(6, 0.0);
  run_goal(traj, label, T);
  std::lock_guard<std::mutex> lk(m_);
  arm_cmd_ = q1;
  grip_cmd_ = g1;
}

void ArmIO::send_points(const Traj & pts, const std::string & label, bool)
{
  if (pts.empty()) {
    return;
  }
  const Vec5 cur = wait_js();
  const double gcur = grip_js();
  Vec5 q_start;
  double g;
  {
    std::lock_guard<std::mutex> lk(m_);
    q_start = arm_cmd_ ? *arm_cmd_ : cur;
    g = grip_cmd_ ? *grip_cmd_ : gcur;
  }
  if (o_.g_min) {
    g = std::max(g, *o_.g_min);
  }
  std::vector<Vec5> Q = {q_start};
  std::vector<double> Ts = {0.0};
  for (const auto & p : pts) {
    Q.push_back(p.q);
    Ts.push_back(Ts.back() + p.dt);
  }
  JointTrajectory traj;
  traj.joint_names = joint_names();
  for (size_t i = 1; i < Q.size(); ++i) {
    JointTrajectoryPoint pt;
    pt.positions.assign(Q[i].data(), Q[i].data() + 5);
    pt.positions.push_back(g);
    if (o_.smooth) {                     // 앞뒤 점 차이로 속도 (마지막 점은 0)
      Vec5 v = Vec5::Zero();
      if (i + 1 < Q.size()) {
        v = (Q[i + 1] - Q[i - 1]) / std::max(Ts[i + 1] - Ts[i - 1], 1e-3);
      }
      pt.velocities.assign(v.data(), v.data() + 5);
      pt.velocities.push_back(0.0);
    }
    pt.time_from_start = dur(Ts[i]);
    traj.points.push_back(pt);
  }
  traj.points.back().velocities.assign(6, 0.0);
  run_goal(traj, label, Ts.back());
  std::lock_guard<std::mutex> lk(m_);
  arm_cmd_ = pts.back().q;
  grip_cmd_ = g;
}

void ArmIO::move(const Vec5 & q, std::optional<double> grip, const std::string & label, std::optional<double> vel)
{
  const Vec5 cur = wait_js();
  const Vec5 q0 = arm_cmd().value_or(cur);
  const double T = std::max(1.0, 1.875 * (q - q0).cwiseAbs().maxCoeff() / vel.value_or(0.6));
  send(q, grip, T, label);
}

void ArmIO::grip(double g, const std::string & label)
{
  {
    std::lock_guard<std::mutex> lk(m_);
    g_floor_.reset();
  }
  send(std::nullopt, g, o_.grip_fast ? 0.45 : 0.8, label);
}

void ArmIO::set_grip_target(double g)
{
  std::lock_guard<std::mutex> lk(m_);
  g_floor_.reset();
  grip_cmd_ = g;
}

double ArmIO::grip_hold(double g_close, double squeeze, const std::string & label)
{
  {
    std::lock_guard<std::mutex> lk(m_);
    g_floor_.reset();
  }
  send(std::nullopt, g_close, o_.grip_fast ? 0.5 : 0.8, label);
  if (o_.grip_fast) {                    // 그리퍼가 멈출 때까지만 기다림 (최대 0.4 s)
    const auto t0 = std::chrono::steady_clock::now();
    double prev = grip_js();
    while (std::chrono::steady_clock::now() - t0 < 400ms) {
      std::this_thread::sleep_for(50ms);
      const double g = grip_js();
      if (std::abs(g - prev) < 0.003) {
        break;
      }
      prev = g;
    }
  } else {
    std::this_thread::sleep_for(300ms);
  }
  const double g_touch = grip_js();
  const double hold = std::max(g_close, g_touch - squeeze);
  char b[160];
  std::snprintf(b, sizeof(b), "%s 힘 줄이기 (닿은 %.3f → 유지 %.3f)", label.c_str(), g_touch, hold);
  send(std::nullopt, hold, o_.grip_fast ? 0.15 : 0.3, b);
  std::lock_guard<std::mutex> lk(m_);
  g_floor_ = hold;
  return g_touch;
}

// ---------------------------------------------------------------- SagArm
SagArm::SagArm(ArmIO & arm, std::function<double(const Vec5 &)> tip_z, const CellConfig & cfg, Logger log)
: arm_(arm), tip_z_(std::move(tip_z)), cfg_(cfg), log_(std::move(log)) {}

void SagArm::begin()
{
  const auto c = arm_.arm_cmd();
  cmd_ = (c ? *c : arm_.wait_js()) - applied_;   // 계획은 보정 안 된 값으로
}

void SagArm::send_points(const Traj & pts, const std::string & label, bool settle)
{
  double T = 0;
  for (const auto & p : pts) {
    T += p.dt;
  }
  const Vec5 b0 = applied_, b1 = cfg_.sag_comp ? bias_ : Vec5::Zero();
  Traj out;
  double t = 0;
  for (const auto & p : pts) {
    t += p.dt;
    out.push_back({p.q + b0 + (b1 - b0) * minjerk(T > 0 ? t / T : 1.0), p.dt});
  }
  arm_.send_points(out, label);
  applied_ = b1;
  const Vec5 q_nom = pts.back().q;
  cmd_ = q_nom;
  std::this_thread::sleep_for(std::chrono::milliseconds(cfg_.grip_fast ? 80 : 150));
  const Vec5 err = q_nom - arm_.wait_js();
  if (log_) {
    char b[200];
    std::snprintf(b, sizeof(b), "      처짐 j2 %+.1f° j3 %+.1f° j4 %+.1f°  끝 높이오차 %+.1f mm", err(1) / kPi * 180,
      err(2) / kPi * 180, err(3) / kPi * 180, (tip_z_(q_nom) - tip_z_(q_nom - err)) * 1000);
    log_(b);
  }
  if (cfg_.sag_comp) {
    bias_ = (bias_ + cfg_.sag_gain * err).cwiseMax(-0.12).cwiseMin(0.12);
    if (settle && err.cwiseAbs().maxCoeff() > 0.3 * kPi / 180) {
      send_points({{q_nom, 0.6}}, label + " (처짐 보정)");
    }
  }
}

void SagArm::move(const Vec5 & q, std::optional<double>, const std::string & label, std::optional<double> vel)
{
  if (!cmd_) {
    begin();
  }
  send_points(joint_minjerk(*cmd_, q, vel.value_or(0.6 * cfg_.ik_fast), 1.0 / cfg_.ik_fast), label);
}

}  // namespace arm_core
