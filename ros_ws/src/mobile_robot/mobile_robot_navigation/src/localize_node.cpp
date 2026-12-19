// localize: 위치(amcl) 다듬기 (D125 파이썬 → 12-17 C++). 2D Pose Estimate 로 대충 찍은 뒤, 제자리 한 바퀴로
// 라이다를 여러 방향에서 보여 amcl 을 모음. amcl 은 움직여야(0.25 m·0.2 rad 마다) 갱신됨 → 서 있으면 안 모임.
//   ros2 run mobile_robot_navigation localize                                   # 25 cm 뒤로 → 모일 때까지 한 바퀴씩 (최대 3바퀴)
//   ros2 run mobile_robot_navigation localize --ros-args -p back:=0.0 -p max_spins:=2
// 모였다 = 흔들림 x·y ±xy_ok(8 cm), 방향 ±yaw_ok(3°) 안 (판단 go_area_core::converged). 못 모이면 종료 코드 1.
// Nav2 behavior_server 의 BackUp·Spin (몸 테두리 충돌 검사) → velocity_smoother → twist_mux. Ctrl+C = 목표 취소 뒤 끝.
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <ctime>
#include <mutex>
#include <future>
#include <optional>
#include <thread>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "mobile_robot_navigation/go_area.hpp"
#include "nav2_msgs/action/back_up.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace ga = mobile_robot_navigation::goarea;
using BackUp = nav2_msgs::action::BackUp;
using Spin = nav2_msgs::action::Spin;
using namespace std::chrono_literals;

namespace
{
std::atomic<bool> g_stop{false};
void on_sigint(int) {g_stop = true;}
void say(const std::string & icon, const std::string & text)
{
  char b[16];
  std::time_t t = std::time(nullptr);
  std::strftime(b, sizeof(b), "%H:%M:%S", std::localtime(&t));
  std::printf("%s %s %s\n", b, icon.c_str(), text.c_str());
  std::fflush(stdout);
}
std::string f1(double v)
{
  char b[32];
  std::snprintf(b, sizeof(b), "%.1f", v);
  return b;
}
}  // namespace

class Localize : public rclcpp::Node
{
public:
  Localize()
  : Node("localize")
  {
    back_ = declare_parameter("back", 0.25);      // 테이블 앞이면 먼저 뒤로 (돌 때 모서리가 안 닿게)
    turns_ = declare_parameter("turns", 1.0);
    max_spins_ = static_cast<int>(declare_parameter("max_spins", 3));
    xy_ok_ = declare_parameter("xy_ok", 0.08) * 100;
    yaw_ok_ = declare_parameter("yaw_ok", 3.0);
    rclcpp::QoS qos(1);
    qos.reliable().transient_local();
    sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("amcl_pose", qos,
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) {
          std::lock_guard<std::mutex> l(mu_);
          pose_ = *m;
        });
    back_ac_ = rclcpp_action::create_client<BackUp>(this, "backup");
    spin_ac_ = rclcpp_action::create_client<Spin>(this, "spin");
  }

  int run()
  {
    auto before = show("📍", "처음", true);
    if (!before) {say("📍", "처음: amcl 값 아직 없음 (서 있으면 안 보냄) → 돌면서 받음");}
    if (back_ > 0) {
      BackUp::Goal g;
      g.target.x = back_;
      g.speed = 0.05;
      g.time_allowance = rclcpp::Duration(15s);
      say("↩", f1(back_ * 100) + " cm 뒤로 (돌 때 앞이 안 닿게)");
      if (!act<BackUp>(back_ac_, g, "BackUp", 20.0)) {return 1;}
    }
    auto after = before;
    for (int i = 1; i <= max_spins_; ++i) {
      Spin::Goal g;
      g.target_yaw = static_cast<float>(2 * M_PI * turns_);
      g.time_allowance = rclcpp::Duration(std::chrono::seconds(static_cast<int>(40 * turns_) + 10));
      say("🔄", "제자리 " + f1(turns_) + "바퀴 (" + std::to_string(i) + "/" + std::to_string(max_spins_) +
        ", 라이다로 사방을 보여 amcl 을 모음)");
      if (!act<Spin>(spin_ac_, g, "Spin", 40 * turns_ + 15)) {return 1;}
      std::this_thread::sleep_for(1s);
      auto prev = after;
      after = show("✅", std::to_string(i) + "바퀴 뒤", false);
      if (!after) {return 1;}
      if (prev) {
        const double dyaw = std::atan2(std::sin(after->yaw - prev->yaw), std::cos(after->yaw - prev->yaw));
        say("📐", "이번에 amcl 이 고친 양: " + f1(std::hypot(after->x - prev->x, after->y - prev->y) * 100) +
          " cm · 방향 " + f1(dyaw * 180 / M_PI) + "°");
      }
      if (ga::converged(after->s, xy_ok_, yaw_ok_)) {
        say("🎯", "모임 (±" + f1(std::max(after->s.x_cm, after->s.y_cm)) + " cm · ±" + f1(after->s.yaw_deg) + "°)");
        return 0;
      }
    }
    say("⛔", std::to_string(max_spins_) + "바퀴 돌아도 안 모임 → RViz 에서 라이다 점이 벽과 맞게 2D Pose Estimate 다시");
    return 1;
  }

private:
  struct Now { ga::Spread s; double x, y, yaw; };
  double back_, turns_, xy_ok_, yaw_ok_;
  int max_spins_;
  std::mutex mu_;
  std::optional<geometry_msgs::msg::PoseWithCovarianceStamped> pose_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_;
  rclcpp_action::Client<BackUp>::SharedPtr back_ac_;
  rclcpp_action::Client<Spin>::SharedPtr spin_ac_;

  std::optional<Now> show(const std::string & icon, const std::string & title, bool quiet)
  {
    std::optional<geometry_msgs::msg::PoseWithCovarianceStamped> m;
    const auto t0 = std::chrono::steady_clock::now();
    while (!g_stop && std::chrono::steady_clock::now() - t0 < 3s) {
      {
        std::lock_guard<std::mutex> l(mu_);
        m = pose_;
      }
      if (m) {break;}
      std::this_thread::sleep_for(100ms);
    }
    if (!m) {
      if (!quiet) {say("⚠️", "amcl_pose 를 못 받음 — Nav2 가 켜져 있고 2D Pose Estimate 를 찍었는지");}
      return std::nullopt;
    }
    const auto & c = m->pose.covariance;
    const auto & p = m->pose.pose;
    Now n{ga::spread_from_cov(c[0], c[7], c[35]), p.position.x, p.position.y,
      std::atan2(2 * p.orientation.w * p.orientation.z, 1 - 2 * p.orientation.z * p.orientation.z)};
    say(icon, title + ": 흔들림 x ±" + f1(n.s.x_cm) + " cm · y ±" + f1(n.s.y_cm) + " cm · 방향 ±" + f1(n.s.yaw_deg) + "°");
    return n;
  }

  template<class A>
  bool act(typename rclcpp_action::Client<A>::SharedPtr ac, const typename A::Goal & g, const std::string & name,
    double timeout)
  {
    if (!ac->wait_for_action_server(5s)) {
      say("⛔", "Nav2 " + name + " 서버 없음 (navigation.launch 의 behavior_server)");
      return false;
    }
    auto gf = ac->async_send_goal(g);
    if (gf.wait_for(5s) != std::future_status::ready || !gf.get()) {
      say("⛔", name + " 거절됨");
      return false;
    }
    auto h = gf.get();
    auto rf = ac->async_get_result(h);
    const auto t0 = std::chrono::steady_clock::now();
    while (rf.wait_for(100ms) != std::future_status::ready) {
      if (g_stop || std::chrono::steady_clock::now() - t0 > std::chrono::duration<double>(timeout)) {
        say("🛑", name + " 취소");
        ac->async_cancel_goal(h).wait_for(3s);
        return false;
      }
    }
    if (rf.get().code != rclcpp_action::ResultCode::SUCCEEDED) {
      say("⛔", name + " 실패 — 주변이 막혔으면 넓은 곳에서");
      return false;
    }
    return true;
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_sigint);
  auto n = std::make_shared<Localize>();
  rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 2);
  ex.add_node(n);
  std::thread spin([&ex]() {ex.spin();});
  const int code = g_stop ? 130 : n->run();
  ex.cancel();
  spin.join();
  rclcpp::shutdown();
  return g_stop ? 130 : code;
}
