// 바퀴 잠금·브레이크·막힘 알림 — wheel_guard.py 를 C++ 로 옮김 (12-10, C++ 전환 ①). 동작·토픽·파라미터 같음.
//
// twist_mux 가 실제로 바퀴 명령을 고르고, 이 노드는 twist_mux 가 못 하는 세 가지를 한다.
// 1) 잠금 만들기: /robot/stop_lock(Bool, latched), /arm/state(String) → 잠금 Bool 3개를 20Hz 로
//      /wheel_lock/stop, /wheel_lock/arm_moving, /wheel_lock/arm_busy
//    twist_mux 잠금은 timeout 이 있어서 이 노드가 죽으면 바퀴가 전부 막힌다 (안전 쪽).
//    /arm/state 가 arm_state_timeout(1초) 넘게 끊기면 팔 잠금 둘 다 켬.
// 2) 브레이크: 잠금이 걸려 '방금까지 통과하던 입력'이 막히는 순간 /cmd_vel_brake(255)로 0 을 0.25초.
// 3) 알림(보고 전용): /cmd_vel_mux/active "통과입력 막힌이유", /robot/event '🚧 바퀴 막힘: …',
//    /cmd_vel 발행자가 0개·2개 이상이면 경고.
// 파라미터: config(기본 = 이 패키지 config/twist_mux.yaml), use_arm(true), arm_state_timeout(1.0)
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "mobile_robot_safety/mux_core.hpp"

namespace mrs = mobile_robot_safety;
using std_msgs::msg::Bool;
using std_msgs::msg::String;
using geometry_msgs::msg::Twist;

namespace
{
std::string json_escape(const std::string & s)
{
  std::string out;
  for (char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      default: out += c;
    }
  }
  return out;
}
}  // namespace

class WheelGuard : public rclcpp::Node
{
public:
  WheelGuard()
  : Node("wheel_guard"), mux_({}, {})
  {
    std::string path = declare_parameter<std::string>("config", "");
    if (path.empty()) {
      path = ament_index_cpp::get_package_share_directory("mobile_robot_safety") + "/config/twist_mux.yaml";
    }
    use_arm_ = declare_parameter<bool>("use_arm", true);
    arm_timeout_ = declare_parameter<double>("arm_state_timeout", 1.0);
    hold_.grace = declare_parameter<double>("arm_grace", 2.0);   // 12-20: 팔 신호 끊김을 이만큼 기다림
    const mrs::Config cfg = mrs::load_config_file(path);
    if (cfg.use_stamped) {
      RCLCPP_ERROR(get_logger(), "%s: use_stamped 가 true → 빅핑키(Twist)와 타입이 안 맞아 바퀴가 안 움직임", path.c_str());
    }
    mux_ = mrs::Mux(cfg.sources, cfg.locks);
    std::map<std::string, std::string> topic;
    for (const auto & e : cfg.sources) {topic[e.name] = e.topic;}
    for (const auto & e : cfg.locks) {topic[e.name] = e.topic;}

    for (const auto & s : cfg.sources) {   // '언제 왔나' + 움직이려는 명령인지 (twist_mux 와 같은 판단)
      const std::string name = s.name;
      subs_.push_back(create_subscription<Twist>(s.topic, 10,
        [this, name](const Twist::SharedPtr m) {on_input(name, *m);}));
    }
    auto latched = rclcpp::QoS(1).transient_local().reliable();
    stop_sub_ = create_subscription<Bool>("/robot/stop_lock", latched,
        [this](const Bool::SharedPtr m) {on_stop(m->data);});
    arm_sub_ = create_subscription<String>("/arm/state", 10,
        [this](const String::SharedPtr m) {arm_state_ = m->data; arm_t_ = now_s();});

    for (const char * n : {"stop_lock", "arm_moving", "arm_lock"}) {
      pub_lock_[n] = create_publisher<Bool>(topic.at(n), 10);
    }
    pub_brake_ = create_publisher<Twist>(topic.at("brake"), 10);
    pub_active_ = create_publisher<String>("/cmd_vel_mux/active", 10);
    pub_event_ = create_publisher<String>("/robot/event", 10);
    t0_ = now_s();
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {tick();});
    RCLCPP_INFO(get_logger(), "wheel_guard 시작 (C++, 설정 %s, 팔 %s)", path.c_str(),
      use_arm_ ? "켬" : "끔 → 팔 잠금 안 걸음");
    if (!use_arm_) {
      event("⚠️", "팔 잠금 꺼짐 (arm:=false). 팔 상태가 들어오면 다시 잠금");
    }
  }

  ~WheelGuard() override
  {
    try {
      pub_brake_->publish(Twist());   // 꺼질 때 마지막으로 0
    } catch (...) {
    }
  }

private:
  double now_s() {return get_clock()->now().seconds();}

  void event(const std::string & icon, const std::string & text)
  {
    String m;
    m.data = "{\"icon\": \"" + json_escape(icon) + "\", \"text\": \"" + json_escape(text) +
      "\", \"src\": \"" + get_name() + "\"}";
    pub_event_->publish(m);
  }

  void on_stop(bool on)
  {
    if (on != stop_) {
      RCLCPP_INFO(get_logger(), on ? "멈춤 잠금 ON" : "멈춤 잠금 OFF");
      on ? event("🛑", "멈춤: 바퀴 잠금") : event("▶️", "바퀴 잠금 풀림");
    }
    stop_ = on;
  }

  void on_input(const std::string & name, const Twist & m)
  {
    mux_.feed(name, now_s());
    if (std::fabs(m.linear.x) > 1e-3 || std::fabs(m.angular.z) > 1e-3) {
      moving_.insert(name);
    } else {
      moving_.erase(name);
    }
  }

  void tick()
  {
    const double now = now_s();
    const bool fresh = now - arm_t_ < arm_timeout_;
    const auto eff = hold_.step(arm_state_, fresh, now);   // 12-20: 잠깐 끊김은 기다림, home 이면 주행 계속
    const auto [arm_moving, arm_busy] = mrs::arm_locks(eff.first, eff.second, use_arm_);
    if (use_arm_ && hold_.mode != last_mode_ && now - t0_ > 3.0) {
      using H = mrs::ArmHold;
      if (hold_.mode == H::HOME_KEEP) {
        event("⚠️", "팔 신호 끊김: 팔이 home 이라 주행은 계속 (팔 작업은 다시 연결될 때까지 멈춤)");
      } else if (hold_.mode == H::LOCKED) {
        event("⚠️", "팔 신호 끊김: 팔이 " + hold_.last_real + " 중이었음 → 바퀴 잠금 (다시 연결되면 풀림)");
      } else if (hold_.mode == H::LIVE && (last_mode_ == H::HOME_KEEP || last_mode_ == H::LOCKED)) {
        event("✅", "팔 신호 돌아옴");
      }
      last_mode_ = hold_.mode;
    }
    const std::pair<const char *, bool> locks[] = {
      {"stop_lock", stop_}, {"arm_moving", arm_moving}, {"arm_lock", arm_busy}};
    for (const auto & [name, on] : locks) {
      Bool b;
      b.data = on;
      pub_lock_.at(name)->publish(b);
      mux_.set_lock(name, on, now);
    }

    const mrs::Selection s = mux_.select(now);
    if (brake_.step(now, s.active, s.blocked)) {
      pub_brake_->publish(Twist());
    }
    std::string report = (s.active.empty() ? "-" : s.active) + (s.reason.empty() ? "" : " " + s.reason);
    String a;
    a.data = report;
    pub_active_->publish(a);
    if (report != last_report_) {
      RCLCPP_INFO(get_logger(), "통과: %s", report.c_str());
      last_report_ = report;
      const std::string b = mrs::blocked_text(s.reason, &moving_);
      if (!b.empty() && b != last_blocked_) {
        event("🚧", b);
      }
      last_blocked_ = b;
    }
    check_output(now);
  }

  void check_output(double now)
  {
    // /cmd_vel 을 보내는 게 twist_mux 하나뿐인지 (5초 뒤부터, 바뀔 때만 알림)
    if (now - t0_ < 5.0) {
      return;
    }
    const int n = static_cast<int>(count_publishers("/cmd_vel"));
    if (n == out_warned_) {
      return;
    }
    if (n == 0) {
      event("⚠️", "/cmd_vel 보내는 노드 없음: twist_mux 가 안 떴음 (sudo apt install ros-jazzy-twist-mux)");
    } else if (n > 1) {
      event("⚠️", "/cmd_vel 보내는 노드 " + std::to_string(n) + "개: 잠금 우회 가능 (ros2 topic info /cmd_vel -v)");
    }
    out_warned_ = n;
  }

  bool use_arm_{true};
  double arm_timeout_{1.0};
  mrs::ArmHold hold_;
  mrs::ArmHold::Mode last_mode_{mrs::ArmHold::LIVE};
  mrs::Mux mux_;
  mrs::Brake brake_;
  std::set<std::string> moving_;   // 마지막 명령이 0 이 아닌 입력
  bool stop_{true};                // 첫 값을 받기 전엔 잠금 (robot·docking launch 의 stop_lock_release 가 켤 때 false 하나, 그 뒤엔 link)
  std::string arm_state_;
  double arm_t_{-1e9};
  double t0_{0.0};
  std::string last_report_{"\x01"};   // 파이썬 None: 첫 보고는 반드시 찍힘
  std::string last_blocked_;
  bool last_stale_{false};
  int out_warned_{-1};              // 파이썬 None
  std::vector<rclcpp::Subscription<Twist>::SharedPtr> subs_;
  rclcpp::Subscription<Bool>::SharedPtr stop_sub_;
  rclcpp::Subscription<String>::SharedPtr arm_sub_;
  std::map<std::string, rclcpp::Publisher<Bool>::SharedPtr> pub_lock_;
  rclcpp::Publisher<Twist>::SharedPtr pub_brake_;
  rclcpp::Publisher<String>::SharedPtr pub_active_;
  rclcpp::Publisher<String>::SharedPtr pub_event_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  {
    auto node = std::make_shared<WheelGuard>();
    rclcpp::spin(node);
  }   // 노드가 사라질 때 마지막 0 (shutdown 전)
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
