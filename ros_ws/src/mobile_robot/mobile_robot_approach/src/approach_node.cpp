// 이리 와: 손 든 사람에게 다가감 (C++, 12-10 C++ 전환 ③). 예전 파이썬 approach_node.py 와 이름·토픽·파라미터·동작 같음.
// 판단(라이다 점·사람 찾기·앞 통로·부드럽게)은 approach_core (파이썬과 gtest 로 같음 확인). 여기는 ROS 연결만.
//
// 구독  /person/target (PersonTarget), /scan_filtered (LaserScan), /arm/state (String)
// 발행  cmd_topic (robot.launch: /cmd_vel_follow → twist_mux) 또는 dry_run 이면 /follow/cmd_vel_preview,
//       /follow/state, /robot/say, /robot/event
// 서비스 /follow/enable (SetBool) 기본 꺼짐
// 안전 (파이썬과 같음): 기본 꺼짐 + dry_run, 대상·라이다 0.5초 끊기면 멈춤·전진 안 함, 앞 통로 막히면 즉시 정지,
//   팔 작업 중이면 켜기 거절·도는 중이면 멈추고 꺼짐, Ctrl+C 때 0 을 다섯 번 보내고 끔.
// 한 번만 오기 (D78): 도착하면(제자리에서 방향만 맞춘 뒤, 최대 2초) 스스로 꺼짐. 못 찾음 10초·놓침 3초도 꺼짐.
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "geometry_msgs/msg/twist.hpp"
#include "mobile_robot_approach/approach_core.hpp"
#include "mobile_robot_interfaces/msg/person_target.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace ac = mobile_robot_approach;
using geometry_msgs::msg::Twist;
using std_msgs::msg::String;

namespace
{
std::atomic<bool> g_stop{false};

double wall()
{
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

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

// 건넴 거리 D (mobile_robot_common/geometry.load_handover_dist 와 같은 규칙): ~/give_grid.json 의 dist, 0.45~1.5 만
std::optional<double> load_handover_dist()
{
  const char * home = std::getenv("HOME");
  if (!home) {return std::nullopt;}
  try {
    const YAML::Node j = YAML::LoadFile(std::string(home) + "/give_grid.json");   // JSON 은 YAML 로 읽힘
    const auto d = j["dist"];
    if (!d || !d.IsScalar()) {return std::nullopt;}
    const double v = d.as<double>();
    if (v >= 0.45 && v <= 1.5) {return v;}
  } catch (const std::exception &) {
  }
  return std::nullopt;
}

// 이리 와 상태 → 터미널 한 줄 (approach_node.py 의 approach_event 와 같음)
bool approach_event(const std::string & s, std::string & icon, std::string & text)
{
  const auto sp = s.find(' ');
  const std::string kind = s.substr(0, sp), rest = sp == std::string::npos ? "" : s.substr(sp + 1);
  if (kind == "APPROACH") {icon = "🚗"; text = "손 든 분께 가는 중 (" + rest + ")";}
  else if (kind == "BLOCKED") {icon = "🚧"; text = "앞이 막혀서 멈춤 (" + rest + ")";}
  else if (kind == "ARRIVED") {icon = "🚗"; text = "도착 (" + rest + ")";}
  else if (kind == "DONE") {icon = "✅"; text = "도착해서 멈춤 (" + rest + ", 다시 오려면 \"이리 와\")";}
  else if (kind == "NOT_FOUND") {icon = "⚠️"; text = "손 든 사람을 못 찾아 멈춤";}
  else if (kind == "NO_TARGET") {icon = "👀"; text = "손 든 사람을 찾는 중";}
  else if (kind == "TURN_ONLY") {icon = "↪️"; text = "방향만 맞추는 중 — 라이다로 거리를 못 잼 (" + rest + ")";}
  else if (kind == "LOST") {icon = "👀"; text = "사람을 놓침";}
  else if (kind == "TIMEOUT") {icon = "⚠️"; text = "사람을 못 찾아 멈춤";}
  else if (kind == "ARM_BUSY") {icon = "🦾"; text = "팔 작업 중이라 멈춤";}
  else {return false;}
  return true;
}
}  // namespace

class ApproachNode : public rclcpp::Node
{
public:
  ApproachNode()
  : Node("approach_node"), tf_buf_(get_clock()), tf_listener_(tf_buf_)
  {
    dry_run_ = declare_parameter<bool>("dry_run", true);
    enabled_ = declare_parameter<bool>("start_enabled", false);
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    cam_x_ = declare_parameter<double>("camera_x", 0.0);
    cam_y_ = declare_parameter<double>("camera_y", 0.0);
    cam_yaw_ = declare_parameter<double>("camera_yaw_deg", 0.0) * (M_PI / 180.0);
    stop_dist_ = declare_parameter<double>("stop_distance", 0.5);
    const double block = declare_parameter<double>("block_distance", 0.25);
    use_d_ = declare_parameter<bool>("use_handover_dist", true);
    ac::FollowerParams fp;
    fp.stop_dist = stop_dist_;
    fp.block_dist = block;
    fp.max_lin = declare_parameter<double>("max_linear", 0.15);
    fp.min_lin = declare_parameter<double>("min_linear", 0.05);
    fp.slow_dist = declare_parameter<double>("slow_distance", 1.0);
    fp.max_ang = declare_parameter<double>("max_angular", 0.4);
    fp.k_ang = declare_parameter<double>("k_angular", 1.2);
    declare_parameter<double>("turn_first_deg", 20.0);   // 예전 이름 (파이썬도 안 씀, 설정 파일 호환)
    timeout_ = declare_parameter<double>("timeout", 0.5);
    const auto scan_topic = declare_parameter<std::string>("scan_topic", "/scan_filtered");
    const auto busy = declare_parameter<std::vector<std::string>>("arm_busy_states",
      {"moving_support", "supporting", "moving_done", "moving_run", "moving_policy", "holding", "tracking", "stopped",
        "error"});
    arm_busy_states_ = std::set<std::string>(busy.begin(), busy.end());
    arm_timeout_ = declare_parameter<double>("arm_state_timeout", 2.0);
    fp.restart_margin = declare_parameter<double>("restart_margin", 0.15);
    fp.deadband_deg = declare_parameter<double>("heading_deadband_deg", 4.0);
    fp.full_stop_heading_deg = declare_parameter<double>("full_stop_heading_deg", 45.0);
    fp.tau_dist = declare_parameter<double>("filter_tau_dist", 0.25);
    fp.tau_heading = declare_parameter<double>("filter_tau_heading", 0.3);
    fp.hold = declare_parameter<double>("hold_time", 0.8);
    fp.lin_acc = declare_parameter<double>("lin_acc", 0.25);
    fp.lin_dec = declare_parameter<double>("lin_dec", 0.5);
    fp.ang_acc = declare_parameter<double>("ang_acc", 1.0);
    fp.ang_dec = declare_parameter<double>("ang_dec", 2.0);
    ctrl_ = std::make_unique<ac::SmoothFollower>(fp);
    session_ = std::make_unique<ac::ApproachSession>(declare_parameter<double>("search_timeout", 10.0),
        declare_parameter<double>("lost_timeout", 3.0), declare_parameter<double>("align_max", 2.0));

    sub_target_ = create_subscription<mobile_robot_interfaces::msg::PersonTarget>(
      "/person/target", 10, [this](mobile_robot_interfaces::msg::PersonTarget::ConstSharedPtr m) {
        // 켜기 전에 찍힌 화면의 결과는 버림 (12-10 실기: "멈춰" 뒤 다시 "이리 와" 하면 새로 고르기 전의 예전 대상으로
        // 한 번 출발 → 놓친 뒤에도 hold 0.8초 동안 반 속도로 감). stamp 가 0 이면(시각 없음) 받은 시각으로
        const double stamp = m->header.stamp.sec + m->header.stamp.nanosec * 1e-9;
        if ((stamp != 0.0 ? stamp : wall()) < enable_t_) {
          return;
        }
        target_ = *m;
        target_t_ = wall();
      });
    sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {on_scan(m);});
    const auto cmd_topic = declare_parameter<std::string>("cmd_topic", "/cmd_vel");
    const std::string out_topic = dry_run_ ? "/follow/cmd_vel_preview" : cmd_topic;
    pub_cmd_ = create_publisher<Twist>(out_topic, 10);
    pub_state_ = create_publisher<String>("/follow/state", 10);
    pub_say_ = create_publisher<String>("/robot/say", 10);
    pub_event_ = create_publisher<String>("/robot/event", 10);
    sub_arm_ = create_subscription<String>("/arm/state", 10, [this](String::ConstSharedPtr m) {
        arm_state_ = m->data;
        arm_t_ = wall();
      });
    srv_ = create_service<std_srvs::srv::SetBool>("/follow/enable",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
      std::shared_ptr<std_srvs::srv::SetBool::Response> res) {on_enable(*req, *res);});
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {step();});
    RCLCPP_INFO(get_logger(), "출력: %s  (%s), %s (C++)", out_topic.c_str(),
      dry_run_ ? "dry_run: 로봇 안 움직임" : "실제 주행", enabled_ ? "켜짐" : "꺼짐 — /follow/enable 로 켜기");
  }

  void publish(double lin, double ang)
  {
    Twist t;
    t.linear.x = lin;
    t.angular.z = ang;
    pub_cmd_->publish(t);
  }

  void disable() {enabled_ = false;}

private:
  void on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr m)
  {
    if (!scan_tf_) {
      try {
        const auto t = tf_buf_.lookupTransform(base_frame_, m->header.frame_id, tf2::TimePointZero,
            tf2::durationFromSec(0.1));
        const auto & q = t.transform.rotation;
        const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
        scan_tf_ = ac::XYYaw{t.transform.translation.x, t.transform.translation.y, yaw};
        RCLCPP_INFO(get_logger(), "라이다 위치 (base_link 기준) x=%.3f y=%.3f yaw=%.0f°", scan_tf_->x, scan_tf_->y,
          yaw * (180.0 / M_PI));
      } catch (const std::exception & e) {
        // 켠 직후엔 빅핑키의 TF 가 아직 없는 게 정상 → 5초 넘게 없을 때만 경고
        if (tf_wait_ == 0.0) {tf_wait_ = wall();}
        if (wall() - tf_wait_ > 5.0) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
            "라이다 TF 없음 (빅핑키 bringup 의 robot_state_publisher 확인): %s", e.what());
        }
        return;
      }
    }
    scan_ = m;
    scan_t_ = wall();
  }

  bool arm_busy() const
  {
    return wall() - arm_t_ < arm_timeout_ && arm_busy_states_.count(arm_state_) > 0;
  }

  void say(const std::string & text)
  {
    RCLCPP_INFO(get_logger(), "말하기: %s", text.c_str());
    String m;
    m.data = text;
    pub_say_->publish(m);
  }

  void event(const std::string & icon, const std::string & text)
  {
    String m;
    m.data = "{\"icon\": \"" + json_escape(icon) + "\", \"text\": \"" + json_escape(text) +
      "\", \"src\": \"" + get_name() + "\"}";
    pub_event_->publish(m);
  }

  void on_enable(const std_srvs::srv::SetBool::Request & req, std_srvs::srv::SetBool::Response & res)
  {
    if (req.data && arm_busy()) {
      say("작업 중이에요. 트레이를 받치고 있어서 지금은 갈 수 없어요. \"됐어\" 하면 갈게요.");
      res.success = false;
      res.message = "팔 작업 중 (" + arm_state_ + ")";
      return;
    }
    enabled_ = req.data;
    if (enabled_) {
      enable_t_ = wall();   // 예전 대상 버림 (새로 고른 사람만 따라감)
      target_.reset();
      session_->start(enable_t_);
    }
    if (enabled_) {   // 켤 때마다 D 를 다시 읽음 (보정을 새로 해도 robot 재시작 필요 없음)
      const auto d = use_d_ ? load_handover_dist() : std::nullopt;
      ctrl_->stop_dist = d ? *d : stop_dist_;
      RCLCPP_INFO(get_logger(), "정지 거리 %.2f m (%s)", ctrl_->stop_dist, d ? "건넴 거리 D" : "기본값");
    }
    ctrl_->reset();
    if (!enabled_) {publish(0.0, 0.0);}
    res.success = true;
    res.message = enabled_ ? "켜짐" : "꺼짐";
  }

  void set_state(const std::string & s)
  {
    const std::string kind = s.substr(0, s.find(' ')), old = state_.substr(0, state_.find(' '));
    if (kind != old) {   // 종류가 바뀔 때만 로그 (숫자 변화는 토픽으로)
      RCLCPP_INFO(get_logger(), "상태: %s", s.c_str());
      std::string icon, text;
      if (approach_event(s, icon, text)) {event(icon, text);}
    }
    state_ = s;
    String m;
    m.data = s;
    pub_state_->publish(m);
  }

  void finish(const std::string & end)
  {
    enabled_ = false;
    ctrl_->reset();
    for (int i = 0; i < 3; ++i) {publish(0.0, 0.0);}   // 0 을 몇 번 (twist_mux 는 곧 다음 순위로)
    if (end == "arrived") {
      set_state("DONE " + state_.substr(state_.find(' ') + 1));
      say("도착했어요.");
    } else if (end == "not_found") {
      set_state("NOT_FOUND");
      say("손 든 분을 못 찾았어요. 손을 들고 다시 불러 주세요.");
    } else {
      set_state("LOST");
      say("손 든 분을 놓쳐서 멈췄어요.");
    }
  }

  void step()
  {
    const double now = wall();
    if (!enabled_) {
      set_state("OFF");
      return;
    }
    if (arm_busy()) {
      enabled_ = false;
      publish(0.0, 0.0);
      set_state("ARM_BUSY " + arm_state_);
      say("팔 작업을 시작해서 멈출게요.");
      return;
    }
    std::optional<double> heading, dist;
    double clear = ac::kInf;
    if (target_ && target_->found && now - target_t_ <= timeout_) {
      const double ray = cam_yaw_ + static_cast<double>(target_->bearing);   // base_link 기준 카메라→사람 방향
      heading = ray;                                                         // 라이다로 못 찾으면 카메라 방향만
      if (scan_ && scan_tf_ && now - scan_t_ < timeout_) {
        const auto pts = ac::scan_to_points(scan_->ranges, scan_->angle_min, scan_->angle_increment,
            scan_->range_min, scan_->range_max, *scan_tf_);
        const auto person = ac::find_person(pts, {cam_x_, cam_y_}, ray);
        clear = ac::front_clearance(pts, 0.30, 0.35, person);               // 대상 사람은 장애물이 아님
        if (person) {
          dist = std::hypot(person->first, person->second);
          heading = std::atan2(person->second, person->first);
        }
      }
    }
    const auto c = ctrl_->step(now, 0.05, dist, heading, clear);
    set_state(c.state);
    // 한 번만 오기 (D78): 도착(방향 맞춤까지)·못 찾음·놓침이면 스스로 끔. 다시 오려면 "이리 와" 다시
    const std::string end = session_->update(now, c.state.substr(0, c.state.find(' ')), c.ang);
    if (!end.empty()) {
      finish(end);
      return;
    }
    // 멈춰 있는 동안 0 을 계속 보내면 twist_mux 에서 아래 순위(Nav2)를 막으니, 0 은 몇 번만
    if (c.lin == 0.0 && c.ang == 0.0) {
      if (++zero_sent_ > 5) {return;}
    } else {
      zero_sent_ = 0;
    }
    publish(c.lin, c.ang);
  }

  tf2_ros::Buffer tf_buf_;
  tf2_ros::TransformListener tf_listener_;
  bool dry_run_, enabled_, use_d_;
  std::string base_frame_;
  double cam_x_, cam_y_, cam_yaw_, stop_dist_, timeout_, arm_timeout_;
  std::set<std::string> arm_busy_states_;
  std::unique_ptr<ac::SmoothFollower> ctrl_;
  std::unique_ptr<ac::ApproachSession> session_;
  std::optional<mobile_robot_interfaces::msg::PersonTarget> target_;
  double target_t_{0}, scan_t_{0}, arm_t_{0}, tf_wait_{0}, enable_t_{0};
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  std::optional<ac::XYYaw> scan_tf_;
  std::string arm_state_, state_;
  int zero_sent_{0};
  rclcpp::Subscription<mobile_robot_interfaces::msg::PersonTarget>::SharedPtr sub_target_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<String>::SharedPtr sub_arm_;
  rclcpp::Publisher<Twist>::SharedPtr pub_cmd_;
  rclcpp::Publisher<String>::SharedPtr pub_state_, pub_say_, pub_event_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  // 기본 설정이면 Ctrl+C 순간 rclcpp 가 먼저 통신을 끊어 마지막 정지 명령이 못 감 → Ctrl+C 를 직접 받아 0 을 보낸 뒤 끔
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, [](int) {g_stop = true;});
  std::signal(SIGTERM, [](int) {g_stop = true;});
  auto node = std::make_shared<ApproachNode>();
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(node);
  while (rclcpp::ok() && !g_stop) {
    ex.spin_some(std::chrono::milliseconds(20));
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  node->disable();
  for (int i = 0; i < 5; ++i) {   // 한 번은 유실될 수 있으니 여러 번
    node->publish(0.0, 0.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  RCLCPP_INFO(node->get_logger(), "정지 명령 보내고 종료");
  node.reset();
  rclcpp::shutdown();
  return 0;
}
