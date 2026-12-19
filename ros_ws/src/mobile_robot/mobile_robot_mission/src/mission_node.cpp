// mission_node (C++, 12-14 C++ 전환 ⑤): 파이썬 mission_node.py 를 그대로 옮김. 판단은 ROS 없는 라이브러리
// (fetch_mission = 임무 상태 머신, mission_logic = 당김·요청·steer·Stall, handover = 손) — 파이썬과 gtest 로 같음 확인.
// 이름·토픽·서비스·액션·파라미터가 예전 파이썬과 같음 → launch·설정 파일 그대로 (되돌리기 mission_node_py 는 12-17 지움)
//
// 구독  /mission/request (String JSON) ← command_node, /arm/state, /cmd_vel_mux/active, /odom, /person/wrists, /front/person/wrists,
//       /omx/joint_states·/omx/dynamic_joint_states (당김·그리퍼), 라이다(scan_topic) + TF
// 발행  /mission/state (마지막 값 유지), /robot/say, /robot/event, /cmd_vel_mission, /handover/record,
//       /mission/event {"task","event": started|done|failed|stopped,"message"} — 요청에 task_id 가 있을 때만 (팀 통역 노드용, 12-14)
// 팔    /arm/run (ArmRun 액션), /arm/stop·/arm/home (Trigger).  정책  /policy/run (RunPolicy).  다가가기 끄기  /follow/enable
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "mobile_robot_approach/approach_core.hpp"
#include "mobile_robot_interfaces/action/arm_run.hpp"
#include "mobile_robot_interfaces/action/run_policy.hpp"
#include "mobile_robot_mission/fetch_mission.hpp"
#include "mobile_robot_mission/handover.hpp"
#include "mobile_robot_mission/json.hpp"
#include "mobile_robot_mission/mission_logic.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace mm = mobile_robot_mission;
namespace ap = mobile_robot_approach;
using mm::Json;
using String = std_msgs::msg::String;
using ArmRun = mobile_robot_interfaces::action::ArmRun;
using RunPolicy = mobile_robot_interfaces::action::RunPolicy;
using Twist = geometry_msgs::msg::Twist;

namespace
{
constexpr double PI = 3.141592653589793;
constexpr double CAM_Y = 0.0, HFOV_DEG = 70.0;           // geometry.py
constexpr double STALE = 0.5;                            // arm_sense.STALE
const std::set<std::string> ARM_MOVING = {"moving_support", "moving_done", "moving_run", "moving_policy", "tracking"};
const char * MOTORS[6] = {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"};
const char * JOINTS[6] = {"joint1", "joint2", "joint3", "joint4", "joint5", "gripper_joint_1"};
std::atomic<bool> g_stop{false};

double wall()                                            // 파이썬 time.time()
{
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}
void sleep_s(double s) {std::this_thread::sleep_for(std::chrono::duration<double>(s));}
double radians(double d) {return d * (PI / 180.0);}
double degrees(double r) {return r * (180.0 / PI);}

std::string home() {const char * h = std::getenv("HOME"); return h ? h : "";}
std::string strftime_now(const char * f)
{
  std::time_t t = std::time(nullptr);
  char b[64];
  std::strftime(b, sizeof(b), f, std::localtime(&t));
  return b;
}
std::optional<Json> read_json(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {return std::nullopt;}
  std::stringstream ss;
  ss << f.rdbuf();
  try {
    return Json::parse(ss.str());
  } catch (const std::exception &) {
    return std::nullopt;
  }
}
double rad_to_lerobot(int m, double rad)                 // joint_units.rad_to_lerobot
{
  double raw = (rad + PI) / 0.0015339807878856412;
  return m == 5 ? raw / 4095 * 100 : raw / 4095 * 200 - 100;
}
// geometry.bearing_from_u / torso_u (어깨 가운데, 없으면 박스) / person_distance
double bearing_from_u(double u, double w, double hfov_deg)
{
  double fx = (w / 2) / std::tan(radians(hfov_deg) / 2);
  return std::atan2(w / 2 - u, fx);
}
std::optional<double> geo_torso_u(const Json & p, double min_conf = 0.5)
{
  double s = 0;
  int n = 0;
  for (const char * k : {"ls", "rs"}) {
    const Json & q = p.get(k);
    if (q.truthy() && q[2].num() >= min_conf) {
      s += q[0].num();
      ++n;
    }
  }
  if (n) {return s / n;}
  const Json & b = p.get("box");
  if (!b.truthy()) {return std::nullopt;}
  return (b[0].num() + b[2].num()) / 2;
}
}  // namespace

// ---------- 팔 관절·전류 (arm_sense.JointReader 의 sense) ----------
class JointSense
{
public:
  void on_js(const sensor_msgs::msg::JointState & m)
  {
    std::lock_guard<std::mutex> lk(mu_);
    for (size_t i = 0; i < m.name.size() && i < m.position.size(); ++i) {
      for (int j = 0; j < 6; ++j) {
        if (m.name[i] == JOINTS[j]) {
          q_[j] = rad_to_lerobot(j, m.position[i]);
          have_[j] = true;
        }
      }
    }
    q_t_ = wall();
  }
  void on_dyn(const control_msgs::msg::DynamicJointState & m)
  {
    std::lock_guard<std::mutex> lk(mu_);
    for (size_t i = 0; i < m.joint_names.size() && i < m.interface_values.size(); ++i) {
      const std::string & n = m.joint_names[i];
      if (n.size() != 5 || n.rfind("dxl1", 0) != 0 || n[4] < '1' || n[4] > '6') {continue;}
      int mi = n[4] - '1';                               // dxl11 = shoulder_pan … dxl16 = gripper
      const auto & iv = m.interface_values[i];
      for (size_t k = 0; k < iv.interface_names.size() && k < iv.values.size(); ++k) {
        const std::string & item = iv.interface_names[k];
        if (item == "Present Load" || item == "Present Current") {
          long v = std::lround(iv.values[k]);
          cur_[mi] = v > 32767 ? v - 65536 : v;
          have_cur_[mi] = true;
        }
        if (mi == 5 && item == "Present Temperature") {temp_ = std::lround(iv.values[k]);}
      }
    }
    cur_t_ = wall();
  }
  // {grip_pos, q(팔 5개), cur, grip_temp}. 못 읽으면 {}
  Json sense() const
  {
    std::lock_guard<std::mutex> lk(mu_);
    Json out = Json::object();
    if (wall() - q_t_ >= STALE) {return out;}
    for (bool h : have_) {
      if (!h) {return out;}
    }
    out.set("grip_pos", q_[5]);
    Json q = Json::object();
    for (int j = 0; j < 5; ++j) {q.set(MOTORS[j], q_[j]);}
    out.set("q", q);
    bool any = false;
    Json c = Json::object();
    for (int j = 0; j < 6; ++j) {
      if (have_cur_[j]) {
        c.set(MOTORS[j], Json::integer(cur_[j]));
        any = true;
      }
    }
    if (wall() - cur_t_ < STALE && any) {out.set("cur", c);}
    if (temp_ && wall() - cur_t_ < STALE) {out.set("grip_temp", Json::integer(*temp_));}
    return out;
  }

private:
  mutable std::mutex mu_;
  std::array<double, 6> q_{};
  std::array<bool, 6> have_{}, have_cur_{};
  std::array<long, 6> cur_{};
  std::optional<long> temp_;
  double q_t_ = 0, cur_t_ = 0;
};

class MissionNode : public rclcpp::Node, public mm::MissionIO
{
public:
  MissionNode()
  : Node("mission_node")
  {
    take_timeout_ = declare_parameter<double>("take_timeout", 30.0);
    take_wait_ = declare_parameter<double>("take_wait", 120.0);   // 트레이 받기: 들고 confirm 기다리는 최대 초 (12-19, 넘으면 트레이에 도로 놓고 실패)
    slots_ = declare_parameter<std::vector<std::string>>("slots", {"driver", "wrench"});
    {                                                    // 팔 경로 파일 = arm_node 와 같은 곳 (12-17 저장소 config)
      const char * env_seq = std::getenv("TRAY_SEQ");
      seq_file_ = declare_parameter<std::string>("seq_file", env_seq && *env_seq ? std::string(env_seq) :
          home() + "/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/config/tray_seq.json");
    }
    rcl_interfaces::msg::ParameterDescriptor dyn;
    dyn.dynamic_typing = true;                           // launch 가 '2' 를 숫자로 바꿔도 받게
    auto ps = declare_parameter("policy_slots", rclcpp::ParameterValue(std::string("")), dyn);
    policy_slots_ = mm::parse_policy_slots(param_text(ps));
    policy_timeout_ = declare_parameter<double>("policy_timeout", 20.0);
    approach_up_ = declare_parameter<double>("approach_up", 0.3);
    start_up_ = declare_parameter<double>("start_up", 0.1);
    declare_parameter<int64_t>("arm_port", 5577);
    arm_backend_ = declare_parameter<std::string>("arm_backend", "ros2_control");
    if (arm_backend_ != "ros2_control") {
      RCLCPP_ERROR(get_logger(), "C++ mission_node 는 ros2_control 팔만 (예전 lerobot 소켓 임무는 12-17 지움, 보정 도구는 임무 없이 씀)");
    }
    pull_.grasp_min = grasp_min_ = declare_parameter<double>("grasp_min", 48.2);
    pull_.use_pull = declare_parameter<bool>("use_pull", true);
    pull_.pull_delta = declare_parameter<double>("pull_delta", 0.6);
    pull_.cur_delta = static_cast<double>(declare_parameter<int64_t>("cur_delta", 25));
    pull_.grip_delta = declare_parameter<double>("grip_delta", 1.0);
    pull_.hot_temp = static_cast<double>(declare_parameter<int64_t>("hot_temp", 60));
    pull_.pull_hold = declare_parameter<double>("pull_hold", 0.25);
    bool hand_give = declare_parameter<bool>("hand_give", false);
    mm::HandCfg hc;
    hc.hfov = declare_parameter<double>("hand_hfov", 70.0);
    hc.deadband = declare_parameter<double>("hand_deadband", 4.0);
    hc.max_turn = declare_parameter<double>("hand_max_turn", 20.0);
    hc.turn_sign = declare_parameter<double>("hand_turn_sign", 1.0);
    hc.look_sec = declare_parameter<double>("hand_look_sec", 6.0);
    hc.grace_sec = declare_parameter<double>("hand_grace_sec", 2.0);
    hc.dir_tol = declare_parameter<double>("hand_dir_tol", 20.0);
    hc.search_offsets = declare_parameter<std::vector<double>>("hand_search_offsets", {30.0, -30.0});
    hc.settle_sec = declare_parameter<double>("hand_settle_sec", 0.3);
    hc.peek_sec = declare_parameter<double>("hand_peek_sec", 1.0);
    hc.react_sec = declare_parameter<double>("hand_react_sec", 1.5);
    hc.min_give_dist = declare_parameter<double>("min_give_dist", 0.6);
    if (hand_give) {hand_ = hc;}
    cam_x_ = declare_parameter<double>("camera_x", -0.25);
    dist_tol_ = declare_parameter<double>("dist_tol", 0.08);
    dist_max_move_ = declare_parameter<double>("dist_max_move", 0.40);
    dist_speed_ = declare_parameter<double>("dist_speed", 0.06);
    const auto scan_topic = declare_parameter<std::string>("scan_topic", "/scan_filtered");

    // 라이다 + TF (scan_reader.ScanReader): 라이다 없이도 임무는 돎 (거리 맞추기만 건너뜀)
    tf_buf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_ = std::make_shared<tf2_ros::TransformListener>(*tf_buf_);
    sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(scan_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::SharedPtr m) {on_scan(m);});

    sub_arm_ = create_subscription<String>("/arm/state", 10, [this](String::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(mu_);
          arm_topic_ = m->data;
          arm_topic_t_ = wall();
        });
    sub_mux_ = create_subscription<String>("/cmd_vel_mux/active", 10, [this](String::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(mu_);
          mux_report_ = m->data;
        });
    pub_state_ = create_publisher<String>("/mission/state", rclcpp::QoS(1).transient_local());
    pub_say_ = create_publisher<String>("/robot/say", 10);
    pub_event_ = create_publisher<String>("/robot/event", 10);
    pub_cmd_ = create_publisher<Twist>("/cmd_vel_mission", 10);
    sub_req_ = create_subscription<String>("/mission/request", 10, [this](String::ConstSharedPtr m) {on_request(m->data);});
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>("/odom", 10,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          const auto & q = m->pose.pose.orientation;
          std::lock_guard<std::mutex> lk(mu_);
          odom_xy_ = std::make_pair(m->pose.pose.position.x, m->pose.pose.position.y);
          yaw_ = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
        });
    sub_wr_ = create_subscription<String>("/person/wrists", 10, [this](String::ConstSharedPtr m) {
          try {
            Json j = Json::parse(m->data);
            std::lock_guard<std::mutex> lk(mu_);
            wrists_ = j;
            wrists_t_ = wall();
          } catch (const std::exception &) {
          }
        });
    sub_front_ = create_subscription<String>("/front/person/wrists", 10, [this](String::ConstSharedPtr m) {
          try {
            Json j = Json::parse(m->data);
            std::lock_guard<std::mutex> lk(mu_);
            front_ = j;
            front_t_ = wall();
          } catch (const std::exception &) {
          }
        });
    pub_rec_ = create_publisher<String>("/handover/record", 10);
    pub_mev_ = create_publisher<String>("/mission/event", 50);
    sub_js_ = create_subscription<sensor_msgs::msg::JointState>("/omx/joint_states", 10,
        [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {sense_.on_js(*m);});
    sub_dyn_ = create_subscription<control_msgs::msg::DynamicJointState>("/omx/dynamic_joint_states", 10,
        [this](control_msgs::msg::DynamicJointState::ConstSharedPtr m) {sense_.on_dyn(*m);});

    ac_arm_ = rclcpp_action::create_client<ArmRun>(this, "/arm/run");
    cli_stop_ = create_client<std_srvs::srv::Trigger>("/arm/stop");
    cli_home_ = create_client<std_srvs::srv::Trigger>("/arm/home");
    cli_follow_ = create_client<std_srvs::srv::SetBool>("/follow/enable");
    if (!policy_slots_.empty()) {
      ac_policy_ = rclcpp_action::create_client<RunPolicy>(this, "/policy/run");
      std::string s;
      for (int x : policy_slots_) {s += (s.empty() ? "" : ", ") + std::to_string(x);}
      RCLCPP_INFO(get_logger(), "모방학습으로 잡을 칸: [%s] (/policy/run)", s.c_str());
    }
    diag_dir_ = home() + "/robot_logs";
    set_state("IDLE");
    RCLCPP_INFO(get_logger(), "mission_node 시작 (C++): /mission/request 대기");
  }

  ~MissionNode() override
  {
    cancel_ = true;
    confirm_cv_.notify_all();
    if (worker_.joinable()) {worker_.detach();}          // 끌 때: 임무 스레드는 멈춤 신호만 (팔은 arm_node 가 힘 유지)
  }

  // ---------- MissionIO ----------
  void set_state(const std::string & s) override
  {
    {
      std::lock_guard<std::mutex> lk(mu_);
      if (s != cur_) {RCLCPP_INFO(get_logger(), "임무 상태: %s → %s", cur_.c_str(), s.c_str());}
      cur_ = s;
    }
    String m;
    m.data = s;
    pub_state_->publish(m);
  }
  void say(const std::string & text) override
  {
    RCLCPP_INFO(get_logger(), "말하기: %s", text.c_str());
    {
      std::lock_guard<std::mutex> lk(mu_);
      last_said_ = text;
    }
    String m;
    m.data = text;
    pub_say_->publish(m);
  }
  void log(const std::string & text) override {RCLCPP_INFO(get_logger(), "%s", text.c_str());}
  void event(const std::string & icon, const std::string & text) override
  {
    Json e = Json::object();
    e.set("icon", icon);
    e.set("text", text);
    e.set("src", "mission");
    String m;
    m.data = e.dump();
    pub_event_->publish(m);
  }
  std::string arm_state() override
  {
    std::lock_guard<std::mutex> lk(mu_);
    return arm_topic_.empty() ? "offline" : arm_topic_;
  }
  bool has_path(const std::string & name) override
  {
    auto d = read_json(seq_file_);
    return d && d->get(name).truthy();
  }
  std::pair<bool, std::string> arm_run(const std::string & seq, const std::string & after, bool reverse,
    const Json & extra) override
  {
    if (!ac_arm_->wait_for_action_server(std::chrono::seconds(2))) {return {false, "팔 노드(/arm/run) 없음"};}
    ArmRun::Goal goal;
    goal.seq = seq;
    goal.reverse = reverse;
    goal.start = extra.has("start") && extra.get("start").truthy() ? static_cast<int>(extra.get("start").num()) : 1;
    goal.after = after;
    goal.open_here = extra.get("open_here").truthy();
    goal.setup = extra.get("setup").truthy();
    goal.end = extra.has("end") && extra.get("end").truthy() ? static_cast<int>(extra.get("end").num()) : 0;
    // arm_ros.to_waypoints: grip open = 58, firm = 10, 그 밖 = NaN (지금 그리퍼 목표 그대로). keep_grip = 점에 적힌 그리퍼
    std::string grip = extra.get("grip").is_str() ? extra.get("grip").str() : "";
    double g = grip == "open" ? 58.0 : grip == "firm" ? 10.0 : std::nan("");
    for (const auto & w : extra.get("qs").arr()) {
      mobile_robot_interfaces::msg::ArmWaypoint wp;
      const Json & q = w.get("q");
      for (int m = 0; m < 5; ++m) {wp.q[m] = q.get(MOTORS[m]).num();}
      wp.gripper = w.get("keep_grip").truthy() ? (q.has("gripper") ? q.get("gripper").num() : g) : g;
      wp.slow = w.get("slow").truthy();
      goal.waypoints.push_back(wp);
    }
    started_ = false;
    rclcpp_action::Client<ArmRun>::SendGoalOptions opt;
    opt.feedback_callback = [this](auto, auto) {started_ = true;};
    auto fut = ac_arm_->async_send_goal(goal, opt);
    if (fut.wait_for(std::chrono::seconds(3)) != std::future_status::ready || !fut.get()) {
      return {false, "팔 노드가 받지 않음"};
    }
    auto gh = fut.get();
    auto res = ac_arm_->async_get_result(gh);
    double t_end = wall() + 3.0;                         // 거절이면 결과가 바로 옴, 시작이면 피드백이 옴
    while (wall() < t_end && !started_ &&
      res.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {}
    if (res.wait_for(std::chrono::seconds(0)) == std::future_status::ready && !started_) {
      auto r = res.get();
      if (r.result && r.result->ok) {                    // 아주 짧은 동작: 결과가 피드백보다 먼저 옴
        set_arm_goal(gh, res);
        return {true, ""};
      }
      set_arm_goal(nullptr, {});
      return {false, r.result ? r.result->message : "결과 없음"};
    }
    set_arm_goal(gh, res);
    return {true, ""};
  }
  // 끝날 때까지. 끝난 상태. 멈춤이면 목표 취소. 팔 노드가 죽어 결과가 안 오면(/arm/state 5초 끊김) 'offline'
  std::string arm_wait() override
  {
    std::shared_ptr<rclcpp_action::ClientGoalHandle<ArmRun>> gh;
    std::shared_future<rclcpp_action::ClientGoalHandle<ArmRun>::WrappedResult> res;
    {
      std::lock_guard<std::mutex> lk(mu_);
      gh = arm_gh_;
      res = arm_res_;
    }
    if (!gh || !res.valid()) {return arm_state();}
    bool sent_cancel = false;
    double last_seen = wall();
    while (res.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready) {
      if (cancel_ && !sent_cancel) {
        ac_arm_->async_cancel_goal(gh);
        sent_cancel = true;
      }
      double seen;
      {
        std::lock_guard<std::mutex> lk(mu_);
        seen = arm_topic_t_;
      }
      if (wall() - seen < 1.0) {
        last_seen = wall();
      } else if (wall() - last_seen > 5.0) {
        ac_arm_->async_cancel_goal(gh);
        set_arm_goal(nullptr, {});
        return "offline";
      }
    }
    auto r = res.get();
    set_arm_goal(nullptr, {});
    return r.result && !r.result->state.empty() ? r.result->state : arm_state();
  }
  bool cancelled() override {return cancel_;}
  std::optional<mm::PolicyResult> run_policy(const std::string & name, const std::string & tool,
    std::optional<int> slot) override
  {
    if (!ac_policy_ || !ac_policy_->wait_for_action_server(std::chrono::seconds(2))) {return std::nullopt;}
    RunPolicy::Goal goal;
    goal.policy_name = name;
    goal.tool = tool;
    goal.slot = static_cast<uint8_t>(slot ? *slot : 0);
    goal.timeout_sec = static_cast<float>(policy_timeout_);
    auto fut = ac_policy_->async_send_goal(goal);
    if (fut.wait_for(std::chrono::seconds(3)) != std::future_status::ready || !fut.get()) {
      return mm::PolicyResult{false, "error", "정책 노드가 목표를 받지 않음"};
    }
    auto gh = fut.get();
    auto res = ac_policy_->async_get_result(gh);
    bool sent_cancel = false, lent = false;
    double t_end = wall() + policy_timeout_ + 60.0;
    std::optional<double> left_t, gone_t;
    while (res.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready) {
      double now = wall();
      if (arm_state() == "moving_policy") {
        lent = true;
        left_t.reset();
      } else if (lent && !left_t) {
        left_t = now;                                    // 정상이면 팔을 돌려준 뒤 곧 결과가 옴
      }
      if (ac_policy_->action_server_is_ready()) {
        gone_t.reset();
      } else if (!gone_t) {
        gone_t = now;
      }
      if ((left_t && now - *left_t > 3.0) || (gone_t && now - *gone_t > 1.0)) {
        return mm::PolicyResult{false, "lost", "정책 노드 응답 없음 (꺼졌을 수 있음, 팔은 arm_node 가 그 자리에서 힘 유지)"};
      }
      if (cancel_ && !sent_cancel) {
        ac_policy_->async_cancel_goal(gh);
        sent_cancel = true;
      }
      if (wall() > t_end) {
        ac_policy_->async_cancel_goal(gh);
        return mm::PolicyResult{false, "error", "정책 노드 응답 없음"};
      }
    }
    auto r = res.get();
    if (!r.result) {return mm::PolicyResult{false, "error", "결과 없음"};}
    const auto & rr = *r.result;
    if (sent_cancel && rr.reason != "ok" && rr.reason != "stopped" && rr.reason != "stopped_holding") {
      return mm::PolicyResult{false, "stopped", rr.message};
    }
    return mm::PolicyResult{rr.success, rr.reason, rr.message};
  }
  std::string wait_take(double timeout, double remind_at, const std::function<void()> & remind) override
  {
    {
      std::lock_guard<std::mutex> lk(confirm_mu_);
      confirm_ = false;
    }
    mm::TakeHooks h;
    h.now = wall;
    h.cancelled = [this]() {return cancel_.load();};
    h.confirm_wait = [this](double s) {
        std::unique_lock<std::mutex> lk(confirm_mu_);
        confirm_cv_.wait_for(lk, std::chrono::duration<double>(s), [this]() {return confirm_;});
        return confirm_;
      };
    h.sense = [this]() {return sense_.sense();};
    h.log = [this](const std::string & s) {log(s);};
    h.info = [this](const std::string & s) {RCLCPP_INFO(get_logger(), "%s", s.c_str());};
    h.diag = [this](const std::string & s) {diag(s);};
    return mm::wait_take(pull_, h, timeout, remind_at, remind);
  }
  Json path_q(const std::string & name) override
  {
    Json out = Json::array();
    auto d = read_json(seq_file_);
    if (d) {
      for (const auto & w : d->get(name).arr()) {out.push(w.get("q"));}
    }
    return out;
  }
  std::vector<bool> path_slow(const std::string & name) override
  {
    std::vector<bool> out;
    auto d = read_json(seq_file_);
    if (d) {
      for (const auto & w : d->get(name).arr()) {out.push_back(w.get("slow").truthy());}
    }
    return out;
  }
  Json hand_calib() override
  {
    auto c = read_json(home() + "/give_grid.json");    // handover.load_calib
    if (!c || !c->is_obj() || !c->get("points").truthy() || !c->has("u_ref")) {return Json();}
    std::lock_guard<std::mutex> lk(mu_);
    if (wrists_.truthy() && !c->has("w")) {c->set("w", wrists_.has("w") ? wrists_.get("w") : Json(640));}
    return *c;
  }
  Json arm_pose() override {return sense_.sense().get("q");}
  Json arm_sense() override {return sense_.sense();}
  Json hand_frame() override
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (wrists_.get("paused").truthy()) {return Json();}    // 카메라를 놓은 동안의 표시는 장면이 아님
    return wall() - wrists_t_ < 0.3 ? wrists_ : Json();
  }
  double now() override {return wall();}
  void sleep(double sec) override {sleep_s(sec);}
  bool hand_camera_ok() override
  {
    std::lock_guard<std::mutex> lk(mu_);
    return wall() - wrists_t_ < 2.0 && !wrists_.get("paused").truthy();
  }
  bool hand_camera_paused() override
  {
    std::lock_guard<std::mutex> lk(mu_);
    return wall() - wrists_t_ < 2.0 && wrists_.get("paused").truthy();
  }
  bool front_sees_person() override
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (front_.is_null() || wall() - front_t_ > 0.5) {return false;}
    double w = front_.has("w") ? front_.get("w").num() : 640.0;
    for (const auto & p : front_.get("people").arr()) {
      const Json & b = p.get("box");
      double u = (b[0].num() + b[2].num()) / 2;
      if (std::abs((u - w / 2) / (w / 2)) * (HFOV_DEG / 2) <= 25.0) {return true;}
    }
    return false;
  }
  // 라이다로 잰 사람까지 거리 [m] (0.8초 동안 잰 값의 중앙값). 못 재면 없음
  std::optional<double> person_dist() override
  {
    double hfov = hand_ ? hand_->hfov : HFOV_DEG;
    std::vector<double> vals;
    double t_end = wall() + 0.8;
    while (wall() < t_end && !cancel_) {
      Json m = hand_frame();
      auto pts = scan_points();
      const Json * per = m.truthy() ? mm::ho::biggest(m) : nullptr;
      auto u = per ? geo_torso_u(*per) : std::nullopt;
      if (u && pts) {
        double w = m.has("w") ? m.get("w").num() : 640.0;
        auto p = ap::find_person(*pts, {cam_x_, CAM_Y}, bearing_from_u(*u, w, hfov));
        if (p) {vals.push_back(std::hypot(p->first, p->second));}
      }
      sleep_s(0.1);
    }
    if (vals.size() < 3) {return std::nullopt;}
    std::sort(vals.begin(), vals.end());
    return vals[vals.size() / 2];
  }
  // 사람 쪽으로 천천히 가서 거리를 target 으로. 가면서 방향도 맞춤(steer). 앞으로만. 돈 각도 = last_drive_yaw [도]
  std::pair<bool, std::string> drive_to(double target) override
  {
    std::optional<std::pair<double, double>> xy0;
    std::optional<double> yaw0;
    {
      std::lock_guard<std::mutex> lk(mu_);
      xy0 = odom_xy_;
      yaw0 = yaw_;
    }
    if (!xy0) {return {false, "odom/라이다 없음"};}       // 파이썬: odom 없음 또는 ScanReader 가 안 만들어짐
    wait_arm_still();
    double prev = yaw0 ? *yaw0 : 0.0, turned = 0.0;
    last_drive_yaw_ = 0.0;
    double hfov = hand_ ? hand_->hfov : HFOV_DEG;
    double t_end = wall() + 15.0;
    std::optional<double> lost_since;
    std::string why = "시간 초과";
    mm::Stall stall(1.5, 0.01);
    while (wall() < t_end) {
      if (cancel_) {
        why = "멈춤";
        break;
      }
      std::pair<double, double> xy;
      std::optional<double> yaw;
      {
        std::lock_guard<std::mutex> lk(mu_);
        xy = *odom_xy_;
        yaw = yaw_;
      }
      if (yaw0 && yaw) {
        turned += std::atan2(std::sin(*yaw - prev), std::cos(*yaw - prev));
        prev = *yaw;
        last_drive_yaw_ = degrees(turned);
      }
      double dist = std::hypot(xy.first - xy0->first, xy.second - xy0->second);
      double moved = dist + 0.2 * std::abs(turned);     // 돌기만 해도 '움직임'
      if (stall.stuck(wall(), moved)) {
        why = stalled("거리 맞추기");
        break;
      }
      if (dist >= dist_max_move_) {
        why = mm::fmt("%.2f", dist_max_move_) + " m 까지만";
        break;
      }
      Json m = hand_frame();
      auto pts = scan_points();
      const Json * per = m.truthy() ? mm::ho::biggest(m) : nullptr;
      auto u = per ? geo_torso_u(*per) : std::nullopt;
      std::optional<ap::Pt> pos;
      if (u && pts) {
        double w = m.has("w") ? m.get("w").num() : 640.0;
        pos = ap::find_person(*pts, {cam_x_, CAM_Y}, bearing_from_u(*u, w, hfov));
      }
      if (!pos) {
        stall.pause();                                   // 일부러 멈춘 동안은 '안 움직임'으로 안 셈
        if (!lost_since) {lost_since = wall();}
        if (wall() - *lost_since > 0.5) {
          why = "사람을 놓침";
          break;
        }
        pub_cmd_->publish(Twist());
        sleep_s(0.05);
        continue;
      }
      lost_since.reset();
      if (std::hypot(pos->first, pos->second) <= target + 0.02) {
        why = "";
        break;
      }
      if (ap::front_clearance(*pts, 0.30, 0.35, pos) < 0.15) {   // 사람 말고 다른 게 앞에 있음
        why = "앞에 물체";
        break;
      }
      auto la = mm::steer(*pos, dist_speed_);
      Twist t;
      t.linear.x = la.first;
      t.angular.z = la.second;
      pub_cmd_->publish(t);
      sleep_s(0.05);
    }
    for (int i = 0; i < 3; ++i) {
      pub_cmd_->publish(Twist());
      sleep_s(0.05);
    }
    sleep_s(0.4);                                        // 완전히 선 뒤에 팔을 움직이도록
    return {why.empty(), why};
  }
  // /odom 방향을 보면서 제자리 회전. 성공 true
  bool turn(double deg) override
  {
    wait_arm_still();
    std::optional<double> y0;
    {
      std::lock_guard<std::mutex> lk(mu_);
      y0 = yaw_;
    }
    if (!y0) {
      log("/odom 이 없어서 회전 못 함");
      return false;
    }
    double goal = radians(deg), total = 0.0, prev = *y0;
    double t_end = wall() + 15.0;
    mm::Stall stall;
    while (wall() < t_end && !cancel_) {
      double y;
      {
        std::lock_guard<std::mutex> lk(mu_);
        y = *yaw_;
      }
      total += std::atan2(std::sin(y - prev), std::cos(y - prev));
      prev = y;
      double left = goal - total;
      if (std::abs(left) < radians(3)) {break;}
      if (stall.stuck(wall(), degrees(total))) {
        stalled("돌기");
        break;
      }
      Twist t;
      t.angular.z = std::max(-0.5, std::min(0.5, 1.2 * left));
      if (std::abs(t.angular.z) < 0.15) {t.angular.z = std::copysign(0.15, left);}
      pub_cmd_->publish(t);
      sleep_s(0.05);
    }
    pub_cmd_->publish(Twist());
    return !cancel_ && wall() < t_end;
  }
  // 다가가기(approach_node)를 끄고 응답 확인. 노드가 없으면 true, 응답이 없으면 false
  bool follow_off() override
  {
    if (!cli_follow_->wait_for_service(std::chrono::milliseconds(500))) {return true;}
    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    req->data = false;
    auto fut = cli_follow_->async_send_request(req).share();
    bool ok = fut.wait_for(std::chrono::seconds(2)) == std::future_status::ready && fut.get() && fut.get()->success;
    log(std::string("다가가기 끄기: ") + (ok ? "확인" : "응답 없음"));
    return ok;
  }
  void record(const std::string & cmd) override
  {
    String m;
    m.data = cmd;
    pub_rec_->publish(m);
  }
  // 임무 기록 (mission_record.py): ~/robot_logs/YYYYMMDD/mission.jsonl 한 줄, 칸마다 마지막 놓임 ~/robot_logs/slot_put.json
  void mission_record(const Json & rec) override
  {
    std::string d = diag_dir_ + "/" + strftime_now("%Y%m%d");
    std::filesystem::create_directories(d);
    std::ofstream f(d + "/mission.jsonl", std::ios::app);
    f << rec.dump() << "\n";
  }
  Json slot_put(int slot) override
  {
    auto d = read_json(diag_dir_ + "/slot_put.json");
    return d ? d->get(std::to_string(slot)) : Json();
  }
  void set_slot_put(int slot, const std::string & how) override
  {
    std::string p = diag_dir_ + "/slot_put.json";
    Json d = read_json(p).value_or(Json::object());
    if (!d.is_obj()) {d = Json::object();}
    Json e = Json::object();
    e.set("how", how);
    e.set("t", strftime_now("%Y-%m-%d %H:%M:%S"));
    d.set(std::to_string(slot), e);
    std::filesystem::create_directories(diag_dir_);
    {
      std::ofstream f(p + ".tmp");
      f << d.dump();
    }
    std::filesystem::rename(p + ".tmp", p);             // 쓰다 끊겨도 반쪽 파일이 남지 않게
  }
  bool use_pull() const override {return pull_.use_pull;}
  double dist_tol() const override {return dist_tol_;}
  double dist_max_move() const override {return dist_max_move_;}
  double last_drive_yaw() const override {return last_drive_yaw_;}
  std::string last_said() const override
  {
    std::lock_guard<std::mutex> lk(mu_);
    return last_said_;
  }
  std::string strftime(const char * f) override {return strftime_now(f);}

private:
  static std::string param_text(const rclcpp::ParameterValue & v)
  {
    switch (v.get_type()) {
      case rclcpp::ParameterType::PARAMETER_STRING: return v.get<std::string>();
      case rclcpp::ParameterType::PARAMETER_INTEGER: return std::to_string(v.get<int64_t>());
      case rclcpp::ParameterType::PARAMETER_DOUBLE: return std::to_string(static_cast<int64_t>(v.get<double>()));
      case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY: {
          std::string s;
          for (auto x : v.get<std::vector<int64_t>>()) {s += (s.empty() ? "" : ",") + std::to_string(x);}
          return s;
        }
      case rclcpp::ParameterType::PARAMETER_STRING_ARRAY: {
          std::string s;
          for (const auto & x : v.get<std::vector<std::string>>()) {s += (s.empty() ? "" : ",") + x;}
          return s;
        }
      default: return "";
    }
  }

  void set_arm_goal(std::shared_ptr<rclcpp_action::ClientGoalHandle<ArmRun>> gh,
    std::shared_future<rclcpp_action::ClientGoalHandle<ArmRun>::WrappedResult> res)
  {
    std::lock_guard<std::mutex> lk(mu_);
    arm_gh_ = gh;
    arm_res_ = res;
  }

  Json call_arm(const std::string & name)                // arm_ros.call
  {
    auto & c = name == "stop" ? cli_stop_ : cli_home_;
    Json r = Json::object();
    if (!c->wait_for_service(std::chrono::seconds(1))) {
      r.set("ok", false);
      r.set("msg", "/arm/" + name + " 없음");
      return r;
    }
    auto fut = c->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>()).share();
    if (fut.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
      r.set("ok", false);
      r.set("msg", "응답 없음");
      return r;
    }
    auto res = fut.get();
    size_t sp = res->message.find(' ');
    r.set("ok", static_cast<bool>(res->success));
    r.set("msg", sp == std::string::npos ? res->message : res->message.substr(sp + 1));
    return r;
  }
  Json arm_stop()
  {
    std::shared_ptr<rclcpp_action::ClientGoalHandle<ArmRun>> gh;
    {
      std::lock_guard<std::mutex> lk(mu_);
      gh = arm_gh_;
    }
    if (gh) {ac_arm_->async_cancel_goal(gh);}
    return call_arm("stop");
  }
  void arm_stop_async() {std::thread([this]() {arm_stop();}).detach();}

  // 팀 서버 명령의 진행·결과 (task_id 가 있을 때만). mobile_robot_link 가 TaskEvent 로 바꿈
  void mission_event(const std::string & task, const std::string & ev, const std::string & message = "")
  {
    if (task.empty()) {return;}
    Json e = Json::object();
    e.set("task", task);
    e.set("event", ev);
    e.set("message", message);
    String m;
    m.data = e.dump();
    pub_mev_->publish(m);
  }

  void diag(const std::string & s)                       // diag.diag_logger('mission'): ~/robot_logs/YYYYMMDD/mission.log
  {
    std::string d = diag_dir_ + "/" + strftime_now("%Y%m%d");
    std::filesystem::create_directories(d);
    std::ofstream f(d + "/mission.log", std::ios::app);
    auto tp = std::chrono::system_clock::now();
    int ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(tp.time_since_epoch()).count() % 1000);
    char b[8];
    std::snprintf(b, sizeof(b), ".%03d", ms);
    f << strftime_now("%H:%M:%S") << b << " " << s << "\n";
  }

  void on_scan(sensor_msgs::msg::LaserScan::SharedPtr m)
  {
    if (!tf_ok_) {
      try {
        auto t = tf_buf_->lookupTransform("base_link", m->header.frame_id, tf2::TimePointZero,
            tf2::durationFromSec(0.1));
        const auto & q = t.transform.rotation;
        std::lock_guard<std::mutex> lk(mu_);
        scan_tf_ = {t.transform.translation.x, t.transform.translation.y,
          std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))};
        tf_ok_ = true;
      } catch (const std::exception &) {
        return;
      }
    }
    std::lock_guard<std::mutex> lk(mu_);
    scan_ = m;
    scan_t_ = wall();
  }
  std::optional<std::vector<ap::Pt>> scan_points()
  {
    sensor_msgs::msg::LaserScan::SharedPtr m;
    ap::XYYaw tf;
    {
      std::lock_guard<std::mutex> lk(mu_);
      if (!scan_ || !tf_ok_ || wall() - scan_t_ > 0.5) {return std::nullopt;}
      m = scan_;
      tf = scan_tf_;
    }
    return ap::scan_to_points(m->ranges, m->angle_min, m->angle_increment, m->range_min, m->range_max, tf);
  }

  void wait_arm_still(double sec = 1.5)                  // mux 가 보는 /arm/state 가 '움직이는 중'이 아닐 때까지
  {
    double t_end = wall() + sec;
    while (ARM_MOVING.count(arm_state()) && wall() < t_end && !cancel_) {sleep_s(0.05);}
  }
  std::string stalled(const std::string & what)          // 바퀴에 명령했는데 안 움직임 → 무엇이 막는지 알리고 멈춤
  {
    pub_cmd_->publish(Twist());
    std::string why;
    {
      std::lock_guard<std::mutex> lk(mu_);
      why = mux_report_.empty() ? "wheel_guard 응답 없음 (robot 다시 켜기)" : mux_report_;
    }
    RCLCPP_WARN(get_logger(), "%s: 바퀴가 안 움직임 (%s)", what.c_str(), why.c_str());
    event("🚧", what + " 못 함: 바퀴가 안 움직임 (" + why + ")");
    return "바퀴가 안 움직임";
  }

  // ---------- 요청 ----------
  bool busy() const {return working_.load();}
  void start(std::function<std::string()> fn, const std::string & tid = "")
  {
    cancel_ = false;
    {
      std::lock_guard<std::mutex> lk(confirm_mu_);
      confirm_ = false;
    }
    if (worker_.joinable()) {worker_.join();}           // 이미 끝난 스레드 (busy 가 아님을 확인한 뒤에만 부름)
    working_ = true;
    worker_ = std::thread([this, fn, tid]() {
          mission_event(tid, "started");
          std::string result;
          try {
            result = fn();
          } catch (const std::exception & e) {         // 코드 문제로 임무가 죽어도 팔은 멈춘 채 들고 있고, 정리할 길을 남긴다
            RCLCPP_ERROR(get_logger(), "임무 중 오류: %s", e.what());
            event("❌", std::string("임무 중 오류: ") + e.what() + " → \"됐어\"로 공구를 제자리에");
            arm_stop();
            say("문제가 생겨서 멈췄어요. \"됐어\"라고 하시면 공구를 제자리에 넣을게요.");
            set_state("STOPPED");
            mission_event(tid, "stopped", std::string("임무 중 오류: ") + e.what());
            working_ = false;
            return;
          }
          mission_event(tid, result == "DONE" ? "done" : result == "STOPPED" ? "stopped" : "failed",
            result == "DONE" ? "" : result == "STOPPED" ? "멈춤" : last_said());
          if (result != "STOPPED") {set_state("IDLE");}
          working_ = false;
        });
  }

  void on_request(const std::string & data)
  {
    std::string cur;
    {
      std::lock_guard<std::mutex> lk(mu_);
      cur = cur_;
    }
    RCLCPP_INFO(get_logger(), "요청: %s (지금 %s)", data.c_str(), cur.c_str());
    auto d = mm::decide(data, cur, busy(), slots_, policy_slots_, [this](const std::string & n) {return has_path(n);});
    std::string tid, cmd;                                // 팀 서버 명령 (mobile_robot_link) 이면 결과를 /mission/event 로
    try {
      Json req = Json::parse(data);
      tid = req.get("task_id").is_str() ? req.get("task_id").str() :
        req.get("task_id").is_num() ? std::to_string(static_cast<int64_t>(req.get("task_id").num())) : "";
      cmd = req.get("cmd").is_str() ? req.get("cmd").str() : "";
    } catch (const std::exception &) {
    }
    if (!d.log.empty()) {log(d.log);}
    if (!d.say.empty()) {say(d.say);}
    if (d.act.empty() && !d.say.empty() && (cmd == "fetch" || cmd == "store" || cmd == "move" || cmd == "take")) {
      mission_event(tid, "failed", d.say);
    }
    if (d.act == "cancel") {
      cancel_ = true;
      confirm_cv_.notify_all();
      arm_stop_async();
    } else if (d.act == "confirm") {
      {
        std::lock_guard<std::mutex> lk(confirm_mu_);
        confirm_ = true;
      }
      confirm_cv_.notify_all();
    } else if (d.act == "recover") {
      start([this]() {return recover_last();});
    } else if (d.act == "fetch") {
      mm::MissionOptions o;
      o.take_timeout = take_timeout_;
      o.grasp_min = grasp_min_;
      o.hand = hand_;
      o.pick = d.pick;
      o.slot = d.slot;
      o.policy = d.policy;
      o.approach_up = approach_up_;
      o.start_up = start_up_;
      last_tool_ = d.tool;
      last_pick_ = d.pick;
      last_slot_ = d.slot;
      auto m = std::make_shared<mm::FetchMission>(*this, d.tool, o);
      start([this, m]() {
          std::string r;
          try {
            r = m->run();
          } catch (...) {
            keep_last(*m, true);
            throw;
          }
          keep_last(*m, true);
          return r;
        }, tid);
    } else if (d.act == "store") {
      mm::MissionOptions o;
      o.take_timeout = take_timeout_;
      o.grasp_min = grasp_min_;
      o.hand = hand_;
      last_tool_ = d.tool.empty() ? "tool" : d.tool;
      last_pick_ = d.pick;
      last_slot_ = d.slot;
      auto m = std::make_shared<mm::StoreMission>(*this, d.tool, *d.slot, d.pick, o);
      start([this, m]() {                              // 멈춘 뒤 "됐어" = 쥐고 있으면 그 칸에 좌표로 넣기
          std::string r;
          try {
            r = m->run();
          } catch (...) {
            keep_last(*m, false);
            throw;
          }
          keep_last(*m, false);
          return r;
        }, tid);
    } else if (d.act == "move") {                        // 칸 → 칸 (12-17 반납: 1 → 2, 오픈암이 2번에서 집어 감)
      mm::MissionOptions o;
      o.grasp_min = grasp_min_;
      o.policy = d.policy;
      o.approach_up = approach_up_;
      o.start_up = start_up_;
      last_tool_ = d.tool.empty() ? "tool" : d.tool;
      auto m = std::make_shared<mm::MoveMission>(*this, d.tool, *d.slot, *d.to, o);
      start([this, m]() {                              // 멈춘 뒤 "됐어" = 넣던 중이면 to 칸, 집던 중이면 from 칸에 좌표로
          std::string r;
          try {
            r = m->run();
          } catch (...) {
            keep_last(*m, true);
            last_pick_ = m->pick;
            last_slot_ = m->slot;
            throw;
          }
          keep_last(*m, true);
          last_pick_ = m->pick;
          last_slot_ = m->slot;
          return r;
        }, tid);
    } else if (d.act == "take") {                        // 오픈암 트레이에서 받기 (12-19): 3 → 들고 기다림(confirm) → 1
      mm::MissionOptions o;
      o.grasp_min = grasp_min_;
      o.approach_up = approach_up_;
      o.start_up = start_up_;
      last_tool_ = d.tool.empty() ? "tool" : d.tool;
      auto m = std::make_shared<mm::TakeMission>(*this, d.tool, *d.slot, *d.to, take_wait_, o);
      start([this, m]() {                              // 멈춘 뒤 "됐어" = 쥐고 있었으면 to 칸에 좌표로
          std::string r;
          try {
            r = m->run();
          } catch (...) {
            keep_last(*m, true);
            last_pick_ = m->pick;
            last_slot_ = m->slot;
            throw;
          }
          keep_last(*m, true);
          last_pick_ = m->pick;
          last_slot_ = m->slot;
          return r;
        }, tid);
    } else if (d.act == "home") {
      go_home(tid);
    }
  }
  void keep_last(const mm::FetchMission & m, bool fetch)
  {
    last_gave_ = m.gave;
    last_yaw_ = m.hand_yaw;
    last_by_policy_ = fetch && m.by_policy;
    last_policy_mid_ = fetch && m.policy_mid;
    last_near_slot_ = fetch && m.near_slot;
  }
  std::string recover_last()                             // STOPPED 뒤 정리: 가져오던 공구를 제자리에
  {
    std::string r = mm::recover(*this, last_tool_, last_gave_, last_yaw_, last_pick_, last_slot_, last_by_policy_,
        last_policy_mid_, last_near_slot_);
    if (r == "DONE") {last_by_policy_ = last_policy_mid_ = last_near_slot_ = false;}
    return r;
  }
  // "제자리로 가": 하는 중이면 멈추고 정리, 멈춘 상태면 정리, 아니면 팔 노드의 home
  void go_home(const std::string & tid = "")
  {
    if (busy()) {
      say("하던 걸 멈추고 공구를 제자리에 넣을게요.");
      event("🏠", "제자리로: 하던 걸 멈추고 공구를 제자리에");    // 화면에도 한 줄 (12-14 사용자)
      cancel_ = true;
      confirm_cv_.notify_all();
      arm_stop_async();
      std::thread([this, tid]() {
          while (busy()) {sleep_s(0.1);}
          std::string cur;
          {
            std::lock_guard<std::mutex> lk(mu_);
            cur = cur_;
          }
          if (cur == "STOPPED") {
            start([this]() {return recover_last();}, tid);
          } else {
            mission_event(tid, "done", "하던 작업이 끝남");
          }
        }).detach();
      return;
    }
    std::string cur;
    {
      std::lock_guard<std::mutex> lk(mu_);
      cur = cur_;
    }
    if (cur == "STOPPED") {
      say("공구를 제자리에 넣고 돌아갈게요.");
      event("🏠", "제자리로: 멈춘 공구를 제자리에 넣고 home");
      start([this]() {return recover_last();}, tid);
      return;
    }
    std::thread([this, tid]() {                          // 콜백 안에서 서비스 답을 기다리지 않게
        Json r = call_arm("home");
        if (r.get("ok").truthy()) {
          bool already = r.get("msg").str() == "already";
          say(already ? "이미 제자리에 있어요." : "제자리로 돌아갈게요.");
          event("🏠", already ? "이미 제자리" : "제자리로 돌아감");
          mission_event(tid, "done", already ? "already" : "");
        } else {
          std::string msg = r.get("msg").str();
          say(msg.empty() ? "팔이 준비되지 않았어요." : msg);
          event("⚠️", "제자리로 못 감: " + (msg.empty() ? std::string("팔이 준비되지 않음") : msg));
          mission_event(tid, "failed", msg.empty() ? "팔이 준비되지 않음" : msg);
        }
      }).detach();
  }

  // 파라미터
  double take_wait_ = 120.0;
  double take_timeout_, policy_timeout_, approach_up_, start_up_, grasp_min_, cam_x_, dist_tol_, dist_max_move_,
    dist_speed_;
  std::vector<std::string> slots_;
  std::string seq_file_;
  std::set<int> policy_slots_;
  std::string arm_backend_;
  mm::PullParams pull_;
  std::optional<mm::HandCfg> hand_;

  // 상태
  mutable std::mutex mu_;
  std::string cur_ = "IDLE", arm_topic_, mux_report_, last_said_, diag_dir_;
  double arm_topic_t_ = 0, wrists_t_ = 0, front_t_ = 0, scan_t_ = 0;
  Json wrists_, front_;
  std::optional<std::pair<double, double>> odom_xy_;
  std::optional<double> yaw_;
  std::atomic<double> last_drive_yaw_{0.0};
  std::atomic<bool> cancel_{false}, working_{false}, started_{false}, tf_ok_{false};
  std::mutex confirm_mu_;
  std::condition_variable confirm_cv_;
  bool confirm_ = false;
  std::thread worker_;
  std::string last_tool_, last_pick_, last_gave_;
  std::optional<int> last_slot_;
  double last_yaw_ = 0.0;
  bool last_by_policy_ = false, last_policy_mid_ = false, last_near_slot_ = false;
  std::shared_ptr<rclcpp_action::ClientGoalHandle<ArmRun>> arm_gh_;
  std::shared_future<rclcpp_action::ClientGoalHandle<ArmRun>::WrappedResult> arm_res_;
  JointSense sense_;
  sensor_msgs::msg::LaserScan::SharedPtr scan_;
  ap::XYYaw scan_tf_;

  // ROS
  std::shared_ptr<tf2_ros::Buffer> tf_buf_;
  std::shared_ptr<tf2_ros::TransformListener> tf_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<String>::SharedPtr sub_arm_, sub_mux_, sub_req_, sub_wr_, sub_front_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js_;
  rclcpp::Subscription<control_msgs::msg::DynamicJointState>::SharedPtr sub_dyn_;
  rclcpp::Publisher<String>::SharedPtr pub_state_, pub_say_, pub_event_, pub_rec_, pub_mev_;
  rclcpp::Publisher<Twist>::SharedPtr pub_cmd_;
  rclcpp_action::Client<ArmRun>::SharedPtr ac_arm_;
  rclcpp_action::Client<RunPolicy>::SharedPtr ac_policy_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr cli_stop_, cli_home_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr cli_follow_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, [](int) {g_stop = true;});
  std::signal(SIGTERM, [](int) {g_stop = true;});
  auto node = std::make_shared<MissionNode>();
  // 콜백(요청)은 짧게, 기다림은 임무 스레드에서 → 실행기 스레드 2개 (임무 스레드가 기다리는 답을 받는 쪽이 늘 비어 있게)
  rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 2);
  ex.add_node(node);
  std::thread spin([&ex]() {ex.spin();});
  while (!g_stop && rclcpp::ok()) {std::this_thread::sleep_for(std::chrono::milliseconds(50));}
  // 파이썬과 같음: 끌 때 팔에 따로 명령하지 않음 (robot 의 Ctrl+C 는 arm_node 도 같이 받아 그 자리에서 힘 유지)
  RCLCPP_INFO(node->get_logger(), "✅ 종료 완료");
  ex.cancel();
  spin.join();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
