// arm_node (C++, 12-14 C++ 전환 ④): 파이썬 mobile_robot_arm/arm_node.py 를 그대로 옮김. 판단은 arm_core (gtest 로 파이썬과 같음 확인).
// 이름·토픽·서비스·액션·파라미터가 예전 파이썬과 같음 → launch·다른 노드 그대로 (되돌리기 arm_node_py 는 12-17 지움)
//
// 밑 (ros2_control 표준, 이름공간 /omx):
//   보냄  arm_controller / gripper_controller FollowJointTrajectory (같은 시각표로 둘 다. 멈추면 팔만 취소 → 그리퍼는 계속 쥠)
//         dynamixel_hardware_interface/set_dxl_torque (켤 땐 목표 = 지금 자세 먼저, 끌 땐 home 에서만)
//   읽음  joint_states, dynamixel_hardware_interface/dxl_state (힘 상태)
// 위 (예전과 같은 이름): /arm/state (10 Hz), /arm/support·done·stop·home (Trigger), /arm/run (ArmRun 액션),
//   /arm/lend (SetBool) + /arm/lend_alive (Bool): 정책 노드가 팔을 빌림. 2초 소식 없으면 거둠(stopped, 힘 유지)
// 힘은 home 이고 공구를 안 쥐었을 때만 뺌. 어떤 멈춤에서도 힘 유지.
#include <fstream>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "controller_manager_msgs/srv/set_hardware_component_state.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "dynamixel_interfaces/msg/dynamixel_state.hpp"
#include "mobile_robot_arm/arm_core.hpp"
#include "mobile_robot_interfaces/action/arm_run.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace ac = mobile_robot_arm;
using FJT = control_msgs::action::FollowJointTrajectory;
using FJTClient = rclcpp_action::Client<FJT>;
using FJTGoalHandle = rclcpp_action::ClientGoalHandle<FJT>;
using ArmRun = mobile_robot_interfaces::action::ArmRun;
using ArmRunGH = rclcpp_action::ServerGoalHandle<ArmRun>;
using SetBool = std_srvs::srv::SetBool;
using Trigger = std_srvs::srv::Trigger;
using String = std_msgs::msg::String;

namespace
{
constexpr double LEND_TIMEOUT = 2.0;
constexpr double STALE = 0.5;                            // arm_sense.STALE
constexpr int CODE_OK = 0, CODE_PATH = -4;
std::atomic<bool> g_stop{false};

double wall()   // 벽시계 [s] (파이썬 time.time()). 이름이 now 면 노드 안에선 rclcpp::Node::now() 가 잡힘 (12-14 노트북 빌드 오류)
{
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

void sleep_s(double s) {std::this_thread::sleep_for(std::chrono::duration<double>(s));}

std::string json_str(const std::string & s)
{
  std::string o = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') {o += '\\';}
    if (c == '\n') {
      o += "\\n";
      continue;
    }
    o += c;
  }
  return o + "\"";
}

std::string home_dir()
{
  const char * h = std::getenv("HOME");
  return h ? h : "";
}
}  // namespace

// 관절 값 읽기 (arm_sense.JointReader 의 pose·fresh 부분)
class JointReader
{
public:
  void on_js(const sensor_msgs::msg::JointState & m)
  {
    std::lock_guard<std::mutex> lk(mu_);
    for (size_t i = 0; i < m.name.size() && i < m.position.size(); ++i) {
      for (int j = 0; j < 6; ++j) {
        if (m.name[i] == ac::JOINT_NAMES[j]) {
          q_[j] = ac::rad_to_lerobot(j, m.position[i]);
          have_[j] = true;
        }
      }
    }
    t_ = wall();
  }
  bool fresh() const
  {
    std::lock_guard<std::mutex> lk(mu_);
    return fresh_locked();
  }
  std::optional<ac::Pose> pose() const
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (!fresh_locked()) {return std::nullopt;}
    return q_;
  }

private:
  bool fresh_locked() const
  {
    if (wall() - t_ >= STALE) {return false;}
    for (bool h : have_) {
      if (!h) {return false;}
    }
    return true;
  }
  mutable std::mutex mu_;
  ac::Pose q_{};
  std::array<bool, 6> have_{};
  double t_ = 0.0;
};

class ArmNode : public rclcpp::Node
{
public:
  ArmNode()
  : Node("arm_node")
  {
    seq_name_ = declare_parameter<std::string>("seq", "cycle");
    support_end_ = static_cast<int>(declare_parameter<int64_t>("support_end", 6));
    speed_ = declare_parameter<double>("speed", 1.5);
    release_at_home_ = declare_parameter<bool>("release_at_home", true);
    const auto ctrl = declare_parameter<std::string>("controller", "/omx/arm_controller/follow_joint_trajectory");
    const auto gctrl = declare_parameter<std::string>("gripper_controller", "/omx/gripper_controller/follow_joint_trajectory");
    // 팔 경로 = 저장소 mobile_robot_arm/config/tray_seq.json (12-17, 예전 ~/tray_seq.json). 가르치기·보정 도구가 같은 파일에 씀
    // → 빌드 없이 바로 적용. 다른 곳: 환경변수 TRAY_SEQ 또는 -p seq_file:=…
    const char * env_seq = std::getenv("TRAY_SEQ");
    seq_file_ = declare_parameter<std::string>("seq_file", env_seq && *env_seq ? std::string(env_seq) :
        home_dir() + "/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/config/tray_seq.json");
    if (!std::ifstream(seq_file_)) {RCLCPP_WARN(get_logger(), "팔 경로 파일 없음: %s (-p seq_file:=… 또는 TRAY_SEQ)", seq_file_.c_str());}

    cb_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions so;
    so.callback_group = cb_;
    sub_js_ = create_subscription<sensor_msgs::msg::JointState>(
      "/omx/joint_states", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {reader_.on_js(*m);}, so);
    sub_dxl_ = create_subscription<dynamixel_interfaces::msg::DynamixelState>(
      "/omx/dynamixel_hardware_interface/dxl_state", 10,
      [this](dynamixel_interfaces::msg::DynamixelState::ConstSharedPtr m) {on_dxl(*m);}, so);
    jtc_ = rclcpp_action::create_client<FJT>(this, ctrl, cb_);
    jtc_g_ = rclcpp_action::create_client<FJT>(this, gctrl, cb_);
    cli_torque_ = create_client<SetBool>("/omx/dynamixel_hardware_interface/set_dxl_torque",
        rclcpp::ServicesQoS(), cb_);
    // 12-20: 통신 오류(read error)로 controller_manager 가 팔 하드웨어·컨트롤러를 끄면 다시 켬 (전원·USB 가 살아 있으면 돌아옴)
    hw_name_ = declare_parameter<std::string>("hw_component", "mobile_robot_arm");
    recover_ctrls_ = declare_parameter<std::vector<std::string>>("recover_controllers",
        std::vector<std::string>{"joint_state_broadcaster", "arm_controller", "gripper_controller"});
    cli_hw_ = create_client<SetHW>(declare_parameter<std::string>("hw_state_service",
        "/omx/controller_manager/set_hardware_component_state"), rclcpp::ServicesQoS(), cb_);
    cli_sw_ = create_client<SwitchC>(declare_parameter<std::string>("switch_service",
        "/omx/controller_manager/switch_controller"), rclcpp::ServicesQoS(), cb_);

    pub_state_ = create_publisher<String>("/arm/state", 10);
    pub_event_ = create_publisher<String>("/robot/event", 10);
    pub_say_ = create_publisher<String>("/robot/say", 10);
    for (const char * name : {"support", "done", "stop", "home"}) {
      std::string cmd = name;
      srvs_.push_back(create_service<Trigger>("/arm/" + cmd,
        [this, cmd](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res) {on_trigger(cmd, *res);},
        rclcpp::ServicesQoS(), cb_));
    }
    run_srv_ = rclcpp_action::create_server<ArmRun>(this, "/arm/run",
        [](const rclcpp_action::GoalUUID &, std::shared_ptr<const ArmRun::Goal>) {
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<ArmRunGH>) {
          stop_ = true;
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<ArmRunGH> gh) {std::thread([this, gh]() {on_run(gh);}).detach();},
        rcl_action_server_get_default_options(), cb_);
    lend_srv_ = create_service<SetBool>("/arm/lend",
        [this](const std::shared_ptr<SetBool::Request> req, std::shared_ptr<SetBool::Response> res) {on_lend(*req, *res);},
        rclcpp::ServicesQoS(), cb_);
    sub_alive_ = create_subscription<std_msgs::msg::Bool>("/arm/lend_alive", 10,
        [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          if (m->data && state() == "moving_policy") {lend_t_ = wall();}
        }, so);
    // tick 은 겹쳐 돌지 않게 따로 (파이썬은 GIL 이 막아 줌)
    tick_cb_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {tick();}, tick_cb_);
    RCLCPP_INFO(get_logger(), "arm_node 시작 (C++, ros2_control, 경로 \"%s\" 받쳐줘 1~%d번, 속도 x%.1f)",
      seq_name_.c_str(), support_end_, speed_);
  }

  // 끌 때: 움직이면 멈추고 기다린 뒤, home 이고 공구를 안 쥐었을 때만 힘 OFF. 그 밖엔 힘 유지.
  void shutdown()
  {
    stop_ = true;
    double t_end = wall() + 2.0;
    while (busy() && wall() < t_end) {sleep_s(0.05);}
    if (busy()) {return;}
    auto q = reader_.pose();
    if (q && !holding_tool(&*q) && ac::at_home(*q, ac::load(seq_file_)) && torque_any_.load() == 1) {
      torque_set(false, 1.5);
    }
  }

private:
  // ---------- 상태 ----------
  std::string state() const
  {
    std::lock_guard<std::mutex> lk(dm_);
    return state_;
  }
  void set(const std::string & s, const std::string & msg = "")
  {
    std::lock_guard<std::mutex> lk(dm_);
    if (s != state_ || !msg.empty()) {
      std::string line = "팔 상태: " + state_ + " → " + s + (msg.empty() ? "" : " " + msg);
      RCLCPP_INFO(get_logger(), "%s", line.c_str());
    }
    state_ = s;
    msg_ = msg;
  }
  std::string msg() const
  {
    std::lock_guard<std::mutex> lk(dm_);
    return msg_;
  }
  void alert(const std::string & text, bool error = false)
  {
    if (error) {
      RCLCPP_ERROR(get_logger(), "%s", text.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "%s", text.c_str());
    }
  }
  void event(const std::string & icon, const std::string & text)
  {
    String m;
    m.data = "{\"icon\": " + json_str(icon) + ", \"text\": " + json_str(text) + ", \"src\": \"arm\"}";
    pub_event_->publish(m);
  }
  void on_dxl(const dynamixel_interfaces::msg::DynamixelState & m)
  {
    // 1 = 켜짐, 0 = 꺼짐, -1 = 아직 모름 (파이썬 None)
    bool all = !m.torque_state.empty(), any = false;
    for (bool b : m.torque_state) {
      all = all && b;
      any = any || b;
    }
    torque_ = all ? 1 : 0;
    torque_any_ = any ? 1 : 0;
  }
  bool busy() const {return working_.load();}

  std::optional<double> grip_cmd() const
  {
    std::lock_guard<std::mutex> lk(dm_);
    return grip_cmd_;
  }
  void set_grip_cmd(std::optional<double> g)
  {
    std::lock_guard<std::mutex> lk(dm_);
    grip_cmd_ = g;
  }
  bool holding_tool(const ac::Pose * q) const {return ac::holding_tool(q, grip_cmd());}

  void tick()
  {
    if (state() == "moving_policy" && wall() - lend_t_ > LEND_TIMEOUT) {
      std::lock_guard<std::mutex> lk(cmd_mu_);          // 그사이 정상으로 돌려받았을 수 있음 → 잠근 뒤 다시 확인
      if (state() == "moving_policy" && wall() - lend_t_ > LEND_TIMEOUT) {
        alert("정책 노드 소식 없음 → 팔은 그 자리에서 힘 유지 (stopped)", true);
        finish_lend("stopped", "정책 노드 소식 없음");
      }
    }
    bool fresh = reader_.fresh();
    std::string st = state();
    // 정책이 팔을 쓰는 중엔 offline 으로 바꾸지 않음 (다시 연결 처리가 그리퍼 명령을 보내 정책과 겹침)
    if (!fresh && !busy() && st != "offline" && st != "moving_policy") {
      {
        std::lock_guard<std::mutex> lk(dm_);
        resume_ = st == "idle" ? "idle" : "stopped";
      }
      set("offline", "팔 상태가 안 옴 (arm_control 켜졌나, USB·12V)");
    }
    if (fresh && state() == "offline" && !connecting_.exchange(true)) {   // 한 번만
      std::thread([this]() {on_connect();}).detach();
    }
    st = state();
    String m;
    m.data = st;
    pub_state_->publish(m);
    if (st == "offline") {
      if (off_since_ == 0.0) {off_since_ = wall();}
      if (wall() - off_since_ > 5.0 && !off_told_) {
        event("⚠️", "팔 연결 안 됨 (arm_control·USB·12V 확인)");
        off_told_ = true;
      }
    } else {
      off_since_ = 0.0;
      off_told_ = false;
    }
    if (st != "offline") {was_on_ = true;}   // 켤 때(아직 spawner 가 컨트롤러를 켜는 중)는 건드리지 않음
    if (was_on_ && st == "offline" && !fresh && off_since_ > 0.0 && wall() - off_since_ > 1.0 && wall() >= next_recover_ &&
        !recovering_.exchange(true)) {
      std::thread([this]() {recover();}).detach();
    } else if (st != "offline") {
      if (recover_tries_ > 0) {event("✅", "팔 다시 연결됨");}
      recover_tries_ = 0;
      next_recover_ = 0.0;
    }
    if (st != last_pub_) {
      auto ev = ac::arm_event(last_pub_, st);
      if (ev) {event(ev->first, ev->second);}
      last_pub_ = st;
    }
  }

  // 팔 하드웨어·컨트롤러 다시 켜기 (12-20). 값이 다시 오면 tick → on_connect 가 이어서 (home 이면 힘 OFF → idle)
  void recover()
  {
    const int n = ++recover_tries_;
    next_recover_ = wall() + ac::recover_delay(n);
    bool ok = false;
    std::string why = "controller_manager 서비스 없음";
    if (cli_hw_->service_is_ready() && cli_sw_->service_is_ready()) {
      auto rq = std::make_shared<SetHW::Request>();
      rq->name = hw_name_;
      rq->target_state.id = lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
      rq->target_state.label = "active";
      auto f = cli_hw_->async_send_request(rq).share();
      if (f.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
        why = "하드웨어 켜기 응답 없음";
      } else if (!f.get()->ok) {
        why = "하드웨어 켜기 거절 (USB·12V?)";
      } else {
        auto rs = std::make_shared<SwitchC::Request>();
        rs->activate_controllers = recover_ctrls_;
        rs->strictness = SwitchC::Request::BEST_EFFORT;
        rs->activate_asap = true;
        rs->timeout = rclcpp::Duration::from_seconds(2.0);
        auto g = cli_sw_->async_send_request(rs).share();
        ok = g.wait_for(std::chrono::seconds(3)) == std::future_status::ready && g.get()->ok;
        why = ok ? "" : "컨트롤러 켜기 실패";
      }
    }
    char buf[200];
    if (ok) {
      std::snprintf(buf, sizeof(buf), "팔 다시 연결 시도 %d번째: 제어기 다시 켬 (값이 오면 이어서)", n);
      event("🔁", buf);
    } else if (n == 1 || n % 5 == 0) {
      std::snprintf(buf, sizeof(buf), "팔 다시 연결 시도 %d번째 실패: %s → %.0f초마다 계속", n, why.c_str(), ac::recover_delay(n + 1));
      event("⚠️", buf);
    }
    recovering_ = false;
  }

  // 처음 (또는 다시) 팔 값이 들어옴: home 이면 힘 OFF → idle. 아니면 그 자리에서 힘 유지 (쥐었으면 꽉 → holding)
  void on_connect()
  {
    if (!busy()) {stop_ = false;}
    double t_end = wall() + 2.0;                          // 힘 상태(dxl_state)를 알 때까지 잠깐 기다림
    while (torque_.load() < 0 && wall() < t_end) {sleep_s(0.05);}
    auto d = ac::load(seq_file_);
    auto q = reader_.pose();
    if (!q) {
      connecting_ = false;
      return;
    }
    std::string resume;
    {
      std::lock_guard<std::mutex> lk(dm_);
      resume = resume_;
    }
    std::optional<bool> tq, ta;
    if (torque_.load() >= 0) {tq = torque_.load() == 1;}
    if (torque_any_.load() >= 0) {ta = torque_any_.load() == 1;}
    auto o = ac::connect(d, *q, resume, release_at_home_, tq, ta, grip_cmd());
    if (o.state == "idle") {
      if (o.torque_off) {torque_set(false);}
    } else if (o.held) {
      // 쥔 것으로 본다 (보내기가 실패해도): '제자리로'가 그리퍼를 여는 빈손 길이 아니라 pick 거꾸로(칸에 넣기)로 감
      ac::Pose hq = *q;
      hq[ac::GRIP] = ac::GRIP_FIRM;
      {
        std::lock_guard<std::mutex> lk(dm_);
        grip_cmd_ = ac::GRIP_FIRM;
        hold_q_ = hq;
      }
      if (o.send_firm) {send_traj({{hq, 0.05}}, true, false);}
    }
    set(o.state, o.msg);
    {
      std::lock_guard<std::mutex> lk(dm_);
      resume_.clear();
    }
    connecting_ = false;
  }

  // ---------- 힘 ----------
  bool torque_set(bool on, double timeout = 3.0)
  {
    if (!cli_torque_->wait_for_service(std::chrono::seconds(1))) {
      alert("set_dxl_torque 서비스 없음", true);
      return false;
    }
    auto done = [this, on]() {return on ? torque_.load() == 1 : torque_any_.load() == 0;};
    auto ask = [this](bool v) -> std::shared_ptr<SetBool::Response> {
        auto req = std::make_shared<SetBool::Request>();
        req->data = v;
        auto fut = cli_torque_->async_send_request(req).share();
        if (fut.wait_for(std::chrono::seconds(1)) != std::future_status::ready) {return nullptr;}
        return fut.get();
      };
    double t_end = wall() + timeout;
    auto r = ask(on);
    if (!on && r && r->message.rfind("Already", 0) == 0 && torque_any_.load() == 1) {
      // 드라이버는 '하나라도 꺼짐'이면 '이미 꺼짐'으로 답하고 아무것도 안 함 → 켰다가 다시 끔 (home 에서만 불림)
      ask(true);
      sleep_s(0.2);
      ask(false);
    }
    while (wall() < t_end && !done()) {sleep_s(0.02);}  // 'Already…' 답은 안 믿고 dxl_state 로 확인
    bool ok = done();
    RCLCPP_INFO(get_logger(), "팔 힘 %s: %s", on ? "ON" : "OFF", ok ? "확인" : "확인 못 함");
    if (!ok) {alert(std::string("팔 힘 ") + (on ? "ON" : "OFF") + " 확인 못 함", true);}
    return ok;
  }

  // 움직이기 전 힘 켜기. 켜기 전에 컨트롤러 목표를 지금 자세로 (손으로 옮긴 뒤 켜도 예전 목표로 튀지 않게)
  bool ensure_torque()
  {
    if (torque_.load() == 1) {return true;}
    auto q = reader_.pose();
    if (!q) {return false;}
    auto r = send_traj({{*q, 0.2}}, false, true);
    if (!r.first) {                                      // 목표를 못 맞췄으면 힘을 켜지 않음 (켜는 순간 예전 목표로 튐)
      alert("힘 켜기 전 목표 맞추기 실패: " + r.second, true);
      return false;
    }
    return torque_set(true);
  }

  // ---------- 컨트롤러에 보내기 ----------
  FJT::Goal make_goal(const std::vector<std::pair<ac::Pose, double>> & pts, bool gripper)
  {
    FJT::Goal goal;
    if (gripper) {
      goal.trajectory.joint_names = {ac::JOINT_NAMES[5]};
    } else {
      goal.trajectory.joint_names.assign(ac::JOINT_NAMES.begin(), ac::JOINT_NAMES.begin() + 5);
    }
    for (const auto & p : pts) {
      auto r = ac::to_rad(p.first);
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      if (gripper) {
        pt.positions = {r[5]};
      } else {
        pt.positions.assign(r.begin(), r.begin() + 5);
      }
      pt.velocities.assign(pt.positions.size(), 0.0);
      auto d = ac::to_duration(p.second);
      pt.time_from_start.sec = d.first;
      pt.time_from_start.nanosec = d.second;
      goal.trajectory.points.push_back(pt);
    }
    return goal;
  }

  FJTGoalHandle::SharedPtr send_goal(const FJTClient::SharedPtr & client, const FJT::Goal & goal)
  {
    if (!client->wait_for_action_server(std::chrono::seconds(2))) {return nullptr;}
    auto fut = client->async_send_goal(goal);           // std::shared_future
    if (fut.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {return nullptr;}
    return fut.get();                                    // 거절이면 nullptr
  }

  // seg = [(LeRobot 자세, 도착 s)]. 팔과 그리퍼를 같은 시각표로. (성공?, 이유).
  // 멈춤이면 팔 목표만 취소 → 팔은 그 자리에 서고 그리퍼는 계속 쥠. 시간 넘김·팔 값 끊김이면 실패 (멈춰 있음).
  std::pair<bool, std::string> send_traj(const std::vector<std::pair<ac::Pose, double>> & seg, bool gripper_only,
    bool hold_only)
  {
    auto pts = ac::prepare_points(seg, gripper_only, hold_only, grip_cmd(),
        (!gripper_only && !hold_only && !seg.empty() && ac::firm(seg[0].first)) ? reader_.pose() : std::nullopt);
    auto gh_g = send_goal(jtc_g_, make_goal(pts, true));  // 힘 켜기 전 맞추기도 그리퍼까지
    if (!gh_g) {return {false, "gripper_controller 가 목표를 받지 않음 (arm_control motion:=true)"};}
    FJTGoalHandle::SharedPtr gh = gh_g;
    FJTClient::SharedPtr cli = jtc_g_;
    if (!gripper_only) {
      gh = send_goal(jtc_, make_goal(pts, false));
      {
        std::lock_guard<std::mutex> lk(dm_);
        arm_gh_ = gh;
      }
      if (!gh) {return {false, "arm_controller 가 목표를 받지 않음 (arm_control motion:=true)"};}
      cli = jtc_;
    }
    auto res = cli->async_get_result(gh);                 // std::shared_future
    double t_limit = wall() + pts.back().second + 5.0;
    double stale_since = 0.0;
    while (res.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
      std::string why;
      if (stop_) {
        why = "stop";
      } else if (wall() > t_limit) {
        why = "움직임이 시간 안에 안 끝남";
      } else if (!reader_.fresh()) {
        if (stale_since == 0.0) {stale_since = wall();}
        if (wall() - stale_since > 1.0) {why = "움직이는 중 팔 상태가 끊김";}
      } else {
        stale_since = 0.0;
      }
      if (!why.empty()) {
        if (!gripper_only) {jtc_->async_cancel_goal(gh);}   // 팔만 세움 (그리퍼 목표는 그대로 → 계속 쥠)
        res.wait_for(std::chrono::seconds(2));
        return {false, why == "stop" ? "" : why};
      }
    }
    auto wr = res.get();
    int code = wr.result ? wr.result->error_code : -999;
    if (code == CODE_OK) {return {true, ""};}
    if (code == CODE_PATH) {return {false, "움직이다 무언가에 걸려 멈췄어요"};}
    return {false, "컨트롤러 오류 " + std::to_string(code) + " " + (wr.result ? wr.result->error_string : std::string())};
  }

  // 쥐기·열기 전에 팔이 정말 그 자리에 왔나 (1 단위 안, 최대 1.5 s)
  void settle(const ac::Pose & target, double tol = 1.0, double timeout = 1.5)
  {
    double t_end = wall() + timeout;
    while (wall() < t_end && !stop_) {
      auto q = reader_.pose();
      if (q && ac::dist(*q, target) < tol) {return;}
      sleep_s(0.02);
    }
  }

  // ---------- 실행 ----------
  std::pair<std::string, std::string> run_path(const ac::Path & path, const std::string & moving, const std::string & after)
  {
    set(moving);
    auto cur = reader_.pose();
    if (!cur) {
      set("error", "팔 상태가 안 옴");
      return {state(), msg()};
    }
    if (!ensure_torque()) {
      set("error", "팔 힘을 켜지 못함");
      return {state(), msg()};
    }
    ac::Pose prev = *cur;
    auto steps = ac::plan(*cur, path, grip_cmd(), speed_);
    for (size_t i = 0; i < steps.size(); ++i) {
      const auto & step = steps[i];
      if (stop_) {
        set("stopped", moving + " 멈춤");
        return {state(), msg()};
      }
      std::pair<bool, std::string> r{true, ""};
      if (step.kind == ac::Step::TRAJ) {
        for (const auto & p : step.seg) {
          auto bad = ac::wrap_risk(prev, p.first);
          if (!bad.empty()) {                              // 경계를 넘어 한 바퀴 돌 위험 → 움직이지 않음
            std::string s;
            for (size_t k = 0; k < bad.size(); ++k) {s += (k ? " / " : "") + bad[k];}
            alert("이동 거부 (한 바퀴 돌 위험): " + s, true);
            set("stopped", "관절이 경계를 넘어가 있음: 손으로 돌려 놓아야 함");
            return {state(), msg()};
          }
          prev = p.first;
        }
        r = send_traj(step.seg, false, false);
        if (r.first) {
          set_grip_cmd(step.seg.back().first[ac::GRIP]);
          if (i + 1 < steps.size() && steps[i + 1].kind == ac::Step::GRIP) {
            settle(step.seg.back().first);                // 손잡이를 제대로 감싸게 다 선 뒤 쥠
          }
        }
      } else if (step.kind == ac::Step::GRIP) {
        r = send_traj({{step.q, std::max(0.05, step.sec)}}, true, false);
        if (r.first) {set_grip_cmd(step.q[ac::GRIP]);}
      } else {
        double t_end = wall() + step.sec;
        while (wall() < t_end && !stop_) {sleep_s(0.02);}
      }
      if (!r.first) {
        set("stopped", r.second.empty() ? moving + " 멈춤" : r.second);
        if (!stop_) {alert("팔 멈춤: " + msg());}        // '멈춰'가 아닌 멈춤(부딪힘·시간 초과·컨트롤러 오류)은 화면에도
        return {state(), msg()};
      }
    }
    if (!path.empty()) {
      std::lock_guard<std::mutex> lk(dm_);
      hold_q_ = path.back().q;
    }
    auto q = reader_.pose();                              // 잰 자세로만 판단 (모르면 힘 유지)
    if (after == "idle" && release_at_home_ && q && ac::at_home(*q, ac::load(seq_file_))) {torque_set(false);}
    set(after);
    return {state(), msg()};
  }

  // run_path 가 예외로 죽어도 '움직이는 중'으로 굳지 않게: 팔을 세우고 error
  std::pair<std::string, std::string> run_guarded(const ac::BeginOut & job)
  {
    std::pair<std::string, std::string> out;
    try {
      out = run_path(job.path, job.moving, job.after);
    } catch (const std::exception & e) {
      alert(std::string("팔 동작 중 오류: ") + e.what(), true);
      stop_ = true;
      FJTGoalHandle::SharedPtr gh;
      {
        std::lock_guard<std::mutex> lk(dm_);
        gh = arm_gh_;
      }
      if (gh) {jtc_->async_cancel_goal(gh);}             // 팔을 그 자리에 세움 (그리퍼는 그대로 쥠)
      set("error", std::string("팔 동작 중 오류: ") + e.what());
      out = {state(), msg()};
    }
    working_ = false;
    return out;
  }

  // 명령 확인 (판단은 arm_core::begin). 'already' 의 부수 효과(힘 끄기·idle)도 여기서.
  ac::BeginOut begin(const std::string & cmd, const ac::Request & req = {})
  {
    ac::BeginIn in;
    in.cmd = cmd;
    in.req = req;
    {
      std::lock_guard<std::mutex> lk(dm_);
      in.state = state_;
      in.kind = kind_;
      in.grip_cmd = grip_cmd_;
      in.hold_q = hold_q_;
    }
    in.seq_name = seq_name_;
    in.support_end = support_end_;
    in.busy = busy();
    in.release_at_home = release_at_home_;
    in.cur = reader_.pose();
    auto d = ac::load(seq_file_);
    auto o = ac::begin(d, in);
    if (o.why == "already" && o.set_idle) {
      if (o.torque_off) {torque_set(false);}
      set("idle");
    }
    return o;
  }

  void start_job(const ac::BeginOut & job, const std::string & kind)
  {
    {
      std::lock_guard<std::mutex> lk(dm_);
      kind_ = kind;
    }
    stop_ = false;
    working_ = true;
    set(job.moving);
  }

  // ---------- 서비스·액션 ----------
  void on_trigger(const std::string & cmd, Trigger::Response & res)
  {
    if (cmd == "stop") {
      if (busy()) {
        stop_ = true;
        res.success = true;
        res.message = "멈추는 중";
      } else {
        res.success = true;
        res.message = "움직이는 중이 아님";
      }
      return;
    }
    ac::BeginOut job;
    {
      std::lock_guard<std::mutex> lk(cmd_mu_);
      job = begin(cmd);
      if (job.ok) {
        start_job(job, (cmd == "support" || cmd == "done") ? "tray" : "run");
        std::thread([this, job]() {run_guarded(job);}).detach();
      }
    }
    if (!job.ok && job.why != "already") {
      alert(cmd + " 거절 [" + state() + "] " + job.why);
      String m;
      m.data = ac::say_for(state());
      pub_say_->publish(m);
    }
    res.success = job.ok || job.why == "already";
    std::string w = job.why.empty() ? "시작" : job.why;
    res.message = state() + " " + w;
  }

  // 모방학습 정책 노드가 팔을 빌림(True) / 돌려줌(False). 빌려 간 동안 이 노드는 팔에 아무것도 보내지 않는다
  void on_lend(const SetBool::Request & req, SetBool::Response & res)
  {
    std::lock_guard<std::mutex> lk(cmd_mu_);
    if (req.data) {
      std::string kind;
      {
        std::lock_guard<std::mutex> l2(dm_);
        kind = kind_;
      }
      auto why = ac::lend_refusal(state(), busy(), kind);
      if (!why.empty()) {
        res.success = false;
        res.message = why;
        return;
      }
      {
        std::lock_guard<std::mutex> l2(dm_);
        kind_ = "policy";
      }
      lend_t_ = wall();
      set("moving_policy", "정책이 팔을 씀");
      res.success = true;
      res.message = "빌려줌";
      return;
    }
    if (state() != "moving_policy") {
      res.success = true;
      res.message = "빌려준 상태 아님 (" + state() + ")";
      return;
    }
    finish_lend("holding");
    res.success = true;
    res.message = "돌려받음";
  }

  // 정책이 끝난 자리를 이 노드의 기억(hold_q·grip_cmd)으로: 쥐고 있으면 꽉(GRIP_FIRM) 그대로 이어감
  void finish_lend(const std::string & st, const std::string & why = "")
  {
    auto q = reader_.pose();
    if (q) {
      std::lock_guard<std::mutex> lk(dm_);
      ac::Pose h = *q;
      hold_q_ = h;                                       // 팔 5개만 쓰임 (열 때 그리퍼는 GRIP_OPEN 으로 덮음)
      grip_cmd_ = ac::lend_grip_cmd((*q)[ac::GRIP]);
    }
    set(st, why);
  }

  void on_run(const std::shared_ptr<ArmRunGH> gh)
  {
    const auto g = gh->get_goal();
    ac::Request req;
    req.seq = g->seq;
    req.reverse = g->reverse;
    req.start = g->start;
    req.end = g->end;
    req.after = g->after;
    req.open_here = g->open_here;
    req.setup = g->setup;
    for (const auto & w : g->waypoints) {
      ac::Waypoint x;
      for (int m = 0; m < 5; ++m) {x.q[m] = w.q[m];}
      if (!std::isnan(w.gripper)) {x.gripper = w.gripper;}   // NaN = 지금 그리퍼 목표 그대로
      x.slow = w.slow;
      req.waypoints.push_back(x);
    }
    auto result = std::make_shared<ArmRun::Result>();
    ac::BeginOut job;
    {
      std::lock_guard<std::mutex> lk(cmd_mu_);
      job = begin("run", req);
      if (job.ok) {
        start_job(job, "run");
        if (gh->is_canceling()) {stop_ = true;}         // 시작 전에 온 멈춤도 지키기
      }
    }
    if (!job.ok) {
      alert("run 거절 [" + state() + "] " + job.why);
      result->ok = false;
      result->state = state();
      result->message = job.why;
      gh->abort(result);
      return;
    }
    auto fb = std::make_shared<ArmRun::Feedback>();
    fb->state = job.moving;
    gh->publish_feedback(fb);
    auto out = run_guarded(job);
    result->ok = out.first == job.after;
    result->state = out.first;
    result->message = out.second;
    if (gh->is_canceling()) {
      gh->canceled(result);
    } else if (result->ok) {
      gh->succeed(result);
    } else {
      gh->abort(result);
    }
  }

  // 파라미터
  std::string seq_name_, seq_file_;
  int support_end_ = 6;
  double speed_ = 1.5;
  bool release_at_home_ = true;

  // 상태 (dm_ 으로 보호)
  mutable std::mutex dm_;
  std::string state_ = "offline", msg_, kind_ = "tray", resume_;
  std::optional<double> grip_cmd_;                       // 마지막으로 보낸 그리퍼 목표 (≤ 10.5 = 꽉 쥐는 중)
  std::optional<ac::Pose> hold_q_;
  FJTGoalHandle::SharedPtr arm_gh_;

  std::mutex cmd_mu_;                                    // 명령 받기 (파이썬 self.lock)
  std::atomic<bool> stop_{false}, working_{false}, connecting_{false};
  std::atomic<int> torque_{-1}, torque_any_{-1};
  std::atomic<double> lend_t_{0.0};
  double off_since_ = 0.0;
  using SetHW = controller_manager_msgs::srv::SetHardwareComponentState;
  using SwitchC = controller_manager_msgs::srv::SwitchController;
  rclcpp::Client<SetHW>::SharedPtr cli_hw_;
  rclcpp::Client<SwitchC>::SharedPtr cli_sw_;
  std::string hw_name_;
  std::vector<std::string> recover_ctrls_;
  std::atomic<bool> recovering_{false}, was_on_{false};
  std::atomic<int> recover_tries_{0};
  std::atomic<double> next_recover_{0.0};
  bool off_told_ = false;
  std::string last_pub_;

  JointReader reader_;
  rclcpp::CallbackGroup::SharedPtr cb_, tick_cb_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js_;
  rclcpp::Subscription<dynamixel_interfaces::msg::DynamixelState>::SharedPtr sub_dxl_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_alive_;
  FJTClient::SharedPtr jtc_, jtc_g_;
  rclcpp::Client<SetBool>::SharedPtr cli_torque_;
  rclcpp::Publisher<String>::SharedPtr pub_state_, pub_event_, pub_say_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> srvs_;
  rclcpp::Service<SetBool>::SharedPtr lend_srv_;
  rclcpp_action::Server<ArmRun>::SharedPtr run_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  // Ctrl+C 를 직접 받음: 기본 처리는 신호가 오면 바로 통신을 닫아서 'home 이면 힘 OFF' 를 못 함
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, [](int) {g_stop = true;});
  std::signal(SIGTERM, [](int) {g_stop = true;});
  auto node = std::make_shared<ArmNode>();
  rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 4);
  ex.add_node(node);
  std::thread spin([&ex]() {ex.spin();});
  while (!g_stop && rclcpp::ok()) {std::this_thread::sleep_for(std::chrono::milliseconds(50));}
  // 실행기는 계속 돌려야 힘 끄기 서비스 답을 받음 → 끄는 일은 다른 스레드에서 (안의 기다림은 모두 시간 제한 있음)
  std::thread t([&node]() {node->shutdown();});
  t.join();
  RCLCPP_INFO(node->get_logger(), "✅ 종료 완료");
  ex.cancel();
  spin.join();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
