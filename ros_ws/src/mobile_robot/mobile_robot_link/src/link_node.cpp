// mobile_robot_link (12-14): 팀 서버(main_service) ↔ 모바일 안쪽 통역 노드. 판단은 link_core (ROS 없음, gtest).
// 토픽 이름은 module_id 파라미터로 (/mobile/…) — 노드 코드에 서버 쪽 절대 이름을 박지 않음 (factory_interfaces README).
//   받기  /<module>/task/command (TaskCommand, reliable depth 20)
//   보냄  /<module>/task/event (TaskEvent, reliable depth 50), /<module>/state (ModuleState, transient_local, 1초 + 바뀔 때)
//   안쪽  /mission/request·/mission/event·/mission/state, /arm/state + /arm/support·done·stop, /person/select,
//         /follow/enable·/follow/state, /robot/stop_lock, /robot/event (화면 한 줄)
//   go_area (12-17): 액션 /go_area (mobile_robot_navigation 의 go_area_server, navigation.launch 가 켬) 를 부름.
//         피드백 stage → TaskEvent RUNNING(stage), 결과 → SUCCEEDED/FAILED/CANCELED/REJECTED, 취소 = 액션 취소
//         (서버가 Nav2 목표 취소·도킹 노드 Ctrl+C 를 하고 둘 다 선 뒤 CANCELED. 바퀴 잠금은 core 가 먼저).
//         자리 이름·도킹 표는 서버 한 곳 (areas.yaml·docks.yaml). navigation.launch(cmd_vel_out:=/cmd_vel_nav)·docking.launch(mux:=true) 필요.
#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "factory_interfaces/msg/module_state.hpp"
#include "factory_interfaces/msg/task_command.hpp"
#include "factory_interfaces/msg/task_event.hpp"
#include "mobile_robot_interfaces/action/go_area.hpp"
#include "mobile_robot_link/link_core.hpp"
#include "mobile_robot_mission/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace lk = mobile_robot_link;
using TaskCommand = factory_interfaces::msg::TaskCommand;
using TaskEvent = factory_interfaces::msg::TaskEvent;
using ModuleState = factory_interfaces::msg::ModuleState;
using String = std_msgs::msg::String;
using Trigger = std_srvs::srv::Trigger;
using SetBool = std_srvs::srv::SetBool;
using GoArea = mobile_robot_interfaces::action::GoArea;
using GoHandle = rclcpp_action::ClientGoalHandle<GoArea>;

class LinkNode : public rclcpp::Node
{
public:
  LinkNode()
  : Node("mobile_robot_link"),
    core_(declare_parameter<std::string>("module_id", "mobile"))
  {
    station_id_ = declare_parameter<std::string>("station_id", "");
    go_ac_ = rclcpp_action::create_client<GoArea>(this, "go_area");
    const std::string ns = "/" + core_.module_id();
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    pub_ev_ = create_publisher<TaskEvent>(ns + "/task/event", rclcpp::QoS(50).reliable());
    pub_st_ = create_publisher<ModuleState>(ns + "/state", latched);
    pub_req_ = create_publisher<String>("/mission/request", 10);
    pub_lock_ = create_publisher<std_msgs::msg::Bool>("/robot/stop_lock", latched);
    pub_event_ = create_publisher<String>("/robot/event", 10);
    pub_say_ = create_publisher<String>("/robot/say", 10);
    sub_cmd_ = create_subscription<TaskCommand>(ns + "/task/command", rclcpp::QoS(20).reliable(),
        [this](const TaskCommand & c) {
          lk::Command x;
          x.task_id = c.task_id;
          x.module_id = c.module_id;
          x.type = c.type;
          x.tool = c.tool;
          x.area = c.area;
          x.target_task_id = c.target_task_id;
          x.slot = c.slot;
          apply(core_.on_command(x));
        });
    sub_ms_ = create_subscription<String>("/mission/state", rclcpp::QoS(1).transient_local(),
        [this](const String & m) {apply(core_.on_mission_state(m.data));});
    sub_me_ = create_subscription<String>("/mission/event", rclcpp::QoS(50).reliable(),
        [this](const String & m) {apply(core_.on_mission_event(m.data));});
    sub_arm_ = create_subscription<String>("/arm/state", 10, [this](const String & m) {apply(core_.on_arm_state(m.data));});
    sub_fol_ = create_subscription<String>("/follow/state", 10,
        [this](const String & m) {apply(core_.on_follow_state(m.data));});
    cli_["support"] = create_client<Trigger>("/arm/support");
    cli_["done"] = create_client<Trigger>("/arm/done");
    cli_["stop"] = create_client<Trigger>("/arm/stop");
    cli_["select"] = create_client<Trigger>("/person/select");
    cli_follow_ = create_client<SetBool>("/follow/enable");
    timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {publish_state(true);});
    RCLCPP_INFO(get_logger(), "서버 연결: %s/{task/command → task/event, state}", ns.c_str());
  }

private:
  // ---------- go_area 액션 (12-17) ----------
  void start_go_area(const std::string & area)
  {
    if (!go_ac_->action_server_is_ready()) {
      apply(core_.on_go_area_result(1, false, "go_area 서버 없음 (navigation.launch 를 켰는지)"));
      return;
    }
    GoArea::Goal g;
    g.area = area;
    rclcpp_action::Client<GoArea>::SendGoalOptions o;
    o.goal_response_callback = [this, area](GoHandle::SharedPtr h) {
        if (!h) {
          apply(core_.on_go_area_result(1, false, "go_area 서버가 목표를 거절함 (이미 다른 자리로 가는 중)"));
          return;
        }
        go_h_ = h;
        RCLCPP_INFO(get_logger(), "go_area(%s) 시작", area.c_str());
        if (go_cancel_pending_) {cancel_go_area();}   // 목표가 받아지기 전에 온 취소
      };
    o.feedback_callback = [this](GoHandle::SharedPtr, const std::shared_ptr<const GoArea::Feedback> f) {
        apply(core_.on_go_area_stage(f->stage, f->message));
      };
    o.result_callback = [this](const GoHandle::WrappedResult & r) {
        go_h_.reset();
        if (!r.result) {
          apply(core_.on_go_area_result(1, false, "go_area 결과 없음"));
          return;
        }
        RCLCPP_INFO(get_logger(), "go_area 끝 (code %u): %s", r.result->code, r.result->message.c_str());
        apply(core_.on_go_area_result(r.result->code, r.result->docked, r.result->message));
      };
    go_cancel_pending_ = false;
    go_ac_->async_send_goal(g, o);
  }

  void cancel_go_area()
  {
    if (!go_h_) {
      go_cancel_pending_ = true;
      return;
    }
    go_cancel_pending_ = false;
    go_ac_->async_cancel_goal(go_h_);               // 서버: Nav2 목표 취소·도킹 노드 Ctrl+C → 둘 다 선 뒤 CANCELED 결과
    RCLCPP_WARN(get_logger(), "go_area 취소 요청");
  }

  void apply(const lk::Out & o)
  {
    // 이벤트 먼저, 그다음 행동 (12-19): 행동(서비스 부르기)이 그 자리에서 실패하면 그 안에서 FAILED 를 먼저 보내고
    // 뒤늦게 ACCEPTED 가 나가 화면이 '받음·하는 중' 에 멈췄음 (come_to_person, /person/select 없음)
    for (const auto & e : o.events) {
      TaskEvent m;
      m.stamp = now();
      m.task_id = e.task_id;
      m.module_id = core_.module_id();
      m.state = e.state;
      m.stage = e.stage;
      m.progress = e.progress;
      m.message = e.message;
      pub_ev_->publish(m);
    }
    for (const auto & a : o.actions) {act(a);}
    for (const auto & l : o.logs) {
      RCLCPP_INFO(get_logger(), "%s", l.c_str());
      mobile_robot_mission::Json j = mobile_robot_mission::Json::object();
      j.set("icon", "🌐");
      j.set("text", l);
      j.set("src", "link");
      String s;
      s.data = j.dump();
      pub_event_->publish(s);
    }
    for (const auto & t : o.says) {
      String s;
      s.data = t;
      pub_say_->publish(s);
    }
    publish_state(false);
  }

  void act(const lk::Action & a)
  {
    switch (a.kind) {
      case lk::Action::MISSION: {
          String m;
          m.data = a.text;
          pub_req_->publish(m);
          break;
        }
      case lk::Action::LOCK: {
          std_msgs::msg::Bool m;
          m.data = a.flag;
          pub_lock_->publish(m);
          break;
        }
      case lk::Action::ARM:
      case lk::Action::SELECT: {
          const std::string name = a.kind == lk::Action::SELECT ? "select" : a.text;
          auto & c = cli_.at(name);
          if (!c->service_is_ready()) {
            apply(core_.on_service(name, false, c->get_service_name() + std::string(" 없음")));
            return;
          }
          c->async_send_request(std::make_shared<Trigger::Request>(),
            [this, name](rclcpp::Client<Trigger>::SharedFuture f) {
              auto r = f.get();
              apply(core_.on_service(name, r->success, r->message));
            });
          break;
        }
      case lk::Action::GO_AREA:
        start_go_area(a.text);
        break;
      case lk::Action::GO_CANCEL:
        cancel_go_area();
        break;
      case lk::Action::FOLLOW: {
          if (!cli_follow_->service_is_ready()) {
            if (a.flag) {apply(core_.on_service("follow", false, "/follow/enable 없음"));}
            return;
          }
          auto req = std::make_shared<SetBool::Request>();
          req->data = a.flag;
          const bool on = a.flag;
          cli_follow_->async_send_request(req, [this, on](rclcpp::Client<SetBool>::SharedFuture f) {
              auto r = f.get();
              if (on) {apply(core_.on_service("follow", r->success, r->message));}
            });
          break;
        }
    }
  }

  void publish_state(bool periodic)
  {
    const lk::State s = core_.state();
    const std::string key = std::to_string(s.state) + "|" + s.task_id + "|" + std::to_string(s.queue_len) + "|" + s.message;
    if (!periodic && key == last_key_) {return;}
    last_key_ = key;
    ModuleState m;
    m.stamp = now();
    m.module_id = core_.module_id();
    m.station_id = station_id_;
    m.state = s.state;
    m.task_id = s.task_id;
    m.queue_len = s.queue_len;
    m.message = s.message;
    pub_st_->publish(m);
  }

  lk::LinkCore core_;
  std::string station_id_, last_key_;
  rclcpp::Publisher<TaskEvent>::SharedPtr pub_ev_;
  rclcpp::Publisher<ModuleState>::SharedPtr pub_st_;
  rclcpp::Publisher<String>::SharedPtr pub_req_, pub_event_, pub_say_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_lock_;
  rclcpp::Subscription<TaskCommand>::SharedPtr sub_cmd_;
  rclcpp::Subscription<String>::SharedPtr sub_ms_, sub_me_, sub_arm_, sub_fol_;
  std::map<std::string, rclcpp::Client<Trigger>::SharedPtr> cli_;
  rclcpp::Client<SetBool>::SharedPtr cli_follow_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp_action::Client<GoArea>::SharedPtr go_ac_;
  GoHandle::SharedPtr go_h_;
  bool go_cancel_pending_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LinkNode>());
  rclcpp::shutdown();
  return 0;
}
