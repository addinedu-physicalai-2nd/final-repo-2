// FleetLinkManager: 로봇 모듈 쪽(ROS, factory_interfaces) 입구·출구
//   보냄: TaskCommand  → /<module>/task/command        (reliable, depth 20)
//   받음: TaskEvent    ← /<module>/task/event          (reliable, depth 50) → on_event
//         ModuleState  ← /<module>/state               (transient_local)    → 모듈 상태 보관
//         MobileSlotState   ← /mobile/slots            (transient_local)    → on_slots
//         AssemblyTrayState ← /assembly/tray           (transient_local)    → 보관 (상태 JSON)
// 구독 콜백은 executor 스레드에서 돈다 (JobManager 와 같은 스레드)
#pragma once

#include "main_service/job_manager.hpp"

#include <factory_interfaces/msg/assembly_tray_state.hpp>
#include <factory_interfaces/msg/mobile_slot_state.hpp>
#include <factory_interfaces/msg/module_state.hpp>
#include <factory_interfaces/msg/task_command.hpp>
#include <factory_interfaces/msg/task_event.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <functional>
#include <map>
#include <string>
#include <vector>

namespace main_service
{

class FleetLinkManager
{
public:
  using OnEvent = std::function<void (const Event &)>;
  using OnSlots = std::function<void (const std::vector<std::string> &, bool known, int product_count)>;
  using OnState = std::function<void (const std::string & module, int state, const std::string & task_id,
      const std::string & message)>;
  using Log = std::function<void (const std::string &)>;
  using Clock = std::function<double ()>;        // 단조 시계 (초)

  FleetLinkManager(rclcpp::Node & node, const std::vector<std::string> & modules,
    OnEvent on_event, OnState on_state, OnSlots on_slots, Log log, Clock clock);

  void send(const Cmd & c);                       // JobManager 의 send 콜백
  void say(const std::string & text);             // /robot/say → (브리지 50→53) 모바일 tts_node 스피커
  std::string modules_json(double now) const;     // {"mobile":{state,task_id,...}|null, ...}
  std::string tray_json() const;                  // 조립 트레이 or null
  int product_count() const {return product_count_;}

private:
  rclcpp::Node & node_;
  OnEvent on_event_;
  OnState on_state_;
  OnSlots on_slots_;
  Log log_;
  Clock clock_;
  std::map<std::string, rclcpp::Publisher<factory_interfaces::msg::TaskCommand>::SharedPtr> cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr say_pub_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  std::map<std::string, factory_interfaces::msg::ModuleState> mod_state_;
  std::map<std::string, double> mod_seen_;
  factory_interfaces::msg::AssemblyTrayState tray_;
  bool have_tray_ = false;
  int product_count_ = -1;
};

}  // namespace main_service
