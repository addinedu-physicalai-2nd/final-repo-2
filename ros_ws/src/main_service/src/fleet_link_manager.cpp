#include "main_service/fleet_link_manager.hpp"

#include "main_service/json.hpp"

#include <sstream>
#include <utility>

using factory_interfaces::msg::AssemblyTrayState;
using factory_interfaces::msg::MobileSlotState;
using factory_interfaces::msg::ModuleState;
using factory_interfaces::msg::TaskCommand;
using factory_interfaces::msg::TaskEvent;

namespace main_service
{

namespace
{
const char * module_state_name(uint8_t s)
{
  switch (s) {
    case ModuleState::IDLE: return "idle";
    case ModuleState::RUNNING: return "running";
    case ModuleState::WAITING: return "waiting";
    case ModuleState::ERROR: return "error";
    case ModuleState::PAUSED: return "paused";
  }
  return "?";
}
}  // namespace

FleetLinkManager::FleetLinkManager(rclcpp::Node & node, const std::vector<std::string> & modules,
  OnEvent on_event, OnState on_state, OnSlots on_slots, Log log, Clock clock)
: node_(node), on_event_(std::move(on_event)), on_state_(std::move(on_state)), on_slots_(std::move(on_slots)),
  log_(std::move(log)),
  clock_(std::move(clock))
{
  const auto latched = rclcpp::QoS(1).reliable().transient_local();
  say_pub_ = node_.create_publisher<std_msgs::msg::String>("/robot/say", rclcpp::QoS(10).reliable());
  for (const auto & m : modules) {
    cmd_pub_[m] = node_.create_publisher<TaskCommand>("/" + m + "/task/command", rclcpp::QoS(20).reliable());
    subs_.push_back(node_.create_subscription<TaskEvent>("/" + m + "/task/event", rclcpp::QoS(50).reliable(),
        [this, m](const TaskEvent & e) {
          Event ev;
          ev.task_id = e.task_id;
          ev.module_id = e.module_id.empty() ? m : e.module_id;
          ev.state = e.state;
          ev.stage = e.stage;
          ev.progress = e.progress;
          ev.message = e.message;
          on_event_(ev);
        }));
    subs_.push_back(node_.create_subscription<ModuleState>("/" + m + "/state", latched,
        [this, m](const ModuleState & s) {
          mod_state_[m] = s;
          mod_seen_[m] = clock_();
          on_state_(m, s.state, s.task_id, s.message);
        }));
  }
  subs_.push_back(node_.create_subscription<MobileSlotState>("/mobile/slots", latched,
      [this](const MobileSlotState & s) {
        product_count_ = s.product_count;
        on_slots_(s.slot_tool, s.known, s.product_count);
      }));
  subs_.push_back(node_.create_subscription<AssemblyTrayState>("/assembly/tray", latched,
      [this](const AssemblyTrayState & t) {
        tray_ = t;
        have_tray_ = true;
      }));
}

void FleetLinkManager::say(const std::string & text)
{
  std_msgs::msg::String m;
  m.data = text;
  say_pub_->publish(m);
}

void FleetLinkManager::send(const Cmd & c)
{
  const auto it = cmd_pub_.find(c.module_id);
  if (it == cmd_pub_.end()) {
    log_("모듈 " + c.module_id + " 이 modules 설정에 없어 보내지 못함");
    return;
  }
  TaskCommand m;
  m.stamp = node_.now();
  m.task_id = c.task_id;
  m.module_id = c.module_id;
  m.station_id = c.station_id;
  m.type = c.type;
  m.tool = c.tool;
  m.slot = c.slot;
  m.area = c.area;
  m.count = c.count;
  m.target_task_id = c.target_task_id;
  m.utterance_id = c.utterance_id;
  m.job_id = c.job_id;
  if (it->second->get_subscription_count() == 0) {      // 보내기는 함 (ACCEPTED 가 없으면 JobManager 가 다시 보냄)
    log_("  주의: /" + c.module_id + "/task/command 구독자 없음 (모듈 꺼짐 또는 domain_bridge 확인)");
  }
  it->second->publish(m);
}

std::string FleetLinkManager::modules_json(double now) const
{
  std::ostringstream o;
  o << "{";
  bool first = true;
  for (const auto & [m, pub] : cmd_pub_) {
    (void)pub;
    o << (first ? "" : ",") << json_esc(m) << ":";
    first = false;
    const auto s = mod_state_.find(m);
    if (s == mod_state_.end()) {
      o << "null";
      continue;
    }
    o << "{\"state\":\"" << module_state_name(s->second.state) << "\",\"task_id\":" <<
      json_esc(s->second.task_id) << ",\"queue_len\":" << s->second.queue_len << ",\"message\":" <<
      json_esc(s->second.message) << ",\"age_s\":" << static_cast<int>(now - mod_seen_.at(m)) << "}";
  }
  o << "}";
  return o.str();
}

std::string FleetLinkManager::tray_json() const
{
  if (!have_tray_) {
    return "null";
  }
  std::ostringstream o;
  auto bools = [&o](const std::vector<bool> & v) {
      o << "[";
      for (size_t i = 0; i < v.size(); ++i) {
        o << (i ? "," : "") << (v[i] ? "true" : "false");
      }
      o << "]";
    };
  o << "{\"known\":" << (tray_.known ? "true" : "false") << ",\"product\":";
  bools(tray_.product);
  o << ",\"socket\":";
  bools(tray_.socket);
  o << ",\"plug\":";
  bools(tray_.plug);
  o << ",\"step_name\":" << json_esc(tray_.step_name) << ",\"done\":" << tray_.done << "}";
  return o.str();
}

}  // namespace main_service
