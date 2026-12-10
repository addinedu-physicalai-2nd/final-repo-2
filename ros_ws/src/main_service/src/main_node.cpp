// main_service (5090, 도메인 50): 음성 의도를 받아 모듈들에 작업을 시키고 결과를 모은다.
//
//   ai_service ─HTTP POST /voice_intent (VoiceIntent JSON)─▶ main_node ─▶ JobManager (작업 순서)
//   JobManager ─TaskCommand─▶ /<module>/task/command        (mobile 53 · assembly 52 · openarm 51, domain_bridge)
//   모듈       ─TaskEvent · ModuleState─▶ /<module>/task/event · /<module>/state
//   모바일     ─MobileSlotState─▶ /mobile/slots   (칸에 실린 공구)
//   조립 셀    ─AssemblyTrayState─▶ /assembly/tray
//   GET /api/state: 작업·모듈 상태 JSON (관제 UI 가 붙을 자리, 다른 PC 에서는 http://<5090 IP>:8090/api/state)
//
// JobManager 는 executor 스레드(구독·타이머)에서만 만짐. HTTP 스레드는 받은 의도를 줄에 넣기만 → 잠금은 줄·상태 문자열만
#include "main_service/job_manager.hpp"
#include "main_service/json.hpp"
#include "third_party/httplib.h"

#include <factory_interfaces/msg/assembly_tray_state.hpp>
#include <factory_interfaces/msg/mobile_slot_state.hpp>
#include <factory_interfaces/msg/module_state.hpp>
#include <factory_interfaces/msg/task_command.hpp>
#include <factory_interfaces/msg/task_event.hpp>
#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <ctime>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <sys/socket.h>

using namespace std::chrono_literals;
using factory_interfaces::msg::AssemblyTrayState;
using factory_interfaces::msg::MobileSlotState;
using factory_interfaces::msg::ModuleState;
using factory_interfaces::msg::TaskCommand;
using factory_interfaces::msg::TaskEvent;

namespace main_service
{

namespace
{
double mono()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string clock_str(const char * fmt)
{
  const std::time_t t = std::time(nullptr);
  std::tm tm{};
  localtime_r(&t, &tm);
  char buf[32];
  std::strftime(buf, sizeof(buf), fmt, &tm);
  return buf;
}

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

Intent parse_intent(const std::string & body)
{
  Intent in;
  in.utterance_id = json_str(body, "utterance_id");
  in.station_id = json_str(body, "station_id");
  in.module = json_str(body, "module");
  in.text = json_str(body, "text");
  in.action = json_str(body, "action");
  in.tool = json_str(body, "tool");
  in.area = json_str(body, "area");
  in.source = json_str(body, "source");
  in.slot = static_cast<int>(json_num(body, "slot", -1));
  in.count = static_cast<int>(json_num(body, "count", 0));
  return in;
}
}  // namespace

class MainNode : public rclcpp::Node
{
public:
  MainNode()
  : Node("main_service")
  {
    const auto modules = declare_parameter<std::vector<std::string>>(
      "modules", {"mobile", "assembly", "openarm"});
    http_host_ = declare_parameter<std::string>("http_host", "0.0.0.0");
    http_port_ = static_cast<int>(declare_parameter<int>("http_port", 8090));
    JobConfig cfg;
    cfg.assembly_area = declare_parameter<std::string>("assembly_area", cfg.assembly_area);
    cfg.openarm_area = declare_parameter<std::string>("openarm_area", cfg.openarm_area);
    cfg.resend_s = declare_parameter<double>("resend_s", cfg.resend_s);
    cfg.resend_max = static_cast<int>(declare_parameter<int>("resend_max", cfg.resend_max));
    cfg.slot_confirm_timeout_s = declare_parameter<double>("slot_confirm_timeout_s", cfg.slot_confirm_timeout_s);
    cfg.max_count = static_cast<int>(declare_parameter<int>("max_count", cfg.max_count));
    cfg.n_slots = static_cast<int>(declare_parameter<int>("mobile_slots", cfg.n_slots));
    cfg.id_prefix = "m" + clock_str("%m%d-%H%M%S") + "-";   // 다시 켜도 task_id 가 겹치지 않게 (모듈은 같은 id 를 무시)

    jm_ = std::make_unique<JobManager>(cfg,
        [this](const Cmd & c) {send(c);},
        [this](const std::string & s) {log(s);});

    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    for (const auto & m : modules) {
      cmd_pub_[m] = create_publisher<TaskCommand>("/" + m + "/task/command", rclcpp::QoS(20).reliable());
      subs_.push_back(create_subscription<TaskEvent>("/" + m + "/task/event", rclcpp::QoS(50).reliable(),
          [this, m](const TaskEvent & e) {on_event(m, e);}));
      subs_.push_back(create_subscription<ModuleState>("/" + m + "/state", latched,
          [this, m](const ModuleState & s) {
            mod_state_[m] = s;
            mod_seen_[m] = mono();
          }));
    }
    subs_.push_back(create_subscription<MobileSlotState>("/mobile/slots", latched,
        [this](const MobileSlotState & s) {
          jm_->on_slots(s.slot_tool, s.known, mono());
          product_count_ = s.product_count;
        }));
    subs_.push_back(create_subscription<AssemblyTrayState>("/assembly/tray", latched,
        [this](const AssemblyTrayState & t) {tray_ = t; have_tray_ = true;}));

    timer_ = create_wall_timer(50ms, [this] {step();});

    svr_.Post("/voice_intent", [this](const httplib::Request & req, httplib::Response & res) {
        Intent in = parse_intent(req.body);
        if (in.action.empty()) {
          res.status = 400;
          res.set_content("{\"ok\":false,\"error\":\"action 없음\"}", "application/json");
          return;
        }
        {
          std::lock_guard<std::mutex> lk(in_mtx_);
          inbox_.push_back(in);
        }
        res.status = 202;                                  // 받음 (처리는 executor 스레드에서 곧바로)
        res.set_content("{\"ok\":true}", "application/json");
      });
    svr_.Get("/api/state", [this](const httplib::Request &, httplib::Response & res) {
        std::lock_guard<std::mutex> lk(state_mtx_);
        res.set_header("Access-Control-Allow-Origin", "*");
        res.set_content(state_json_, "application/json");
      });
    // httplib 기본은 SO_REUSEPORT 까지 켬 → main_service 를 두 번 켜도 둘 다 8090 을 잡아 요청이 섞임. REUSEADDR 만
    svr_.set_socket_options([](socket_t sock) {
        int yes = 1;
        setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const void *>(&yes), sizeof(yes));
      });
    http_thread_ = std::thread([this] {
          if (!svr_.listen(http_host_, http_port_) && !stopping_) {
            RCLCPP_FATAL(get_logger(), "HTTP %s:%d 를 열지 못해 끝냄 (main_service 가 이미 켜져 있거나 다른 프로그램이 포트를 씀)",
            http_host_.c_str(), http_port_);
            rclcpp::shutdown();
          }
        });
    RCLCPP_INFO(get_logger(), "main_service 시작: VoiceIntent POST http://%s:%d/voice_intent, 상태 GET /api/state",
      http_host_.c_str(), http_port_);
  }

  ~MainNode() override
  {
    stopping_ = true;
    svr_.stop();
    if (http_thread_.joinable()) {
      http_thread_.join();
    }
  }

private:
  void send(const Cmd & c)
  {
    const auto it = cmd_pub_.find(c.module_id);
    if (it == cmd_pub_.end()) {
      log("모듈 " + c.module_id + " 이 modules 설정에 없어 보내지 못함");
      return;
    }
    TaskCommand m;
    m.stamp = now();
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
    if (it->second->get_subscription_count() == 0) {      // 보내기는 함 (ACCEPTED 가 없으면 JobManager 가 다시 보냄)
      log("  주의: /" + c.module_id + "/task/command 구독자 없음 (모듈 꺼짐 또는 domain_bridge 확인)");
    }
    it->second->publish(m);
  }

  void on_event(const std::string & module, const TaskEvent & e)
  {
    Event ev;
    ev.task_id = e.task_id;
    ev.module_id = e.module_id.empty() ? module : e.module_id;
    ev.state = e.state;
    ev.stage = e.stage;
    ev.progress = e.progress;
    ev.message = e.message;
    jm_->on_event(ev, mono());
  }

  void step()
  {
    std::deque<Intent> got;
    {
      std::lock_guard<std::mutex> lk(in_mtx_);
      got.swap(inbox_);
    }
    const double t = mono();
    for (const auto & in : got) {
      log("음성 [" + in.source + "] \"" + in.text + "\" → " + in.module + "/" + in.action +
        (in.tool.empty() ? "" : " " + in.tool) + (in.count > 0 ? " " + std::to_string(in.count) + "개" : ""));
      jm_->submit(in, t);
    }
    jm_->tick(t);
    if (++n_step_ % 4 == 0 || !got.empty()) {               // 상태 문자열은 0.2 s 마다
      std::string js = build_state(t);
      std::lock_guard<std::mutex> lk(state_mtx_);
      state_json_.swap(js);
    }
  }

  std::string build_state(double t) const
  {
    std::ostringstream o;
    o << "{\"jobs\":" << jm_->to_json() << ",\"modules\":{";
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
      o << "{\"state\":\"" << module_state_name(s->second.state) << "\",\"task_id\":" << json_esc(s->second.task_id) <<
        ",\"queue_len\":" << s->second.queue_len << ",\"message\":" << json_esc(s->second.message) <<
        ",\"age_s\":" << static_cast<int>(t - mod_seen_.at(m)) << "}";
    }
    o << "},\"mobile_product_count\":" << product_count_ << ",\"assembly_tray\":";
    if (!have_tray_) {
      o << "null";
    } else {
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
    }
    o << ",\"log\":[";
    for (size_t i = 0; i < log_.size(); ++i) {
      o << (i ? "," : "") << json_esc(log_[i]);
    }
    o << "]}";
    return o.str();
  }

  void log(const std::string & s)
  {
    RCLCPP_INFO(get_logger(), "%s", s.c_str());
    log_.push_back(clock_str("%H:%M:%S ") + s);
    if (log_.size() > 100) {
      log_.pop_front();
    }
  }

  std::unique_ptr<JobManager> jm_;
  std::map<std::string, rclcpp::Publisher<TaskCommand>::SharedPtr> cmd_pub_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  std::map<std::string, ModuleState> mod_state_;
  std::map<std::string, double> mod_seen_;
  AssemblyTrayState tray_;
  bool have_tray_ = false;
  int product_count_ = -1;
  rclcpp::TimerBase::SharedPtr timer_;
  std::deque<std::string> log_;
  size_t n_step_ = 0;

  std::string http_host_;
  int http_port_ = 8090;
  httplib::Server svr_;
  std::thread http_thread_;
  std::atomic<bool> stopping_{false};
  std::mutex in_mtx_, state_mtx_;
  std::deque<Intent> inbox_;
  std::string state_json_ = "{}";
};

}  // namespace main_service

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<main_service::MainNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
