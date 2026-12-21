// main_service (5090, 도메인 50): 음성 의도를 받아 모듈들에 작업을 시키고 결과를 모은다.
//
//   ai_service ─HTTP─▶ ClientLinkManager ─take()─▶ main_node ─submit()─▶ JobManager (작업 순서)
//                      (/voice_intent, /api/state)                         │ send
//   모듈 ◀─TaskCommand── FleetLinkManager ◀──────────────────────────────────┘
//   모듈 ──TaskEvent · ModuleState · Slots · Tray──▶ FleetLinkManager ─on_event / on_slots─▶ JobManager
//   기록: 위 흐름마다 DBManager::record_* → 5090 로컬 MySQL (db/schema.sql). 관제 UI: http://<5090>:8090/
//
// main_node 는 네 객체를 만들고 서로 잇기만 한다. JobManager 는 executor 스레드(구독·타이머)에서만 만짐
#include "main_service/client_link_manager.hpp"
#include "main_service/db_manager.hpp"
#include "main_service/fleet_link_manager.hpp"
#include "main_service/job_manager.hpp"
#include "main_service/json.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using namespace std::chrono_literals;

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
}  // namespace

class MainNode : public rclcpp::Node
{
public:
  MainNode()
  : Node("main_service")
  {
    const auto modules = declare_parameter<std::vector<std::string>>(
      "modules", {"mobile", "assembly", "openarm"});
    const auto http_host = declare_parameter<std::string>("http_host", "0.0.0.0");
    const int http_port = static_cast<int>(declare_parameter<int>("http_port", 8090));
    JobConfig cfg;
    cfg.assembly_area = declare_parameter<std::string>("assembly_area", cfg.assembly_area);
    cfg.openarm_area = declare_parameter<std::string>("openarm_area", cfg.openarm_area);
    cfg.resend_s = declare_parameter<double>("resend_s", cfg.resend_s);
    cfg.resend_max = static_cast<int>(declare_parameter<int>("resend_max", cfg.resend_max));
    cfg.tool_dest = declare_parameter<std::string>("tool_dest", cfg.tool_dest);
    cfg.take_confirm_stage = declare_parameter<std::string>("take_confirm_stage", cfg.take_confirm_stage);
    cfg.mobile_parked = declare_parameter<bool>("mobile_parked", cfg.mobile_parked);
    cfg.tray_out = declare_parameter<bool>("tray_out", cfg.tray_out);
    cfg.go_areas = declare_parameter<std::vector<std::string>>("go_areas", cfg.go_areas);
    cfg.max_count = static_cast<int>(declare_parameter<int>("max_count", cfg.max_count));
    cfg.n_slots = static_cast<int>(declare_parameter<int>("mobile_slots", cfg.n_slots));
    cfg.slots_init = declare_parameter<std::vector<std::string>>("mobile_slots_init", std::vector<std::string>{});
    for (auto & [type, sec] : cfg.step_timeout_s) {            // yaml: step_timeout: {go_area: 180, ...}
      sec = declare_parameter<double>("step_timeout." + type, sec);
    }
    cfg.default_step_timeout_s = declare_parameter<double>("step_timeout.default", cfg.default_step_timeout_s);
    cfg.module_silence_s = declare_parameter<double>("module_silence_s", cfg.module_silence_s);
    cfg.id_prefix = "c" + clock_str("%m%d%H%M%S") + "-";    // task_id = c<켠 시각>-<번호>: 다시 켜도 안 겹침 (모듈은 같은 id 를 무시)
    DBConfig dbc;
    dbc.enabled = declare_parameter<bool>("db_enabled", dbc.enabled);
    dbc.host = declare_parameter<std::string>("db_host", dbc.host);
    dbc.port = static_cast<int>(declare_parameter<int>("db_port", dbc.port));
    dbc.database = declare_parameter<std::string>("db_name", dbc.database);
    dbc.user = declare_parameter<std::string>("db_user", dbc.user);
    if (const char * pw = std::getenv("MAIN_DB_PASSWORD")) {   // 비밀번호는 설정 파일 말고 환경변수로
      dbc.password = pw;
    }
    std::string share;
    try {
      share = ament_index_cpp::get_package_share_directory("main_service");
    } catch (...) {
    }
    dbc.schema_file = declare_parameter<std::string>("db_schema", share.empty() ? "" : share + "/db/schema.sql");
    const auto web_dir = declare_parameter<std::string>("web_dir", share.empty() ? "" : share + "/web");

    auto log = [this](const std::string & s) {this->log(s);};
    db_ = std::make_unique<DBManager>(dbc, log, mono);
    jm_ = std::make_unique<JobManager>(cfg,
        [this](const Cmd & c) {
          db_->record_command(c);
          fleet_->send(c);
        }, log);
    jm_->set_on_job([this](const Job & j) {db_->record_job(j);});
    jm_->set_say([this](const std::string & t) {fleet_->say(t);});
    fleet_ = std::make_unique<FleetLinkManager>(*this, modules,
        [this](const Event & e) {
          db_->record_event(e);
          jm_->on_event(e, mono());
        },
        [this](const std::string & m, int st, const std::string & tid, const std::string & msg) {
          db_->record_module_state(m, st, tid, msg);
          jm_->on_module_state(m, st, tid, msg, mono());
        },
        [this](const std::vector<std::string> & slot_tool, bool known, int) {
          db_->record_slots(slot_tool, known);
          jm_->on_slots(slot_tool, known, mono());
        }, log, mono);
    client_ = std::make_unique<ClientLinkManager>(http_host, http_port, log,
        [this](const std::string & why) {
          RCLCPP_FATAL(get_logger(), "%s", why.c_str());
          rclcpp::shutdown();
        });

    if (db_->connect()) {
      for (const auto & [kind, last] : db_->last_job_seq()) {   // 다시 켜도 작업 번호가 DB 와 안 겹치게 (D12 다음 D13)
        jm_->set_job_seq(kind, last);
      }
    }
    client_->set_db_api([this](const std::string & m, const std::string & p,
      const std::map<std::string, std::string> & q, const std::string & b) {return db_->http(m, p, q, b);});
    client_->set_web_dir(web_dir);
    client_->start();
    timer_ = create_wall_timer(50ms, [this] {step();});
  }

  ~MainNode() override
  {
    client_->stop();
  }

private:
  void step()
  {
    const std::deque<Intent> got = client_->take();
    const double t = mono();
    for (const auto & in : got) {
      log("음성 [" + in.source + "] \"" + in.text + "\" → " + in.module + "/" + in.action +
        (in.tool.empty() ? "" : " " + in.tool) + (in.count > 0 ? " " + std::to_string(in.count) + "개" : ""));
      capture_.clear();
      capturing_ = true;                                   // submit 이 남기는 로그 = 받았거나 안 받은 이유
      const std::string job = jm_->submit(in, t);
      capturing_ = false;
      db_->record_intent(in, job);
      if (!in.utterance_id.empty()) {                      // 화면이 보낸 명령의 결과 (UI 가 utterance_id 로 찾아 보여 줌)
        std::string why;
        for (const auto & c : capture_) {
          if (c.rfind("  ", 0) != 0) {                     // 들여쓴 줄(계획 세부)은 빼고 첫 줄
            why = c;
            break;
          }
        }
        results_.push_back({in.utterance_id, job, why});
        if (results_.size() > 20) {
          results_.pop_front();
        }
      }
    }
    jm_->tick(t);
    if (++n_step_ % 4 == 0 || !got.empty()) {               // 상태 문자열은 0.2 s 마다
      client_->set_state(build_state(t));
    }
  }

  std::string build_state(double t) const
  {
    std::ostringstream o;
    o << "{\"jobs\":" << jm_->to_json() << ",\"modules\":" << fleet_->modules_json(t) <<
      ",\"mobile_product_count\":" << fleet_->product_count() << ",\"assembly_tray\":" << fleet_->tray_json() <<
      ",\"db\":" << (db_->connected() ? "true" : "false") << ",\"results\":[";
    for (size_t i = 0; i < results_.size(); ++i) {
      o << (i ? "," : "") << "{\"id\":" << json_esc(results_[i].id) << ",\"job\":" << json_esc(results_[i].job) <<
        ",\"why\":" << json_esc(results_[i].why) << "}";
    }
    o << "],\"log\":[";
    for (size_t i = 0; i < log_.size(); ++i) {
      o << (i ? "," : "") << json_esc(log_[i]);
    }
    o << "]}";
    return o.str();
  }

  void log(const std::string & s)
  {
    RCLCPP_INFO(get_logger(), "%s", s.c_str());
    if (capturing_) {
      capture_.push_back(s);
    }
    log_.push_back(clock_str("%H:%M:%S ") + s);
    if (log_.size() > 100) {
      log_.pop_front();
    }
  }

  std::unique_ptr<DBManager> db_;
  std::unique_ptr<JobManager> jm_;
  std::unique_ptr<FleetLinkManager> fleet_;
  std::unique_ptr<ClientLinkManager> client_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::deque<std::string> log_;
  size_t n_step_ = 0;
  struct Result {std::string id, job, why;};
  std::deque<Result> results_;                             // 최근 명령 결과 (utterance_id 가 있는 것)
  std::vector<std::string> capture_;
  bool capturing_ = false;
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
