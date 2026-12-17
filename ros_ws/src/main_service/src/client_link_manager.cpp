#include "main_service/client_link_manager.hpp"

#include "main_service/json.hpp"
#include "third_party/httplib.h"

#include <sys/socket.h>

#include <utility>

namespace main_service
{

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

ClientLinkManager::ClientLinkManager(std::string host, int port, Log log, Fatal fatal)
: host_(std::move(host)), port_(port), log_(std::move(log)), fatal_(std::move(fatal)),
  svr_(std::make_unique<httplib::Server>())
{
  svr_->Post("/voice_intent", [this](const httplib::Request & req, httplib::Response & res) {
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
  svr_->Get("/api/state", [this](const httplib::Request &, httplib::Response & res) {
      std::lock_guard<std::mutex> lk(state_mtx_);
      res.set_header("Access-Control-Allow-Origin", "*");
      res.set_content(state_json_, "application/json");
    });
  auto db = [this](const httplib::Request & req, httplib::Response & res) {
      res.set_header("Access-Control-Allow-Origin", "*");
      if (!db_api_) {
        res.status = 503;
        res.set_content("{\"ok\":false,\"error\":\"DB API 없음\"}", "application/json");
        return;
      }
      std::map<std::string, std::string> query;
      for (const auto & [k, v] : req.params) {
        query[k] = v;
      }
      const auto [code, js] = db_api_(req.method, req.matches[1], query, req.body);
      res.status = code;
      res.set_content(js, "application/json");
    };
  svr_->Get(R"(/api/db/([a-z_]+))", db);
  svr_->Post(R"(/api/db/([a-z_]+))", db);
  // httplib 기본은 SO_REUSEPORT 까지 켬 → main_service 를 두 번 켜도 둘 다 포트를 잡아 요청이 섞임. REUSEADDR 만
  svr_->set_socket_options([](socket_t sock) {
      int yes = 1;
      setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const void *>(&yes), sizeof(yes));
    });
}

void ClientLinkManager::set_web_dir(const std::string & dir)
{
  if (dir.empty() || !svr_->set_mount_point("/", dir)) {
    log_("관제 UI 폴더 없음: " + dir + " (화면 없이 /api 만)");
    return;
  }
  svr_->Get("/", [](const httplib::Request &, httplib::Response & res) {res.set_redirect("/index.html");});
}

ClientLinkManager::~ClientLinkManager()
{
  stop();
}

void ClientLinkManager::start()
{
  thread_ = std::thread([this] {
        if (!svr_->listen(host_, port_) && !stopping_) {
          fatal_("HTTP " + host_ + ":" + std::to_string(port_) +
          " 를 열지 못해 끝냄 (main_service 가 이미 켜져 있거나 다른 프로그램이 포트를 씀)");
        }
      });
  log_("HTTP 열림: 관제 UI http://" + host_ + ":" + std::to_string(port_) + "/ , VoiceIntent POST /voice_intent, "
    "상태 GET /api/state, DB /api/db/...");
}

void ClientLinkManager::stop()
{
  stopping_ = true;
  if (svr_) {
    svr_->stop();
  }
  if (thread_.joinable()) {
    thread_.join();
  }
}

std::deque<Intent> ClientLinkManager::take()
{
  std::deque<Intent> got;
  std::lock_guard<std::mutex> lk(in_mtx_);
  got.swap(inbox_);
  return got;
}

void ClientLinkManager::set_state(std::string json)
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  state_json_.swap(json);
}

}  // namespace main_service
