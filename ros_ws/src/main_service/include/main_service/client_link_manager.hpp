// ClientLinkManager: 사람 쪽(HTTP) 입구·출구
//   POST /voice_intent  ai_service 가 보낸 VoiceIntent JSON → 받은 줄(inbox)에 넣기만 함
//   GET  /api/state     상태 JSON (관제 UI 가 붙을 자리). 내용은 main_node 가 set_state() 로 채움
// HTTP 는 자기 스레드에서 돈다. JobManager 는 만지지 않음 → executor 스레드가 take() 로 꺼내 감
#pragma once

#include "main_service/job_manager.hpp"

#include <atomic>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace httplib
{
class Server;
}

namespace main_service
{

Intent parse_intent(const std::string & body);   // VoiceIntent JSON → Intent (ai_service README 형식)

class ClientLinkManager
{
public:
  using Log = std::function<void (const std::string &)>;
  using Fatal = std::function<void (const std::string &)>;   // 포트를 못 열었을 때 (main_node 가 끝냄)

  ClientLinkManager(std::string host, int port, Log log, Fatal fatal);
  ~ClientLinkManager();

  void start();
  void stop();
  std::deque<Intent> take();                      // 받은 의도 꺼내기 (executor 스레드)
  void set_state(std::string json);               // /api/state 내용 바꾸기

  const std::string & host() const {return host_;}
  int port() const {return port_;}

private:
  std::string host_;
  int port_;
  Log log_;
  Fatal fatal_;
  std::unique_ptr<httplib::Server> svr_;
  std::thread thread_;
  std::atomic<bool> stopping_{false};
  std::mutex in_mtx_, state_mtx_;
  std::deque<Intent> inbox_;
  std::string state_json_ = "{}";
};

}  // namespace main_service
