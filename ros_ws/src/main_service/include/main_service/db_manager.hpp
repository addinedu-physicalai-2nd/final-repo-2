// DBManager: 기록 자리 (5090 로컬 MySQL 예정). 지금은 연결하지 않고 받기만 한다 (db_enabled: false)
//   main_node 가 아래 시점마다 부름 → 나중에 MySQL 을 붙일 때 이 클래스 안만 채우면 됨 (다른 클래스는 그대로)
//     record_intent   음성 의도가 들어왔을 때 (받은 작업 id, 무시면 "")
//     record_command  모듈에 명령을 보낼 때 (다시 보내기 포함)
//     record_event    모듈 이벤트를 받았을 때
//     record_job      작업이 시작·끝날 때
//     record_slots    모바일 칸이 바뀌었을 때
#pragma once

#include "main_service/job_manager.hpp"

#include <functional>
#include <string>
#include <vector>

namespace main_service
{

struct DBConfig
{
  bool enabled = false;
  std::string host = "127.0.0.1";
  int port = 3306;
  std::string database = "factory";
  std::string user;
  std::string password;                           // 레포에 넣지 말 것 (환경변수·로컬 파일로)
};

class DBManager
{
public:
  using Log = std::function<void (const std::string &)>;

  DBManager(DBConfig cfg, Log log);

  bool connect();                                 // 지금: enabled 면 "아직 없음" 알림만
  bool enabled() const {return cfg_.enabled;}

  void record_intent(const Intent & in, const std::string & job_id);
  void record_command(const Cmd & c);
  void record_event(const Event & e);
  void record_job(const Job & j);
  void record_slots(const std::vector<std::string> & slot_tool, bool known);

private:
  DBConfig cfg_;
  Log log_;
};

}  // namespace main_service
