// DBManager: 기록 (5090 로컬 MySQL, db/schema.sql) + 관제 UI DB 탭의 조회·정리
//   기록: main_node 가 아래 시점마다 부름 → 큐에 넣고 기록 스레드가 MySQL 에 씀 (executor 를 막지 않음)
//     record_intent        음성·UI 명령이 들어왔을 때 (받은 작업 id, 무시면 "")
//     record_command       모듈에 명령을 보낼 때 (다시 보내기는 tries + 1)
//     record_event         모듈 이벤트를 받았을 때 (명령의 accepted_at·끝 상태도 채움)
//     record_job           작업이 시작·끝날 때
//     record_slots         모바일 칸이 바뀌었을 때 (바뀔 때만)
//     record_module_state  모듈 상태가 바뀌었을 때 (바뀔 때만)
//   조회·정리: HTTP 스레드가 http() 를 부름 (/api/db/...). 기록과 다른 연결
//   MySQL 이 없거나(빌드 때 libmysqlclient 없음) 연결이 안 되면 기록 없이 계속 (main 은 멈추지 않음)
#pragma once

#include "main_service/job_manager.hpp"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

struct MYSQL;

namespace main_service
{

struct DBConfig
{
  bool enabled = false;
  std::string host = "127.0.0.1";
  int port = 3306;
  std::string database = "factory";
  std::string user;
  std::string password;                           // 레포에 넣지 말 것 (환경변수 MAIN_DB_PASSWORD)
  std::string schema_file;                        // 켤 때 실행할 db/schema.sql ("" = 안 함)
  size_t max_queue = 20000;                       // 기록 대기열이 이보다 길면 버림 (DB 가 오래 멈췄을 때)
};

class DBManager
{
public:
  using Log = std::function<void (const std::string &)>;
  using Clock = std::function<double ()>;        // main 의 단조 시계 (Job.created 와 같은 기준)

  DBManager(DBConfig cfg, Log log, Clock mono);
  ~DBManager();

  bool connect();                                 // 연결 + 스키마 + 기록 스레드 시작. 실패하면 false (기록 없이 계속)
  bool enabled() const {return cfg_.enabled;}
  bool connected() const {return connected_;}
  std::map<std::string, int> last_job_seq();      // 종류(D, TB ...)별 DB 의 마지막 작업 번호 → JobManager::set_job_seq

  void record_intent(const Intent & in, const std::string & job_id);
  void record_command(const Cmd & c);
  void record_event(const Event & e);
  void record_job(const Job & j);
  void record_slots(const std::vector<std::string> & slot_tool, bool known);
  void record_module_state(const std::string & module, int state, const std::string & task_id,
    const std::string & message);

  // /api/db/... (HTTP 스레드). 돌려줌: {HTTP 상태, JSON}
  std::pair<int, std::string> http(const std::string & method, const std::string & path,
    const std::map<std::string, std::string> & query, const std::string & body);

private:
  void push(std::string sql);
  void writer();
  bool open(MYSQL *& m, const char * who);
  bool run_schema(MYSQL * m);
  std::string rows_json(const std::string & sql, long * total = nullptr);   // 읽기 연결 (rd_mtx_ 잡고 부름)
  std::string one_json(const std::string & sql);
  std::string count_of(const std::string & sql);
  bool exec_rd(const std::string & sql, long * affected = nullptr);
  std::string now() const;
  std::string ago(double mono_t) const;           // 단조 시각 → 로컬 시각 문자열

  DBConfig cfg_;
  Log log_;
  Clock mono_;
  std::atomic<bool> connected_{false};
  MYSQL * wr_ = nullptr;                          // 기록 스레드 전용
  MYSQL * rd_ = nullptr;                          // 조회·정리 (HTTP 스레드)
  std::mutex rd_mtx_;
  std::thread thread_;
  std::mutex q_mtx_;
  std::condition_variable q_cv_;
  std::deque<std::string> q_;
  bool stop_ = false;
  size_t dropped_ = 0;
  std::atomic<long> written_{0}, failed_{0};
  std::string last_error_;
  std::vector<std::string> last_slots_;           // 바뀔 때만 기록
  bool last_known_ = false;
  std::map<std::string, std::pair<int, std::string>> last_state_;   // 모듈 → (state, task_id)
};

}  // namespace main_service
