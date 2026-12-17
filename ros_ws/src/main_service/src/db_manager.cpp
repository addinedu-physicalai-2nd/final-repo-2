#include "main_service/db_manager.hpp"

#include "main_service/json.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <sstream>
#include <stdexcept>

#ifdef MAIN_HAVE_MYSQL
#include <mysql.h>
#endif

namespace main_service
{

namespace
{
// SQL 문자열 값 ('...'). utf8mb4 에서 따옴표·역슬래시는 한 바이트라 이 이스케이프로 안전
std::string sq(const std::string & s)
{
  std::string o = "'";
  for (const char c : s) {
    switch (c) {
      case '\0': o += "\\0"; break;
      case '\'': o += "\\'"; break;
      case '\\': o += "\\\\"; break;
      case '\n': o += "\\n"; break;
      case '\r': o += "\\r"; break;
      case '\x1a': o += "\\Z"; break;
      default: o += c;
    }
  }
  return o + "'";
}

std::string cut(const std::string & s, size_t n)    // VARCHAR 길이 (UTF-8 글자 중간에서 자르지 않음)
{
  if (s.size() <= n) {
    return s;
  }
  size_t k = n;
  while (k > 0 && (static_cast<unsigned char>(s[k]) & 0xC0) == 0x80) {
    --k;
  }
  return s.substr(0, k);
}

std::string num_or_null(int v, int null_if)
{
  return v == null_if ? "NULL" : std::to_string(v);
}

const char * ev_state(int st)
{
  static const char * n[] = {"accepted", "running", "succeeded", "failed", "canceled", "rejected"};
  return st >= 0 && st <= 5 ? n[st] : "failed";
}

const char * mod_state(int st)
{
  static const char * n[] = {"idle", "running", "waiting", "error", "paused"};
  return st >= 0 && st <= 4 ? n[st] : "offline";
}

std::string q(const std::map<std::string, std::string> & m, const std::string & k, const std::string & def = "")
{
  const auto it = m.find(k);
  return it == m.end() ? def : it->second;
}

int qi(const std::map<std::string, std::string> & m, const std::string & k, int def, int lo, int hi)
{
  try {
    const int v = std::stoi(q(m, k, std::to_string(def)));
    return v < lo ? lo : v > hi ? hi : v;
  } catch (...) {
    return def;
  }
}

bool is_date(const std::string & s)                 // YYYY-MM-DD
{
  if (s.size() != 10 || s[4] != '-' || s[7] != '-') {
    return false;
  }
  for (size_t i = 0; i < 10; ++i) {
    if (i != 4 && i != 7 && (s[i] < '0' || s[i] > '9')) {
      return false;
    }
  }
  return true;
}

std::vector<std::string> split_ids(const std::string & s)
{
  std::vector<std::string> out;
  std::string cur;
  for (const char c : s + ",") {
    if (c == ',' || c == ' ') {
      if (!cur.empty()) {
        out.push_back(cur);
      }
      cur.clear();
    } else if (std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_') {
      cur += c;
    }
  }
  return out;
}

std::pair<int, std::string> err(int code, const std::string & msg)
{
  return {code, "{\"ok\":false,\"error\":" + json_esc(msg) + "}"};
}
}  // namespace

DBManager::DBManager(DBConfig cfg, Log log, Clock mono)
: cfg_(std::move(cfg)), log_(std::move(log)), mono_(std::move(mono))
{
}

DBManager::~DBManager()
{
  {
    std::lock_guard<std::mutex> lk(q_mtx_);
    stop_ = true;
  }
  q_cv_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
#ifdef MAIN_HAVE_MYSQL
  if (rd_) {
    mysql_close(rd_);
  }
#endif
}

std::string DBManager::now() const
{
  const auto t = std::chrono::system_clock::now();
  const std::time_t s = std::chrono::system_clock::to_time_t(t);
  const int ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
      t.time_since_epoch()).count() % 1000);
  std::tm tm{};
  localtime_r(&s, &tm);
  char buf[40];
  std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm);
  char out[48];
  std::snprintf(out, sizeof(out), "%s.%03d", buf, ms);
  return out;
}

std::string DBManager::ago(double mono_t) const
{
  const double back = mono_ ? mono_() - mono_t : 0.0;
  const auto t = std::chrono::system_clock::now() - std::chrono::milliseconds(static_cast<long>(back * 1000.0));
  const std::time_t s = std::chrono::system_clock::to_time_t(t);
  const int ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
      t.time_since_epoch()).count() % 1000);
  std::tm tm{};
  localtime_r(&s, &tm);
  char buf[40];
  std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm);
  char out[48];
  std::snprintf(out, sizeof(out), "%s.%03d", buf, ms);
  return out;
}

// ---------------------------------------------------------------- 연결
bool DBManager::open(MYSQL *& m, const char * who)
{
#ifdef MAIN_HAVE_MYSQL
  m = mysql_init(nullptr);
  unsigned int timeout = 3;
  mysql_options(m, MYSQL_OPT_CONNECT_TIMEOUT, &timeout);
  mysql_options(m, MYSQL_SET_CHARSET_NAME, "utf8mb4");
  if (!mysql_real_connect(m, cfg_.host.c_str(), cfg_.user.c_str(), cfg_.password.c_str(), cfg_.database.c_str(),
      static_cast<unsigned int>(cfg_.port), nullptr, CLIENT_MULTI_STATEMENTS))
  {
    log_(std::string("DB 연결 실패 (") + who + "): " + mysql_error(m));
    mysql_close(m);
    m = nullptr;
    return false;
  }
  return true;
#else
  (void)m;
  (void)who;
  return false;
#endif
}

bool DBManager::run_schema(MYSQL * m)
{
#ifdef MAIN_HAVE_MYSQL
  if (cfg_.schema_file.empty()) {
    return true;
  }
  std::ifstream f(cfg_.schema_file);
  if (!f) {
    log_("DB 스키마 파일을 못 읽음: " + cfg_.schema_file + " (표가 이미 있으면 괜찮음)");
    return true;
  }
  std::stringstream ss;
  ss << f.rdbuf();
  if (mysql_query(m, ss.str().c_str()) != 0) {
    log_(std::string("DB 스키마 실행 실패: ") + mysql_error(m));
    return false;
  }
  do {                                                       // 여러 문장 결과를 다 비워야 다음 쿼리가 됨
    MYSQL_RES * r = mysql_store_result(m);
    if (r) {
      mysql_free_result(r);
    }
  } while (mysql_next_result(m) == 0);
  return true;
#else
  (void)m;
  return false;
#endif
}

bool DBManager::connect()
{
  if (!cfg_.enabled) {
    log_("DB 기록 꺼짐 (db_enabled: false)");
    return false;
  }
#ifndef MAIN_HAVE_MYSQL
  log_("DB 기록: libmysqlclient 없이 빌드됨 → 기록 없이 계속 (sudo apt install libmysqlclient-dev 후 다시 빌드)");
  cfg_.enabled = false;
  return false;
#else
  if (!open(wr_, "기록") || !run_schema(wr_) || !open(rd_, "조회")) {
    log_("DB 기록 없이 계속 (" + cfg_.user + "@" + cfg_.host + ":" + std::to_string(cfg_.port) + "/" + cfg_.database +
      "). 처음이면 db/setup_mysql.sh, 비밀번호는 MAIN_DB_PASSWORD");
    if (wr_) {
      mysql_close(wr_);
      wr_ = nullptr;
    }
    cfg_.enabled = false;
    return false;
  }
  connected_ = true;
  thread_ = std::thread([this] {writer();});
  log_("DB 연결: " + cfg_.user + "@" + cfg_.host + ":" + std::to_string(cfg_.port) + "/" + cfg_.database);
  return true;
#endif
}

void DBManager::push(std::string sql)
{
  if (!connected_) {
    return;
  }
  std::lock_guard<std::mutex> lk(q_mtx_);
  if (q_.size() >= cfg_.max_queue) {
    ++dropped_;
    return;
  }
  q_.push_back(std::move(sql));
  q_cv_.notify_one();
}

void DBManager::writer()
{
#ifdef MAIN_HAVE_MYSQL
  std::string last_err;
  for (;;) {
    std::string sql;
    {
      std::unique_lock<std::mutex> lk(q_mtx_);
      q_cv_.wait(lk, [this] {return stop_ || !q_.empty();});
      if (q_.empty()) {
        break;                                                // stop_ + 다 씀
      }
      sql = std::move(q_.front());
      q_.pop_front();
    }
    for (int attempt = 0; attempt < 2; ++attempt) {
      if (wr_ && mysql_query(wr_, sql.c_str()) == 0) {
        ++written_;
        break;
      }
      const unsigned int code = wr_ ? mysql_errno(wr_) : 2006;
      const std::string e = wr_ ? mysql_error(wr_) : "연결 없음";
      if ((code == 2006 || code == 2013) && attempt == 0) {   // 서버가 끊김 → 한 번 다시 연결
        if (wr_) {
          mysql_close(wr_);
        }
        wr_ = nullptr;
        open(wr_, "기록 재연결");
        continue;
      }
      ++failed_;
      if (e != last_err) {                                    // 같은 오류는 한 번만 로그
        log_("DB 기록 실패: " + e + " (" + cut(sql, 120) + ")");
        last_err = e;
      }
      break;
    }
  }
  if (wr_) {
    mysql_close(wr_);
    wr_ = nullptr;
  }
#endif
}

std::map<std::string, int> DBManager::last_job_seq()
{
  std::map<std::string, int> seq;
#ifdef MAIN_HAVE_MYSQL
  if (!connected_) {
    return seq;
  }
  std::lock_guard<std::mutex> lk(rd_mtx_);
  if (mysql_query(rd_, "SELECT job_id FROM jobs") != 0) {
    return seq;
  }
  MYSQL_RES * r = mysql_store_result(rd_);
  if (!r) {
    return seq;
  }
  while (MYSQL_ROW row = mysql_fetch_row(r)) {
    const std::string id = row[0] ? row[0] : "";
    size_t k = 0;
    while (k < id.size() && std::isalpha(static_cast<unsigned char>(id[k]))) {
      ++k;
    }
    if (k == 0 || k == id.size()) {
      continue;
    }
    try {
      const int n = std::stoi(id.substr(k));
      int & cur = seq[id.substr(0, k)];
      cur = std::max(cur, n);
    } catch (...) {
    }
  }
  mysql_free_result(r);
#endif
  return seq;
}

// ---------------------------------------------------------------- 기록
void DBManager::record_intent(const Intent & in, const std::string & job_id)
{
  if (!connected_) {
    return;
  }
  push("INSERT INTO voice_intents (created_at, utterance_id, station_id, source, module, action, tool, slot, area, "
    "count, text, job_id) VALUES (" + sq(now()) + "," + sq(cut(in.utterance_id, 64)) + "," + sq(cut(in.station_id, 32)) +
    "," + sq(cut(in.source, 16)) + "," + sq(cut(in.module, 16)) + "," + sq(cut(in.action, 32)) + "," +
    sq(cut(in.tool, 32)) + "," + num_or_null(in.slot, -1) + "," + sq(cut(in.area, 32)) + "," +
    num_or_null(in.count, 0) + "," + sq(cut(in.text, 255)) + "," + (job_id.empty() ? "NULL" : sq(job_id)) + ")");
}

void DBManager::record_command(const Cmd & c)
{
  if (!connected_) {
    return;
  }
  push("INSERT INTO task_commands (task_id, job_id, module, type, tool, slot, area, count, target_task_id, sent_at) "
    "VALUES (" + sq(c.task_id) + "," + (c.job_id.empty() ? "NULL" : sq(c.job_id)) + "," + sq(c.module_id) + "," +
    sq(c.type) + "," + sq(cut(c.tool, 32)) + "," + num_or_null(c.slot, -1) + "," + sq(cut(c.area, 32)) + "," +
    num_or_null(c.count, 0) + "," + sq(c.target_task_id) + "," + sq(now()) + ") "
    "ON DUPLICATE KEY UPDATE tries = tries + 1");
}

void DBManager::record_event(const Event & e)
{
  if (!connected_) {
    return;
  }
  const std::string t = now();
  push("INSERT INTO task_events (created_at, task_id, module, state, stage, message, progress) VALUES (" + sq(t) +
    "," + sq(cut(e.task_id, 48)) + "," + sq(cut(e.module_id, 16)) + "," + sq(ev_state(e.state)) + "," +
    sq(cut(e.stage, 64)) + "," + sq(cut(e.message, 512)) + "," +
    (e.progress < 0.0 ? std::string("NULL") : std::to_string(e.progress)) + ")");
  if (e.state <= RUNNING) {
    push("UPDATE task_commands SET accepted_at = COALESCE(accepted_at, " + sq(t) + ") WHERE task_id = " + sq(e.task_id));
  } else {
    push("UPDATE task_commands SET accepted_at = COALESCE(accepted_at, " + sq(t) + "), finished_at = " + sq(t) +
      ", final_state = " + sq(ev_state(e.state)) + ", final_message = " + sq(cut(e.message, 512)) +
      " WHERE task_id = " + sq(e.task_id) + " AND final_state IS NULL");
  }
}

void DBManager::record_job(const Job & j)
{
  if (!connected_) {
    return;
  }
  std::string plan;
  int done = 0;
  for (const auto & p : j.plan) {
    plan += (plan.empty() ? "" : " → ") + p.label;
    done += p.status == 2 ? 1 : 0;
  }
  const bool ended = j.status == JobStatus::Succeeded || j.status == JobStatus::Failed ||
    j.status == JobStatus::Canceled;
  const std::string t = now();
  const std::string fin = ended ? sq(t) : "NULL";
  const std::string dur = ended ? std::to_string(j.finished - j.created) : "NULL";
  push("INSERT INTO jobs (job_id, kind, title, status, tool, slot, count, dest, station_id, utterance_id, text, plan, "
    "steps_done, message, created_at, started_at, finished_at, duration_s) VALUES (" + sq(j.id) + "," +
    sq(cut(j.kind, 16)) + "," + sq(cut(j.title, 128)) + "," + sq(status_name(j.status)) + "," + sq(cut(j.tool, 32)) +
    "," + num_or_null(j.slot, -1) + "," + std::to_string(j.count) + "," + sq(cut(j.dest, 32)) + "," +
    sq(cut(j.in.station_id, 32)) + "," + sq(cut(j.in.utterance_id, 64)) + "," + sq(cut(j.in.text, 255)) + "," +
    sq(cut(plan, 1024)) + "," + std::to_string(done) + "," + sq(cut(j.message, 512)) + "," + sq(ago(j.created)) + "," +
    (j.status == JobStatus::Running ? sq(t) : "NULL") + "," + fin + "," + dur + ") "
    "ON DUPLICATE KEY UPDATE status = VALUES(status), plan = VALUES(plan), steps_done = VALUES(steps_done), "
    "slot = VALUES(slot), message = VALUES(message), started_at = COALESCE(started_at, VALUES(started_at)), "
    "finished_at = VALUES(finished_at), duration_s = VALUES(duration_s)");
}

void DBManager::record_slots(const std::vector<std::string> & slot_tool, bool known)
{
  if (!connected_ || (slot_tool == last_slots_ && known == last_known_)) {
    return;
  }
  last_slots_ = slot_tool;
  last_known_ = known;
  push("INSERT INTO mobile_slots (created_at, main_slot, aux_slot, known) VALUES (" + sq(now()) + "," +
    sq(slot_tool.size() > 0 ? cut(slot_tool[0], 32) : "") + "," + sq(slot_tool.size() > 1 ? cut(slot_tool[1], 32) : "") +
    "," + (known ? "1" : "0") + ")");
}

void DBManager::record_module_state(const std::string & module, int state, const std::string & task_id,
  const std::string & message)
{
  if (!connected_) {
    return;
  }
  const auto it = last_state_.find(module);
  if (it != last_state_.end() && it->second.first == state && it->second.second == task_id) {
    return;
  }
  last_state_[module] = {state, task_id};
  push("INSERT INTO module_states (created_at, module, state, task_id, message) VALUES (" + sq(now()) + "," +
    sq(cut(module, 16)) + "," + sq(mod_state(state)) + "," + sq(cut(task_id, 48)) + "," + sq(cut(message, 255)) + ")");
}

// ---------------------------------------------------------------- 조회·정리 (HTTP 스레드)
std::string DBManager::rows_json(const std::string & sql, long * total)
{
#ifdef MAIN_HAVE_MYSQL
  if (mysql_query(rd_, sql.c_str()) != 0) {
    const unsigned int code = mysql_errno(rd_);
    if (code == 2006 || code == 2013) {                      // 끊김 → 다시 연결 한 번
      mysql_close(rd_);
      rd_ = nullptr;
      if (!open(rd_, "조회 재연결") || mysql_query(rd_, sql.c_str()) != 0) {
        throw std::runtime_error(rd_ ? mysql_error(rd_) : "DB 연결 없음");
      }
    } else {
      throw std::runtime_error(mysql_error(rd_));
    }
  }
  MYSQL_RES * r = mysql_store_result(rd_);
  if (!r) {
    return "[]";
  }
  const unsigned int nf = mysql_num_fields(r);
  MYSQL_FIELD * f = mysql_fetch_fields(r);
  std::ostringstream o;
  o << "[";
  bool first = true;
  while (MYSQL_ROW row = mysql_fetch_row(r)) {
    o << (first ? "" : ",") << "{";
    first = false;
    for (unsigned int i = 0; i < nf; ++i) {
      o << (i ? "," : "") << json_esc(f[i].name) << ":";
      if (!row[i]) {
        o << "null";
      } else if (IS_NUM(f[i].type) && f[i].type != MYSQL_TYPE_TIMESTAMP) {
        o << row[i];
      } else {
        o << json_esc(row[i]);
      }
    }
    o << "}";
  }
  o << "]";
  if (total) {
    *total = static_cast<long>(mysql_num_rows(r));
  }
  mysql_free_result(r);
  return o.str();
#else
  (void)sql;
  (void)total;
  return "[]";
#endif
}

std::string DBManager::count_of(const std::string & sql)
{
  const std::string o = one_json(sql);                      // {"COUNT(*)":12}
  const size_t c = o.rfind(':');
  return c == std::string::npos ? "0" : o.substr(c + 1, o.size() - c - 2);
}

std::string DBManager::one_json(const std::string & sql)
{
  const std::string a = rows_json(sql);
  return a.size() > 2 ? a.substr(1, a.size() - 2) : "null";
}

bool DBManager::exec_rd(const std::string & sql, long * affected)
{
#ifdef MAIN_HAVE_MYSQL
  if (mysql_query(rd_, sql.c_str()) != 0) {
    throw std::runtime_error(mysql_error(rd_));
  }
  if (affected) {
    *affected += static_cast<long>(mysql_affected_rows(rd_));
  }
  return true;
#else
  (void)sql;
  (void)affected;
  return false;
#endif
}

std::pair<int, std::string> DBManager::http(const std::string & method, const std::string & path,
  const std::map<std::string, std::string> & query, const std::string & body)
{
  if (!connected_) {
    return {200, "{\"ok\":false,\"enabled\":" + std::string(cfg_.enabled ? "true" : "false") +
      ",\"connected\":false,\"error\":\"DB 꺼짐 또는 연결 안 됨 (main_service 로그 확인)\"}"};
  }
  std::lock_guard<std::mutex> lk(rd_mtx_);
  try {
    if (method == "GET" && path == "summary") {
      size_t pending;
      {
        std::lock_guard<std::mutex> ql(q_mtx_);
        pending = q_.size();
      }
      std::ostringstream o;
      o << "{\"ok\":true,\"connected\":true,\"database\":" << json_esc(cfg_.database) << ",\"tables\":" <<
        one_json("SELECT (SELECT COUNT(*) FROM jobs) jobs, (SELECT COUNT(*) FROM task_commands) task_commands, "
                 "(SELECT COUNT(*) FROM task_events) task_events, (SELECT COUNT(*) FROM voice_intents) voice_intents, "
                 "(SELECT COUNT(*) FROM module_states) module_states, (SELECT COUNT(*) FROM mobile_slots) mobile_slots") <<
        ",\"status\":" << rows_json("SELECT status, COUNT(*) n FROM jobs GROUP BY status") <<
        ",\"range\":" << one_json("SELECT MIN(created_at) oldest, MAX(created_at) newest FROM jobs") <<
        ",\"size_kb\":" << one_json("SELECT ROUND(SUM(data_length + index_length) / 1024) kb FROM information_schema.tables "
                                    "WHERE table_schema = DATABASE()") <<
        ",\"writer\":{\"pending\":" << pending << ",\"written\":" << written_.load() << ",\"failed\":" << failed_.load() <<
        ",\"dropped\":" << dropped_ << "}}";
      return {200, o.str()};
    }
    if (method == "GET" && path == "jobs") {                 // ?status=&kind=&q=&from=&to=&limit=&offset=
      std::string w = " WHERE 1=1";
      const std::string st = q(query, "status"), kd = q(query, "kind"), tx = q(query, "q");
      const std::string from = q(query, "from"), to = q(query, "to");
      if (!st.empty()) {
        w += " AND status = " + sq(st);
      }
      if (!kd.empty()) {
        w += " AND kind = " + sq(kd);
      }
      if (!tx.empty()) {
        w += " AND (job_id LIKE " + sq("%" + tx + "%") + " OR title LIKE " + sq("%" + tx + "%") + " OR text LIKE " +
          sq("%" + tx + "%") + " OR message LIKE " + sq("%" + tx + "%") + ")";
      }
      if (is_date(from)) {
        w += " AND created_at >= " + sq(from);
      }
      if (is_date(to)) {
        w += " AND created_at < DATE_ADD(" + sq(to) + ", INTERVAL 1 DAY)";
      }
      const int limit = qi(query, "limit", 50, 1, 500), offset = qi(query, "offset", 0, 0, 1000000);
      const std::string total = count_of("SELECT COUNT(*) FROM jobs" + w);
      return {200, "{\"ok\":true,\"total\":" + total + ",\"rows\":" +
        rows_json("SELECT job_id, kind, title, status, tool, count, dest, text, plan, steps_done, message, created_at, "
                  "started_at, finished_at, duration_s FROM jobs" + w + " ORDER BY created_at DESC LIMIT " +
                  std::to_string(limit) + " OFFSET " + std::to_string(offset)) + "}"};
    }
    if (method == "GET" && path == "job") {                  // ?id=TB3 → 작업 + 명령 + 이벤트
      const std::string id = q(query, "id");
      if (id.empty()) {
        return err(400, "id 없음");
      }
      return {200, "{\"ok\":true,\"job\":" + one_json("SELECT * FROM jobs WHERE job_id = " + sq(id)) +
        ",\"commands\":" + rows_json("SELECT * FROM task_commands WHERE job_id = " + sq(id) + " ORDER BY sent_at") +
        ",\"events\":" + rows_json("SELECT e.* FROM task_events e JOIN task_commands c ON c.task_id = e.task_id "
                                   "WHERE c.job_id = " + sq(id) + " ORDER BY e.id") +
        ",\"intents\":" + rows_json("SELECT * FROM voice_intents WHERE job_id = " + sq(id)) + "}"};
    }
    if (method == "GET" && (path == "intents" || path == "module_states" || path == "mobile_slots" || path == "events")) {
      static const std::map<std::string, std::string> table = {
        {"intents", "voice_intents"}, {"module_states", "module_states"}, {"mobile_slots", "mobile_slots"},
        {"events", "task_events"}};
      const std::string t = table.at(path);
      std::string w = " WHERE 1=1";
      const std::string tx = q(query, "q"), md = q(query, "module");
      if (!md.empty() && path != "intents" && path != "mobile_slots") {
        w += " AND module = " + sq(md);
      }
      if (!tx.empty()) {
        w += path == "intents" ? " AND (text LIKE " + sq("%" + tx + "%") + " OR action LIKE " + sq("%" + tx + "%") + ")" :
          path == "mobile_slots" ? " AND (main_slot LIKE " + sq("%" + tx + "%") + " OR aux_slot LIKE " + sq("%" + tx + "%") + ")" :
          " AND (message LIKE " + sq("%" + tx + "%") + " OR task_id LIKE " + sq("%" + tx + "%") + ")";
      }
      const int limit = qi(query, "limit", 100, 1, 1000), offset = qi(query, "offset", 0, 0, 1000000);
      return {200, "{\"ok\":true,\"total\":" + count_of("SELECT COUNT(*) FROM " + t + w) + ",\"rows\":" +
        rows_json("SELECT * FROM " + t + w + " ORDER BY id DESC LIMIT " + std::to_string(limit) + " OFFSET " +
                  std::to_string(offset)) + "}"};
    }
    if (method == "GET" && path == "stats") {
      return {200, "{\"ok\":true,\"daily\":" + rows_json("SELECT * FROM v_daily_jobs ORDER BY day DESC, kind LIMIT 60") +
        ",\"steps\":" + rows_json("SELECT * FROM v_step_stats ORDER BY module, type") + "}"};
    }
    if (method == "POST" && path == "delete") {              // {"ids": "D1,TB2"} → 작업과 그 명령·이벤트·명령 기록
      const auto ids = split_ids(json_str(body, "ids"));
      if (ids.empty()) {
        return err(400, "ids 없음");
      }
      std::string in;
      for (const auto & id : ids) {
        in += (in.empty() ? "" : ",") + sq(id);
      }
      long n = 0;
      exec_rd("DELETE e FROM task_events e JOIN task_commands c ON c.task_id = e.task_id WHERE c.job_id IN (" + in + ")", &n);
      exec_rd("DELETE FROM voice_intents WHERE job_id IN (" + in + ")", &n);
      long jobs = 0;
      exec_rd("DELETE FROM jobs WHERE job_id IN (" + in + ")", &jobs);   // task_commands 는 FK 로 같이 지워짐
      log_("DB: 작업 " + std::to_string(jobs) + "개 삭제 (" + json_str(body, "ids") + ")");
      return {200, "{\"ok\":true,\"jobs\":" + std::to_string(jobs) + ",\"rows\":" + std::to_string(n) + "}"};
    }
    if (method == "POST" && path == "cleanup") {             // {"before": "2026-12-10"} 또는 {"keep_days": 7}: 그 전 기록 전부
      std::string before = json_str(body, "before");
      const int keep = static_cast<int>(json_num(body, "keep_days", -1));
      std::string cond;
      if (is_date(before)) {
        cond = sq(before);
      } else if (keep >= 0) {
        cond = "DATE_SUB(CURDATE(), INTERVAL " + std::to_string(keep) + " DAY)";
      } else {
        return err(400, "before (YYYY-MM-DD) 또는 keep_days 필요");
      }
      long n = 0;
      exec_rd("DELETE FROM task_events WHERE created_at < " + cond, &n);
      exec_rd("DELETE FROM voice_intents WHERE created_at < " + cond, &n);
      exec_rd("DELETE FROM module_states WHERE created_at < " + cond, &n);
      exec_rd("DELETE FROM mobile_slots WHERE created_at < " + cond, &n);
      exec_rd("DELETE FROM task_commands WHERE sent_at < " + cond + " AND job_id IS NULL", &n);
      long jobs = 0;
      exec_rd("DELETE FROM jobs WHERE created_at < " + cond, &jobs);
      log_("DB: " + cond + " 이전 기록 정리 (작업 " + std::to_string(jobs) + ", 다른 줄 " + std::to_string(n) + ")");
      return {200, "{\"ok\":true,\"jobs\":" + std::to_string(jobs) + ",\"rows\":" + std::to_string(n) + "}"};
    }
    if (method == "POST" && path == "reset") {               // {"confirm": "초기화"} → 모든 표 비우기
      if (json_str(body, "confirm") != "초기화") {
        return err(400, "confirm 에 '초기화' 를 넣어야 함");
      }
      exec_rd("SET FOREIGN_KEY_CHECKS = 0");
      for (const char * t : {"task_events", "task_commands", "jobs", "voice_intents", "module_states", "mobile_slots"}) {
        exec_rd(std::string("TRUNCATE TABLE ") + t);
      }
      exec_rd("SET FOREIGN_KEY_CHECKS = 1");
      log_("DB: 모든 기록 초기화");
      return {200, "{\"ok\":true}"};
    }
    return err(404, "모르는 DB API: " + method + " " + path);
  } catch (const std::exception & e) {
    return err(500, e.what());
  }
}

}  // namespace main_service
