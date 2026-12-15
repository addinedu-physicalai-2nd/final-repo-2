#include "main_service/job_manager.hpp"

#include "main_service/json.hpp"

#include <algorithm>
#include <cstdio>
#include <sstream>
#include <utility>

namespace main_service
{

const char * status_name(JobStatus s)
{
  switch (s) {
    case JobStatus::Queued: return "queued";
    case JobStatus::Running: return "running";
    case JobStatus::Succeeded: return "succeeded";
    case JobStatus::Failed: return "failed";
    case JobStatus::Canceled: return "canceled";
  }
  return "?";
}

namespace
{
// 사람이 읽는 단계 이름 "mobile go_area(assembly)"
std::string step_name(const Cmd & c)
{
  std::string s = c.module_id + " " + c.type;
  std::string args;
  if (!c.area.empty()) {
    args += c.area;
  }
  if (!c.tool.empty()) {
    args += (args.empty() ? "" : ", ") + c.tool;
  }
  if (c.slot > 0) {
    args += (args.empty() ? "" : ", ") + std::string("칸 ") + std::to_string(c.slot);
  }
  if (c.count > 0) {
    args += (args.empty() ? "" : ", ") + std::to_string(c.count) + "개";
  }
  return args.empty() ? s : s + "(" + args + ")";
}

const char * state_ko(int st)
{
  switch (st) {
    case FAILED: return "실패";
    case CANCELED: return "취소";
    case REJECTED: return "거절";
    default: return "?";
  }
}
}  // namespace

JobManager::JobManager(JobConfig cfg, Send send, Log log)
: cfg_(std::move(cfg)), send_(std::move(send)), log_(std::move(log)),
  slot_tool_(static_cast<size_t>(std::max(0, cfg_.n_slots)), "")
{
  if (!cfg_.slots_init.empty()) {
    slot_tool_ = cfg_.slots_init;
  }
}

// task_id: 모듈로 가는 명령마다 하나 (기계용). job_id: 사람 명령 하나 = 작업 하나 (화면·로그·DB 용)
//   D 부품 가져오기(배달)  A 조립  TB 공구 가져오기  TS 공구 넣기  H 받쳐 주기  C 이리 와  R 복귀  G 장소 이동
std::string JobManager::new_task_id()
{
  return cfg_.id_prefix + std::to_string(++seq_);
}

std::string JobManager::new_job_id(const std::string & kind)
{
  return kind + std::to_string(++job_seq_[kind]);
}

Cmd JobManager::make(const Job & j, const std::string & module, const std::string & type)
{
  Cmd c;
  c.module_id = module;
  c.type = type;
  c.station_id = j.in.station_id;
  c.utterance_id = j.in.utterance_id;
  c.job_id = j.id;
  c.task_id = new_task_id();
  return c;
}

int JobManager::slot_of(const std::string & tool) const
{
  for (size_t i = 0; i < slot_tool_.size(); ++i) {
    if (!tool.empty() && slot_tool_[i] == tool) {
      return static_cast<int>(i) + 1;
    }
  }
  return -1;
}

int JobManager::empty_slot() const
{
  for (size_t i = 0; i < slot_tool_.size(); ++i) {
    if (slot_tool_[i].empty()) {
      return static_cast<int>(i) + 1;
    }
  }
  return -1;
}

const Job * JobManager::job(const std::string & id) const
{
  const auto it = jobs_.find(id);
  return it == jobs_.end() ? nullptr : &it->second;
}

std::string JobManager::submit(const Intent & in, double now)
{
  const std::string module = in.module.empty() ? "mobile" : in.module;
  const std::string & a = in.action;
  if (a.empty() || a == "unknown") {
    log_("알아듣지 못한 말이라 무시: \"" + in.text + "\"");
    return "";
  }
  if (a == "stop") {                                 // 지금 작업 + 기다리는 작업 모두 취소
    int n = 0;
    while (!queue_.empty()) {
      Job & q = jobs_.at(queue_.front());
      queue_.pop_front();
      q.status = JobStatus::Canceled;
      q.message = "멈춰 (시작 전 취소)";
      q.finished = now;
      if (on_job_) {
        on_job_(q);
      }
      ++n;
    }
    if (!cur_.empty()) {
      Job & j = jobs_.at(cur_);
      cancel_step(j);
      ++n;
      finish(j, JobStatus::Canceled, "멈춰", now);
    }
    log_("멈춰: 작업 " + std::to_string(n) + "개 취소");
    return "";
  }

  Job j;
  std::string kind;
  j.in = in;
  j.in.module = module;
  j.created = now;
  if (module == "mobile") {
    if (a == "done") {                               // 큐 밖: 하던 일(받쳐 주기 등)을 끝내는 말
      j.id = !cur_.empty() ? cur_ : !order_.empty() ? order_.back() : std::string();   // 지금(없으면 마지막) 작업에 딸림
      Cmd c = make(j, "mobile", "confirm");
      side_[c.task_id] = "confirm";
      log_("바로 보냄: " + step_name(c) + " [" + c.task_id + "]");
      send_(c);
      return c.task_id;
    }
    if (a == "home" && module_paused("mobile")) {    // 멈춘 뒤 '제자리로' = 정리: 큐(멈춤으로 막혀 있음)를 안 거치고 바로
      j.id = !cur_.empty() ? cur_ : !order_.empty() ? order_.back() : std::string();
      Cmd c = make(j, "mobile", "arm_home");
      side_[c.task_id] = "arm_home (멈춤 정리)";
      log_("바로 보냄: " + step_name(c) + " [" + c.task_id + "] (모바일 PAUSED)");
      send_(c);
      return c.task_id;
    }
    if (a == "fetch_product") {
      j.kind = "product";
      kind = "D";
      j.count = std::clamp(in.count > 0 ? in.count : 1, 1, cfg_.max_count);
      j.title = "부품 " + std::to_string(j.count) + "개 가져오기";
      if (!in.area.empty()) {                      // "부품 세 개 작업장으로 갖다줘" → 마지막에 사람 대신 그 구역으로
        if (std::find(cfg_.go_areas.begin(), cfg_.go_areas.end(), in.area) != cfg_.go_areas.end()) {
          j.dest = in.area;
          j.title = "부품 " + std::to_string(j.count) + "개 " + in.area + " 로";
        } else {
          log_("부품을 가져갈 수 없는 구역이라 말한 사람에게 (area \"" + in.area + "\")");
        }
      }
    } else if (a == "fetch") {
      if (in.tool.empty()) {
        log_("가져올 공구가 없어 무시: \"" + in.text + "\"");
        return "";
      }
      j.kind = "tool";
      kind = "TB";
      j.tool = in.tool;
      j.title = in.tool + " 가져오기";
    } else {
      static const std::map<std::string, std::string> simple = {
        {"store", "store_tool"}, {"support", "support_tray"}, {"home", "arm_home"},
        {"come", "come_to_person"}, {"go", "go_area"}};
      const auto it = simple.find(a);
      if (it == simple.end()) {
        log_("모바일이 하지 않는 명령이라 무시: " + a);
        return "";
      }
      if (a == "go" && std::find(cfg_.go_areas.begin(), cfg_.go_areas.end(), in.area) == cfg_.go_areas.end()) {
        log_("말로 갈 수 있는 구역이 아니라 무시 (area \"" + in.area + "\"): \"" + in.text + "\"");
        return "";
      }
      if (a == "store" && in.tool.empty() && in.slot <= 0) {
        log_("넣을 칸·공구가 없어 무시: \"" + in.text + "\"");
        return "";
      }
      static const std::map<std::string, std::string> kinds = {
        {"store", "TS"}, {"support", "H"}, {"home", "R"}, {"come", "C"}, {"go", "G"}};
      kind = kinds.at(a);
      j.kind = "simple";
      j.title = it->second;
      j.tool = in.tool;
      j.slot = in.slot;
    }
  } else if (module == "assembly" && a == "assemble") {   // 시험용 (음성 호출어는 모바일만)
    j.kind = "simple";
    kind = "A";
    j.title = "assemble";
    j.count = std::clamp(in.count > 0 ? in.count : 1, 1, cfg_.max_count);
  } else {
    log_(module + " 의 " + a + " 은 main_service 가 다루지 않아 무시");
    return "";
  }

  j.id = new_job_id(kind);
  const std::string id = j.id;
  log_("작업 받음 " + id + ": " + j.title + " (\"" + in.text + "\")");
  jobs_[id] = std::move(j);
  order_.push_back(id);
  queue_.push_back(id);
  if (cur_.empty()) {
    start_next(now);
  } else {
    log_("  " + cur_ + " 이 끝나면 시작 (기다리는 작업 " + std::to_string(queue_.size()) + "개)");
  }
  return id;
}

void JobManager::start_next(double now)
{
  while (cur_.empty() && !queue_.empty()) {
    cur_ = queue_.front();
    queue_.pop_front();
    Job & j = jobs_.at(cur_);
    j.status = JobStatus::Running;
    j.phase = 0;
    if (on_job_) {
      on_job_(j);
    }
    advance(j, now);
  }
}

void JobManager::send_step(Job & j, Cmd c, double now)
{
  ++j.step_no;                                       // task_id 는 make 에서 (명령마다 새 번호)
  j.cur = c;
  if (module_paused(c.module_id)) {                  // 멈춰 뒤 모듈이 PAUSED: 보내면 거절됨 → 됐어·제자리로 정리될 때까지 기다림
    j.held = true;
    j.accepted = false;
    j.stage = c.module_id + " 멈춤 정리 기다림 (됐어 / 제자리로)";
    log_("  " + j.id + " → " + step_name(c) + ": " + c.module_id + " PAUSED → 풀리면 보냄");
    return;
  }
  j.held = false;
  j.accepted = false;
  j.tries = 1;
  j.last_sent = now;
  j.step_started = now;
  j.stage.clear();
  log_("  " + j.id + " → " + step_name(c) + " [" + c.task_id + "]");
  send_(c);
}

void JobManager::advance(Job & j, double now)
{
  j.cur.task_id.clear();
  if (j.kind == "product") {
    switch (j.phase) {
      case 0: {
          Cmd c = make(j, "mobile", "go_area");
          c.area = cfg_.assembly_area;
          return send_step(j, c, now);
        }
      case 1: {
          Cmd c = make(j, "assembly", "deliver");
          c.count = j.count;
          return send_step(j, c, now);
        }
      case 2: {
          if (j.dest.empty()) {
            return send_step(j, make(j, "mobile", "come_to_person"), now);
          }
          Cmd c = make(j, "mobile", "go_area");      // 작업장으로 (도킹 상태에서 빠져나오는 건 모바일이 함)
          c.area = j.dest;
          return send_step(j, c, now);
        }
      default:
        return finish(j, JobStatus::Succeeded, "", now);
    }
  }
  if (j.kind == "tool") {
    switch (j.phase) {
      case 0: {
          const int s = slot_of(j.tool);
          if (s > 0) {                                     // 이미 실려 있음 → 바로 사람에게
            j.slot = s;
            j.phase = 3;
            log_("  " + j.tool + " 이 모바일 " + std::to_string(s) + "번 칸에 있음 → 오픈암 안 거침");
            return advance(j, now);
          }
          j.slot = empty_slot();
          if (j.slot <= 0) {                               // 실을 자리가 없으면 오픈암까지 가 봐야 소용없음
            return finish(j, JobStatus::Failed, "모바일 칸이 다 차서 " + j.tool + " 을 실을 수 없음", now);
          }
          Cmd c = make(j, "mobile", "go_area");
          c.area = cfg_.openarm_area;
          return send_step(j, c, now);
        }
      case 1: {
          Cmd c = make(j, "openarm", "load_tool");
          c.tool = j.tool;
          c.slot = j.slot;
          return send_step(j, c, now);
        }
      case 2: {                                            // 적재 완료
          if (cfg_.slot_confirm_timeout_s > 0.0) {
            const int s = slot_of(j.tool);
            if (s <= 0) {                                  // 모바일 카메라 확인 기다림 (on_slots·tick)
              j.wait_since = now;
              j.stage = "칸 확인 기다림";
              log_("  " + j.id + ": 모바일 칸 확인(/mobile/slots) 기다림");
              return;
            }
            j.slot = s;
          } else if (j.slot > 0 && j.slot <= static_cast<int>(slot_tool_.size())) {
            slot_tool_[j.slot - 1] = j.tool;               // 확인을 안 기다리는 설정: 실었다고 봄
          }
          j.wait_since = -1.0;
          j.phase = 3;
          return advance(j, now);
        }
      case 3: {
          Cmd c = make(j, "mobile", "fetch_tool");
          c.tool = j.tool;
          c.slot = j.slot;
          return send_step(j, c, now);
        }
      default:
        if (j.slot > 0 && j.slot <= static_cast<int>(slot_tool_.size()) && slot_tool_[j.slot - 1] == j.tool) {
          slot_tool_[j.slot - 1].clear();                  // 사람에게 건넴
        }
        return finish(j, JobStatus::Succeeded, "", now);
    }
  }
  // simple
  if (j.phase == 0) {
    const std::string module = j.title == "assemble" ? "assembly" : "mobile";
    if (j.title == "store_tool" && j.slot <= 0) {           // 칸을 안 말했으면 장부의 빈 칸을 정해서 보냄 (모바일이 고르면 장부가 모름)
      j.slot = empty_slot();
      if (j.slot > 0) {
        log_("  " + j.id + ": 빈 칸 " + std::to_string(j.slot) + "번에 넣기");
      }
    }
    Cmd c = make(j, module, j.title);
    c.tool = j.tool;
    c.slot = j.slot;
    c.area = j.in.area;
    c.count = module == "assembly" ? j.count : 0;
    return send_step(j, c, now);
  }
  if (j.title == "store_tool") {                           // 사람이 공구를 칸에 넣음 → 장부 갱신
    if (j.slot > 0 && j.slot <= static_cast<int>(slot_tool_.size())) {
      slot_tool_[j.slot - 1] = j.tool.empty() ? "?" : j.tool;   // "?" = 뭔가 있음 (공구 모름) → 빈 칸으로 안 씀
      log_("  장부: " + std::to_string(j.slot) + "번 칸 = " + slot_tool_[j.slot - 1]);
    } else if (!j.tool.empty()) {
      log_("  장부: " + j.tool + " 을 넣은 칸을 모름 (/mobile/slots 로 맞춰짐)");
    }
  }
  finish(j, JobStatus::Succeeded, "", now);
}

void JobManager::finish(Job & j, JobStatus st, const std::string & msg, double now)
{
  j.status = st;
  j.message = msg;
  j.finished = now;
  j.cur.task_id.clear();
  j.wait_since = -1.0;
  log_("작업 " + j.id + " " + status_name(st) + (msg.empty() ? "" : " — " + msg) +
    " (" + std::to_string(static_cast<int>(now - j.created)) + " s)");
  if (on_job_) {
    on_job_(j);
  }
  if (cur_ == j.id) {
    cur_.clear();
  }
  start_next(now);
}

void JobManager::on_event(const Event & ev, double now)
{
  const auto side = side_.find(ev.task_id);
  if (side != side_.end()) {
    if (ev.state >= SUCCEEDED) {
      log_("  " + side->second + " [" + ev.task_id + "] 끝 (state " + std::to_string(ev.state) +
        (ev.message.empty() ? "" : ", " + ev.message) + ")");
      side_.erase(side);
    }
    return;
  }
  if (cur_.empty()) {
    return;
  }
  Job & j = jobs_.at(cur_);
  if (j.cur.task_id.empty() || ev.task_id != j.cur.task_id) {
    return;                                                // 지난 작업·다른 곳(HMI)에서 시킨 작업
  }
  switch (ev.state) {
    case ACCEPTED:
      j.accepted = true;
      return;
    case RUNNING:
      j.accepted = true;
      j.stage = ev.stage;
      return;
    case SUCCEEDED:
      j.history.push_back(step_name(j.cur) + " ✓");
      log_("  " + j.id + " ✓ " + step_name(j.cur));
      ++j.phase;
      return advance(j, now);
    default: {
        const std::string what = step_name(j.cur) + " " + state_ko(ev.state);
        j.history.push_back(what);
        finish(j, ev.state == CANCELED ? JobStatus::Canceled : JobStatus::Failed,
          what + (ev.message.empty() ? "" : ": " + ev.message), now);
      }
  }
}

void JobManager::on_slots(const std::vector<std::string> & slot_tool, bool known, double now)
{
  slot_tool_ = slot_tool;
  slots_known_ = known;
  if (cur_.empty()) {
    return;
  }
  Job & j = jobs_.at(cur_);
  if (j.kind == "tool" && j.phase == 2 && j.wait_since >= 0.0) {
    const int s = slot_of(j.tool);
    if (s > 0) {
      log_("  " + j.id + ": 모바일이 " + j.tool + " 을 " + std::to_string(s) + "번 칸에서 확인");
      j.slot = s;
      j.wait_since = -1.0;
      j.phase = 3;
      advance(j, now);
    }
  }
}

void JobManager::cancel_step(Job & j)
{
  if (j.held) {                                            // 아직 안 보낸 단계: 모듈에 보낼 취소 없음
    j.held = false;
    return;
  }
  if (j.cur.task_id.empty()) {
    return;
  }
  Cmd c = make(j, j.cur.module_id, "cancel");
  c.target_task_id = j.cur.task_id;
  side_[c.task_id] = "cancel " + j.cur.task_id;
  send_(c);
}

void JobManager::on_module_state(const std::string & module, int state, const std::string & task_id,
  const std::string & message, double now)
{
  ModuleView & v = modules_[module];
  v.state = state;
  v.task_id = task_id;
  v.message = message;
  v.seen = now;
}

bool JobManager::module_paused(const std::string & module) const
{
  const auto it = modules_.find(module);
  return it != modules_.end() && it->second.seen >= 0.0 && it->second.state == 4;   // ModuleState.PAUSED
}

double JobManager::step_limit(const std::string & type) const
{
  const auto it = cfg_.step_timeout_s.find(type);
  return it == cfg_.step_timeout_s.end() ? cfg_.default_step_timeout_s : it->second;
}

void JobManager::tick(double now)
{
  const double dt = last_tick_ < 0.0 ? 0.0 : now - last_tick_;
  last_tick_ = now;
  if (cur_.empty()) {
    return;
  }
  Job & j = jobs_.at(cur_);
  if (j.wait_since >= 0.0 && now - j.wait_since > cfg_.slot_confirm_timeout_s) {
    return finish(j, JobStatus::Failed, "오픈암 적재 뒤 모바일 칸 확인이 안 옴", now);
  }
  if (j.cur.task_id.empty()) {
    return;
  }
  if (j.held) {                                            // PAUSED 로 미뤄 둔 단계: 풀리면 그때 보냄
    if (!module_paused(j.cur.module_id)) {
      log_("  " + j.cur.module_id + " PAUSED 풀림 → " + j.id + " 보냄");
      --j.step_no;
      return send_step(j, j.cur, now);
    }
    return;
  }
  // 지금 단계 모듈 상태 (ModuleState 를 한 번이라도 받은 모듈만 판단: 아직 안 보내는 모듈은 시간 제한만 적용)
  const auto mv = modules_.find(j.cur.module_id);
  if (mv != modules_.end() && mv->second.seen >= 0.0) {
    const ModuleView & v = mv->second;
    if (cfg_.module_silence_s > 0.0 && now - v.seen > cfg_.module_silence_s) {
      cancel_step(j);                                      // 혹시 살아 있으면 멈추게
      return finish(j, JobStatus::Failed, j.cur.module_id + " 상태가 " +
               std::to_string(static_cast<int>(now - v.seen)) + " s 동안 안 옴 (꺼짐·끊김)", now);
    }
    if (v.state == 3 && v.seen >= j.step_started) {        // ERROR (단계를 보낸 뒤에 받은 값만)
      return finish(j, JobStatus::Failed, j.cur.module_id + " 오류" + (v.message.empty() ? "" : ": " + v.message), now);
    }
    if (v.state == 4) {                                    // PAUSED: 사람 확인·정지 중 → 시간 제한을 세지 않음
      j.step_started += dt;
      if (j.stage != "모듈 멈춤 (PAUSED)") {
        j.stage = "모듈 멈춤 (PAUSED)";
        log_("  " + j.cur.task_id + ": " + j.cur.module_id + " PAUSED → 시간 제한 멈춤");
      }
    }
  }
  if (j.accepted) {
    const double limit = step_limit(j.cur.type);
    if (limit > 0.0 && now - j.step_started > limit) {
      cancel_step(j);
      return finish(j, JobStatus::Failed, step_name(j.cur) + " 시간 초과 (" +
               std::to_string(static_cast<int>(limit)) + " s)", now);
    }
    return;
  }
  if (now - j.last_sent < cfg_.resend_s) {
    return;
  }
  if (j.tries >= cfg_.resend_max) {
    return finish(j, JobStatus::Failed, j.cur.module_id + " 응답 없음 (" + step_name(j.cur) + ")", now);
  }
  ++j.tries;
  j.last_sent = now;
  log_("  " + j.cur.task_id + " 다시 보냄 (" + std::to_string(j.tries) + "번째, ACCEPTED 없음)");
  send_(j.cur);
}

std::string JobManager::to_json() const
{
  std::ostringstream o;
  o << "{\"current\":" << (cur_.empty() ? "null" : json_esc(cur_)) << ",\"queue\":[";
  for (size_t i = 0; i < queue_.size(); ++i) {
    o << (i ? "," : "") << json_esc(queue_[i]);
  }
  o << "],\"slots_known\":" << (slots_known_ ? "true" : "false") << ",\"slots\":[";
  for (size_t i = 0; i < slot_tool_.size(); ++i) {
    o << (i ? "," : "") << json_esc(slot_tool_[i]);
  }
  o << "],\"jobs\":[";
  const size_t from = order_.size() > 30 ? order_.size() - 30 : 0;
  for (size_t k = from; k < order_.size(); ++k) {
    const Job & j = jobs_.at(order_[k]);
    o << (k > from ? "," : "") << "{\"id\":" << json_esc(j.id) << ",\"kind\":" << json_esc(j.kind) <<
      ",\"title\":" << json_esc(j.title) << ",\"status\":\"" << status_name(j.status) << "\"" <<
      ",\"text\":" << json_esc(j.in.text) << ",\"task_id\":" << json_esc(j.cur.task_id) <<
      ",\"step\":" << json_esc(j.cur.task_id.empty() ? "" : step_name(j.cur)) <<
      ",\"stage\":" << json_esc(j.stage) << ",\"message\":" << json_esc(j.message) << ",\"history\":[";
    for (size_t i = 0; i < j.history.size(); ++i) {
      o << (i ? "," : "") << json_esc(j.history[i]);
    }
    o << "]}";
  }
  o << "]}";
  return o.str();
}

}  // namespace main_service
