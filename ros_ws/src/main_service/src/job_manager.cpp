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
  if (cfg_.mobile_parked) {
    mobile_at_ = cfg_.openarm_area;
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
    if (a == "ask_load") {                           // "지금 모바일에 뭐 실려 있어" → 장부로 답 (모바일 스피커)
      const std::string ans = load_answer();
      log_("대답: " + ans);
      if (say_) {
        say_(ans);
      }
      return "";
    }
    if (a == "fetch_product" && !in.tool.empty()) {   // "부품 두 개랑 망치 가져와" → 공구 작업에 완성품을 얹어 한 번에
      j.kind = "tool";
      kind = "DT";
      j.tool = in.tool;
      j.product = std::clamp(in.count > 0 ? in.count : 1, 1, cfg_.max_count);
      j.dest = cfg_.tool_dest;                     // 끝: 공구 가져오기와 같은 규칙 (작업장을 말하면 작업장까지만)
      if (!in.area.empty()) {
        if (std::find(cfg_.go_areas.begin(), cfg_.go_areas.end(), in.area) != cfg_.go_areas.end()) {
          j.dest = in.area;
        } else {
          log_("가져갈 수 없는 구역이라 무시 (area \"" + in.area + "\")");
        }
      }
      j.title = "부품 " + std::to_string(j.product) + "개 + " + in.tool + (j.dest.empty() ? " 가져오기" : " " + j.dest + " 로");
    } else if (a == "fetch_product") {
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
      j.dest = cfg_.tool_dest;                     // "" = 사람에게 와서 주슬롯 공구를 들어 줌 (fetch_tool)
      if (!in.area.empty()) {                      // "망치 작업장으로 가져와" → 그 구역까지만 (그 뒤 '이리 와'는 따로)
        if (std::find(cfg_.go_areas.begin(), cfg_.go_areas.end(), in.area) != cfg_.go_areas.end()) {
          j.dest = in.area;
        } else {
          log_("공구를 가져갈 수 없는 구역이라 무시하고 " + (cfg_.tool_dest.empty() ? std::string("사람에게") : cfg_.tool_dest + " 로") +
            " (area \"" + in.area + "\")");
        }
      }
      j.title = in.tool + (j.dest.empty() ? " 가져오기" : " " + j.dest + " 로");
    } else if (a == "return") {                    // "망치 반납해" (공구를 안 말하면 실린 것)
      j.kind = "return";
      kind = "TR";
      j.tool = in.tool;
      j.title = (in.tool.empty() ? std::string("공구") : in.tool) + " 반납";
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

Cmd JobManager::tmpl(const std::string & module, const std::string & type) const
{
  Cmd c;
  c.module_id = module;
  c.type = type;
  return c;
}

namespace
{
PlanStep line(const std::string & key, const std::string & label, std::vector<Cmd> cmds, const std::string & tool = "")
{
  PlanStep p;
  p.key = key;
  p.label = label;
  p.cmds = std::move(cmds);
  p.tool = tool;
  return p;
}
}  // namespace

// 반납 줄 (오픈암 앞 도킹 → [주슬롯이면 보조슬롯으로] → 오픈암 오른팔이 보조슬롯에서 집어 걸기)
void JobManager::add_return(Job & j, const std::string & tool, int slot, bool & docked)
{
  if (!docked) {
    Cmd g = tmpl("mobile", "go_area");
    g.area = cfg_.openarm_area;
    j.plan.push_back(line("go_openarm", "모바일: 오픈암 앞 도킹", {g}));
    docked = true;
  }
  if (slot == 1) {
    Cmd m = tmpl("mobile", "move_to_aux");
    m.tool = tool;
    m.slot = 2;
    j.plan.push_back(line("move_aux", "모바일: " + tool + " 주슬롯 → 보조슬롯", {m}, tool));
  }
  Cmd h = tmpl("openarm", "hang_tool");
  h.tool = tool;
  h.slot = 2;
  j.plan.push_back(line("hang", "오픈암: " + tool + " 보조슬롯에서 집어 걸기", {h}, tool));
}

std::string JobManager::load_answer() const
{
  static const std::map<std::string, std::string> ko = {
    {"driver", "드라이버"}, {"hammer", "망치"}, {"axe", "도끼"}, {"wrench", "스패너"}, {"?", "무슨 공구인지 모르는 것"}};
  auto name = [&](const std::string & t) {
      const auto it = ko.find(t);
      return it == ko.end() ? t : it->second;
    };
  std::vector<std::string> parts;
  static const char * where[] = {"가운데 칸에 ", "바깥 칸에 "};
  for (size_t i = 0; i < slot_tool_.size() && i < 2; ++i) {
    if (!slot_tool_[i].empty()) {
      parts.push_back(where[i] + name(slot_tool_[i]));
    }
  }
  if (parts.empty()) {
    return "지금은 아무 공구도 안 실려 있어요";
  }
  std::string s = parts[0];
  if (parts.size() > 1) {
    s += ", " + parts[1];
  }
  // 받침 있으면 '이', 없으면 '가' (마지막 글자: 한글 3바이트 UTF-8)
  bool batchim = false;
  if (s.size() >= 3) {
    const auto * u = reinterpret_cast<const unsigned char *>(s.data() + s.size() - 3);
    const int cp = ((u[0] & 0x0F) << 12) | ((u[1] & 0x3F) << 6) | (u[2] & 0x3F);
    batchim = cp >= 0xAC00 && cp <= 0xD7A3 && (cp - 0xAC00) % 28 != 0;
  }
  return s + (batchim ? "이" : "가") + " 실려 있어요";
}

Cmd JobManager::to_dest(const Job & j) const
{
  if (j.dest.empty()) {
    return tmpl("mobile", "come_to_person");
  }
  Cmd g = tmpl("mobile", "go_area");
  g.area = j.dest;
  return g;
}

std::string JobManager::dest_label(const Job & j) const
{
  return j.dest.empty() ? std::string("모바일: 사람에게") : "모바일: " + j.dest + " 로";
}

bool JobManager::build_plan(Job & j, double now)
{
  j.plan.clear();
  if (j.kind == "product") {
    Cmd g = tmpl("mobile", "go_area");
    g.area = cfg_.assembly_area;
    j.plan.push_back(line("go_assembly", "모바일: 조립 셀 앞 도킹", {g}));
    Cmd d = tmpl("assembly", "deliver");
    d.count = j.count;
    j.plan.push_back(line("deliver", "조립 셀: 완성품 " + std::to_string(j.count) + "개 싣기", {d}));
    if (j.dest.empty()) {
      j.plan.push_back(line("come", "모바일: 사람에게", {tmpl("mobile", "come_to_person")}));
    } else {
      Cmd t = tmpl("mobile", "go_area");
      t.area = j.dest;
      j.plan.push_back(line("go_dest", "모바일: " + j.dest + " 로", {t}));
    }
    return true;
  }
  if (j.kind == "tool" || j.kind == "return") {
    bool docked = mobile_at_ == cfg_.openarm_area;
    // 반납할 공구: return = 말한 공구 (없으면 실린 것 전부), tool = 가져올 공구가 아닌 실린 것 전부. 보조슬롯 먼저 (주슬롯을 옮길 자리)
    std::vector<std::pair<std::string, int>> back;
    for (int s : {2, 1}) {
      if (s > static_cast<int>(slot_tool_.size())) {
        continue;
      }
      const std::string & t = slot_tool_[s - 1];
      if (t.empty() || (j.kind == "tool" && t == j.tool) || (j.kind == "return" && !j.tool.empty() && t != j.tool)) {
        continue;
      }
      if (t == "?") {
        finish(j, JobStatus::Failed, std::to_string(s) + "번 칸에 무슨 공구인지 모르는 것이 있음 (칸 확인 필요)", now);
        return false;
      }
      back.emplace_back(t, s);
    }
    if (j.kind == "return" && back.empty()) {
      finish(j, JobStatus::Failed, j.tool.empty() ? "모바일에 반납할 공구가 없음" : "모바일에 " + j.tool + " 이 없음", now);
      return false;
    }
    if (j.kind == "tool" && slot_of(j.tool) > 0) {               // 이미 실려 있음 → 바로 가져감
      j.slot = slot_of(j.tool);
      log_("  " + j.tool + " 이 모바일 " + std::to_string(j.slot) + "번 칸에 있음 → 오픈암 안 거침");
      back.clear();
    }
    // 부품 + 공구: 조립 셀 먼저 → 적재가 끝나 모바일이 오픈암으로 출발할 때 오픈암도 공구를 집음 (아래 pick ∥ 도킹)
    // 단, 오픈암 칸에 주차돼 있고 공구를 받아야 하면 오픈암 먼저 (나가는 길이 조립 셀을 지나므로 더 짧고 도킹도 한 번 줄어)
    const bool arm_first = j.product > 0 && docked && slot_of(j.tool) <= 0;
    auto add_product = [&]() {
        Cmd g = tmpl("mobile", "go_area");
        g.area = cfg_.assembly_area;
        j.plan.push_back(line("go_assembly", "모바일: 조립 셀 앞 도킹", {g}));
        Cmd d = tmpl("assembly", "deliver");
        d.count = j.product;
        j.plan.push_back(line("deliver", "조립 셀: 완성품 " + std::to_string(j.product) + "개 싣기", {d}));
      };
    if (arm_first) {
      log_("  모바일이 오픈암 앞에 있음 → " + j.tool + " 먼저 받고 조립 셀로");
    }
    if (j.product > 0 && !arm_first) {
      add_product();
      docked = false;                                            // 조립 셀에 다녀오므로 오픈암 앞이 아님
    }
    for (const auto & [t, s] : back) {
      add_return(j, t, s, docked);
    }
    if (j.kind == "return") {
      return true;
    }
    if (slot_of(j.tool) <= 0) {
      Cmd p = tmpl("openarm", "pick_tool");
      p.tool = j.tool;
      std::vector<Cmd> both = {p};
      if (!docked) {
        Cmd g = tmpl("mobile", "go_area");
        g.area = cfg_.openarm_area;
        both.push_back(g);
      }
      j.plan.push_back(line("pick", docked ? "오픈암: " + j.tool + " 집어 트레이로" :
        "오픈암: " + j.tool + " 집어 트레이로 ∥ 모바일: 오픈암 앞 도킹", both, j.tool));
      if (cfg_.tray_out) {                                       // 집기는 right_receive 까지, 도킹이 끝난 뒤 트레이를 모바일 쪽으로
        Cmd o = tmpl("openarm", "tray_out");
        o.tool = j.tool;
        j.plan.push_back(line("tray_out", "오픈암: 트레이를 모바일 쪽으로", {o}, j.tool));
      }
      Cmd t = tmpl("mobile", "take_from_tray");
      t.tool = j.tool;
      t.slot = 1;
      PlanStep take = line("take", "모바일: 트레이에서 " + j.tool + " 받아 들기 → 오픈암: 트레이 받침대로 → 모바일: 주슬롯에",
        {t}, j.tool);
      take.on_hold = {tmpl("openarm", "tray_home")};   // 모바일이 들고 기다리면 (WAIT_CLEAR) 트레이 치우기
      j.plan.push_back(take);
      j.slot = 1;
      if (arm_first) {
        add_product();
      }
      if (cfg_.mobile_parked) {                                  // 주차 시험: 주슬롯에 넣으면 끝
        return true;
      }
      j.plan.push_back(line(j.dest.empty() ? "come" : "go_dest", dest_label(j), {to_dest(j)}));
    } else if (cfg_.mobile_parked) {
      log_("  주차 시험: " + j.tool + " 이 이미 모바일에 있어 할 일 없음");
      return true;
    } else if (j.product > 0 || !(j.dest.empty() ? mobile_at_ == kPerson : mobile_at_ == j.dest)) {   // 부품을 실었으면 꼭 이동
      j.plan.push_back(line(j.dest.empty() ? "come" : "go_dest", dest_label(j), {to_dest(j)}));
    }
    if (j.dest.empty()) {                                        // 사람 앞에서 OMX 가 주슬롯 공구를 들어 줌
      Cmd h = tmpl("mobile", "fetch_tool");
      h.tool = j.tool;
      h.slot = j.slot;
      j.plan.push_back(line("hand", "모바일: " + j.tool + " 들어 주기", {h}, j.tool));
    }
    return true;
  }
  // simple: 한 줄
  const std::string module = j.title == "assemble" ? "assembly" : "mobile";
  if (j.title == "store_tool") {                           // 넣어줘·갖다놔 = 언제나 주슬롯. 보조슬롯은 반납(오픈암에 걸기) 전용
    if (j.slot > 1) {
      log_("  " + j.id + ": 보조슬롯은 반납용이라 주슬롯(1번)에 넣음");
    }
    j.slot = 1;
    if (!slot_tool_.empty() && !slot_tool_[0].empty()) {
      finish(j, JobStatus::Failed, "주슬롯에 " + slot_tool_[0] +
        " 이 있음 (보조슬롯은 반납용). 먼저 가져가거나 반납해야 넣을 수 있음", now);
      return false;
    }
  }
  Cmd c = tmpl(module, j.title);
  c.tool = j.tool;
  c.slot = j.slot;
  c.area = j.in.area;
  c.count = module == "assembly" ? j.count : 0;
  j.plan.push_back(line(j.title, module + " " + j.title, {c}, j.tool));
  return true;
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
    if (!build_plan(j, now)) {
      continue;                                      // finish 가 cur_ 를 비우고 다음을 시작함
    }
    if (cfg_.mobile_parked) {                        // 주차 시험: 모바일을 움직이는 명령이 있으면 시작 안 함
      bool moves = false;
      for (const auto & p : j.plan) {
        for (const auto & c : p.cmds) {
          moves = moves || (c.module_id == "mobile" && (c.type == "go_area" || c.type == "come_to_person"));
        }
      }
      if (moves) {
        finish(j, JobStatus::Failed, "모바일 주차 시험 중 (mobile_parked): 모바일 이동 작업은 안 함", now);
        continue;
      }
    }
    std::string p;
    for (const auto & s : j.plan) {
      p += (p.empty() ? "" : " → ") + s.label;
    }
    log_("  " + j.id + " 계획: " + p);
    advance(j, now);
  }
}

void JobManager::send_run(Job & j, StepRun & r, double now)
{
  if (module_paused(r.cmd.module_id)) {              // 멈춰 뒤 모듈이 PAUSED: 보내면 거절됨 → 됐어·제자리로 정리될 때까지 기다림
    r.held = true;
    r.accepted = false;
    r.stage = r.cmd.module_id + " 멈춤 정리 기다림 (됐어 / 제자리로)";
    j.stage = r.stage;
    log_("  " + j.id + " → " + step_name(r.cmd) + ": " + r.cmd.module_id + " PAUSED → 풀리면 보냄");
    return;
  }
  r.held = false;
  r.accepted = false;
  r.tries = 1;
  r.last_sent = now;
  r.started = now;
  r.stage.clear();
  log_("  " + j.id + " → " + step_name(r.cmd) + " [" + r.cmd.task_id + "]");
  send_(r.cmd);
}

void JobManager::send_hold(Job & j, double now)
{
  if (j.hold_sent || j.phase >= static_cast<int>(j.plan.size())) {
    return;
  }
  j.hold_sent = true;
  const PlanStep & p = j.plan[j.phase];
  std::vector<StepRun> add;
  for (const Cmd & t : p.on_hold) {
    StepRun r;
    r.cmd = make(j, t.module_id, t.type);
    r.cmd.tool = t.tool;
    r.cmd.slot = t.slot;
    r.cmd.area = t.area;
    r.hold = true;
    ++j.step_no;
    add.push_back(r);
  }
  if (add.empty()) {
    return;
  }
  log_("  " + j.id + ": 모바일이 들고 기다림 → " + step_name(add.front().cmd));
  const size_t from = j.cur.size();
  j.cur.insert(j.cur.end(), add.begin(), add.end());
  for (size_t i = from; i < j.cur.size(); ++i) {
    send_run(j, j.cur[i], now);
  }
}

void JobManager::send_confirm(Job & j, const std::string & why)
{
  if (j.confirm_sent) {
    return;
  }
  j.confirm_sent = true;
  Cmd c = make(j, "mobile", "confirm");
  side_[c.task_id] = "confirm (" + why + ")";
  log_("  " + j.id + ": " + why + " → 모바일 confirm [" + c.task_id + "]");
  send_(c);
}

void JobManager::advance(Job & j, double now)
{
  j.cur.clear();
  j.stage.clear();
  j.hold_sent = false;
  j.confirm_sent = false;
  if (j.phase >= static_cast<int>(j.plan.size())) {
    return finish(j, JobStatus::Succeeded, "", now);
  }
  PlanStep & p = j.plan[j.phase];
  p.status = 1;
  for (const Cmd & t : p.cmds) {                     // 같은 줄의 명령은 동시에
    StepRun r;
    r.cmd = make(j, t.module_id, t.type);
    r.cmd.tool = t.tool;
    r.cmd.slot = t.slot;
    r.cmd.area = t.area;
    r.cmd.count = t.count;
    ++j.step_no;
    j.cur.push_back(r);
  }
  for (auto & r : j.cur) {
    send_run(j, r, now);
  }
}

void JobManager::step_done(Job & j, PlanStep & p)
{
  auto set = [this](int s, const std::string & t) {
      if (s > 0 && s <= static_cast<int>(slot_tool_.size())) {
        slot_tool_[s - 1] = t;
      }
    };
  for (const Cmd & c : p.cmds) {
    if (c.module_id == "mobile" && c.type == "go_area") {
      mobile_at_ = c.area;
    } else if (c.module_id == "mobile" && c.type == "come_to_person") {
      mobile_at_ = kPerson;
    }
  }
  auto only_in = [this](int s, const std::string & t) {   // 공구는 하나뿐: 그 칸에 넣으면 다른 칸의 같은 공구는 지움 (장부 꼬임 방지)
      if (t.empty() || t == "?") {
        return;
      }
      for (size_t i = 0; i < slot_tool_.size(); ++i) {
        if (static_cast<int>(i) + 1 != s && slot_tool_[i] == t) {
          log_("  장부: " + std::to_string(i + 1) + "번 칸의 " + t + " 지움 (" + std::to_string(s) + "번 칸에 넣음)");
          slot_tool_[i].clear();
        }
      }
    };
  if (p.key == "move_aux") {
    set(1, "");
    set(2, p.tool);
    only_in(2, p.tool);
  } else if (p.key == "hang") {
    set(2, "");
  } else if (p.key == "take") {
    set(1, p.tool);
    only_in(1, p.tool);
  } else if (p.key == "hand") {                      // 사람이 받아 감 → 그 칸 비움
    set(j.slot, "");
  } else if (p.key == "store_tool") {                // 사람이 공구를 칸에 넣음 → 장부 갱신
    if (j.slot > 0 && j.slot <= static_cast<int>(slot_tool_.size())) {
      set(j.slot, j.tool.empty() ? "?" : j.tool);   // "?" = 뭔가 있음 (공구 모름) → 빈 칸으로 안 씀
      only_in(j.slot, j.tool);
      log_("  장부: " + std::to_string(j.slot) + "번 칸 = " + slot_tool_[j.slot - 1]);
    } else if (!j.tool.empty()) {
      log_("  장부: " + j.tool + " 을 넣은 칸을 모름 (/mobile/slots 로 맞춰짐)");
    }
  }
  if (p.key == "move_aux" || p.key == "hang" || p.key == "take" || p.key == "hand") {
    log_("  장부: 주슬롯 " + (slot_tool_.empty() || slot_tool_[0].empty() ? std::string("-") : slot_tool_[0]) +
      ", 보조슬롯 " + (slot_tool_.size() < 2 || slot_tool_[1].empty() ? std::string("-") : slot_tool_[1]));
  }
}

void JobManager::finish(Job & j, JobStatus st, const std::string & msg, double now)
{
  j.status = st;
  j.message = msg;
  j.finished = now;
  if (j.phase < static_cast<int>(j.plan.size()) && st != JobStatus::Succeeded) {
    j.plan[j.phase].status = st == JobStatus::Canceled ? 4 : 3;
  }
  j.cur.clear();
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
  StepRun * r = nullptr;
  for (auto & x : j.cur) {
    if (!x.held && x.cmd.task_id == ev.task_id) {
      r = &x;
    }
  }
  if (r == nullptr || r->done) {
    return;                                                // 지난 작업·다른 곳(HMI)에서 시킨 작업
  }
  switch (ev.state) {
    case ACCEPTED:
      r->accepted = true;
      return;
    case RUNNING: {
        r->accepted = true;
        r->stage = ev.stage;
        j.stage = ev.stage;
        const bool hold = r->hold;
        if (!hold && ev.message == "WAIT_CLEAR") {         // 모바일: 트레이에서 받아 들고 기다림 → 트레이 치우기 (r 은 여기서 끝)
          send_hold(j, now);
        } else if (hold && !cfg_.take_confirm_stage.empty() && ev.stage == cfg_.take_confirm_stage) {
          send_confirm(j, step_name(r->cmd) + " " + ev.stage);
        }
        return;
      }
    case SUCCEEDED: {
        r->done = true;
        j.history.push_back(step_name(r->cmd) + " ✓");
        log_("  " + j.id + " ✓ " + step_name(r->cmd));
        PlanStep & p = j.plan[j.phase];
        if (r->hold) {                                     // 트레이 치움 끝 → (아직 들고 기다리면) 모바일이 주슬롯에 넣게
          bool all = true, waiting = false;
          for (const auto & x : j.cur) {
            all = all && (!x.hold || x.done);
            waiting = waiting || (!x.hold && !x.done);
          }
          if (all && waiting) {
            send_confirm(j, "트레이 치움 끝");
          }
        } else if (!p.on_hold.empty() && !j.hold_sent) {   // 기다림 없이 끝남: 트레이는 그래도 치움
          send_hold(j, now);
          return;
        }
        for (const auto & x : j.cur) {
          if (!x.done) {
            return;                                        // 같은 줄의 다른 명령을 기다림
          }
        }
        p.status = 2;
        step_done(j, p);
        ++j.phase;
        return advance(j, now);
      }
    default: {
        r->done = true;
        const std::string what = step_name(r->cmd) + " " + state_ko(ev.state);
        j.history.push_back(what);
        cancel_step(j);                                    // 같은 줄에서 아직 도는 명령은 멈춤
        finish(j, ev.state == CANCELED ? JobStatus::Canceled : JobStatus::Failed,
          what + (ev.message.empty() ? "" : ": " + ev.message), now);
      }
  }
}

void JobManager::on_slots(const std::vector<std::string> & slot_tool, bool known, double)
{
  slot_tool_ = slot_tool;                                  // 모바일 위 카메라가 본 칸 (장부보다 우선)
  slots_known_ = known;
}

void JobManager::cancel_step(Job & j)
{
  for (auto & r : j.cur) {
    if (r.done) {
      continue;
    }
    if (r.held) {                                          // 아직 안 보낸 명령: 모듈에 보낼 취소 없음
      r.held = false;
      r.done = true;
      continue;
    }
    Cmd c = make(j, r.cmd.module_id, "cancel");
    c.target_task_id = r.cmd.task_id;
    side_[c.task_id] = "cancel " + r.cmd.task_id;
    send_(c);
    r.done = true;
  }
}

void JobManager::on_module_state(const std::string & module, int state, const std::string & task_id,
  const std::string & message, double now)
{
  ModuleView & v = modules_[module];
  v.state = state;
  v.task_id = task_id;
  v.message = message;
  v.seen = now;
  if (state != 2 || cur_.empty()) {                      // WAITING 만: 트레이 받기에서 들고 기다림 (RUNNING 이벤트를 놓쳐도)
    return;
  }
  Job & j = jobs_.at(cur_);
  if (j.hold_sent || j.phase >= static_cast<int>(j.plan.size()) || j.plan[j.phase].on_hold.empty()) {
    return;
  }
  for (const auto & r : j.cur) {
    if (!r.hold && !r.done && r.cmd.module_id == module && r.cmd.task_id == task_id) {
      return send_hold(j, now);
    }
  }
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
  const std::string id = cur_;
  for (size_t i = 0; i < jobs_.at(id).cur.size(); ++i) {
    Job & j = jobs_.at(id);
    if (cur_ != id || i >= j.cur.size()) {
      return;                                              // 앞 명령에서 작업이 끝남
    }
    StepRun & r = j.cur[i];
    if (r.done) {
      continue;
    }
    if (r.held) {                                          // PAUSED 로 미뤄 둔 명령: 풀리면 그때 보냄
      if (!module_paused(r.cmd.module_id)) {
        log_("  " + r.cmd.module_id + " PAUSED 풀림 → " + j.id + " 보냄");
        send_run(j, r, now);
      }
      continue;
    }
    // 그 명령 모듈 상태 (ModuleState 를 한 번이라도 받은 모듈만 판단: 아직 안 보내는 모듈은 시간 제한만 적용)
    const auto mv = modules_.find(r.cmd.module_id);
    if (mv != modules_.end() && mv->second.seen >= 0.0) {
      const ModuleView & v = mv->second;
      if (cfg_.module_silence_s > 0.0 && now - v.seen > cfg_.module_silence_s) {
        const std::string m = r.cmd.module_id;
        cancel_step(j);                                    // 혹시 살아 있으면 멈추게
        return finish(j, JobStatus::Failed, m + " 상태가 " +
                 std::to_string(static_cast<int>(now - v.seen)) + " s 동안 안 옴 (꺼짐·끊김)", now);
      }
      if (v.state == 3 && v.seen >= r.started) {           // ERROR (명령을 보낸 뒤에 받은 값만)
        const std::string m = r.cmd.module_id;
        r.done = true;                                     // 오류 난 모듈엔 취소 안 보냄, 같은 줄 다른 명령만
        cancel_step(j);
        return finish(j, JobStatus::Failed, m + " 오류" + (v.message.empty() ? "" : ": " + v.message), now);
      }
      if (v.state == 4) {                                  // PAUSED: 사람 확인·정지 중 → 시간 제한을 세지 않음
        r.started += dt;
        if (r.stage != "모듈 멈춤 (PAUSED)") {
          r.stage = "모듈 멈춤 (PAUSED)";
          j.stage = r.stage;
          log_("  " + r.cmd.task_id + ": " + r.cmd.module_id + " PAUSED → 시간 제한 멈춤");
        }
      }
    }
    if (r.accepted) {
      const double limit = step_limit(r.cmd.type);
      if (limit > 0.0 && now - r.started > limit) {
        const std::string what = step_name(r.cmd);
        cancel_step(j);
        return finish(j, JobStatus::Failed, what + " 시간 초과 (" +
                 std::to_string(static_cast<int>(limit)) + " s)", now);
      }
      continue;
    }
    if (now - r.last_sent < cfg_.resend_s) {
      continue;
    }
    if (r.tries >= cfg_.resend_max) {
      const std::string what = r.cmd.module_id + " 응답 없음 (" + step_name(r.cmd) + ")";
      r.done = true;                                       // 응답 없는 모듈엔 취소 안 보냄
      cancel_step(j);
      return finish(j, JobStatus::Failed, what, now);
    }
    ++r.tries;
    r.last_sent = now;
    log_("  " + r.cmd.task_id + " 다시 보냄 (" + std::to_string(r.tries) + "번째, ACCEPTED 없음)");
    send_(r.cmd);
  }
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
  o << "],\"mobile_at\":" << json_esc(mobile_at_) << ",\"jobs\":[";
  const size_t from = order_.size() > 30 ? order_.size() - 30 : 0;
  for (size_t k = from; k < order_.size(); ++k) {
    const Job & j = jobs_.at(order_[k]);
    std::string step, task;
    for (const auto & r : j.cur) {
      step += (step.empty() ? "" : " ∥ ") + step_name(r.cmd);
      task += (task.empty() ? "" : ",") + r.cmd.task_id;
    }
    o << (k > from ? "," : "") << "{\"id\":" << json_esc(j.id) << ",\"kind\":" << json_esc(j.kind) <<
      ",\"title\":" << json_esc(j.title) << ",\"status\":\"" << status_name(j.status) << "\"" <<
      ",\"tool\":" << json_esc(j.tool) << ",\"count\":" << j.count << ",\"dest\":" << json_esc(j.dest) <<
      ",\"text\":" << json_esc(j.in.text) << ",\"source\":" << json_esc(j.in.source) << ",\"task_id\":" << json_esc(task) <<
      ",\"step\":" << json_esc(step) << ",\"phase\":" << j.phase <<
      ",\"stage\":" << json_esc(j.stage) << ",\"message\":" << json_esc(j.message) << ",\"plan\":[";
    for (size_t i = 0; i < j.plan.size(); ++i) {
      const PlanStep & p = j.plan[i];
      std::string mods;
      std::vector<Cmd> all = p.cmds;
      all.insert(all.end(), p.on_hold.begin(), p.on_hold.end());
      for (const auto & c : all) {
        if (mods.find(c.module_id) == std::string::npos) {
          mods += (mods.empty() ? "" : ",") + c.module_id;
        }
      }
      o << (i ? "," : "") << "{\"key\":" << json_esc(p.key) << ",\"label\":" << json_esc(p.label) <<
        ",\"modules\":" << json_esc(mods) << ",\"status\":" << p.status << "}";
    }
    o << "],\"history\":[";
    for (size_t i = 0; i < j.history.size(); ++i) {
      o << (i ? "," : "") << json_esc(j.history[i]);
    }
    o << "]}";
  }
  o << "]}";
  return o.str();
}

}  // namespace main_service
