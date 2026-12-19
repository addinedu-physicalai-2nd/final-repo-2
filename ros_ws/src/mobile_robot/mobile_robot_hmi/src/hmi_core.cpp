// 모바일 현장 화면 판단 (ROS 없음). 설명은 hmi_core.hpp.
#include "mobile_robot_hmi/hmi_core.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <map>
#include <utility>

namespace mobile_robot_hmi
{

namespace
{
constexpr double kLinkStale = 3.0;     // /mobile/state 는 1초마다 → 3초 넘게 안 오면 link 꺼짐
constexpr double kPoseStale = 2.0;     // 지도 위 몸 (TF) 2초 넘게 안 바뀌면 '오래됨'
const std::vector<std::string> kTools = {"driver", "hammer", "axe", "wrench"};
const std::vector<std::string> kAreas = {"workspace", "assembly", "openarm"};

bool in(const std::string & v, const std::vector<std::string> & l) {return std::find(l.begin(), l.end(), v) != l.end();}
}  // namespace

const std::vector<std::string> & HmiCore::tools() {return kTools;}

std::string HmiCore::module_state_word(uint8_t s)
{
  switch (s) {
    case 0: return "대기";
    case 1: return "작업 중";
    case 2: return "기다리는 중";
    case 3: return "오류";
    case 4: return "멈춤";
    default: return "?";
  }
}

std::string HmiCore::event_state_word(uint8_t s)
{
  switch (s) {
    case 0: return "받음";
    case 1: return "하는 중";
    case 2: return "성공";
    case 3: return "실패";
    case 4: return "취소됨";
    case 5: return "거절";
    default: return "";
  }
}

std::string HmiCore::mission_word(const std::string & s)
{
  static const std::map<std::string, std::string> N = {
    {"IDLE", "대기"}, {"CHECK", "확인"}, {"PICK", "집기"}, {"FIND_HAND", "손 찾기"}, {"FIT_DIST", "거리 맞추기"},
    {"GIVE", "건네기"}, {"WAIT_TAKE", "가져가길 기다림"}, {"RELEASE", "놓기"}, {"TURN_BACK", "몸 되돌리기"},
    {"PUT_BACK", "제자리에 넣기"}, {"READY", "준비"}, {"RECEIVE", "받기"}, {"GRIP", "쥐기"}, {"PUT", "칸에 넣기"},
    {"STOPPED", "멈춤"}, {"WAIT_CLEAR", "트레이 치우길 기다림"}};
  auto it = N.find(s);
  return it == N.end() ? s : it->second;
}

std::string HmiCore::area_word(const std::string & a)
{
  if (a == "assembly") {return "조립대";}
  if (a == "workspace") {return "작업장";}
  if (a == "openarm") {return "오픈암";}
  if (a == "home") {return "오픈암 칸";}
  return a;
}

std::string HmiCore::arm_word(const std::string & s)
{
  static const std::map<std::string, std::string> N = {
    {"", "모름"}, {"idle", "제자리"}, {"moving", "움직이는 중"}, {"moving_support", "받치러 가는 중"}, {"supporting", "트레이 받치는 중"},
    {"moving_done", "돌아오는 중"}, {"stopped", "멈춤"}, {"error", "오류"}, {"offline", "연결 안 됨"}};
  auto it = N.find(s);
  return it == N.end() ? s : it->second;
}

void HmiCore::log(double now, const std::string & kind, const std::string & text)
{
  if (text.empty()) {return;}
  if (!lines_.empty() && lines_.back().text == text && now - lines_.back().t < 10.0) {return;}   // 같은 줄 연달아 안 씀
  lines_.push_back({now, kind, text});
  while (lines_.size() > kLog) {lines_.pop_front();}
}

void HmiCore::on_module_state(uint8_t state, const std::string & task_id, const std::string & message, uint32_t queue,
  double now)
{
  if (link_seen_ && state != mstate_ && (state == 3 || state == 4) && !message.empty()) {   // 오류·멈춤만 (진행은 작업 줄로)
    log(now, state == 3 ? "bad" : "warn", module_state_word(state) + ": " + message);
  }
  link_seen_ = true;
  link_t_ = now;
  mstate_ = state;
  mtask_ = task_id;
  mmsg_ = message;
  mqueue_ = queue;
}

std::vector<std::string> HmiCore::steps_for(const std::string & type, const std::string & area)
{
  if (type == "go_area") {
    std::vector<std::string> s = {"받음", "빠지기", "경로", "이동", "도착"};
    if (area == "assembly" || area == "openarm") {s.push_back("도킹");}
    return s;
  }
  if (type == "fetch_tool") {return {"받음", "집기", "손 찾기", "거리 맞추기", "건네기", "가져가길 기다림", "놓기", "몸 되돌리기"};}
  if (type == "store_tool") {return {"받음", "준비", "받기", "쥐기", "칸에 넣기"};}
  if (type == "move_to_aux") {return {"받음", "집기", "칸에 넣기"};}
  if (type == "take_from_tray") {return {"받음", "확인", "집기", "공구 들고 트레이 치우길 기다림", "칸에 넣기"};}
  if (type == "come_to_person") {return {"받음", "사람 찾기", "다가가기"};}
  if (type == "support_tray") {return {"받음", "받치기"};}
  if (type == "arm_home") {return {"받음", "제자리로"};}
  return {"받음"};
}

std::string HmiCore::job_title(const std::string & type, const std::string & area, const std::string & tool, int32_t slot)
{
  static const std::map<std::string, std::string> T = {{"driver", "드라이버"}, {"hammer", "망치"}, {"axe", "도끼"}, {"wrench", "스패너"}};
  const std::string tw = T.count(tool) ? T.at(tool) : tool;
  if (type == "go_area") {
    // 받침 있으면 '으로' (작업장·오픈암), 없으면 '로' (조립대). 한글 끝 글자 UTF-8 3바이트로 봄
    const std::string w = area_word(area);
    bool batchim = false;
    if (w.size() >= 3) {
      const unsigned char * u = reinterpret_cast<const unsigned char *>(w.data() + w.size() - 3);
      const int cp = ((u[0] & 0x0F) << 12) | ((u[1] & 0x3F) << 6) | (u[2] & 0x3F);
      batchim = cp >= 0xAC00 && cp <= 0xD7A3 && (cp - 0xAC00) % 28 != 0;
    }
    return w + (batchim ? "으로 이동" : "로 이동");
  }
  if (type == "fetch_tool") {return (tw.empty() ? std::string("공구") : tw) + " 가져다주기";}
  if (type == "store_tool") {return (slot > 0 ? std::to_string(slot) + "번 칸에 " : std::string()) + "공구 넣기";}
  if (type == "move_to_aux") {return (tw.empty() ? std::string("공구") : tw) + " 반납 (1→2번 칸)";}
  if (type == "take_from_tray") {return (tw.empty() ? std::string("공구") : tw) + " 트레이에서 받기";}
  if (type == "come_to_person") {return "사람에게 가기";}
  if (type == "support_tray") {return "트레이 받치기";}
  if (type == "arm_home") {return "팔 제자리";}
  if (type == "confirm") {return "됐어";}
  if (type == "cancel") {return "취소";}
  return type;
}

void HmiCore::on_task_command(const std::string & task_id, const std::string & type, const std::string & area,
  const std::string & tool, int32_t slot, const std::string & job_id, double now)
{
  if (type == "cancel" || type == "confirm") {return;}      // 작업이 아니라 작업에 대한 말
  jobs_[task_id] = {type, area, tool, job_id, slot, now};
  while (jobs_.size() > 30) {                                // 가장 오래된 것부터 버림
    auto old = jobs_.begin();
    for (auto it = jobs_.begin(); it != jobs_.end(); ++it) {if (it->second.t < old->second.t) {old = it;}}
    jobs_.erase(old);
  }
}

void HmiCore::on_task_event(const std::string & task_id, uint8_t state, const std::string & stage, const std::string & message,
  double now)
{
  const bool ended = ev_state_ >= 2 && ev_state_ <= 5;
  if (task_id == ev_task_ && ended && state <= 1) {return;}   // 끝난 작업에 늦게 온 '받음·하는 중' 은 버림 (12-19: 화면이 하는 중에 멈췄음)
  if (task_id != ev_task_) {
    stages_.clear();
    stage_t_.clear();
    ev_stage_.clear();
    stages_.push_back("받음");
    stage_t_.push_back(now);
  }
  ev_task_ = task_id;
  ev_state_ = state;
  ev_t_ = now;
  if (!stage.empty()) {
    ev_stage_ = stage;
    if (std::find(stages_.begin(), stages_.end(), stage) == stages_.end()) {
      stages_.push_back(stage);
      stage_t_.push_back(now);
    }
  }
  ev_msg_ = message;
  // 로그는 시작과 끝만, 사람 말로: "망치 트레이에서 받기 시작" / "… 성공" / "… 실패: 이유". 진행 단계는 '지금 하는 일' 에
  if (state == 1) {return;}
  std::string title = "작업";
  if (jobs_.count(task_id)) {
    const Job & j = jobs_.at(task_id);
    title = job_title(j.type, j.area, j.tool, j.slot);
  }
  std::string t = title + (state == 0 ? " 시작" : " " + event_state_word(state));
  const bool code = !message.empty() && std::all_of(message.begin(), message.end(),
      [](char c) {return (c >= 'A' && c <= 'Z') || c == '_';});   // WAIT_CLEAR 같은 코드는 안 보임
  if (state >= 3 && !message.empty() && !code) {t += ": " + message;}
  log(now, state == 2 ? "good" : state >= 3 ? "bad" : "task", t);
}

void HmiCore::on_robot_event(const std::string & s, double now)
{
  std::string icon, text = s;
  try {
    Json j = Json::parse(s);
    if (j.is_obj()) {
      icon = j["icon"].is_str() ? j["icon"].str() : "";
      text = j["text"].is_str() ? j["text"].str() : "";
    }
  } catch (const std::exception &) {
  }
  const bool bad = icon == "❌" || icon == "⛔";
  const bool warn = icon == "⚠️";
  if (bad || warn) {log(now, bad ? "bad" : "warn", text);}
}

void HmiCore::set_main_slots(bool ok, const std::vector<std::string> & slots, double now)
{
  main_ok_ = ok;
  if (ok) {
    main_slots_ = slots;
    main_t_ = now;
  }
}

void HmiCore::on_pose(double x, double y, double yaw, double now)
{
  px_ = x;
  py_ = y;
  pyaw_ = yaw;
  pose_t_ = now;
}

void HmiCore::note_command(const Cmd & c, double now)
{
  log(now, "cmd", "화면에서 시킴: " + job_title(c.type, c.area, c.tool, c.slot));
}

Json HmiCore::state(double now) const
{
  // Json::set 은 넣은 값을 돌려줌 (자기 자신 아님) → 객체는 O({…}) 로 한 번에 만듦
  using KV = std::pair<std::string, Json>;
  auto O = [](std::initializer_list<KV> l) {
      Json j = Json::object();
      for (const auto & kv : l) {j.set(kv.first, kv.second);}
      return j;
    };
  auto pill = [&O](const std::string & lv, const std::string & tx) {return O({{"level", lv}, {"text", tx}});};

  Json s = Json::object();
  // 위 줄 알림 (조립 셀·main 화면의 pill 과 같은 뜻: ok / busy / warn / bad / off)
  Json pills = Json::object();
  const bool link_on = link_seen_ && now - link_t_ < kLinkStale;
  pills.set("link", pill(link_on ? "ok" : "off", link_on ? "link 연결" : "link 꺼짐"));
  pills.set("nav", pill(go_area_ready_ ? "ok" : "off", go_area_ready_ ? "Nav2 켜짐" : "Nav2 꺼짐"));
  {
    std::string d = dock_, lv = "ok", tx;
    while (!d.empty() && (d.back() == '\n' || d.back() == ' ')) {d.pop_back();}
    if (d.rfind("docked", 0) == 0) {
      tx = "도킹 " + area_word(d.size() > 7 ? d.substr(7) : "");
    } else if (d.rfind("unknown", 0) == 0) {
      tx = "도킹 상태 모름";
      lv = "bad";
    } else {
      tx = "칸 밖";
    }
    pills.set("dock", pill(lv, tx));
  }
  pills.set("arm", pill(arm_ == "error" || arm_ == "offline" ? "bad" : arm_ == "stopped" ? "warn" :
    arm_.empty() ? "off" : arm_ == "idle" ? "ok" : "busy", "팔 " + arm_word(arm_)));
  const bool pose_ok = px_.has_value() && now - pose_t_ < kPoseStale;
  pills.set("pose", pill(pose_ok ? "ok" : px_ ? "warn" : "off", pose_ok ? "위치 있음" : px_ ? "위치 오래됨" : "위치 없음"));
  s.set("pills", pills);

  // 알람 (빨강·노랑): 사람이 봐야 하는 것만
  Json al = Json::array();
  auto alarm = [&al, &pill](const std::string & lv, const std::string & t) {al.push(pill(lv, t));};
  if (!link_on) {alarm("warn", "mobile_robot_link 가 꺼져 있음 → 화면 명령이 안 감 (robot link:=true)");}
  if (link_on && mstate_ == 3) {alarm("bad", "모바일 오류: " + mmsg_);}
  if (link_on && mstate_ == 4) {alarm("warn", "멈춤: " + mmsg_);}
  if (dock_.rfind("unknown", 0) == 0) {
    alarm("bad", "도킹 상태 모름 → 로봇을 칸 밖으로 옮긴 뒤 상태 초기화 (echo undocked > ~/.ros/mobile_dock_state)");
  }
  if (arm_ == "error") {alarm("bad", "팔 오류: 팔 주변 확인 후 '팔 제자리'");}
  if (arm_ == "offline") {alarm("bad", "팔 연결 안 됨 (arm_control·USB·12V)");}
  if (!go_area_ready_) {alarm("warn", "go_area 서버 없음 → 자리 이동 안 됨 (navigation.launch)");}
  s.set("alarms", al);

  // 지금 일
  s.set("module", O({{"state", Json(static_cast<int>(mstate_))}, {"word", link_on ? module_state_word(mstate_) : "모름"},
    {"task_id", mtask_}, {"message", mmsg_}, {"queue", Json(static_cast<int>(mqueue_))}}));
  // 위→아래 흐름 (main 화면처럼): 작업 종류의 단계 틀 + 실제로 지나온 단계. 각 줄 = 이름·상태(0 아직 1 하는 중 2 끝 3 실패)·걸린 초
  Json flow = Json::array();
  std::string type, area, tool, job;
  int32_t slot = -1;
  if (jobs_.count(ev_task_)) {
    const Job & j = jobs_.at(ev_task_);
    type = j.type; area = j.area; tool = j.tool; slot = j.slot; job = j.job_id;
  }
  if (!ev_task_.empty()) {
    std::vector<std::string> tpl = steps_for(type, area);
    for (const auto & x : stages_) {if (std::find(tpl.begin(), tpl.end(), x) == tpl.end()) {tpl.push_back(x);}}
    const std::string cur = stages_.empty() ? std::string() : stages_.back();
    const auto ci = std::find(tpl.begin(), tpl.end(), cur) - tpl.begin();
    const bool end_ok = ev_state_ == 2, end_bad = ev_state_ == 3 || ev_state_ == 4 || ev_state_ == 5;
    for (size_t i = 0; i < tpl.size(); ++i) {
      const auto si = std::find(stages_.begin(), stages_.end(), tpl[i]) - stages_.begin();
      const bool seen = si < static_cast<long>(stages_.size());
      int status = 0;
      if (static_cast<long>(i) < ci) {status = 2;}
      else if (static_cast<long>(i) == ci) {status = end_ok ? 2 : end_bad ? 3 : 1;}
      double secs = -1;
      if (seen) {
        const double t1 = si + 1 < static_cast<long>(stage_t_.size()) ? stage_t_[si + 1] : (status == 1 ? now : ev_t_);
        secs = t1 - stage_t_[si];
      }
      flow.push(O({{"name", tpl[i]}, {"status", status}, {"secs", secs}, {"seen", seen}}));
    }
  }
  s.set("task", O({{"task_id", ev_task_}, {"state", ev_state_ == 255 ? Json() : Json(static_cast<int>(ev_state_))},
    {"word", event_state_word(ev_state_)}, {"stage", ev_stage_}, {"message", ev_msg_}, {"flow", flow},
    {"type", type}, {"area", area}, {"title", ev_task_.empty() ? std::string() : job_title(type, area, tool, slot)},
    {"from", job == "HMI" ? "화면" : job.empty() ? "" : "서버"}}));
  s.set("inside", O({{"mission", mission_}, {"mission_word", mission_word(mission_)}, {"arm", arm_},
    {"arm_word", arm_word(arm_)}, {"follow", follow_}}));
  s.set("pose", px_ ? O({{"x", *px_}, {"y", *py_}, {"yaw", *pyaw_}, {"age", now - pose_t_}}) : Json());
  s.set("camera", O({{"on", cam_ && cam_age_ < 2.0}}));
  // 상판: 1·2번 칸 (메인 장부) + 받침 트레이 (팔 상태로: 받치는 동안 = 팔이 들고 있음)
  {
    const bool fresh = main_ok_ && now - main_t_ < 5.0;
    Json sl = Json::array();
    for (size_t i = 0; i < 2; ++i) {sl.push(fresh && i < main_slots_.size() ? Json(main_slots_[i]) : Json());}
    const bool held = arm_ == "moving_support" || arm_ == "supporting" || arm_ == "moving_done";
    s.set("deck", O({{"slots", sl}, {"known", fresh}, {"tray", held ? "held" : "on"},
      {"tray_word", held ? "팔이 들고 있음" : "있음"}}));
  }

  // 할 수 있는 명령 (버튼을 켜고 끔. 실제 허락은 link 가 함)
  const bool idle = link_on && mstate_ == 0;
  const bool arm_home = arm_.empty() || arm_ == "idle" || arm_ == "offline";
  s.set("can", O({{"go_area", idle && go_area_ready_ && arm_home}, {"mission", idle}, {"confirm", link_on},
    {"cancel", link_on && !mtask_.empty()}}));

  Json lg = Json::array();
  for (auto it = lines_.rbegin(); it != lines_.rend(); ++it) {
    lg.push(O({{"t", it->t}, {"kind", it->kind}, {"text", it->text}}));
  }
  s.set("log", lg);
  Json tl = Json::array();
  for (const auto & t : kTools) {tl.push(t);}
  s.set("tools", tl);
  return s;
}

CmdResult HmiCore::command(const Json & b, const std::string & task_id) const
{
  CmdResult r;
  auto fail = [&r](const std::string & why) {r.ok = false; r.error = why; return r;};
  if (!b.is_obj()) {return fail("명령은 JSON 객체여야 함");}
  const std::string type = b["type"].is_str() ? b["type"].str() : "";
  Cmd c;
  c.task_id = task_id;
  c.type = type;
  auto slot = [&b]() -> int {return b["slot"].is_num() ? static_cast<int>(b["slot"].num()) : -1;};
  auto tool = [&b]() -> std::string {return b["tool"].is_str() ? b["tool"].str() : "";};
  if (type == "go_area") {
    c.area = b["area"].is_str() ? b["area"].str() : "";
    if (!in(c.area, kAreas)) {return fail("모르는 자리: " + c.area);}
  } else if (type == "fetch_tool") {
    c.tool = tool();
    c.slot = slot();
    if (!in(c.tool, kTools)) {return fail("공구를 골라 주세요");}
  } else if (type == "store_tool") {
    c.tool = tool();
    c.slot = slot();
    if (c.slot != 1 && c.slot != 2 && c.tool.empty()) {return fail("칸(1·2) 이나 공구를 골라 주세요");}
  } else if (type == "move_to_aux") {
    c.tool = tool();
    c.slot = slot() > 0 ? slot() : 2;
    if (!in(c.tool, kTools)) {return fail("공구를 골라 주세요");}
    if (c.slot != 2) {return fail("옮길 칸은 2번 (보조 칸)");}
  } else if (type == "arm_home" || type == "support_tray" || type == "come_to_person" || type == "confirm") {
    // 값 없음
  } else if (type == "cancel") {
    c.target_task_id = b["target_task_id"].is_str() ? b["target_task_id"].str() : "";
    if (c.target_task_id.empty()) {return fail("취소할 작업이 없음");}
  } else {
    return fail("모르는 명령: " + type);
  }
  r.ok = true;
  r.cmd = c;
  return r;
}

}  // namespace mobile_robot_hmi
