#include "mobile_robot_link/link_core.hpp"

#include <map>

#include "mobile_robot_mission/json.hpp"

namespace mobile_robot_link
{
using mobile_robot_mission::Json;

namespace
{
Action mission(const Json & req) {return Action{Action::MISSION, req.dump(), false};}
Action arm(const std::string & name) {return Action{Action::ARM, name, false};}
Action lock(bool on) {return Action{Action::LOCK, "", on};}

// 임무가 '하는 중'인 상태 (command_node.mission_active 와 같음: IDLE·DONE·FAILED 가 아니면)
bool active_state(const std::string & s) {return !(s == "IDLE" || s.empty() || s == "DONE" || s == "FAILED");}
}  // namespace

std::string LinkCore::stage_name(const std::string & s)
{
  static const std::map<std::string, std::string> N = {
    {"CHECK", "확인"}, {"PICK", "집기"}, {"FIND_HAND", "손 찾기"}, {"FIT_DIST", "거리 맞추기"}, {"GIVE", "건네기"},
    {"WAIT_TAKE", "가져가길 기다림"}, {"RELEASE", "놓기"}, {"TURN_BACK", "몸 되돌리기"}, {"PUT_BACK", "제자리에 넣기"},
    {"READY", "준비"}, {"RECEIVE", "받기"}, {"GRIP", "쥐기"}, {"PUT", "칸에 넣기"}, {"STOPPED", "멈춤"},
    {"WAIT_CLEAR", "공구 들고 트레이 치우길 기다림"}};
  auto it = N.find(s);
  return it == N.end() ? "" : it->second;
}

std::string LinkCore::area_word(const std::string & a)
{
  if (a == "assembly") {return "조립대";}
  if (a == "workspace") {return "작업장";}
  if (a == "openarm") {return "오픈암";}
  return a;
}

Event LinkCore::make(const std::string & id, uint8_t st, const std::string & stage, float prog, const std::string & msg)
{
  Event e;
  e.task_id = id;
  e.state = st;
  e.stage = stage;
  e.progress = prog;
  e.message = msg;
  return e;
}

bool LinkCore::mission_busy() const {return active_state(mission_);}

void LinkCore::finish(Out & o, uint8_t st, const std::string & msg)
{
  if (!active_ || active_->finished) {return;}
  active_->finished = true;
  o.events.push_back(make(active_->id, st, "", 1.0f, msg));
  static const char * N[] = {"ACCEPTED", "RUNNING", "SUCCEEDED", "FAILED", "CANCELED", "REJECTED"};
  o.logs.push_back("작업 " + active_->id + " (" + active_->type + ") 끝: " + N[st] + (msg.empty() ? "" : " " + msg));
}

Out LinkCore::on_command(const Command & c)
{
  Out o;
  auto reject = [&](const std::string & why) {
      o.events.push_back(make(c.task_id, ev::REJECTED, "", -1.0f, why));
      o.logs.push_back("서버 명령 거절 " + c.task_id + " (" + c.type + "): " + why);
      return o;
    };
  if (!c.module_id.empty() && c.module_id != module_id_) {return o;}   // 다른 모듈 것
  if (c.task_id.empty()) {return reject("task_id 없음");}
  if (!seen_.insert(c.task_id).second) {                              // 네트워크 재전송: 한 번만
    o.logs.push_back("같은 task_id 다시 옴 (무시): " + c.task_id);
    return o;
  }

  if (c.type == "cancel") {
    if (!active_ || active_->finished || active_->id != c.target_task_id) {
      return reject((active_ && active_->id == c.target_task_id ? "이미 끝난 작업: " : "모르는 작업 (하는 중 아님): ") +
               c.target_task_id);
    }
    // "멈춰" 와 같은 길 (command_node.do_stop): 바퀴 잠금, 다가가기 끔, 팔 멈춤, 임무 중이면 임무 취소
    active_->cancel_requested = true;
    o.actions.push_back(lock(true));
    o.actions.push_back(Action{Action::FOLLOW, "", false});
    o.actions.push_back(arm("stop"));
    if (mission_busy()) {
      Json r = Json::object();
      r.set("cmd", "cancel");
      o.actions.push_back(mission(r));
    }
    o.events.push_back(make(c.task_id, ev::SUCCEEDED, "", 1.0f, "취소 요청: " + c.target_task_id));
    // 임무 작업은 임무가 멈췄다고 알려 올 때 CANCELED. 받쳐주기·다가가기는 지금 끝 (임무 결과가 없음)
    if (active_->type == "support_tray" || active_->type == "come_to_person") {finish(o, ev::CANCELED, "취소됨");}
    // go_area: 바퀴 잠금으로 바로 서고, go_area 프로그램에 Ctrl+C (Nav2 목표 취소·도킹 노드 정지) → 끝나면 CANCELED
    if (active_->type == "go_area") {o.actions.push_back(Action{Action::GO_CANCEL, "", false});}
    return o;
  }

  if (c.type == "confirm") {                                         // "됐어" — 큐를 안 거치는 바로 명령
    o.events.push_back(make(c.task_id, ev::ACCEPTED, "", 0.0f, ""));
    if (mission_ == "WAIT_TAKE" || mission_ == "WAIT_CLEAR" || mission_ == "STOPPED") {   // WAIT_CLEAR = 트레이 받기: 트레이 치웠음 (12-19)
      if (mission_ == "STOPPED") {o.actions.push_back(lock(false));}   // 멈춘 뒤 정리: 잠금을 풀어야 몸 되돌리기가 안 막힘
      Json r = Json::object();
      r.set("cmd", "confirm");
      o.actions.push_back(mission(r));
      o.events.push_back(make(c.task_id, ev::SUCCEEDED, "", 1.0f, mission_ == "STOPPED" ? "멈춘 공구 정리 시작" :
        mission_ == "WAIT_CLEAR" ? "트레이 치움 확인 → 1번 칸에 넣기" : "건네기 확인"));
    } else if (mission_busy()) {
      o.events.back() = make(c.task_id, ev::REJECTED, "", -1.0f, "지금(" + mission_ + ")은 됐어를 받을 수 없음");
    } else {
      o.actions.push_back(arm("done"));                                 // 받쳐 주던 트레이 정리
      if (arm_ == "supporting" || arm_ == "moving_support") {o.says.push_back("트레이 정리할게요");}   // 받친 트레이가 없으면 팔이 거절 말을 함
      o.events.push_back(make(c.task_id, ev::SUCCEEDED, "", 1.0f, "트레이 정리 요청"));
    }
    return o;
  }

  if (active_ && !active_->finished) {
    return reject("다른 작업 중: " + active_->id + " (" + active_->type + ")");
  }

  const std::set<std::string> uses_mission = {"fetch_tool", "store_tool", "arm_home", "move_to_aux", "take_from_tray"};
  if (uses_mission.count(c.type) && mission_ == "STOPPED" && c.type != "arm_home") {
    return reject("멈춘 작업이 있음 → confirm(됐어) 또는 arm_home 으로 먼저 정리");
  }
  if ((c.type == "fetch_tool" || c.type == "store_tool" || c.type == "move_to_aux" || c.type == "take_from_tray") && mission_busy()) {
    return reject("현장(음성) 작업 중(" + mission_ + ")");          // 받아 놓고 실패시키지 않고 바로 이유를 알림
  }
  if ((c.type == "support_tray" || c.type == "come_to_person") && mission_busy()) {
    return reject("임무 중(" + mission_ + ")");
  }

  Json r = Json::object();
  if (c.type == "fetch_tool") {
    if (c.tool.empty()) {return reject("tool 없음");}
    r.set("cmd", "fetch");
    r.set("tool", c.tool);
    if (c.slot > 0) {r.set("slot", c.slot);}
    r.set("task_id", c.task_id);
    o.actions.push_back(lock(false));
    o.actions.push_back(mission(r));
  } else if (c.type == "store_tool") {
    if (c.slot <= 0 && c.tool.empty()) {return reject("slot 또는 tool 이 있어야 함");}
    r.set("cmd", "store");
    r.set("tool", c.tool);
    r.set("slot", c.slot > 0 ? c.slot : 0);
    r.set("task_id", c.task_id);
    o.actions.push_back(lock(false));
    o.actions.push_back(mission(r));
  } else if (c.type == "move_to_aux") {              // 반납 (12-17): OMX 가 주슬롯(1) → 보조슬롯(2), 오픈암 오른팔이 2번에서 집어 감
    r.set("cmd", "move");
    r.set("tool", c.tool);
    r.set("from", 1);
    r.set("to", c.slot > 0 ? c.slot : 2);
    r.set("task_id", c.task_id);
    o.actions.push_back(lock(false));
    o.actions.push_back(mission(r));
  } else if (c.type == "take_from_tray") {           // 오픈암 트레이에서 받기 (12-19): 3번 칸(트레이) 정책으로 쥠 → 들고 WAITING → confirm → slot(기본 1)
    if (c.tool.empty()) {return reject("tool 없음");}
    r.set("cmd", "take");
    r.set("tool", c.tool);
    r.set("from", 3);
    r.set("to", c.slot > 0 ? c.slot : 1);
    r.set("task_id", c.task_id);
    o.actions.push_back(lock(false));
    o.actions.push_back(mission(r));
  } else if (c.type == "arm_home") {
    r.set("cmd", "home");
    r.set("task_id", c.task_id);
    o.actions.push_back(lock(false));                                  // 멈춤 잠금이 남아 있으면 몸 되돌리기가 막힘
    o.actions.push_back(mission(r));
  } else if (c.type == "support_tray") {
    o.actions.push_back(arm("support"));
    o.says.push_back("받쳐 드릴게요");
  } else if (c.type == "come_to_person") {
    o.actions.push_back(lock(false));
    o.actions.push_back(Action{Action::SELECT, "", false});
    o.says.push_back("갈게요, 손을 들어주세요");
  } else if (c.type == "go_area") {
    if (c.area.empty()) {return reject("area 없음");}
    if (mission_busy()) {return reject("임무 중(" + mission_ + ")");}
    // 팔이 밖에 나와 있으면 움직이지 않음 (받치는 중·움직이는 중·멈춤·오류). 팔 노드가 없거나(빈 값) 꺼져 있으면(offline) 감
    if (!(arm_.empty() || arm_ == "idle" || arm_ == "offline")) {return reject("팔이 제자리가 아님 (" + arm_ + ")");}
    o.actions.push_back(lock(false));
    o.actions.push_back(Action{Action::GO_AREA, c.area, false});
    go_area_ = c.area;
    o.says.push_back(area_word(c.area) + (c.area == "assembly" ? "로 갈게요." : "으로 갈게요."));
  } else {
    return reject("모르는 type: " + c.type +
             " (fetch_tool / store_tool / move_to_aux / take_from_tray / support_tray / confirm / arm_home / come_to_person / go_area / cancel)");
  }
  active_ = Task{c.task_id, c.type};
  last_stage_.clear();
  std::string what = c.type == "fetch_tool" ? "공구 가져오기 " + c.tool :
    c.type == "store_tool" ? "칸에 넣기 " + (c.slot > 0 ? std::to_string(c.slot) + "번 칸" : c.tool) :
    c.type == "arm_home" ? "팔 제자리로" : c.type == "support_tray" ? "트레이 받쳐 주기" :
    c.type == "go_area" ? "자리 이동 " + c.area :
    c.type == "move_to_aux" ? "보조슬롯으로 옮기기 " + c.tool + " (1→" + std::to_string(c.slot > 0 ? c.slot : 2) + "번 칸)" :
    c.type == "take_from_tray" ? "오픈암 트레이에서 받기 " + c.tool + " (→" + std::to_string(c.slot > 0 ? c.slot : 1) + "번 칸)" :
    "사람에게 다가가기";
  o.events.push_back(make(c.task_id, ev::ACCEPTED, "", 0.0f, what));
  o.logs.push_back("서버 명령 " + c.task_id + ": " + what);
  return o;
}

Out LinkCore::on_mission_event(const std::string & json)
{
  Out o;
  Json j;
  try {
    j = Json::parse(json);
  } catch (const std::exception &) {
    return o;
  }
  const std::string task = j.get("task").is_str() ? j.get("task").str() : "";
  const std::string e = j.get("event").is_str() ? j.get("event").str() : "";
  const std::string msg = j.get("message").is_str() ? j.get("message").str() : "";
  if (!active_ || active_->finished || task != active_->id) {return o;}
  if (e == "started") {
    o.events.push_back(make(task, ev::RUNNING, "시작", 0.0f, ""));
  } else if (e == "done") {
    finish(o, ev::SUCCEEDED, msg);
  } else if (e == "failed") {
    finish(o, ev::FAILED, msg);
  } else if (e == "stopped") {
    // 멈춤 = 이 작업은 끝나지 않음 (공구는 '됐어'로 정리). 끝 상태는 CANCELED 하나
    finish(o, ev::CANCELED, active_->cancel_requested ? "서버 취소로 멈춤 (공구 정리는 confirm)" :
      "현장에서 멈춤 (공구 정리는 confirm)");
  }
  return o;
}

Out LinkCore::on_mission_state(const std::string & s)
{
  Out o;
  mission_ = s;
  if (active_ && !active_->finished &&
    (active_->type == "fetch_tool" || active_->type == "store_tool" || active_->type == "move_to_aux" ||
     active_->type == "take_from_tray"))
  {
    std::string st = stage_name(s);
    if (!st.empty() && st != last_stage_ && s != "STOPPED") {
      last_stage_ = st;
      o.events.push_back(make(active_->id, ev::RUNNING, st, -1.0f, s));
    }
  }
  return o;
}

Out LinkCore::on_arm_state(const std::string & s)
{
  Out o;
  const std::string prev = arm_;
  arm_ = s;
  // 받쳐 주기는 사람이 끝내는 일: 받치는 동안은 작업 중(RUNNING), "됐어"(confirm → /arm/done)로 정리가 끝나 idle 이 되면 SUCCEEDED
  // (받치기 시작에 끝내면 서버가 다음 작업을 보내 팔이 트레이를 든 채 다른 일을 받음)
  if (active_ && !active_->finished && active_->type == "support_tray" && s != prev) {
    if (s == "supporting") {
      o.events.push_back(make(active_->id, ev::RUNNING, "받치는 중", -1.0f, "됐어로 끝"));
    } else if (s == "moving_done") {
      o.events.push_back(make(active_->id, ev::RUNNING, "트레이 정리", -1.0f, ""));
    } else if (s == "idle" && (prev == "moving_done" || prev == "supporting")) {
      finish(o, ev::SUCCEEDED, "트레이 정리 끝");
    } else if (s == "stopped" || s == "error" || s == "offline") {
      finish(o, ev::FAILED, "팔 " + s);
    } else if (s == "moving_support") {
      o.events.push_back(make(active_->id, ev::RUNNING, "트레이 꺼내기", -1.0f, ""));
    }
  }
  return o;
}

Out LinkCore::on_follow_state(const std::string & s)
{
  Out o;
  const std::string kind = s.substr(0, s.find(' '));
  if (kind == follow_) {return o;}                                  // 종류가 바뀔 때만 (숫자 변화는 무시)
  follow_ = kind;
  if (active_ && !active_->finished && active_->type == "come_to_person") {
    if (kind == "DONE") {
      finish(o, ev::SUCCEEDED, "도착 " + (s.size() > kind.size() ? s.substr(kind.size() + 1) : ""));
    } else if (kind == "NOT_FOUND") {
      finish(o, ev::FAILED, "손 든 사람을 못 찾음");
    } else if (kind == "LOST") {
      finish(o, ev::FAILED, "사람을 놓침");
    } else if (kind == "ARM_BUSY") {
      finish(o, ev::FAILED, "팔 작업이 시작돼 멈춤");
    } else if (kind == "APPROACH") {
      o.events.push_back(make(active_->id, ev::RUNNING, "다가가기", -1.0f, s));
    }
  }
  return o;
}

Out LinkCore::on_service(const std::string & name, bool ok, const std::string & message)
{
  Out o;
  if (!active_ || active_->finished) {return o;}
  if (name == "support" && active_->type == "support_tray") {
    if (!ok) {finish(o, ev::FAILED, message.empty() ? "팔이 받지 않음" : message);}
  } else if (name == "select" && active_->type == "come_to_person") {
    if (!ok) {
      finish(o, ev::FAILED, message.empty() ? "사람을 찾을 수 없음" : message);
    } else {
      o.actions.push_back(Action{Action::FOLLOW, "", true});
    }
  } else if (name == "follow" && active_->type == "come_to_person") {
    if (!ok) {
      finish(o, ev::FAILED, message.empty() ? "다가가기가 받지 않음" : message);
    } else {
      follow_.clear();
      o.events.push_back(make(active_->id, ev::RUNNING, "다가가기", -1.0f, ""));
    }
  }
  return o;
}

Out LinkCore::on_go_area_stage(const std::string & stage, const std::string & message)
{
  Out o;
  if (!active_ || active_->finished || active_->type != "go_area") {return o;}
  if (stage != last_stage_) {
    last_stage_ = stage;
    o.events.push_back(make(active_->id, ev::RUNNING, stage, -1.0f, message));
  }
  return o;
}

Out LinkCore::on_go_area_result(uint8_t code, bool docked, const std::string & message)
{
  Out o;
  if (!active_ || active_->finished || active_->type != "go_area") {return o;}
  const std::string w = area_word(go_area_);
  if (code == 0) {
    finish(o, ev::SUCCEEDED, docked ? "도착·도킹 완료" : "도착");
    o.says.push_back(w + (docked ? "에 도킹했어요." : "에 도착했어요."));
  } else if (code == 2 || active_->cancel_requested) {
    finish(o, ev::CANCELED, message.empty() ? "서버 취소로 멈춤" : message);
  } else {
    finish(o, code == 3 ? ev::REJECTED : ev::FAILED, message.empty() ? "go_area 실패" : message);
    o.says.push_back(w + (go_area_ == "assembly" ? "로" : "으로") + " 못 갔어요.");
  }
  return o;
}

State LinkCore::state() const
{
  State s;
  if (mission_ == "STOPPED") {
    s.state = ms::PAUSED;
    s.message = "멈춘 작업: confirm(됐어) 또는 arm_home 으로 공구 정리";
  } else if (active_ && !active_->finished) {
    s.state = (mission_ == "WAIT_TAKE" || mission_ == "WAIT_CLEAR") ? ms::WAITING : ms::RUNNING;
    s.task_id = active_->id;
    s.queue_len = 1;
    s.message = mission_ == "WAIT_TAKE" ? "사람이 공구를 가져가길 기다림" :
      mission_ == "WAIT_CLEAR" ? "트레이에서 공구를 받아 들고 기다림 (트레이 치우면 confirm)" :
      active_->type == "support_tray" && arm_ == "supporting" ? "트레이 받치는 중 (됐어로 끝)" :
      active_->type == "go_area" ? "자리 이동 " + last_stage_ : stage_name(mission_);
  } else if (arm_ == "error") {
    s.state = ms::ERROR;
    s.message = "팔 오류 (팔 주변 확인 후 제자리로)";
  } else if (arm_ == "offline") {
    s.state = ms::ERROR;
    s.message = "팔 연결 안 됨 (arm_control·USB·12V)";
  } else if (mission_busy()) {
    s.state = ms::RUNNING;                                           // 서버 밖(음성) 작업
    s.message = "현장 명령: " + stage_name(mission_);
  }
  return s;
}

}  // namespace mobile_robot_link
