// 파이썬 fetch_mission.py 를 줄마다 그대로 옮김 (12-14 C++ 전환 ⑤). 부르는 순서·말·기록까지 같아야 정답 비교가 됨.
#include "mobile_robot_mission/fetch_mission.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace mobile_robot_mission
{

std::string fmt(const char * f, double v)
{
  char b[64];
  std::snprintf(b, sizeof(b), f, v);
  return b;
}

std::string tool_name(const std::string & tool)
{
  static const std::map<std::string, std::string> N = {
    {"driver", "드라이버"}, {"wrench", "스패너"}, {"hammer", "망치"}, {"axe", "도끼"}};
  auto it = N.find(tool);
  return it == N.end() ? tool : it->second;
}

namespace
{
std::string slot_str(std::optional<int> s) {return s ? std::to_string(*s) : "None";}
bool slot_true(std::optional<int> s) {return s.has_value() && *s != 0;}
Json slot_json(std::optional<int> s) {return s ? Json::integer(*s) : Json();}

Json kw(std::initializer_list<std::pair<const char *, Json>> l)
{
  Json o = Json::object();
  for (const auto & kv : l) {o.set(kv.first, kv.second);}
  return o;
}

Json qs_item(const Json & q, std::optional<bool> slow, bool keep_grip = false, bool with_keep = false)
{
  Json o = Json::object();
  o.set("q", q);
  if (with_keep) {o.set("keep_grip", keep_grip);}
  if (slow) {o.set("slow", *slow);}
  return o;
}

double qv(const Json & q, const char * m) {return q.get(m).num();}
}  // namespace

// ---------- FetchMission ----------
FetchMission::FetchMission(MissionIO & io, const std::string & tool_, const MissionOptions & o)
: tool(tool_), io_(io)
{
  pick = o.pick.empty() ? "pick_" + tool_ : o.pick;
  slot = o.slot;
  name = tool_name(tool_);
  take_timeout_ = o.take_timeout;
  grasp_min_ = o.grasp_min;
  pick_retry_ = o.pick_retry;
  hand_ = o.hand;
  policy_ = o.policy;
  policy_retry_ = o.policy_retry;
  approach_up_ = o.approach_up;
  start_up_ = o.start_up;
  log_rec = kw({{"kind", "fetch"}, {"tool", tool_}, {"slot", slot_json(slot)}, {"pick", Json()},
    {"policy", Json::array()}, {"put", Json()}, {"events", Json::array()}});
}

void FetchMission::ev(const std::string & icon, const std::string & text)
{
  Json e = Json::array();
  e.push(io_.strftime("%H:%M:%S"));
  e.push(icon);
  e.push(text);
  Json evs = log_rec.get("events");
  evs.push(e);
  log_rec.set("events", evs);
  io_.event(icon, text);
}

void FetchMission::slot_put(const std::string & how)
{
  if (!log_rec.get("put").truthy()) {log_rec.set("put", how);}
  if (slot_true(slot)) {
    try {
      io_.set_slot_put(*slot, how);
    } catch (...) {
    }
  }
}

void FetchMission::begin_rec(const std::string & kind)
{
  log_rec.set("kind", kind);
  log_rec.set("t0", io_.strftime("%Y-%m-%d %H:%M:%S"));
  try {
    log_rec.set("slot_before", slot_true(slot) ? io_.slot_put(*slot) : Json());
  } catch (...) {
    log_rec.set("slot_before", Json());
  }
}

void FetchMission::end_rec(const std::string & result)
{
  log_rec.set("result", result);
  try {
    io_.mission_record(log_rec);
  } catch (...) {
  }
}

bool FetchMission::arm(const std::string & seq, const std::string & after, bool reverse, const Json & extra)
{
  check_cancel();                                         // "멈춰" 뒤엔 새 동작을 보내지 않음
  auto r = io_.arm_run(seq, after, reverse, extra);
  if (!r.first) {
    io_.log("팔 거절: " + seq + " " + r.second);
    return false;
  }
  std::string final = io_.arm_wait();
  if (final == "stopped" || io_.cancelled()) {throw Cancelled();}
  return final == after;
}

void FetchMission::check_cancel()
{
  if (io_.cancelled()) {throw Cancelled();}
}

void FetchMission::rec(const std::string & cmd) {io_.record(cmd);}

std::string FetchMission::done_tail(const std::string & r) {return r;}

std::string FetchMission::run()
{
  rec("start fetch-" + tool);
  begin_rec("fetch");
  std::string result = "ERROR";
  try {
    result = run_body();
  } catch (const Cancelled &) {
    state("STOPPED");
    io_.say("멈췄어요. \"됐어\"라고 하시면 공구를 제자리에 넣을게요.");
    result = "STOPPED";
  } catch (...) {
    rec("stop");
    end_rec(result);
    throw;
  }
  rec("stop");
  end_rec(result);
  return result;
}

std::string FetchMission::run_body()
{
  auto & io = io_;
  state("CHECK");
  std::string armst = io.arm_state();
  if (armst == "offline") {
    io.say("팔이 준비되지 않았어요.");
    return fail();
  }
  if (armst != "idle") {
    io.say("지금 다른 작업 중이에요. 하던 걸 먼저 끝내 주세요.");
    return fail();
  }
  if (hand_ && !io.hand_camera_ok()) {                    // 손 카메라가 안 켜졌으면 집기 전에 멈춤
    if (io.hand_camera_paused()) {
      ev("⚠️", "손 카메라(아래)를 놓은 상태 (/policy/camera_on=true 를 보내는 프로그램이 켜져 있음) → 시작 안 함");
      io.say("아래 카메라를 다른 카메라에 넘겨 둔 상태라 시작하지 않을게요.");
      return fail();
    }
    ev("⚠️", "손 카메라(아래)가 안 켜져 가져와줘를 시작하지 않음");
    io.say("아래 카메라가 안 켜져서 손을 볼 수 없어요. 카메라 연결을 확인해 주세요.");
    return fail();
  }
  if (!io.has_path(pick) || !io.has_path("release")) {
    io.say("아직 " + name + " 가져오는 동작을 배우지 않았어요.");
    return fail();
  }
  if (!io.follow_off()) {                                 // 바퀴 주인은 한 명
    io.say("다가가기를 멈추지 못해서 시작하지 않을게요.");
    return fail();
  }

  // 1. 집기
  state("PICK");
  ev("🦾", name + " 집으러 감" + (slot_true(slot) ? " (" + slot_str(slot) + "번 칸)" : ""));
  io.say("네, " + name + " 가져다 드릴게요.");
  std::string how = policy_ ? pick_by_policy() : "coord1";
  static const std::map<std::string, std::string> PK = {{"ok", "policy"}, {"coord", "coord_after_policy"},
    {"coord1", "coord"}};
  log_rec.set("pick", PK.count(how) ? PK.at(how) : "failed");
  if (how == "FAILED") {return fail();}
  if (how != "ok" && !pick_by_path(how == "coord" ? P3 : 1)) {return fail();}

  // 2. 내밀기
  std::optional<bool> given = hand_ ? present() : std::optional<bool>(false);
  if (!given) {
    io.say(name + "는 제자리에 넣을게요. 필요하면 다시 불러 주세요.");
    return put_back();
  }
  if (!*given) {
    if (!io.has_path("give")) {
      io.say("건넬 자세가 없어서 " + name + "를 제자리에 넣을게요.");
      return put_back();
    }
    state("GIVE");
    if (!arm("give", "holding")) {
      io.say("건네다가 문제가 생겼어요.");
      return fail();
    }
    gave = "give";
  }

  // 3. 기다리기
  state("WAIT_TAKE");
  std::string ask = io.use_pull() ? "잡아서 가져가세요." : "잡으시고 \"됐어\"라고 말해 주세요.";
  io.say(name + " 여기 있어요. " + ask);
  std::string got = io.wait_take(take_timeout_, take_timeout_ / 2, [this]() {io_.say(name + " 받으세요.");});
  if (got == "cancel") {throw Cancelled();}
  static const std::map<std::string, std::pair<std::string, std::string>> EV = {
    {"pull", {"✅", "당김 감지 → 놓음"}}, {"confirm", {"✅", "\"됐어\" → 놓음"}},
    {"timeout", {"↩️", "안 가져가셔서 제자리에 넣음"}}, {"hot", {"🌡️", "그리퍼가 뜨거워 제자리에 넣음"}},
    {"slip", {"⚠️", "공구가 그리퍼에서 빠짐"}}};
  auto e = EV.count(got) ? EV.at(got) : std::make_pair(std::string("•"), got);
  ev(e.first, e.second);
  if (got == "timeout") {
    io.say("안 가져가셔서 다시 넣어 둘게요.");
    return put_back();
  }
  if (got == "hot") {
    io.say("그리퍼가 뜨거워져서 다시 넣어 둘게요. 잠시 쉬었다 불러 주세요.");
    return put_back();
  }
  if (got == "slip") {
    io.say(name + "가 그리퍼에서 빠졌어요. 가져가셨으면 괜찮아요.");
    if (release() == "STOPPED") {return "STOPPED";}
    return fail();
  }

  // 4. 놓기
  std::string r = release();
  if (r != "OK") {return r;}
  slot_put("given_out");
  state("DONE");
  ev("🏁", "건네기 끝");
  io.say("필요하면 또 불러 주세요.");
  return "DONE";
}

bool FetchMission::pick_by_path(int start)
{
  for (int attempt = 0; attempt < pick_retry_ + 1; ++attempt) {
    Json ex = start > 1 ? kw({{"start", start}}) : Json::object();
    if (!arm(pick, "holding", false, ex)) {
      io_.say(name + "를 집다가 문제가 생겼어요.");
      return false;
    }
    start = 1;
    if (grasped()) {return true;}
    arm(pick, "idle", true);
    if (attempt < pick_retry_) {io_.say("잘 못 잡은 것 같아요. 다시 집어 볼게요.");}
  }
  io_.say(name + "를 못 집었어요. 공구가 제자리에 있는지 확인해 주세요.");
  return false;
}

std::string FetchMission::pick_by_policy()
{
  auto & io = io_;
  std::optional<PolicyResult> r;
  for (int attempt = 0; attempt < policy_retry_ + 1; ++attempt) {
    if (!(attempt == 0 ? approach_p3() : to_start())) {
      io.say(name + "를 집다가 문제가 생겼어요.");
      return "FAILED";
    }
    ev("🧠", name + " 정책으로 잡기 (" + slot_str(slot) + "번 칸)");
    policy_mid = true;
    r = io.run_policy("grasp", tool, slot);
    Json pol = log_rec.get("policy");
    pol.push(r ? Json(r->reason) : Json("no_node"));
    log_rec.set("policy", pol);
    if (!r) {
      policy_mid = false;
      ev("⚠️", "정책 노드 없음 → 좌표로 집기");
      return "coord";
    }
    if (r->reason == "stopped") {throw Cancelled();}
    if (r->reason == "lost") {
      ev("❌", "정책 노드 응답 없음 → 멈춤. 정책 노드를 다시 켠 뒤 \"제자리로\"");
      io.say("정책 프로그램이 멈췄어요. 정책을 다시 켠 뒤 제자리로라고 말해 주세요.");
      throw Cancelled();
    }
    if (r->reason == "stopped_holding") {
      policy_mid = false;
      by_policy = true;
      near_slot = true;
      throw Cancelled();
    }
    policy_mid = false;
    if (r->success) {
      by_policy = true;
      check_cancel();
      ev("🦾", name + " 정책으로 집음");
      if (!arm(pick, "holding", false, kw({{"start", RESUME}}))) {
        io.say(name + "를 들다가 문제가 생겼어요.");
        return "FAILED";
      }
      return "ok";
    }
    ev("⚠️", "정책 잡기 실패: " + r->message);
    if (r->reason == "no_model" || r->reason == "busy") {return "coord";}
    if (r->reason == "too_deep" || r->reason == "too_far" || r->reason == "slow") {
      io.say(name + "를 잡다가 멈췄어요. 공구가 제자리에 있는지 확인해 주세요.");
      home_from_p3();
      return "FAILED";
    }
    if (r->reason != "empty" && r->reason != "timeout") {
      io.say("팔이 멈췄어요. 팔 주변을 확인해 주세요.");
      return "FAILED";
    }
    if (attempt < policy_retry_) {io.say("잘 못 잡은 것 같아요. 다시 잡아 볼게요.");}
  }
  if (r && r->reason == "empty") {
    io.say("칸에 " + name + "가 없는 것 같아요. 확인해 주세요.");
    ev("📭", slot_str(slot) + "번 칸 비어 있음 (" + r->message + ")");
    home_from_p3();
    return "FAILED";
  }
  ev("↪️", "정책으로 못 잡음 → 좌표로 집기");
  return "coord";
}

bool FetchMission::approach_p3()
{
  Json pts = io_.path_q(pick);
  if (approach_up_ <= 0 || static_cast<int>(pts.size()) < P3 + 1) {
    if (start_up_ <= 0) {return arm(pick, "holding", false, kw({{"end", P3}}));}
    return arm(pick, "holding", false, kw({{"end", P3 - 1}})) && to_start();
  }
  Json up = above_p3(pts, std::max(approach_up_, start_up_));
  if (!arm(pick, "holding", false, kw({{"end", P3 - 1}}))) {return false;}
  Json qs = Json::array();
  qs.push(qs_item(up, false, true, true));
  qs.push(qs_item(above_p3(pts, start_up_), true, true, true));
  return arm("", "holding", false, kw({{"qs", qs}}));
}

Json FetchMission::above_p3(const Json & pts, double k)
{
  const Json & p3 = pts[P3 - 1];
  const Json & p4 = pts[P3];
  Json up = p3;
  for (const char * m : {"shoulder_lift", "elbow_flex", "wrist_flex"}) {
    up.set(m, qv(p3, m) - k * (qv(p4, m) - qv(p3, m)));
  }
  return up;
}

bool FetchMission::to_start()
{
  Json pts = io_.path_q(pick);
  if (start_up_ <= 0 || static_cast<int>(pts.size()) < P3 + 1) {
    return arm(pick, "holding", false, kw({{"start", P3}, {"end", P3}}));
  }
  Json qs = Json::array();
  qs.push(qs_item(above_p3(pts, start_up_), true, true, true));
  return arm("", "holding", false, kw({{"qs", qs}}));
}

bool FetchMission::home_from_p3()
{
  int n = static_cast<int>(io_.path_q(pick).size());
  return arm(pick, "idle", true, kw({{"start", std::max(1, n - P3 + 1)}}));
}

std::string FetchMission::release()
{
  state("RELEASE");
  bool ok;
  if (!hand_target_.is_null()) {
    if (!arm("", "holding", false, kw({{"open_here", true}}))) {
      io_.say("놓지 못했어요. \"됐어\"라고 하시면 공구를 제자리에 넣을게요.");
      state("STOPPED");
      return "STOPPED";
    }
    ok = arm("release", "idle", false, kw({{"start", 2}}));
  } else {
    ok = arm("release", "idle");
  }
  if (!ok) {
    io_.say("놓다가 문제가 생겼어요.");
    return fail();
  }
  turn_back();
  return "OK";
}

bool FetchMission::grasped()
{
  Json s = io_.arm_sense();
  const Json & g = s.get("grip_pos");
  if (g.is_null()) {
    io_.log("그리퍼 위치를 못 읽음: 잡았나 확인 건너뜀");
    return true;
  }
  double gv = g.num();
  io_.log("그리퍼 위치 " + fmt("%.1f", gv) + " (기준 " + py_float(grasp_min_) + ") → " + (gv >= grasp_min_ ? "쥠" : "빈손"));
  ev("🦾", gv >= grasp_min_ ? name + " 집음" : "빈손 (그리퍼 " + fmt("%.1f", gv) + ") → 다시 집기");
  return gv >= grasp_min_;
}

std::string FetchMission::put_back()
{
  state("PUT_BACK");
  if (policy_mid) {
    auto r = io_.run_policy("retreat", tool, slot);
    if (!r || !r->success || !home_from_p3()) {
      io_.say("팔을 정리하지 못했어요. 공구를 손으로 빼 주세요.");
      return fail();
    }
    policy_mid = false;
    slot_put("policy_retreat");
    state("DONE");
    ev("↩️", "잡던 것을 놓고 home");
    return "DONE";
  }
  if (gave == "give" && !arm("give", "holding", true)) {return fail();}
  if (gave != "pose") {turn_back();}
  if (by_policy) {
    int n = static_cast<int>(io_.path_q(pick).size());
    bool ok = near_slot || arm(pick, "holding", true, kw({{"end", std::max(1, n - RESUME + 1)}}));
    std::optional<PolicyResult> r;
    if (ok) {r = io_.run_policy("place", tool, slot);}
    if (!r || !r->success) {
      io_.say("공구를 제자리에 넣지 못했어요. 손으로 빼 주세요.");
      return fail();
    }
    by_policy = near_slot = false;
    slot_put("policy_place");
    if (!home_from_p3()) {
      io_.say("넣다가 문제가 생겼어요.");
      return fail();
    }
  } else if (!arm(pick, "idle", true)) {
    io_.say("넣다가 문제가 생겼어요.");
    return fail();
  } else {
    slot_put("coord");
  }
  if (gave == "pose") {turn_back();}
  state("DONE");
  ev("↩️", name + " 제자리에 넣음");
  io_.say(name + " 제자리에 넣었어요.");
  return "DONE";
}

void FetchMission::turn_back()
{
  if (std::abs(hand_yaw) >= 1.0) {
    state("TURN_BACK");
    io_.turn(-hand_yaw);
  }
  hand_yaw = 0.0;
}

namespace
{
double max_abs_off(const std::vector<double> & offs)
{
  double m = 0.0;
  bool first = true;
  for (double o : offs) {
    if (first || std::abs(o) > m) {m = std::abs(o);}
    first = false;
  }
  return offs.empty() ? 0.0 : m;
}
}  // namespace

void FetchMission::turn_by(double deg)
{
  const HandCfg & hc = *hand_;
  double lim = hc.max_turn + max_abs_off(hc.search_offsets);
  deg = std::max(-lim, std::min(lim, hand_yaw + deg)) - hand_yaw;
  if (std::abs(deg) < hc.deadband) {return;}
  if (io_.turn(deg)) {hand_yaw += deg;}
  check_cancel();
}

// ---------- 손 건네기 ----------
std::optional<bool> FetchMission::present()
{
  auto & io = io_;
  const HandCfg & hc = *hand_;
  Json calib = io.hand_calib(), grid = io.path_q("give_grid");
  if (!calib.truthy() || !grid.truthy()) {
    io.log("손 건네기: 보정(give_setup) 또는 give_grid 가 없음 → 고정 자세");
    return false;
  }
  auto pairs = ho::grid_by_v(calib, grid);
  std::pair<double, double> ref{calib.get("u_ref").num(), pairs.at(pairs.size() / 2).first};
  state("FIND_HAND");

  if (!person_here()) {
    ev("🔎", "앞에 사람이 안 보임 → 둘러보기");
    if (!search_person()) {
      ev("↩️", "사람을 못 찾아 팔을 안 내밂");
      return std::nullopt;
    }
  }

  io.say(ask_hand_ ? *ask_hand_ : name + " 드릴게요. 손을 내밀어 주세요.");
  io.sleep(hc.react_sec);
  auto h = look(ref, hc.look_sec);
  if (!h && !io.hand_camera_ok()) {
    ev("⚠️", "손 카메라(아래) 영상이 끊김 → 팔을 안 내밂");
    return std::nullopt;
  }

  bool fresh = true;
  if (dist_ready(calib) && fit_once(calib.get("dist").num()) && h) {
    auto h2 = look(ref, 1.5);
    fresh = h2.has_value();
    if (h2) {h = h2;}
  }
  if (!room_to_give()) {return std::nullopt;}
  check_cancel();

  std::optional<double> u;
  if (h && fresh) {
    u = h->first;
  } else {
    u = person_u();
  }
  if (u) {
    double err = ho::yaw_error_deg(*u, calib.get("u_ref").num(),
        calib.has("w") ? calib.get("w").num() : 640.0, hc.hfov);
    turn_by(-err * hc.turn_sign);
  }

  double v = h ? h->second : ref.second;
  Json target = ho::blend_height(v, pairs);
  Json cur = io.arm_pose();
  if (!cur.truthy()) {return false;}
  Json mid = Json::object();
  for (const auto & kv : cur.items()) {
    mid.set(kv.first, kv.second.num() + (target.get(kv.first).num() - kv.second.num()) * 0.7);
  }
  state("GIVE");
  gave = "pose";
  Json qs = Json::array();
  qs.push(qs_item(mid, false));
  qs.push(qs_item(target, true));
  if (!arm("", "holding", false, kw({{"qs", qs}}))) {
    io.log("계산한 자세로 못 감 → 고정 자세");
    return false;
  }
  hand_target_ = target;
  std::string turned = std::abs(hand_yaw) >= 1 ? " (몸 " + fmt("%+.0f", hand_yaw) + "°)" : "";
  if (h) {
    io.log("손 위치 u=" + fmt("%.0f", h->first) + " v=" + fmt("%.0f", h->second) + " → 손 높이로 내밂" + turned);
    ev("✋", "손 높이로 내밂" + turned);
  } else {
    io.log("내민 손이 안 보임 → 기본 높이(v=" + fmt("%.0f", v) + ")로 내밂" + turned);
    ev("✋", "기본 높이로 내밂" + turned);
  }
  return true;
}

std::optional<std::pair<double, double>> FetchMission::look(std::pair<double, double> ref, double sec)
{
  auto & io = io_;
  std::vector<std::pair<std::string, ho::HandFilter>> filt;   // 파이썬 dict (넣은 순서)
  double t_end = io.now() + sec;
  bool extended = false;
  std::vector<std::pair<std::string, int>> cnt = {{"frames", 0}, {"nobody", 0}, {"other_dir", 0},
    {"not_reaching", 0}, {"no_wrist", 0}, {"unstable", 0}};
  auto inc = [&cnt](const char * k) {
      for (auto & kv : cnt) {
        if (kv.first == k) {++kv.second;}
      }
    };
  double grace = hand_ ? hand_->grace_sec : 2.0;
  while (true) {
    if (io.now() >= t_end) {
      bool recent = false;
      for (const auto & f : filt) {
        if (!f.second.buf().empty() && io.now() - f.second.buf().back()[0] < 0.5) {
          recent = true;
          break;
        }
      }
      if (!extended && recent) {
        t_end = io.now() + grace;
        extended = true;
      } else {
        break;
      }
    }
    check_cancel();
    Json msg = io.hand_frame();
    inc("frames");
    if (!msg.truthy() || ho::biggest(msg) == nullptr) {
      inc("nobody");
    } else if (!in_target_dir(msg)) {
      inc("other_dir");
      msg = Json();
    }
    if (msg.truthy() && !in_target_dir(msg)) {msg = Json();}
    std::optional<std::string> side = hand_side_;
    if (msg.truthy() && !side) {
      const Json * p = ho::biggest(msg);
      side = p ? ho::reaching_side(*p) : std::nullopt;
      if (!side) {
        inc("not_reaching");
        filt.clear();
        io.sleep(0.05);
        continue;
      }
    }
    std::optional<ho::Offered> h;
    if (msg.truthy()) {h = ho::offered_hand(msg, ref, ho::MIN_CONF, side);}
    if (msg.truthy() && !h) {inc("no_wrist");}
    if (h) {
      ho::HandFilter * f = nullptr;
      for (auto & kv : filt) {
        if (kv.first == h->side) {f = &kv.second;}
      }
      if (!f) {
        filt.emplace_back(h->side, ho::HandFilter());
        f = &filt.back().second;
      }
      f->add(io.now(), h->u, h->v);
      auto st = f->stable();
      if (st) {
        hand_side_ = h->side;
        io.log(std::string("고른 손: ") + (h->side == "l" ? "왼손" : "오른손") + " (화면 기준)");
        return st;
      }
      inc("unstable");
    }
    io.sleep(0.05);
  }
  std::string s = "손 못 찾음 원인 (확인 횟수, 0.05초마다): ";
  for (size_t k = 0; k < cnt.size(); ++k) {
    s += (k ? ", " : "") + cnt[k].first + " " + std::to_string(cnt[k].second);
  }
  io.log(s);
  return std::nullopt;
}

double FetchMission::person_dir(const Json & msg, const Json & p) const
{
  double w = msg.has("w") ? msg.get("w").num() : 640.0;
  double hfov = hand_ ? hand_->hfov : 70.0, sign = hand_ ? hand_->turn_sign : 1.0;
  return -ho::yaw_error_deg(ho::torso_u(p), w / 2, w, hfov) * sign;
}

bool FetchMission::in_target_dir(const Json & msg) const
{
  const Json * p = ho::biggest(msg);
  if (!p) {return false;}
  double tol = hand_ ? hand_->dir_tol : 20.0;
  return std::abs(person_dir(msg, *p) - target_dir()) <= tol;
}

bool FetchMission::person_here(double sec)
{
  auto & io = io_;
  double t_end = io.now() + sec;
  while (io.now() < t_end) {
    check_cancel();
    Json m = io.hand_frame();
    if (m.truthy() && in_target_dir(m)) {return true;}
    if (io.front_sees_person()) {return true;}
    io.sleep(0.05);
  }
  return false;
}

std::optional<double> FetchMission::person_u()
{
  Json m = io_.hand_frame();
  if (!m.truthy() || !in_target_dir(m)) {return std::nullopt;}
  return ho::torso_u(*ho::biggest(m));
}

bool FetchMission::search_person()
{
  auto & io = io_;
  const HandCfg & hc = *hand_;
  std::vector<double> offs = hc.search_offsets;
  std::vector<double> all{0.0};
  all.insert(all.end(), offs.begin(), offs.end());
  for (double off : all) {
    double want = target_dir() + off;
    double room = hc.max_turn + max_abs_off(offs) - std::abs(hand_yaw);
    double deg = std::max(-room, std::min(room, want));
    if (std::abs(deg) >= 1.0) {
      if (!io.turn(deg)) {break;}
      hand_yaw += deg;
      io.sleep(hc.settle_sec);
    }
    double t_end = io.now() + hc.peek_sec;
    while (io.now() < t_end) {
      check_cancel();
      Json m = io.hand_frame();
      const Json * p = m.truthy() ? ho::biggest(m) : nullptr;
      if (p) {
        double d = person_dir(m, *p);
        if (std::abs(d) <= hc.dir_tol) {
          target_off = hand_yaw + d;
          return true;
        }
      }
      io.sleep(0.05);
    }
  }
  double back = target_dir();
  if (std::abs(back) >= 1.0 && io.turn(back)) {hand_yaw += back;}
  return false;
}

bool FetchMission::room_to_give()
{
  auto & io = io_;
  double near = hand_->min_give_dist;
  std::optional<double> d;
  for (int attempt = 0; attempt < 2; ++attempt) {
    check_cancel();
    d = io.person_dist();
    if (d && *d >= near) {return true;}
    if (!d) {
      io.log("팔 뻗기 전 사람 거리를 못 잼");
      continue;
    }
    io.log("사람이 너무 가까움 " + fmt("%.2f", *d) + " m (< " + py_float(near) + " m)");
    if (attempt == 0) {
      io.say("팔을 내밀게요. 조금만 뒤로 가 주세요.");
      io.sleep(2.5);
    }
  }
  if (!d) {
    ev("⚠️", "사람 거리를 못 재서 팔을 안 내밂");
  } else {
    ev("⚠️", "사람이 너무 가까워 팔을 안 내밂 (" + fmt("%.2f", *d) + " m)");
  }
  return false;
}

bool FetchMission::dist_ready(const Json & calib)
{
  const Json & d = calib.get("dist");
  return (d.is_num() || d.is_bool()) && 0.45 <= (d.is_bool() ? (d.b() ? 1.0 : 0.0) : d.num()) &&
         (d.is_bool() ? (d.b() ? 1.0 : 0.0) : d.num()) <= 1.5;
}

bool FetchMission::fit_once(double D)
{
  auto & io = io_;
  double tol = io.dist_tol(), reach = io.dist_max_move();
  auto d = io.person_dist();
  if (!d) {
    io.log("사람 거리를 못 잼 → 거리 맞추기 건너뜀");
    return false;
  }
  double err = *d - D;
  io.log("사람 거리 " + fmt("%.2f", *d) + " m (건넴 거리 " + fmt("%.2f", D) + " m, 차이 " + fmt("%+.2f", err) + ")");
  if (!(tol < err && err <= reach + tol)) {return false;}
  state("FIT_DIST");
  ev("🚗", "건넴 거리로 다가감 (" + fmt("%.2f", *d) + " → " + fmt("%.2f", D) + " m)");
  auto r = io.drive_to(D);
  hand_yaw += io.last_drive_yaw();
  if (!r.first) {
    io.log("거리 맞추기 멈춤: " + r.second);
    if (r.second == "멈춤") {throw Cancelled();}
  }
  return true;
}

std::string FetchMission::fail()
{
  std::string ls = io_.last_said();
  ev("❌", ls.empty() ? "임무 실패" : ls);
  state("FAILED");
  return "FAILED";
}

// ---------- StoreMission ----------
StoreMission::StoreMission(MissionIO & io, const std::string & tool_, int slot_, const std::string & pick_,
  MissionOptions o)
: FetchMission(io, tool_.empty() ? "tool" : tool_, [&]() {o.pick = pick_; o.slot = slot_; return o;}())
{
  static const std::map<std::string, std::string> N = {
    {"driver", "드라이버"}, {"wrench", "스패너"}, {"hammer", "망치"}, {"axe", "도끼"}};
  name = N.count(tool_) ? N.at(tool_) : "공구";
  ask_hand_ = name + " 받을게요. 손을 내밀어 주세요.";
}

std::string StoreMission::run()
{
  rec("start store-" + slot_str(slot));
  begin_rec("store");
  std::string result = "ERROR";
  try {
    result = run_body();
  } catch (const Cancelled &) {
    state("STOPPED");
    io_.say("멈췄어요.");
    result = "STOPPED";
  } catch (...) {
    rec("stop");
    end_rec(result);
    throw;
  }
  rec("stop");
  end_rec(result);
  return result;
}

std::string StoreMission::run_body()
{
  auto & io = io_;
  state("CHECK");
  std::string armst = io.arm_state();
  if (armst != "idle") {
    io.say(armst == "offline" ? "팔이 준비되지 않았어요." : "지금 다른 작업 중이에요.");
    return fail();
  }
  Json pts = io.path_q(pick);
  if (static_cast<int>(pts.size()) < RESUME + 1) {
    io.say(slot_str(slot) + "번 칸에 넣는 동작을 배우지 않았어요.");
    return fail();
  }
  if (!io.follow_off()) {
    io.say("다가가기를 멈추지 못해서 시작하지 않을게요.");
    return fail();
  }
  state("READY");
  ev("📥", slot_str(slot) + "번 칸에 넣기: 빈손으로 들고 있는 자세");
  io.say("네, " + slot_str(slot) + "번 칸에 넣을게요.");
  {
    Json qs = Json::array();
    Json it = Json::object();
    it.set("q", pts[RESUME]);
    qs.push(it);
    if (!arm("", "holding", false, kw({{"qs", qs}, {"grip", "open"}}))) {
      io.say("팔을 준비하지 못했어요.");
      return fail();
    }
  }

  std::optional<bool> given = hand_ ? present() : std::optional<bool>(false);
  if (!given) {
    io.say("팔을 내밀 수 없어서 돌아갈게요.");
    return go_home_empty(pts);
  }
  if (!*given) {
    Json give = io.path_q("give");
    if (!give.truthy()) {
      io.say("팔을 내밀 자세가 없어요.");
      return go_home_empty(pts);
    }
    state("RECEIVE");
    std::vector<bool> flags = io.path_slow("give");
    if (flags.size() != give.size()) {
      flags.clear();
      for (size_t i = 0; i < give.size(); ++i) {flags.push_back(i == give.size() - 1);}
    }
    Json qs = Json::array();
    for (size_t i = 0; i < give.size(); ++i) {qs.push(qs_item(give[i], static_cast<bool>(flags[i])));}
    if (!arm("", "holding", false, kw({{"qs", qs}, {"grip", "open"}}))) {return fail();}
    gave = "give";
  }
  if (!arm("", "holding", false, kw({{"open_here", true}}))) {return fail();}

  for (int attempt = 0; attempt < RECEIVE_RETRY + 1; ++attempt) {
    state("RECEIVE");
    auto r = io.run_policy("receive", tool, slot);
    if (!r || r->reason == "no_model") {
      io.say("손목 카메라를 쓸 수 없어서 받지 못해요.");
      return back_empty();
    }
    if (r->reason == "stopped" || r->reason == "lost") {throw Cancelled();}
    if (!r->success) {
      io.say("공구를 안 주셔서 돌아갈게요.");
      return back_empty();
    }
    io.say("잡을게요.");
    io.sleep(0.8);
    state("GRIP");
    Json qs = Json::array();
    Json it = Json::object();
    it.set("q", give_pose());
    qs.push(it);
    if (!arm("", "holding", false, kw({{"qs", qs}, {"grip", "firm"}}))) {return fail();}
    auto c = io.run_policy("check", tool, slot);
    if (c && c->success) {
      ev("✅", "받음 (" + c->message + ")");
      break;
    }
    ev("⚠️", "안 잡힘 (" + (c ? c->message : std::string("확인 못 함")) + ")");
    if (!arm("", "holding", false, kw({{"open_here", true}}))) {return fail();}
    if (attempt == RECEIVE_RETRY) {
      io.say("잘 안 잡혀서 돌아갈게요.");
      return back_empty();
    }
    io.say("잘 안 잡혔어요. 다시 넣어 주세요.");
  }

  std::string r = put_back();
  if (r == "DONE") {ev("🏁", slot_str(slot) + "번 칸에 넣음");}
  return r;
}

Json StoreMission::give_pose()
{
  if (!hand_target_.is_null()) {return hand_target_;}
  Json g = io_.path_q("give");
  return g.truthy() ? g[g.size() - 1] : io_.arm_pose();
}

std::string StoreMission::back_empty()
{
  std::string r = release();
  if (r == "OK") {state("FAILED");}
  return r == "OK" ? "FAILED" : r;
}

std::string StoreMission::go_home_empty(const Json & pts)
{
  Json qs = Json::array();
  Json it = Json::object();
  it.set("q", pts[0]);
  qs.push(it);
  arm("", "idle", false, kw({{"qs", qs}, {"grip", "open"}}));
  turn_back();
  return fail();
}

// ---------- MoveMission (12-17) ----------
std::optional<double> end_pose_gap(const Json & a, const Json & b)
{
  if (!a.is_arr() || !b.is_arr() || a.arr().empty() || b.arr().empty()) {return std::nullopt;}
  const Json & qa = a.arr().back();
  const Json & qb = b.arr().back();
  double gap = 0.0;
  for (const char * m : {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"}) {
    if (!qa.get(m).is_num() || !qb.get(m).is_num()) {return std::nullopt;}
    gap = std::max(gap, std::abs(qa.get(m).num() - qb.get(m).num()));
  }
  return gap;
}

MoveMission::MoveMission(MissionIO & io, const std::string & tool_, int from, int to, MissionOptions o)
: FetchMission(io, tool_, [&]() {
      o.pick = "pick_slot" + std::to_string(from);
      o.slot = from;
      o.hand.reset();                                     // 사람에게 내밀지 않음
      return o;
    }()),
  from_slot(from), to_slot(to)
{
  log_rec.set("kind", "move");
  log_rec.set("to", to);
}

std::string MoveMission::run()
{
  rec("start move-" + std::to_string(from_slot) + "-" + std::to_string(to_slot));
  begin_rec("move");
  std::string result = "ERROR";
  try {
    result = run_body();
  } catch (const Cancelled &) {
    state("STOPPED");
    io_.say("멈췄어요. \"됐어\"라고 하시면 공구를 " + std::to_string(placing ? to_slot : from_slot) + "번 칸에 넣을게요.");
    result = "STOPPED";
  } catch (...) {
    rec("stop");
    end_rec(result);
    throw;
  }
  rec("stop");
  end_rec(result);
  return result;
}

std::string MoveMission::run_body()
{
  auto & io = io_;
  const std::string to_pick = "pick_slot" + std::to_string(to_slot);
  state("CHECK");
  const std::string armst = io.arm_state();
  if (armst != "idle") {
    io.say(armst == "offline" ? "팔이 준비되지 않았어요." : "지금 다른 작업 중이에요. 하던 걸 먼저 끝내 주세요.");
    return fail();
  }
  if (from_slot == to_slot) {
    io.say("같은 칸이라 옮기지 않을게요.");
    return fail();
  }
  if (!io.has_path(pick) || !io.has_path(to_pick)) {
    io.say(std::to_string(io.has_path(pick) ? to_slot : from_slot) + "번 칸 동작을 배우지 않았어요.");
    return fail();
  }
  const auto gap = end_pose_gap(io.path_q(pick), io.path_q(to_pick));
  if (!gap || *gap > SAME_POSE_DEG) {
    ev("⛔", pick + "·" + to_pick + " 끝 자세가 다름 (" + (gap ? fmt("%.1f", *gap) + "°" : std::string("모름")) +
      ") → 팔이 경로 밖으로 갈 수 있어 시작 안 함");
    io.say("두 칸 사이를 옮기는 동작이 맞지 않아요. 경로를 확인해 주세요.");
    return fail();
  }
  if (!io.follow_off()) {
    io.say("다가가기를 멈추지 못해서 시작하지 않을게요.");
    return fail();
  }
  // 1. 집기 (가져와줘와 같은 규칙: 정책 → 안 되면 좌표, 좌표는 쥐었나 확인 후 한 번 더)
  state("PICK");
  ev("🦾", name + " " + std::to_string(from_slot) + "번 칸 → " + std::to_string(to_slot) + "번 칸으로 옮기기");
  io.say("네, " + name + "를 " + std::to_string(to_slot) + "번 칸으로 옮길게요.");
  std::string how = policy_ ? pick_by_policy() : "coord1";
  static const std::map<std::string, std::string> PK = {{"ok", "policy"}, {"coord", "coord_after_policy"},
    {"coord1", "coord"}};
  log_rec.set("pick", PK.count(how) ? PK.at(how) : "failed");
  if (how == "FAILED") {return fail();}
  if (how != "ok" && !pick_by_path(how == "coord" ? P3 : 1)) {return fail();}
  // 2. 넣기: to 칸 경로를 거꾸로 (끝 자세 = 지금 자세 → 칸 → 열기 → home)
  state("PUT");
  placing = true;
  by_policy = policy_mid = near_slot = false;             // 넣는 건 좌표 (정책 place 아님)
  pick = to_pick;
  slot = to_slot;
  if (!arm(to_pick, "idle", true)) {
    io.say("넣다가 문제가 생겼어요. 팔 주변을 확인해 주세요.");
    return fail();
  }
  slot_put("coord");
  placing = false;
  state("DONE");
  ev("📦", name + " " + std::to_string(to_slot) + "번 칸에 넣음");
  io.say(name + "를 " + std::to_string(to_slot) + "번 칸에 옮겼어요.");
  return "DONE";
}

std::string recover(MissionIO & io, const std::string & tool, const std::string & gave, double yaw,
  const std::string & pick, std::optional<int> slot, bool by_policy, bool policy_mid, bool near_slot)
{
  MissionOptions o;
  o.pick = pick;
  o.slot = slot;
  FetchMission m(io, tool, o);
  m.gave = gave;
  m.hand_yaw = yaw;
  m.by_policy = by_policy;
  m.policy_mid = policy_mid;
  m.near_slot = near_slot;
  m.begin_rec("recover");
  std::string result = "ERROR";
  try {
    result = m.put_back();
  } catch (const Cancelled &) {
    m.state("STOPPED");
    result = "STOPPED";
  } catch (...) {
    m.end_rec(result);
    throw;
  }
  m.end_rec(result);
  return result;
}

std::pair<std::optional<int>, std::string> pick_path(const std::string & tool, const std::vector<std::string> & slots,
  const std::function<bool(const std::string &)> & has_path)
{
  std::optional<int> slot;
  for (size_t i = 0; i < slots.size(); ++i) {
    if (slots[i] == tool) {
      slot = static_cast<int>(i) + 1;
      break;
    }
  }
  if (slot && has_path("pick_slot" + std::to_string(*slot))) {return {slot, "pick_slot" + std::to_string(*slot)};}
  return {slot, "pick_" + tool};
}


// ---------- 오픈암 트레이에서 받기 (12-19) ----------
TakeMission::TakeMission(MissionIO & io, const std::string & tool_, int from, int to, double wait, MissionOptions o)
: FetchMission(io, tool_, [&]() {
      o.pick = "pick_slot" + std::to_string(from);
      o.slot = from;
      o.policy = true;                                    // 트레이는 좌표 집기 경로가 없음 (3점) → 정책만
      o.policy_retry = 0;                                 // 트레이를 오픈암이 들고 있음: 못 잡으면 다시 하지 않고 알림
      o.hand.reset();
      return o;
    }()),
  from_slot(from), to_slot(to), wait_sec(wait)
{
  log_rec.set("kind", "take");
  log_rec.set("to", to);
}

std::string TakeMission::run()
{
  rec("start take-" + std::to_string(from_slot) + "-" + std::to_string(to_slot));
  begin_rec("take");
  std::string result = "ERROR";
  try {
    result = run_body();
  } catch (const Cancelled &) {
    state("STOPPED");
    if (held_high || placing) {                           // 최고점·넣는 중에 멈춤 → "됐어" = to 칸에 좌표로 (recover 가 pick_slot<to> 거꾸로)
      pick = "pick_slot" + std::to_string(to_slot);
      slot = to_slot;
      by_policy = policy_mid = near_slot = false;
      io_.say("멈췄어요. \"됐어\"라고 하시면 공구를 " + std::to_string(to_slot) + "번 칸에 넣을게요.");
    } else {                                              // 트레이에서 잡는 중 멈춤 → 정리는 트레이 쪽 (정책 place, 기존 규칙)
      io_.say("멈췄어요. \"됐어\"라고 하시면 공구를 트레이에 내려놓을게요.");
    }
    result = "STOPPED";
  } catch (...) {
    rec("stop");
    end_rec(result);
    throw;
  }
  rec("stop");
  end_rec(result);
  return result;
}

std::string TakeMission::put_back_to_tray(const std::string & why)
{
  auto & io = io_;
  ev("↩️", why + " → 트레이에 도로 내려놓기");
  held_high = false;
  state("PUT_BACK");
  if (!arm(pick, "holding", false, kw({{"start", P3}, {"end", P3}}))) {return fail();}   // 쥔 채 트레이 위로
  auto r = io.run_policy("place", tool, slot);                                          // 쥐었던 자리에 내려놓기 → 칸 위
  if (!r || !r->success) {
    io.say("트레이에 내려놓지 못했어요. 팔 주변을 확인해 주세요.");
    return fail();
  }
  by_policy = false;
  home_from_p3();
  return fail();
}

std::string TakeMission::run_body()
{
  auto & io = io_;
  const std::string to_pick = "pick_slot" + std::to_string(to_slot);
  state("CHECK");
  const std::string armst = io.arm_state();
  if (armst != "idle") {
    io.say(armst == "offline" ? "팔이 준비되지 않았어요." : "지금 다른 작업 중이에요. 하던 걸 먼저 끝내 주세요.");
    return fail();
  }
  if (!io.has_path(pick) || static_cast<int>(io.path_q(pick).size()) < P3 || !io.has_path(to_pick)) {
    io.say(std::to_string(io.has_path(pick) ? to_slot : from_slot) + "번 칸 동작을 배우지 않았어요.");
    return fail();
  }
  if (!io.follow_off()) {
    io.say("다가가기를 멈추지 못해서 시작하지 않을게요.");
    return fail();
  }
  // 1. 트레이에서 쥐기 (정책: 3번 칸 + 공구별 모델은 정책 노드가 고름)
  state("PICK");
  ev("🦾", name + " 오픈암 트레이(" + std::to_string(from_slot) + "번 칸)에서 받아 " + std::to_string(to_slot) + "번 칸으로");
  io.say("네, 트레이에서 " + name + "를 받을게요.");
  if (!approach_p3()) {
    io.say(name + "를 받으러 가다가 문제가 생겼어요.");
    return fail();
  }
  ev("🧠", name + " 정책으로 잡기 (" + std::to_string(from_slot) + "번 칸)");
  policy_mid = true;
  auto r = io.run_policy("grasp", tool, slot);
  policy_mid = false;
  Json pol = log_rec.get("policy");
  pol.push(r ? Json(r->reason) : Json("no_node"));
  log_rec.set("policy", pol);
  if (!r) {
    io.say("정책 프로그램이 켜져 있지 않아요.");
    home_from_p3();
    return fail();
  }
  if (r->reason == "stopped") {throw Cancelled();}
  if (r->reason == "stopped_holding") {
    by_policy = true;
    throw Cancelled();
  }
  if (!r->success) {
    ev("⚠️", "정책 잡기 실패: " + r->message);
    io.say(r->reason == "empty" ? "트레이에 " + name + "가 없는 것 같아요." : name + "를 잡지 못했어요. 트레이를 확인해 주세요.");
    home_from_p3();
    return fail();
  }
  by_policy = true;
  log_rec.set("pick", "policy");
  // 2. 쥔 채 최고점으로 → 트레이 치우길 기다림
  if (!arm(pick, "holding", false, kw({{"start", HIGH}, {"end", HIGH}}))) {
    io.say(name + "를 들다가 문제가 생겼어요.");
    return fail();
  }
  held_high = true;
  state("WAIT_CLEAR");
  ev("⏳", name + " 들고 최고점에서 기다림 (트레이 치우면 confirm)");
  const double t0 = io.now();
  std::string w;
  while (true) {
    const double left = wait_sec - (io.now() - t0);
    if (left <= 0) {w = "timeout"; break;}
    w = io.wait_take(left, 0.0, [] {});
    if (w == "cancel") {throw Cancelled();}
    if (w == "confirm" || w == "timeout" || w == "hot") {break;}
    log_rec.set("wait_note", w);                          // pull·slip: 트레이를 빼며 흔들린 것 → 계속 기다림
  }
  if (w != "confirm") {return put_back_to_tray(w == "hot" ? "그리퍼가 뜨거움" : "트레이 치웠다는 확인이 안 옴");}
  check_cancel();
  // 3. 1번 칸에 넣기: 나르는 자세(to 경로 끝 점)로 천천히 → 그 경로를 거꾸로 (칸 위 → 열기 → home)
  state("PUT");
  placing = true;
  by_policy = policy_mid = near_slot = false;             // 넣는 건 좌표
  pick = to_pick;
  slot = to_slot;
  const int n_to = static_cast<int>(io.path_q(to_pick).size());
  if (!arm(to_pick, "holding", false, kw({{"start", n_to}, {"end", n_to}})) || !arm(to_pick, "idle", true)) {
    io.say("넣다가 문제가 생겼어요. 팔 주변을 확인해 주세요.");
    return fail();
  }
  slot_put("coord");
  placing = false;
  state("DONE");
  ev("📦", name + " " + std::to_string(to_slot) + "번 칸에 넣음");
  io.say(name + "를 " + std::to_string(to_slot) + "번 칸에 넣었어요.");
  return "DONE";
}

}  // namespace mobile_robot_mission
