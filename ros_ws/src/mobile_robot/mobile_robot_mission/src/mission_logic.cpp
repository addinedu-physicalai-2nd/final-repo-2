#include "mobile_robot_mission/mission_logic.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "mobile_robot_mission/fetch_mission.hpp"

namespace mobile_robot_mission
{

namespace
{
constexpr double PI = 3.141592653589793;
double radians(double d) {return d * (PI / 180.0);}   // 파이썬 math.radians = x·(π/180)

// 파이썬 f'{x}' (int 면 정수, float 면 repr)
std::string py_num(const Json & j)
{
  if (j.is_int()) {return std::to_string(static_cast<int64_t>(j.num()));}
  return py_float(j.num());
}
std::string py_param(double v)                          // 파라미터: 정수 값이면 int 로 받은 것 (cur_delta 25, hot_temp 60)
{
  if (v == std::floor(v) && std::abs(v) < 1e15) {return std::to_string(static_cast<int64_t>(v));}
  return py_float(v);
}
// 파이썬 repr(dict) 비슷하게 (로그용)
std::string py_repr(const Json & j)
{
  switch (j.type()) {
    case Json::NUL: return "None";
    case Json::BOOL: return j.b() ? "True" : "False";
    case Json::NUM: return py_num(j);
    case Json::STR: return "'" + j.str() + "'";
    case Json::ARR: {
        std::string s = "[";
        for (size_t i = 0; i < j.size(); ++i) {s += (i ? ", " : "") + py_repr(j[i]);}
        return s + "]";
      }
    case Json::OBJ: {
        std::string s = "{";
        for (size_t i = 0; i < j.items().size(); ++i) {
          s += (i ? ", " : "") + std::string("'") + j.items()[i].first + "': " + py_repr(j.items()[i].second);
        }
        return s + "}";
      }
  }
  return "";
}
}  // namespace

std::pair<double, double> steer(std::pair<double, double> pos, double speed, double k, double max_ang,
  double deadband_deg, double full_stop_deg)
{
  double h = std::atan2(pos.second, pos.first);
  double db = radians(deadband_deg);
  double h_eff = std::copysign(std::max(0.0, std::abs(h) - db), h);
  double ang = std::max(-max_ang, std::min(max_ang, k * h_eff));
  double lin = speed * std::max(0.0, 1.0 - std::abs(h) / radians(full_stop_deg));
  return {lin, ang};
}

bool Stall::stuck(double now, double value)
{
  if (!has_ || std::abs(value - v0_) >= min_move_) {
    has_ = true;
    t0_ = now;
    v0_ = value;
    return false;
  }
  return now - t0_ > window_;
}

std::string wait_take(const PullParams & p, const TakeHooks & h, double timeout, double remind_at,
  const std::function<void()> & remind)
{
  double t0 = h.now();
  double t_end = t0 + timeout;
  bool reminded = !remind;
  Json q0;
  double gbase = 0.0;
  int n_base = 0;
  std::optional<double> over_since, slip_since, t_start;
  Json c0;
  double peak = 0.0, gpeak = 0.0, t_log = 0.0;
  while (h.now() < t_end) {
    if (h.cancelled()) {return "cancel";}
    if (!reminded && h.now() - t0 >= remind_at) {
      reminded = true;
      remind();
    }
    if (h.confirm_wait(0.05)) {
      h.info("\"됐어\" 받음. 그때까지 최대 움직임 " + fmt("%.2f", peak) + ", 그리퍼 +" + fmt("%.2f", gpeak));
      return "confirm";
    }
    if (!p.use_pull) {continue;}
    Json s = h.sense();
    const Json & q = s.get("q");
    const Json & gj = s.get("grip_pos");
    if (q.is_null() || gj.is_null()) {
      if (h.now() - t_log > 1.0) {
        h.log("당김 값을 못 읽음 (팔 서버를 새로 빌드했는지): " + py_repr(s));
        t_log = h.now();
      }
      continue;
    }
    double g = gj.num();
    if (!t_start) {t_start = h.now();}
    if (h.now() - *t_start < 0.4) {continue;}
    if (n_base < 5) {
      if (q0.is_null()) {
        q0 = q;
      } else {
        Json nq = Json::object();
        for (const auto & kv : q0.items()) {
          nq.set(kv.first, (kv.second.num() * n_base + q.get(kv.first).num()) / (n_base + 1));
        }
        q0 = nq;
      }
      gbase = (gbase * n_base + g) / (n_base + 1);
      if (c0.is_null()) {c0 = s.get("cur");}
      ++n_base;
      continue;
    }
    std::vector<std::pair<std::string, double>> dq;
    double d_arm = 0.0;
    bool first = true;
    for (const auto & kv : q0.items()) {
      double v = q.get(kv.first).num() - kv.second.num();
      dq.emplace_back(kv.first, v);
      if (first || std::abs(v) > d_arm) {d_arm = std::abs(v);}
      first = false;
    }
    Json cur = s.get("cur").truthy() ? s.get("cur") : Json::object();
    std::vector<std::pair<std::string, double>> dc;
    std::optional<double> d_cur;
    if (c0.truthy()) {
      for (const auto & kv : cur.items()) {
        if (c0.has(kv.first) && kv.first != "gripper") {
          double v = kv.second.num() - c0.get(kv.first).num();
          dc.emplace_back(kv.first, v);
          if (!d_cur || std::abs(v) > *d_cur) {d_cur = std::abs(v);}
        }
      }
    }
    double d_grip = g - gbase;
    peak = std::max(peak, d_arm);
    gpeak = std::max(gpeak, d_grip);
    const Json & tmp = s.get("grip_temp");
    if (h.now() - t_log > 1.0) {
      h.diag("당김 대기: 팔 움직임 " + fmt("%.2f", d_arm) + "/" + py_float(p.pull_delta) + " " +
        (d_cur ? "전류 " + fmt("%.0f", *d_cur) + "/" + py_param(p.cur_delta) + " " : std::string()) +
        "그리퍼 +" + fmt("%.2f", d_grip) + "/" + py_float(p.grip_delta) + " (최대 " + fmt("%.2f", peak) + ", +" +
        fmt("%.2f", gpeak) + ")" + (!tmp.is_null() ? " 그리퍼 온도 " + py_num(tmp) + "°C" : std::string()));
      if (!tmp.is_null() && tmp.num() >= 55) {h.log("그리퍼 모터가 뜨거움 " + py_num(tmp) + "°C (한계 70°C)");}
      t_log = h.now();
    }
    if (!tmp.is_null() && tmp.num() >= p.hot_temp) {
      h.log("그리퍼 " + py_num(tmp) + "°C ≥ " + py_param(p.hot_temp) + "°C → 되돌려 넣기");
      return "hot";
    }
    if (g < p.grasp_min) {
      if (!slip_since) {slip_since = h.now();}
      if (h.now() - *slip_since >= 0.5) {
        h.log("그리퍼 위치 " + fmt("%.1f", g) + " < " + py_float(p.grasp_min) + ": 공구가 빠진 것 같음");
        return "slip";
      }
    } else {
      slip_since.reset();
    }
    bool pulled = d_arm >= p.pull_delta && (!d_cur || *d_cur >= p.cur_delta);
    if (pulled || d_grip >= p.grip_delta) {
      if (!over_since) {over_since = h.now();}
      if (h.now() - *over_since >= p.pull_hold) {
        std::string s1 = "당김 감지: 팔 " + fmt("%.2f", d_arm) + ", 그리퍼 +" + fmt("%.2f", d_grip) + " | 관절 밀림 ";
        for (size_t i = 0; i < dq.size(); ++i) {s1 += (i ? " " : "") + dq[i].first.substr(0, 6) + fmt("%+.2f", dq[i].second);}
        if (!dc.empty()) {
          s1 += " | 전류 변화 ";
          for (size_t i = 0; i < dc.size(); ++i) {
            char b[32];
            std::snprintf(b, sizeof(b), "%+lld", static_cast<long long>(dc[i].second));
            s1 += (i ? " " : "") + dc[i].first.substr(0, 6) + b;
          }
        }
        h.info(s1);
        return "pull";
      }
    } else {
      over_since.reset();
    }
  }
  return "timeout";
}

std::set<int> parse_policy_slots(const std::string & s)
{
  std::string t;
  for (char c : s) {
    if (c != ' ') {t += c;}
  }
  while (!t.empty() && (t.front() == '[' || t.front() == ']')) {t.erase(0, 1);}
  while (!t.empty() && (t.back() == '[' || t.back() == ']')) {t.pop_back();}
  std::set<int> out;
  size_t i = 0;
  while (i <= t.size()) {
    size_t j = t.find(',', i);
    if (j == std::string::npos) {j = t.size();}
    std::string x = t.substr(i, j - i);
    bool dig = !x.empty() && std::all_of(x.begin(), x.end(), [](char c) {return c >= '0' && c <= '9';});
    if (dig && std::stoi(x) > 0) {out.insert(std::stoi(x));}
    i = j + 1;
  }
  return out;
}

Decision decide(const std::string & data, const std::string & cur, bool busy, const std::vector<std::string> & slots,
  const std::set<int> & policy_slots, const std::function<bool(const std::string &)> & has_path)
{
  Decision d;
  Json req;
  try {
    req = Json::parse(data);
  } catch (const std::exception &) {
    d.act = "bad";
    d.log = "잘못된 요청: " + data;
    return d;
  }
  const Json & cmdj = req.get("cmd");
  std::string cmd = cmdj.is_str() ? cmdj.str() : "";
  if (cmd == "cancel") {
    if (busy) {d.act = "cancel";}
    return d;
  }
  if (cmd == "confirm") {
    if (cur == "WAIT_TAKE" || cur == "WAIT_CLEAR") {      // WAIT_CLEAR = 트레이 받기: 트레이 치웠음 (12-19)
      d.act = "confirm";
    } else if (cur == "STOPPED" && !busy) {
      d.act = "recover";
    }
    return d;
  }
  if (cmd == "fetch") {
    if (cur == "STOPPED") {
      d.say = "멈춘 작업이 있어요. \"됐어\"라고 하시면 먼저 정리할게요.";
      return d;
    }
    if (busy) {
      d.say = "지금 공구를 가져가는 중이에요.";
      return d;
    }
    std::string tool = req.get("tool").is_str() ? req.get("tool").str() : "";
    auto pp = pick_path(tool, slots, has_path);
    std::optional<int> slot = pp.first;
    std::string pick = pp.second;
    const Json & rs = req.get("slot");
    if (rs.truthy()) {
      int n = static_cast<int>(rs.num());
      if (has_path("pick_slot" + std::to_string(n))) {
        slot = n;
        pick = "pick_slot" + std::to_string(n);
      }
    }
    d.act = "fetch";
    d.tool = tool;
    d.slot = slot;
    d.pick = pick;
    d.policy = slot && policy_slots.count(*slot);
    return d;
  }
  if (cmd == "store") {
    if (cur == "STOPPED" || busy) {
      d.say = "하던 작업이 있어요. 먼저 끝내 주세요.";
      return d;
    }
    std::string tool = req.get("tool").is_str() ? req.get("tool").str() : "";
    int slot = req.get("slot").truthy() ? static_cast<int>(req.get("slot").num()) : 0;
    if (!slot && !tool.empty()) {
      auto pp = pick_path(tool, slots, has_path);
      slot = pp.first ? *pp.first : 0;
    }
    if (!slot || !has_path("pick_slot" + std::to_string(slot))) {
      d.say = !slot ? "몇 번 칸에 넣을지 말씀해 주세요." : std::to_string(slot) + "번 칸 동작을 배우지 않았어요.";
      return d;
    }
    d.act = "store";
    d.tool = tool;
    d.slot = slot;
    d.pick = "pick_slot" + std::to_string(slot);
    return d;
  }
  if (cmd == "move") {         // 칸 → 칸 (12-17 반납: {"cmd":"move","tool":"axe","from":1,"to":2})
    if (cur == "STOPPED" || busy) {
      d.say = "하던 작업이 있어요. 먼저 끝내 주세요.";
      return d;
    }
    const int from = req.get("from").truthy() ? static_cast<int>(req.get("from").num()) : 1;
    const int to = req.get("to").truthy() ? static_cast<int>(req.get("to").num()) : 2;
    for (int n : {from, to}) {
      if (!has_path("pick_slot" + std::to_string(n))) {
        d.say = std::to_string(n) + "번 칸 동작을 배우지 않았어요.";
        return d;
      }
    }
    d.act = "move";
    d.tool = req.get("tool").is_str() ? req.get("tool").str() : "";
    d.slot = from;
    d.to = to;
    d.pick = "pick_slot" + std::to_string(from);
    d.policy = policy_slots.count(from) > 0;
    return d;
  }
  if (cmd == "take") {         // 오픈암 트레이에서 받기 (12-19: {"cmd":"take","tool":"hammer","from":3,"to":1}) — 트레이는 정책만
    if (cur == "STOPPED" || busy) {
      d.say = "하던 작업이 있어요. 먼저 끝내 주세요.";
      return d;
    }
    const int from = req.get("from").truthy() ? static_cast<int>(req.get("from").num()) : 3;
    const int to = req.get("to").truthy() ? static_cast<int>(req.get("to").num()) : 1;
    for (int n : {from, to}) {
      if (!has_path("pick_slot" + std::to_string(n))) {
        d.say = std::to_string(n) + "번 칸 동작을 배우지 않았어요.";
        return d;
      }
    }
    if (!policy_slots.count(from)) {
      d.say = std::to_string(from) + "번 칸 잡기 정책이 켜져 있지 않아요.";
      d.log = "take: policy_slots 에 " + std::to_string(from) + " 없음 (robot policy_slots:=1,2," + std::to_string(from) + ")";
      return d;
    }
    d.act = "take";
    d.tool = req.get("tool").is_str() ? req.get("tool").str() : "";
    d.slot = from;
    d.to = to;
    d.pick = "pick_slot" + std::to_string(from);
    d.policy = true;
    return d;
  }
  if (cmd == "home") {
    d.act = "home";
    return d;
  }
  d.act = "unknown";
  d.log = "모르는 요청: " + (cmdj.is_null() ? std::string("None") : cmd);
  return d;
}

}  // namespace mobile_robot_mission
