// 파이썬 arm_core.py / arm_node.py(판단 부분) / arm_bridge.py(arm_event·SAY) 를 그대로 옮김 (12-14 C++ 전환 ④).
// 계산 순서까지 파이썬과 같게 둠 (마지막 자리까지 같아야 정답 비교가 됨).
#include "mobile_robot_arm/arm_core.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <set>
#include <sstream>

namespace mobile_robot_arm
{

const std::array<const char *, 6> MOTORS = {
  "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"};
const std::array<const char *, 6> JOINT_NAMES = {
  "joint1", "joint2", "joint3", "joint4", "joint5", "gripper_joint_1"};

namespace
{
constexpr double K = 0.0015339807878856412;            // rad / raw (joint_units.K)
constexpr double TICKS_MAX = 4095;
constexpr double PI = 3.141592653589793;               // math.pi

std::string fmt(const char * f, double v)
{
  char b[64];
  std::snprintf(b, sizeof(b), f, v);
  return b;
}

std::string join(const std::vector<std::string> & v, const std::string & sep)
{
  std::string out;
  for (size_t i = 0; i < v.size(); ++i) {out += (i ? sep : "") + v[i];}
  return out;
}

bool starts_with(const std::string & s, const std::string & p) {return s.rfind(p, 0) == 0;}

Pose with_grip(Pose q, double g)
{
  q[GRIP] = g;
  return q;
}

double arm_max_abs_diff(const Pose & a, const Pose & b)
{
  double m = 0.0;
  bool first = true;
  for (int i = 0; i < N_ARM; ++i) {
    double d = std::abs(a[i] - b[i]);
    if (first || d > m) {m = d;}           // 파이썬 max(): 같으면 앞의 것 (값은 같음)
    first = false;
  }
  return m;
}
}  // namespace

// ---------- 파일 ----------
const std::vector<SeqPoint> * TraySeq::get(const std::string & name) const
{
  for (const auto & s : seqs) {
    if (s.name == name) {return &s.pts;}
  }
  return nullptr;
}

TraySeq parse(const std::string & text)
{
  TraySeq d;
  YAML::Node root = YAML::Load(text);                   // JSON 은 YAML 의 일부 → yaml-cpp 로 읽음 (새 의존성 없음)
  if (!root.IsMap()) {return d;}
  for (const auto & kv : root) {
    if (!kv.second.IsSequence()) {continue;}
    Seq s;
    s.name = kv.first.as<std::string>();
    for (const auto & w : kv.second) {
      SeqPoint p;
      if (w.IsMap() && w["q"] && w["q"].IsMap()) {
        for (int i = 0; i < 6; ++i) {
          if (w["q"][MOTORS[i]]) {p.q[i] = w["q"][MOTORS[i]].as<double>();}
        }
      } else {
        p.has_q = false;
      }
      if (w.IsMap() && w["grip"] && w["grip"].IsScalar()) {p.grip = w["grip"].as<std::string>();}
      if (w.IsMap() && w["slow"] && w["slow"].IsScalar()) {
        // 파이썬 bool(w.get('slow')): true/false 또는 숫자
        const std::string v = w["slow"].Scalar();
        p.slow = !(v == "false" || v == "0" || v == "0.0" || v == "null" || v.empty());
      }
      s.pts.push_back(p);
    }
    d.seqs.push_back(s);
  }
  return d;
}

TraySeq load(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {return {};}
  std::stringstream ss;
  ss << f.rdbuf();
  try {
    return parse(ss.str());
  } catch (const std::exception &) {
    return {};
  }
}

// ---------- 경로 ----------
double hard(int m) {return m == 0 ? PAN_HARD : JOINT_HARD;}

bool firm(const Pose & q) {return q[GRIP] <= GRIP_FIRM + 0.5;}

Path build(const std::vector<SeqPoint> & pts, bool reverse, bool start_closed)
{
  bool closed = start_closed;
  Path qs;
  for (const auto & w : pts) {
    if (w.grip == "close") {
      closed = true;
    } else if (w.grip == "open") {
      closed = false;
    }
    Pose q = w.q;
    if (closed) {
      q[GRIP] = GRIP_FIRM;
    } else if (w.grip == "open") {
      q[GRIP] = std::max(q[GRIP], GRIP_OPEN);
    }
    qs.push_back({q, w.slow});
  }
  if (reverse) {std::reverse(qs.begin(), qs.end());}
  return qs;
}

std::optional<Path> load_path(const TraySeq & d, const std::string & name, bool reverse, bool holding)
{
  const auto * w = d.get(name);
  if (!w || w->empty()) {return std::nullopt;}
  bool has_grip = false;
  for (const auto & p : *w) {has_grip = has_grip || !p.grip.empty();}
  return build(*w, reverse, holding && !(reverse && has_grip));
}

std::optional<Pose> home_pose(const TraySeq & d)
{
  for (const char * name : {"cycle", "pick_slot1", "pick_slot2", "pick_driver", "pick"}) {
    const auto * w = d.get(name);
    if (w && !w->empty()) {return (*w)[0].q;}
  }
  for (const auto & s : d.seqs) {
    if (!s.pts.empty()) {return s.pts[0].q;}
  }
  return std::nullopt;
}

bool at_home(const Pose & q, const TraySeq & d)
{
  auto h = home_pose(d);
  return h.has_value() && arm_max_abs_diff(q, *h) < HOME_TOL;
}

std::vector<std::string> wrap_risk(const Pose & cur, const Pose & target)
{
  std::vector<std::string> bad;
  for (int m = 0; m < N_ARM; ++m) {
    double c = cur[m], t = target[m];
    if (std::abs(t - c) > MAX_JUMP || (c * t < 0 && std::min(std::abs(c), std::abs(t)) > FLIP)) {
      bad.push_back(std::string(MOTORS[m]) + " 지금 " + fmt("%+.0f", c) + " → 목표 " + fmt("%+.0f", t));
    }
  }
  return bad;
}

std::optional<Env> envelope(const TraySeq & d, const Pose * cur)
{
  std::vector<Pose> ref;
  for (const char * n : {"give_grid", "give"}) {
    if (const auto * w = d.get(n)) {
      for (const auto & p : *w) {ref.push_back(p.q);}
    }
  }
  if (ref.empty()) {return std::nullopt;}
  for (const auto & s : d.seqs) {
    if (!starts_with(s.name, "pick_")) {continue;}
    for (const auto & p : s.pts) {
      if (p.has_q) {ref.push_back(p.q);}
    }
  }
  if (cur) {ref.push_back(*cur);}
  Env env;
  for (int m = 0; m < N_ARM; ++m) {
    double lo = ref[0][m], hi = ref[0][m];
    for (const auto & q : ref) {
      lo = std::min(lo, q[m]);
      hi = std::max(hi, q[m]);
    }
    env[m] = {std::max(-hard(m), lo - DIRECT_MARGIN), std::min(hard(m), hi + DIRECT_MARGIN)};
  }
  return env;
}

std::optional<Env> setup_envelope(const TraySeq & d, const Pose & cur)
{
  const auto * give = d.get("give");
  if (!give || give->empty()) {return std::nullopt;}
  const Pose & g = (*give)[0].q;
  Env out;
  for (int m = 0; m < N_ARM; ++m) {
    double r = (m == 0 || m == 4) ? 3.0 : SETUP_REACH;
    out[m] = {std::max(-hard(m), std::min(g[m], cur[m]) - r), std::min(hard(m), std::max(g[m], cur[m]) + r)};
  }
  return out;
}

PathResult direct_path(const TraySeq & d, const Pose & cur, const std::vector<Waypoint> & wps, double grip_cmd,
  bool setup)
{
  auto env = setup ? setup_envelope(d, cur) : envelope(d, &cur);
  if (!env) {return {std::nullopt, "give_grid / give 경로가 없음"};}
  Path path;
  for (const auto & w : wps) {
    std::vector<std::string> bad;
    for (int m = 0; m < N_ARM; ++m) {
      double v = w.q[m];
      if (!((*env)[m].first - CLAMP_TOL <= v && v <= (*env)[m].second + CLAMP_TOL)) {
        bad.push_back(std::string(MOTORS[m]) + "=" + fmt("%.1f", v));
      }
    }
    if (!bad.empty()) {return {std::nullopt, "범위 밖 자세 거부: " + join(bad, ", ")};}
    Pose q{};
    for (int m = 0; m < N_ARM; ++m) {q[m] = std::max((*env)[m].first, std::min((*env)[m].second, w.q[m]));}
    q[GRIP] = w.gripper ? *w.gripper : grip_cmd;
    path.push_back({q, w.slow});
  }
  return {path, ""};
}

PathResult home_path(const TraySeq & d, const Pose & cur, std::optional<double> grip_cmd,
  const std::string & seq_name, int support_end)
{
  if (at_home(cur, d)) {return {std::nullopt, "already"};}
  bool is_held = grip_cmd.has_value() && *grip_cmd <= GRIP_FIRM + 0.5;
  std::vector<Path> cands;
  std::vector<std::string> picks;
  for (const auto & s : d.seqs) {
    if (starts_with(s.name, "pick_") && !s.pts.empty()) {picks.push_back(s.name);}
  }
  if (is_held) {
    for (const auto & n : picks) {cands.push_back(build(*d.get(n), true));}
    if (cands.empty()) {return {std::nullopt, "공구를 쥐고 있어서 그냥은 못 돌아가요. 손으로 받아 주세요."};}
  } else {
    const auto * rel = d.get("release");
    if (rel && !rel->empty()) {cands.push_back(build(*rel));}
    const auto * seq = d.get(seq_name);
    if (seq && !seq->empty() && static_cast<int>(seq->size()) > support_end) {
      Path full = build(*seq);
      // 파이썬 build(...)[support_end:] (support_end 가 음수면 끝에서 셈)
      int s = support_end >= 0 ? support_end : std::max(0, static_cast<int>(full.size()) + support_end);
      cands.push_back(Path(full.begin() + std::min<size_t>(s, full.size()), full.end()));
    }
    for (const auto & n : picks) {cands.push_back(build(*d.get(n), true));}
  }
  bool found = false;
  double best_d = 0.0;
  Path best;
  for (const auto & path : cands) {
    for (size_t i = 0; i < path.size(); ++i) {
      double dd = arm_max_abs_diff(path[i].q, cur);
      if (!found || dd < best_d) {
        found = true;
        best_d = dd;
        best = Path(path.begin() + i, path.end());
      }
    }
  }
  if (!found) {return {std::nullopt, "돌아갈 길(release / cycle / pick_*)이 저장돼 있지 않아요."};}
  if (best_d > HOME_NEAR) {
    return {std::nullopt, "찍어 둔 길과 너무 멀어서 못 돌아가요 (가장 가까운 점과 " + fmt("%.0f", best_d) +
      " 단위). 손으로 home 근처로 옮겨 주세요."};
  }
  if (is_held) {return {best, ""};}
  for (auto & w : best) {w.q[GRIP] = std::max(w.q[GRIP], GRIP_OPEN);}
  return {best, ""};
}

double round_to(double x, int digits)
{
  // 파이썬 round(x, n) = 2진 값을 정확히 반올림한 10진 문자열 → 다시 수 (glibc printf 도 정확히 반올림)
  char b[64];
  std::snprintf(b, sizeof(b), "%.*f", digits, x);
  return std::strtod(b, nullptr);
}

std::vector<Step> plan(const Pose & cur, const Path & path, std::optional<double> grip_cmd, double speed)
{
  speed = std::max(0.1, speed);
  std::vector<Step> steps;
  std::vector<std::pair<Pose, double>> seg;
  double t = 0.0;
  Pose prev = with_grip(cur, grip_cmd ? *grip_cmd : cur[GRIP]);
  for (const auto & w : path) {
    const Pose & q = w.q;
    bool change = firm(prev) != firm(q);
    Pose target = change ? with_grip(q, prev[GRIP]) : q;
    double dd = arm_max_abs_diff(target, prev);
    t += std::max(MIN_SEG, dd / (w.slow ? VEL_FINE : VEL_NORMAL)) / speed;
    seg.push_back({target, round_to(t, 3)});
    if (change) {
      Step a;
      a.kind = Step::TRAJ;
      a.seg = seg;
      steps.push_back(a);
      Step g;
      g.kind = Step::GRIP;
      g.q = q;
      g.sec = firm(q) ? 0.0 : GRIP_OPEN_SEC;
      steps.push_back(g);
      Step s;
      s.kind = Step::WAIT;
      s.sec = GRIP_SETTLE;
      steps.push_back(s);
      seg.clear();
      t = 0.0;
    }
    prev = q;
  }
  if (!seg.empty()) {
    Step a;
    a.kind = Step::TRAJ;
    a.seg = seg;
    steps.push_back(a);
  }
  return steps;
}

double lerobot_to_rad(int m, double u)
{
  double raw = m == GRIP ? u / 100 * TICKS_MAX : (u + 100) / 200 * TICKS_MAX;
  return raw * K - PI;
}

double rad_to_lerobot(int m, double rad)
{
  double raw = (rad + PI) / K;
  return m == GRIP ? raw / TICKS_MAX * 100 : raw / TICKS_MAX * 200 - 100;
}

std::array<double, 6> to_rad(const Pose & q)
{
  std::array<double, 6> r{};
  for (int m = 0; m < 6; ++m) {r[m] = lerobot_to_rad(m, q[m]);}
  return r;
}

std::vector<std::string> check_limits(const Path & path)
{
  std::set<std::string> bad;
  for (const auto & w : path) {
    for (int m = 0; m < N_ARM; ++m) {
      if (std::abs(w.q[m]) > hard(m) + CLAMP_TOL) {bad.insert(MOTORS[m]);}
    }
  }
  return {bad.begin(), bad.end()};                       // std::set = 이름 순 (파이썬 sorted 와 같음)
}

double dist(const Pose & a, const Pose & b) {return arm_max_abs_diff(a, b);}

Path slice_path(const Path & path, int start, int end)
{
  int s = std::max(0, (start ? start : 1) - 1);
  int e = end;
  int n = static_cast<int>(path.size());
  // 파이썬 슬라이스: 음수는 끝에서, 범위를 넘으면 자름
  auto clamp = [n](int i) {
      if (i < 0) {i += n;}
      return std::min(std::max(i, 0), n);
    };
  int b = clamp(s);
  int en = e > 0 ? clamp(e) : n;
  if (en <= b) {return {};}
  return Path(path.begin() + b, path.begin() + en);
}

std::string lend_refusal(const std::string & state, bool busy, const std::string & kind)
{
  if (busy) {return "아직 움직이는 중";}
  if (state == "moving_policy") {return "이미 정책이 팔을 쓰는 중";}
  if (state == "stopped" && kind == "policy") {return "";}
  if (state != "holding") {return "지금(" + state + ")은 빌려줄 수 없음: 칸 위에서 힘을 유지한 채(holding)여야 함";}
  return "";
}

double lend_grip_cmd(double grip_pos) {return grip_pos < GRIP_OPEN - 4 ? GRIP_FIRM : GRIP_OPEN;}

bool held(const std::string & state, const std::string & kind, std::optional<double> grip_cmd)
{
  if (state != "holding") {return false;}
  if (kind == "policy") {return grip_cmd.has_value() && *grip_cmd <= GRIP_FIRM + 0.5;}
  return true;
}

// ---------- 노드 쪽 판단 ----------
bool holding_tool(const Pose * q, std::optional<double> grip_cmd)
{
  bool closed = q != nullptr && (*q)[GRIP] < GRIP_OPEN - 4;
  return closed || (grip_cmd.has_value() && *grip_cmd <= GRIP_FIRM + 0.5);
}

namespace
{
bool in(const std::string & s, std::initializer_list<const char *> l)
{
  for (const char * x : l) {
    if (s == x) {return true;}
  }
  return false;
}

BeginOut refuse(const std::string & why)
{
  BeginOut o;
  o.why = why;
  return o;
}

BeginOut job(Path p, const std::string & moving, const std::string & after)
{
  BeginOut o;
  o.ok = true;
  o.path = std::move(p);
  o.moving = moving;
  o.after = after;
  return o;
}
}  // namespace

BeginOut begin(const TraySeq & d, const BeginIn & in_)
{
  const std::string & st = in_.state;
  if (st == "offline") {return refuse("팔이 연결되지 않음 (arm_control·USB·12V 확인)");}
  if (in_.busy) {return refuse("아직 움직이는 중");}
  if (!in_.cur) {return refuse("팔 상태가 안 옴");}
  const Pose & cur = *in_.cur;
  const std::string & cmd = in_.cmd;
  bool tray = cmd == "support" || cmd == "done";
  if (tray && in(st, {"stopped", "error"}) && in(in_.kind, {"run", "policy"})) {
    return refuse("가져와줘 하다 멈춘 상태: \"됐어\"로 공구부터 정리 (임무 노드)");
  }
  if (tray) {
    const auto * w = d.get(in_.seq_name);
    std::vector<SeqPoint> pts = w ? *w : std::vector<SeqPoint>{};
    if (!(1 <= in_.support_end && in_.support_end < static_cast<int>(pts.size()))) {
      return refuse("받쳐줘 경로 \"" + in_.seq_name + "\" 가 없거나 짧음");
    }
    Path full = build(pts);
    if (cmd == "support") {
      if (!in(st, {"idle", "stopped", "error"})) {return refuse("지금(" + st + ")은 받쳐줘를 할 수 없음");}
      return job(Path(full.begin(), full.begin() + in_.support_end), "moving_support", "supporting");
    }
    if (!in(st, {"supporting", "stopped", "error"})) {return refuse("지금(" + st + ")은 됐어를 할 수 없음");}
    return job(Path(full.begin() + in_.support_end, full.end()), "moving_done", "idle");
  }
  if (cmd == "home") {
    if (st == "supporting") {
      const auto * w = d.get(in_.seq_name);
      Path full = w ? build(*w) : Path{};
      size_t s = std::min<size_t>(std::max(0, in_.support_end), full.size());
      return job(Path(full.begin() + s, full.end()), "moving_done", "idle");
    }
    if (!in(st, {"idle", "holding", "stopped", "error"})) {return refuse("지금(" + st + ")은 돌아갈 수 없음");}
    auto r = home_path(d, cur, in_.grip_cmd, in_.seq_name, in_.support_end);
    if (r.err == "already") {
      BeginOut o = refuse("already");
      if (st != "idle") {
        o.set_idle = true;
        o.torque_off = in_.release_at_home && !holding_tool(&cur, in_.grip_cmd);
      }
      return o;
    }
    if (!r.err.empty()) {return refuse(r.err);}
    return job(*r.path, "moving_run", "idle");
  }
  // run
  if (!in(st, {"idle", "holding", "stopped", "error"})) {return refuse("지금(" + st + ")은 경로를 실행할 수 없음");}
  const Request & req = in_.req;
  std::string after = req.after.empty() ? "holding" : req.after;
  if (after != "holding" && after != "idle") {return refuse("after 는 holding 또는 idle: " + after);}
  Path path;
  if (req.open_here) {
    if (st != "holding" || !in_.hold_q) {return refuse("지금(" + st + ")은 그 자리에서 열 수 없음");}
    path = {{with_grip(*in_.hold_q, GRIP_OPEN), true}};
  } else if (!req.waypoints.empty()) {
    auto r = direct_path(d, cur, req.waypoints, in_.grip_cmd ? *in_.grip_cmd : cur[GRIP], req.setup);
    if (!r.err.empty()) {return refuse(r.err);}
    path = *r.path;
  } else {
    auto p = load_path(d, req.seq, req.reverse, held(st, in_.kind, in_.grip_cmd));
    if (!p) {return refuse("저장된 경로 없음: " + req.seq + " (tray_teach.py teach " + req.seq + ")");}
    path = slice_path(*p, req.start, req.end);
  }
  auto bad = check_limits(path);
  if (!bad.empty()) {return refuse("경계(pan ±103, 나머지 ±98.5) 밖 자세: " + join(bad, ", "));}
  return job(path, "moving_run", after);
}

ConnectOut connect(const TraySeq & d, const Pose & q, const std::string & resume, bool release_at_home,
  std::optional<bool> torque, std::optional<bool> torque_any, std::optional<double> grip_cmd)
{
  ConnectOut o;
  if ((resume.empty() || resume == "idle") && at_home(q, d)) {
    o.torque_off = release_at_home && torque_any.value_or(false) && !holding_tool(&q, grip_cmd);
    o.state = "idle";
    o.msg = "팔 연결됨";
    return o;
  }
  o.held = q[GRIP] < GRIP_OPEN - 4;
  o.send_firm = o.held && torque.value_or(false);
  o.state = o.held ? "holding" : "stopped";
  o.msg = "켤 때 home 이 아님 → 힘 유지. \"핑키야, 제자리로 가\"";
  return o;
}

std::vector<std::pair<Pose, double>> prepare_points(const std::vector<std::pair<Pose, double>> & seg,
  bool gripper_only, bool hold_only, std::optional<double> grip_cmd, const std::optional<Pose> & cur)
{
  auto pts = seg;
  if (hold_only && grip_cmd && *grip_cmd <= GRIP_FIRM + 0.5) {
    for (auto & p : pts) {p.first[GRIP] = *grip_cmd;}
  }
  if (!gripper_only && !hold_only && !pts.empty() && firm(pts[0].first) && cur) {
    pts.insert(pts.begin(), {with_grip(*cur, pts[0].first[GRIP]), 0.0});
    for (auto & p : pts) {p.second += 0.05;}
  }
  return pts;
}

std::optional<std::pair<std::string, std::string>> arm_event(const std::string & prev, const std::string & state)
{
  if (state == "error") {return std::make_pair(std::string("❌"), std::string("팔 오류로 멈춤"));}
  if ((prev.empty() || prev == "offline") && (state == "holding" || state == "stopped")) {
    return std::make_pair(std::string("⚠️"), std::string("팔이 home 이 아닌 자세로 연결됨 → \"핑키야, 제자리로 가\""));
  }
  return std::nullopt;
}

std::string say_for(const std::string & state)
{
  static const std::map<std::string, std::string> SAY = {
    {"moving_support", "트레이를 꺼내는 중이에요. 잠시만요."},
    {"moving_done", "트레이를 돌려놓는 중이에요. 잠시만요."},
    {"supporting", "이미 트레이를 받치고 있어요."},
    {"idle", "지금은 받치고 있는 트레이가 없어요."},
    {"offline", "팔이 준비되지 않았어요."},
    {"holding", "지금 공구를 들고 있어요."},
    {"moving_run", "팔이 움직이는 중이에요. 잠시만요."},
    {"tracking", "지금 공구를 건네는 중이에요."},
  };
  auto it = SAY.find(state);
  return it == SAY.end() ? "지금은 할 수 없어요." : it->second;
}

std::pair<int, unsigned> to_duration(double t)
{
  double frac = std::fmod(t, 1.0);
  if (frac < 0) {frac += 1.0;}                           // 파이썬 % 는 나누는 수의 부호
  return {static_cast<int>(t), static_cast<unsigned>(frac * 1e9)};
}

double recover_delay(int tries)
{
  if (tries <= 0) {return 1.0;}
  return std::min(8.0, std::pow(2.0, tries - 1));
}

}  // namespace mobile_robot_arm
