// 파이썬 arm_core / arm_node(판단) / arm_bridge ↔ C++ arm_core 비교 (12-14, C++ 전환 ④).
// 정답 = tests/arm_golden.py 가 만든 test/arm_golden.json. 같은 입력이면 경로·계획·거절 이유·상태가 한 글자도 같아야 함.
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "mobile_robot_arm/arm_core.hpp"

namespace ac = mobile_robot_arm;

#ifndef GOLDEN_PATH
#define GOLDEN_PATH "test/arm_golden.json"
#endif

namespace
{
constexpr double TOL = 1e-12;

const YAML::Node & golden()
{
  static const YAML::Node g = YAML::LoadFile(GOLDEN_PATH);
  return g;
}

bool is_null(const YAML::Node & n) {return !n || n.IsNull();}

ac::Pose pose(const YAML::Node & n)
{
  ac::Pose p{};
  for (int i = 0; i < 6; ++i) {p[i] = n[i].as<double>();}
  return p;
}

std::optional<double> optd(const YAML::Node & n)
{
  if (is_null(n)) {return std::nullopt;}
  return n.as<double>();
}

void expect_pose(const ac::Pose & a, const YAML::Node & n, const std::string & where)
{
  for (int i = 0; i < 6; ++i) {EXPECT_NEAR(a[i], n[i].as<double>(), TOL) << where << " 관절 " << i;}
}

void expect_path(const std::optional<ac::Path> & p, const YAML::Node & n, const std::string & where)
{
  if (is_null(n)) {
    EXPECT_FALSE(p.has_value()) << where;
    return;
  }
  ASSERT_TRUE(p.has_value()) << where;
  ASSERT_EQ(p->size(), n.size()) << where;
  for (size_t i = 0; i < n.size(); ++i) {
    expect_pose((*p)[i].q, n[i][0], where + " 점 " + std::to_string(i));
    EXPECT_EQ((*p)[i].slow, n[i][1].as<bool>()) << where;
  }
}

void expect_env(const std::optional<ac::Env> & e, const YAML::Node & n, const std::string & where)
{
  if (is_null(n)) {
    EXPECT_FALSE(e.has_value()) << where;
    return;
  }
  ASSERT_TRUE(e.has_value()) << where;
  for (int m = 0; m < 5; ++m) {
    EXPECT_NEAR((*e)[m].first, n[m][0].as<double>(), TOL) << where;
    EXPECT_NEAR((*e)[m].second, n[m][1].as<double>(), TOL) << where;
  }
}

std::vector<ac::Waypoint> waypoints(const YAML::Node & n)
{
  std::vector<ac::Waypoint> out;
  for (const auto & w : n) {
    ac::Waypoint x;
    for (int m = 0; m < 5; ++m) {x.q[m] = w[0][m].as<double>();}
    x.gripper = optd(w[1]);
    x.slow = w[2].as<bool>();
    out.push_back(x);
  }
  return out;
}

ac::Path path_of(const YAML::Node & n)
{
  ac::Path p;
  for (const auto & w : n) {p.push_back({pose(w[0]), w[1].as<bool>()});}
  return p;
}

std::vector<std::string> strs(const YAML::Node & n)
{
  std::vector<std::string> v;
  for (const auto & s : n) {v.push_back(s.as<std::string>());}
  return v;
}

std::vector<ac::TraySeq> & seqs()
{
  static std::vector<ac::TraySeq> v;
  if (v.empty()) {
    for (const auto & sc : golden()["seqs"]) {v.push_back(ac::parse(sc["text"].as<std::string>()));}
  }
  return v;
}
}  // namespace

TEST(ArmCore, TraySeqHomeEnvelopeLoadPath)
{
  int n = 0;
  const auto & G = golden()["seqs"];
  for (size_t i = 0; i < G.size(); ++i) {
    const auto & sc = G[i];
    const auto & d = seqs()[i];
    auto h = ac::home_pose(d);
    if (is_null(sc["home_pose"])) {
      EXPECT_FALSE(h.has_value());
    } else {
      ASSERT_TRUE(h.has_value());
      expect_pose(*h, sc["home_pose"], "home_pose");
    }
    ac::Pose cur = pose(sc["env"]["cur"]);
    expect_env(ac::envelope(d, &cur), sc["env"]["env"], "envelope(cur)");
    expect_env(ac::envelope(d), sc["env"]["env0"], "envelope");
    expect_env(ac::setup_envelope(d, cur), sc["env"]["setup"], "setup_envelope");
    for (const auto & c : sc["load_path"]) {
      expect_path(ac::load_path(d, c[0].as<std::string>(), c[1].as<bool>(), c[2].as<bool>()), c[3],
        "load_path " + c[0].as<std::string>());
      ++n;
    }
  }
  EXPECT_GT(n, 500);
}

TEST(ArmCore, HomePathMatchesPython)
{
  int n = 0, found = 0;
  const auto & G = golden()["seqs"];
  for (size_t i = 0; i < G.size(); ++i) {
    for (const auto & c : G[i]["home"]) {
      ac::Pose cur = pose(c["cur"]);
      auto r = ac::home_path(seqs()[i], cur, optd(c["g"]), c["sn"].as<std::string>(), c["se"].as<int>());
      EXPECT_EQ(r.err, c["err"].as<std::string>());
      expect_path(r.path, c["path"], "home_path");
      EXPECT_EQ(ac::at_home(cur, seqs()[i]), c["at_home"].as<bool>());
      found += r.path.has_value();
      ++n;
    }
  }
  EXPECT_GT(n, 500);
  EXPECT_GT(found, 100);                                 // 길을 찾은 경우도 충분히
}

TEST(ArmCore, DirectPathMatchesPython)
{
  int n = 0;
  const auto & G = golden()["seqs"];
  for (size_t i = 0; i < G.size(); ++i) {
    for (const auto & c : G[i]["direct"]) {
      auto r = ac::direct_path(seqs()[i], pose(c["cur"]), waypoints(c["wps"]), c["g"].as<double>(), c["setup"].as<bool>());
      EXPECT_EQ(r.err, c["err"].as<std::string>());
      expect_path(r.path, c["path"], "direct_path");
      ++n;
    }
  }
  EXPECT_GT(n, 400);
}

TEST(ArmCore, PlanMatchesPython)
{
  int n = 0, steps = 0;
  const auto & G = golden()["seqs"];
  for (size_t i = 0; i < G.size(); ++i) {
    for (const auto & c : G[i]["plan"]) {
      ac::Path path = path_of(c["path"]);
      auto out = ac::plan(pose(c["cur"]), path, optd(c["g"]), c["speed"].as<double>());
      ASSERT_EQ(out.size(), c["steps"].size());
      for (size_t k = 0; k < out.size(); ++k) {
        const auto & s = c["steps"][k];
        const std::string kind = s["k"].as<std::string>();
        if (kind == "traj") {
          ASSERT_EQ(out[k].kind, ac::Step::TRAJ);
          ASSERT_EQ(out[k].seg.size(), s["seg"].size());
          for (size_t j = 0; j < out[k].seg.size(); ++j) {
            expect_pose(out[k].seg[j].first, s["seg"][j][0], "plan traj");
            EXPECT_EQ(out[k].seg[j].second, s["seg"][j][1].as<double>()) << "도착 시각 (round 3)";
          }
        } else if (kind == "grip") {
          ASSERT_EQ(out[k].kind, ac::Step::GRIP);
          expect_pose(out[k].q, s["q"], "plan grip");
          EXPECT_EQ(out[k].sec, s["sec"].as<double>());
        } else {
          ASSERT_EQ(out[k].kind, ac::Step::WAIT);
          EXPECT_EQ(out[k].sec, s["sec"].as<double>());
        }
        ++steps;
      }
      EXPECT_EQ(ac::check_limits(path), strs(c["limits"]));
      ++n;
    }
  }
  EXPECT_GT(n, 300);
  EXPECT_GT(steps, 500);
}

TEST(ArmCore, BeginMatchesArmNode)
{
  int n = 0, ok = 0;
  const auto & G = golden()["seqs"];
  for (size_t i = 0; i < G.size(); ++i) {
    for (const auto & c : G[i]["begin"]) {
      ac::BeginIn in;
      in.cmd = c["cmd"].as<std::string>();
      in.state = c["state"].as<std::string>();
      in.kind = c["kind"].as<std::string>();
      in.grip_cmd = optd(c["grip_cmd"]);
      if (!is_null(c["hold_q"])) {in.hold_q = pose(c["hold_q"]);}
      if (!is_null(c["cur"])) {in.cur = pose(c["cur"]);}
      in.busy = c["busy"].as<bool>();
      in.support_end = c["se"].as<int>();
      in.release_at_home = c["release"].as<bool>();
      const auto & r = c["req"];
      in.req.seq = r["seq"].as<std::string>();
      in.req.reverse = r["reverse"].as<bool>();
      in.req.start = r["start"].as<int>();
      in.req.end = r["end"].as<int>();
      in.req.after = r["after"].as<std::string>();
      in.req.open_here = r["open_here"].as<bool>();
      in.req.setup = r["setup"].as<bool>();
      in.req.waypoints = waypoints(r["waypoints"]);
      auto o = ac::begin(seqs()[i], in);
      const std::string where = in.cmd + " [" + in.state + "/" + in.kind + "]";
      EXPECT_EQ(o.ok, c["ok"].as<bool>()) << where << " " << o.why;
      EXPECT_EQ(o.why, c["why"].as<std::string>()) << where;
      EXPECT_EQ(o.moving, c["moving"].as<std::string>()) << where;
      EXPECT_EQ(o.after, c["after"].as<std::string>()) << where;
      if (o.ok) {expect_path(o.path, c["path"], where);}
      // 'already' 의 부수 효과: 파이썬 기록 = [torque False]? 다음 [set idle]
      bool torque_off = false, set_idle = false;
      for (const auto & e : c["rec"]) {
        if (e[0].as<std::string>() == "torque") {torque_off = !e[1].as<bool>();}
        if (e[0].as<std::string>() == "set") {set_idle = e[1].as<std::string>() == "idle";}
      }
      EXPECT_EQ(o.torque_off, torque_off) << where;
      EXPECT_EQ(o.set_idle, set_idle) << where;
      ok += o.ok;
      ++n;
    }
  }
  EXPECT_GT(n, 1500);
  EXPECT_GT(ok, 300);
}

TEST(ArmCore, ConnectMatchesArmNode)
{
  int n = 0;
  for (const auto & c : golden()["connect"]) {
    const auto & d = seqs()[c["text_i"].as<int>()];
    ac::Pose q = pose(c["q"]);
    std::optional<bool> ta;
    if (!is_null(c["torque_any"])) {ta = c["torque_any"].as<bool>();}
    auto o = ac::connect(d, q, c["resume"].as<std::string>(), c["release"].as<bool>(), c["torque"].as<bool>(), ta,
      optd(c["g"]));
    bool torque_off = false;
    std::string state, msg;
    for (const auto & e : c["rec"]) {
      if (e[0].as<std::string>() == "torque") {torque_off = !e[1].as<bool>();}
      if (e[0].as<std::string>() == "set") {
        state = e[1].as<std::string>();
        msg = e[2].as<std::string>();
      }
    }
    EXPECT_EQ(o.state, state);
    EXPECT_EQ(o.msg, msg);
    EXPECT_EQ(o.torque_off, torque_off);
    EXPECT_EQ(o.send_firm, c["sent"].size() == 1);
    if (o.held) {
      EXPECT_EQ(c["grip_cmd"].as<double>(), ac::GRIP_FIRM);
      ac::Pose hq = q;
      hq[ac::GRIP] = ac::GRIP_FIRM;
      expect_pose(hq, c["hold_q"], "hold_q");
    } else {
      EXPECT_EQ(optd(c["grip_cmd"]), optd(c["g"]));          // 그대로
    }
    ++n;
  }
  EXPECT_EQ(n, 300);
}

TEST(ArmCore, PreparePointsMatchesSendTraj)
{
  int n = 0;
  for (const auto & c : golden()["prepare"]) {
    std::vector<std::pair<ac::Pose, double>> seg;
    for (const auto & s : c["seg"]) {seg.push_back({pose(s[0]), s[1].as<double>()});}
    std::optional<ac::Pose> cur;
    if (!is_null(c["cur"])) {cur = pose(c["cur"]);}
    auto pts = ac::prepare_points(seg, c["go"].as<bool>(), c["ho"].as<bool>(), optd(c["g"]), cur);
    ASSERT_EQ(pts.size(), c["pts"].size());
    for (size_t i = 0; i < pts.size(); ++i) {
      expect_pose(pts[i].first, c["pts"][i][0], "prepare");
      EXPECT_NEAR(pts[i].second, c["pts"][i][1].as<double>(), TOL);
    }
    ++n;
  }
  EXPECT_EQ(n, 300);
}

TEST(ArmCore, SmallRulesMatchPython)
{
  const auto & m = golden()["misc"];
  for (const auto & c : m["wrap"]) {EXPECT_EQ(ac::wrap_risk(pose(c[0]), pose(c[1])), strs(c[2]));}
  for (const auto & c : m["slice"]) {
    ac::Path p;
    for (int i = 0; i < c[0].as<int>(); ++i) {
      ac::Pose q;
      q.fill(i);
      p.push_back({q, false});
    }
    auto s = ac::slice_path(p, c[1].as<int>(), c[2].as<int>());
    std::vector<int> got;
    for (const auto & w : s) {got.push_back(static_cast<int>(w.q[ac::GRIP]));}
    EXPECT_EQ(got, c[3].as<std::vector<int>>()) << "n=" << c[0] << " start=" << c[1] << " end=" << c[2];
  }
  for (const auto & c : m["lend"]) {
    EXPECT_EQ(ac::lend_refusal(c[0].as<std::string>(), c[1].as<bool>(), c[2].as<std::string>()), c[3].as<std::string>());
  }
  for (const auto & c : m["held"]) {
    EXPECT_EQ(ac::held(c[0].as<std::string>(), c[1].as<std::string>(), optd(c[2])), c[3].as<bool>());
  }
  for (const auto & c : m["grip"]) {EXPECT_EQ(ac::lend_grip_cmd(c[0].as<double>()), c[1].as<double>());}
  for (const auto & c : m["event"]) {
    auto e = ac::arm_event(c[0].as<std::string>(), c[1].as<std::string>());
    if (is_null(c[2])) {
      EXPECT_FALSE(e.has_value());
    } else {
      ASSERT_TRUE(e.has_value());
      EXPECT_EQ(e->first, c[2][0].as<std::string>());
      EXPECT_EQ(e->second, c[2][1].as<std::string>());
    }
  }
  for (const auto & c : m["say"]) {EXPECT_EQ(ac::say_for(c[0].as<std::string>()), c[1].as<std::string>());}
  for (const auto & c : m["rad"]) {
    EXPECT_EQ(ac::lerobot_to_rad(c[0].as<int>(), c[1].as<double>()), c[2].as<double>());
    EXPECT_EQ(ac::rad_to_lerobot(c[0].as<int>(), c[3].as<double>()), c[4].as<double>());
  }
  for (const auto & c : m["dur"]) {
    auto d = ac::to_duration(c[0].as<double>());
    EXPECT_EQ(d.first, c[1].as<int>());
    EXPECT_EQ(d.second, c[2].as<unsigned>());
  }
  for (const auto & c : m["round"]) {EXPECT_EQ(ac::round_to(c[0].as<double>(), 3), c[1].as<double>()) << c[0];}
  for (const auto & c : m["holding_tool"]) {
    std::optional<ac::Pose> q;
    if (!is_null(c[0])) {q = pose(c[0]);}
    EXPECT_EQ(ac::holding_tool(q ? &*q : nullptr, optd(c[1])), c[2].as<bool>());
  }
}

// 안전 규칙은 정답 파일과 따로도 (파일이 잘못돼도 잡히게)
TEST(ArmCore, SafetyRulesDirect)
{
  ac::Pose a{}, b{};
  a[0] = 80;
  b[0] = -80;
  EXPECT_EQ(ac::wrap_risk(a, b).size(), 1u);              // 경계를 넘어 한 바퀴 → 거부
  ac::Path p{{b, false}};
  p[0].q[1] = 99.8;
  EXPECT_EQ(ac::check_limits(p), std::vector<std::string>{"shoulder_lift"});
  p[0].q[1] = 0;
  p[0].q[0] = 104.3;                                    // 103 + 여유 1.2 넘음
  EXPECT_EQ(ac::check_limits(p), std::vector<std::string>{"shoulder_pan"});   // pan 만 103
  EXPECT_EQ(ac::lend_refusal("idle", false), "지금(idle)은 빌려줄 수 없음: 칸 위에서 힘을 유지한 채(holding)여야 함");
  EXPECT_EQ(ac::lend_refusal("holding", true), "아직 움직이는 중");
  ac::Pose g{};
  g[ac::GRIP] = 20;
  EXPECT_TRUE(ac::holding_tool(&g, std::nullopt));        // 공구를 쥐었으면 home 이어도 힘을 빼지 않음
  ac::BeginIn in;
  in.cmd = "run";
  in.state = "offline";
  EXPECT_FALSE(ac::begin({}, in).ok);
}

// 12-20: 팔 다시 켜기 간격 1·2·4·8·8 초
TEST(ArmCore, RecoverDelayBacksOff)
{
  namespace ac = mobile_robot_arm;
  EXPECT_DOUBLE_EQ(ac::recover_delay(1), 1.0);
  EXPECT_DOUBLE_EQ(ac::recover_delay(2), 2.0);
  EXPECT_DOUBLE_EQ(ac::recover_delay(3), 4.0);
  EXPECT_DOUBLE_EQ(ac::recover_delay(4), 8.0);
  EXPECT_DOUBLE_EQ(ac::recover_delay(10), 8.0);
}
