// 파이썬 il_grasp.grasp ↔ C++ GraspCore 비교 (12-10, C++ 전환 ②).
// 정답 = tests/grasp_golden.py 가 만든 test/grasp_golden.json. 같은 틱 시각·같은 정책 동작으로 보낸 자세·그리퍼·끝난 이유가 같아야 함.
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <string>
#include <vector>

#include "mobile_robot_policy_executor/grasp_core.hpp"

using mobile_robot_policy_executor::Action;
using mobile_robot_policy_executor::Arm;
using mobile_robot_policy_executor::GraspCore;
using mobile_robot_policy_executor::Params;
using mobile_robot_policy_executor::Tick;

#ifndef GOLDEN_PATH
#define GOLDEN_PATH "test/grasp_golden.json"
#endif

namespace
{
const YAML::Node & golden()
{
  static const YAML::Node g = YAML::LoadFile(GOLDEN_PATH);
  return g;
}

Arm arm(const YAML::Node & n)
{
  Arm a{};
  for (int i = 0; i < 5; ++i) {a[i] = n[i].as<double>();}
  return a;
}

Params base()
{
  const auto & g = golden();
  Params p;
  p.p3 = arm(g["p3"]);
  p.p4 = arm(g["p4"]);
  p.deep_stop = g["deep_stop"].as<double>();
  p.far = g["far"].as<double>();
  p.grip_open = g["grip_open"].as<double>();
  p.grip_firm = g["grip_firm"].as<double>();
  p.latch_n = g["latch_n"].as<int>();
  p.after_grip = g["after_grip"].as<double>();
  p.step = g["step"].as<double>();
  p.sub = g["sub"].as<int>();
  p.fps = g["fps"].as<double>();
  return p;
}
}  // namespace

TEST(GraspCore, MatchesPythonGolden)
{
  const auto & g = golden();
  int n_sc = 0, n_ticks = 0;
  for (const auto & s : g["scenarios"]) {
    Params p = base();
    p.deep = s["deep"].as<double>();
    p.run_max = s["run_max"].as<double>();
    p.speed = s["speed"].as<double>();
    p.start = arm(s["start"]);
    const double stop_at = s["stop_at"].as<double>();
    GraspCore core(p, 0.0);
    Arm follower = p.start;
    const auto times = s["tick_times"];
    const auto acts = s["actions"];
    const auto ticks = s["ticks"];
    std::string why;
    size_t sent_i = 0;
    for (size_t i = 0; i < times.size(); ++i) {
      const double t = times[i].as<double>();
      if (i % p.sub == 0) {
        const auto a = acts[i / p.sub];
        Action x{};
        for (int k = 0; k < 6; ++k) {x[k] = a[k].as<double>();}
        core.on_chunk(t, p.step_dt(), {x});
      }
      Tick tk = core.tick(t, follower, stop_at >= 0 && t >= stop_at);
      if (tk.send) {
        ASSERT_LT(sent_i, ticks.size()) << "scenario " << n_sc << " tick " << i;
        const auto e = ticks[sent_i++];
        for (int k = 0; k < 5; ++k) {
          ASSERT_NEAR(tk.sent[k], e[k].as<double>(), 1e-9) << "scenario " << n_sc << " tick " << i << " joint " << k;
        }
        ASSERT_NEAR(tk.grip, e[5].as<double>(), 1e-12) << "scenario " << n_sc << " tick " << i;
        follower = tk.sent;
        ++n_ticks;
      }
      if (!tk.why.empty()) {
        why = tk.why;
        break;
      }
    }
    EXPECT_EQ(sent_i, ticks.size()) << "scenario " << n_sc;
    EXPECT_EQ(why, s["end"].as<std::string>()) << "scenario " << n_sc << " kind " << s["kind"].as<std::string>();
    if (s["q_grasp"].IsSequence() && why == "held") {
      const Arm q = arm(s["q_grasp"]);
      for (int k = 0; k < 5; ++k) {EXPECT_NEAR(core.q_grasp()[k], q[k], 1e-9);}
    }
    ++n_sc;
  }
  EXPECT_EQ(n_sc, 300);
  std::printf("[grasp golden] %d scenarios, %d ticks identical\n", n_sc, n_ticks);
}

// 묶음의 '앞으로 할 동작': 새 묶음이 늦어도 제때 다음 동작으로 넘어가고, 묶음이 끝나면 마지막 목표에서 섬
TEST(GraspCore, FutureActionsPlayOnTimeThenHold)
{
  Params p = base();
  p.deep = 1.4;
  p.start = p.p3;
  GraspCore core(p, 0.0);
  std::vector<Action> chunk;
  for (int i = 0; i < 5; ++i) {
    Action a{};
    for (int m = 0; m < 5; ++m) {a[m] = p.p3[m];}
    a[0] = p.p3[0] + 0.01 * (i + 1);
    a[5] = p.grip_open;
    chunk.push_back(a);
  }
  const double dt = p.step_dt(), per = p.period();
  core.on_chunk(0.0, dt, chunk);
  double t = 0.0;
  Tick tk;
  for (int i = 0; i < 30; ++i, t += per) {tk = core.tick(t, p.p3, false);}
  EXPECT_EQ(core.stats().n_actions, 5);
  EXPECT_EQ(core.stats().future_used, 4);
  EXPECT_NEAR(tk.sent[0], p.p3[0] + 0.05, 1e-9);   // 마지막 동작에서 섬
  EXPECT_TRUE(tk.why.empty());
  // 1초 넘게 새 묶음이 없으면 slow (파이썬 정책 노드가 멈춤) → 보내지 않음
  for (; t < 1.2; t += per) {tk = core.tick(t, p.p3, false);}
  EXPECT_EQ(tk.why, "slow");
  EXPECT_FALSE(tk.send);
}

// 옛 묶음(시각이 더 이른 것)은 무시. 멈춰는 보내지 않음(그 자리 유지는 노드가 함)
TEST(GraspCore, StaleChunkIgnoredAndStopDoesNotSend)
{
  Params p = base();
  p.start = p.p3;
  GraspCore core(p, 0.0);
  Action a{};
  for (int m = 0; m < 5; ++m) {a[m] = p.p3[m];}
  a[5] = p.grip_open;
  Action b = a;
  b[0] += 0.02;
  core.on_chunk(0.10, p.step_dt(), {b});
  core.on_chunk(0.05, p.step_dt(), {a});   // 늦게 온 옛 묶음
  Tick tk = core.tick(0.11, p.p3, false);
  EXPECT_GT(tk.sent[0], p.p3[0]);
  tk = core.tick(0.12, p.p3, true);
  EXPECT_EQ(tk.why, "stopped");
  EXPECT_FALSE(tk.send);
}

// 한 틱 이동은 항상 step/sub 이하 (정책이 멀리 튀어도)
TEST(GraspCore, StepIsBounded)
{
  Params p = base();
  p.start = p.p3;
  p.far = 10.0;
  p.deep = 100.0;
  p.deep_stop = 100.0;
  GraspCore core(p, 0.0);
  Action a{};
  for (int m = 0; m < 5; ++m) {a[m] = p.p3[m] + 1.0;}
  a[5] = p.grip_open;
  core.on_chunk(0.0, p.step_dt(), {a});
  Arm prev = p.p3;
  for (int i = 0; i < 10; ++i) {
    Tick tk = core.tick(i * p.period(), prev, false);
    ASSERT_TRUE(tk.send);
    for (int m = 0; m < 5; ++m) {EXPECT_LE(std::fabs(tk.sent[m] - prev[m]), p.step / p.sub + 1e-12);}
    prev = tk.sent;
  }
}
