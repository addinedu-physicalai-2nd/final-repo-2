// 파이썬 mux_core ↔ C++ mux_core 비교 (12-10, C++ 전환 ①).
// 정답 = 파이썬이 만든 test/mux_golden.json (tests/mux_golden.py). 같은 설정·같은 순서로 넣어 결과가 한 글자도 다르지 않아야 함.
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <set>
#include <string>
#include <vector>

#include "mobile_robot_safety/mux_core.hpp"

using mobile_robot_safety::Brake;
using mobile_robot_safety::Config;
using mobile_robot_safety::Entry;
using mobile_robot_safety::Mux;

#ifndef GOLDEN_PATH
#define GOLDEN_PATH "test/mux_golden.json"
#endif
#ifndef CONFIG_PATH
#define CONFIG_PATH "config/twist_mux.yaml"
#endif

namespace
{
const YAML::Node & golden()
{
  static const YAML::Node g = YAML::LoadFile(GOLDEN_PATH);   // JSON 도 YAML 이라 yaml-cpp 로 읽음
  return g;
}

std::vector<Entry> entries(const YAML::Node & list)
{
  std::vector<Entry> out;
  for (const auto & e : list) {
    Entry x;
    x.name = e[0].as<std::string>();
    x.priority = e[1].as<int>();
    x.timeout = e[2].as<double>();
    x.topic = e[3].as<std::string>();
    out.push_back(x);
  }
  return out;
}

std::vector<std::string> strings(const YAML::Node & list)
{
  std::vector<std::string> out;
  for (const auto & s : list) {
    out.push_back(s.as<std::string>());
  }
  return out;
}
}  // namespace

// 설정 파일을 C++ 로 읽은 결과 = 파이썬이 읽은 결과 (순서·숫자)
TEST(MuxCore, ConfigSameAsPython)
{
  const Config c = mobile_robot_safety::load_config_file(CONFIG_PATH);
  const auto src = entries(golden()["config"]["sources"]);
  const auto locks = entries(golden()["config"]["locks"]);
  ASSERT_EQ(c.sources.size(), src.size());
  ASSERT_EQ(c.locks.size(), locks.size());
  for (size_t i = 0; i < src.size(); ++i) {
    EXPECT_EQ(c.sources[i].name, src[i].name);
    EXPECT_EQ(c.sources[i].priority, src[i].priority);
    EXPECT_DOUBLE_EQ(c.sources[i].timeout, src[i].timeout);
    EXPECT_EQ(c.sources[i].topic, src[i].topic);
  }
  for (size_t i = 0; i < locks.size(); ++i) {
    EXPECT_EQ(c.locks[i].name, locks[i].name);
    EXPECT_EQ(c.locks[i].priority, locks[i].priority);
  }
  EXPECT_FALSE(c.use_stamped);   // 빅핑키는 Twist
}

TEST(MuxCore, ArmLocksSameAsPython)
{
  for (const auto & a : golden()["arm_locks"]) {
    const auto got = mobile_robot_safety::arm_locks(
      a["state"].as<std::string>(), a["fresh"].as<bool>(), a["use_arm"].as<bool>());
    EXPECT_EQ(got.first, a["locks"][0].as<bool>()) << a["state"].as<std::string>();
    EXPECT_EQ(got.second, a["locks"][1].as<bool>()) << a["state"].as<std::string>();
  }
}

// 입력·잠금·시간을 같은 순서로 넣고 매번 통과 입력·막힌 이유·막힌 목록·브레이크·알림 문장 비교
TEST(MuxCore, ScenariosSameAsPython)
{
  int checked = 0;
  for (const auto & sc : golden()["scenarios"]) {
    Mux m(entries(golden()["config"]["sources"]), entries(golden()["config"]["locks"]));
    Brake brake;
    for (const auto & op : sc) {
      const std::string kind = op["op"].as<std::string>();
      const double t = op["t"].as<double>();
      if (kind == "feed") {
        m.feed(op["name"].as<std::string>(), t);
      } else if (kind == "lock") {
        m.set_lock(op["name"].as<std::string>(), op["on"].as<bool>(), t);
      } else {
        const auto s = m.select(t);
        const auto mv = strings(op["moving"]);
        const std::set<std::string> moving(mv.begin(), mv.end());
        ASSERT_EQ(s.active, op["active"].as<std::string>()) << "t=" << t;
        ASSERT_EQ(s.reason, op["reason"].as<std::string>()) << "t=" << t;
        ASSERT_EQ(s.blocked, strings(op["blocked"])) << "t=" << t;
        ASSERT_EQ(brake.step(t, s.active, s.blocked), op["brake"].as<bool>()) << "t=" << t;
        ASSERT_EQ(mobile_robot_safety::blocked_text(s.reason, &moving), op["text"].as<std::string>()) << "t=" << t;
        ASSERT_EQ(mobile_robot_safety::blocked_text(s.reason), op["text_all"].as<std::string>()) << "t=" << t;
        ++checked;
      }
    }
  }
  EXPECT_GT(checked, 1000);
}

// 안전 규칙 몇 개는 정답 파일과 별도로 직접 (파일이 잘못 만들어져도 잡히게)
TEST(MuxCore, SafetyRulesDirect)
{
  const Config c = mobile_robot_safety::load_config_file(CONFIG_PATH);
  Mux m(c.sources, c.locks);
  // 잠금을 한 번도 안 받음 = 잠김 (wheel_guard 가 죽으면 바퀴 전부 막힘)
  m.feed("mission", 1.0);
  auto s = m.select(1.0);
  EXPECT_EQ(s.active, "");
  EXPECT_EQ(s.blocked, std::vector<std::string>{"mission"});
  // 잠금 다 풀림 → 임무 통과, 수동이 오면 수동
  m.set_lock("stop_lock", false, 1.0);
  m.set_lock("arm_moving", false, 1.0);
  m.set_lock("arm_lock", false, 1.0);
  EXPECT_EQ(m.select(1.0).active, "mission");
  m.feed("teleop", 1.0);
  EXPECT_EQ(m.select(1.0).active, "teleop");
  // 팔 작업 중(60) → 다가가기(50) 막힘, 임무(80) 통과
  m.feed("follow", 1.0);
  m.set_lock("arm_lock", true, 1.0);
  s = m.select(1.0);
  EXPECT_EQ(s.reason, "arm_lock(follow)");
  // 멈춤(255) → brake 빼고 전부 막힘
  m.set_lock("stop_lock", true, 1.0);
  m.feed("brake", 1.0);
  s = m.select(1.0);
  EXPECT_EQ(s.active, "brake");
  EXPECT_EQ(mobile_robot_safety::blocked_text(s.reason), "바퀴 막힘: teleop,mission,follow ← 멈춤 잠금");
  // 모르는 팔 상태는 움직임 (안전 쪽)
  EXPECT_EQ(mobile_robot_safety::arm_locks("뭔지모름", true), std::make_pair(true, true));
}

// 12-20: 팔 신호 잠깐 끊김은 기다림, home 이면 주행 계속, 움직이던 중이면 전부 잠금
TEST(MuxCore, ArmHoldGraceAndHome)
{
  namespace m = mobile_robot_safety;
  m::ArmHold h;
  EXPECT_EQ(h.step("offline", true, 0.0), std::make_pair(std::string("offline"), true));   // 켤 때: 예전 그대로
  EXPECT_EQ(h.step("idle", true, 1.0).first, "idle");
  EXPECT_EQ(h.step("idle", false, 2.0).first, "idle");                 // 끊김 1초 안
  EXPECT_EQ(h.mode, m::ArmHold::GRACE);
  EXPECT_EQ(h.step("offline", true, 5.0).first, "idle");               // home 이었음 → 주행 계속
  EXPECT_EQ(h.mode, m::ArmHold::HOME_KEEP);
  EXPECT_EQ(m::arm_locks("idle", true), std::make_pair(false, false));
  EXPECT_EQ(h.step("idle", true, 6.0).first, "idle");                  // 돌아옴
  EXPECT_EQ(h.mode, m::ArmHold::LIVE);

  m::ArmHold g;
  g.step("moving_run", true, 0.0);
  EXPECT_EQ(g.step("offline", true, 1.0).first, "moving_run");         // 기다리는 동안은 그대로 (움직임 잠금 유지)
  const auto e = g.step("offline", true, 3.0);
  EXPECT_EQ(g.mode, m::ArmHold::LOCKED);
  EXPECT_EQ(m::arm_locks(e.first, e.second), std::make_pair(true, true));   // 전부 잠금

  m::ArmHold k;
  k.step("holding", true, 0.0);
  const auto f = k.step("x", false, 3.0);
  EXPECT_EQ(m::arm_locks(f.first, f.second), std::make_pair(false, true));  // 쥐고 있었음: Nav2·다가가기만 잠금
}
