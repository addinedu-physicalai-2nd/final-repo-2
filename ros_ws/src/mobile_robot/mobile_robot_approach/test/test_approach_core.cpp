// 파이썬 geometry.py·smooth.py ↔ C++ approach_core 비교 (12-10, C++ 전환 ③).
// 정답 = tests/approach_golden.py 가 만든 test/approach_golden.json.
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "mobile_robot_approach/approach_core.hpp"

namespace ac = mobile_robot_approach;

#ifndef GOLDEN_PATH
#define GOLDEN_PATH "test/approach_golden.json"
#endif

namespace
{
const YAML::Node & golden()
{
  static const YAML::Node g = YAML::LoadFile(GOLDEN_PATH);
  return g;
}
std::optional<double> opt(const YAML::Node & n)
{
  if (!n || n.IsNull()) {return std::nullopt;}
  return n.as<double>();
}
}  // namespace

TEST(ApproachCore, GeometryMatchesPython)
{
  int n = 0, found = 0;
  for (const auto & s : golden()["scenes"]) {
    std::vector<float> r;
    const auto rs = s["ranges"], nf = s["nonfinite"];
    for (size_t i = 0; i < rs.size(); ++i) {
      const std::string k = nf[i].as<std::string>();
      r.push_back(k == "inf" ? std::numeric_limits<float>::infinity() :
        k == "nan" ? std::numeric_limits<float>::quiet_NaN() : rs[i].as<float>());
    }
    const ac::XYYaw tf{s["tf"][0].as<double>(), s["tf"][1].as<double>(), s["tf"][2].as<double>()};
    const auto pts = ac::scan_to_points(r, s["amin"].as<double>(), s["inc"].as<double>(), 0.05, 12.0, tf);
    ASSERT_EQ(static_cast<int>(pts.size()), s["n_pts"].as<int>()) << "scene " << n;
    const auto person = ac::find_person(pts, {s["cam"][0].as<double>(), s["cam"][1].as<double>()}, s["ray"].as<double>());
    if (s["person"].IsNull()) {
      EXPECT_FALSE(person) << "scene " << n;
    } else {
      ASSERT_TRUE(person) << "scene " << n;
      EXPECT_NEAR(person->first, s["person"][0].as<double>(), 1e-9) << "scene " << n;
      EXPECT_NEAR(person->second, s["person"][1].as<double>(), 1e-9) << "scene " << n;
      ++found;
    }
    const double clear = ac::front_clearance(pts, 0.30, 0.35, person);
    const double clear0 = ac::front_clearance(pts);
    const auto e = opt(s["clear"]), e0 = opt(s["clear0"]);
    if (e) {EXPECT_NEAR(clear, *e, 1e-9) << "scene " << n;} else {EXPECT_TRUE(std::isinf(clear)) << "scene " << n;}
    if (e0) {EXPECT_NEAR(clear0, *e0, 1e-9) << "scene " << n;} else {EXPECT_TRUE(std::isinf(clear0));}
    ++n;
  }
  EXPECT_EQ(n, 120);
  std::printf("[approach golden] scenes %d (person %d) identical\n", n, found);
}

TEST(ApproachCore, FollowerMatchesPython)
{
  int n_steps = 0;
  int sc = 0;
  for (const auto & f : golden()["follows"]) {
    const auto p = f["params"];
    ac::FollowerParams fp;
    fp.stop_dist = p["stop_dist"].as<double>();
    fp.restart_margin = p["restart_margin"].as<double>();
    fp.slow_dist = p["slow_dist"].as<double>();
    fp.max_lin = p["max_lin"].as<double>();
    fp.min_lin = p["min_lin"].as<double>();
    fp.max_ang = p["max_ang"].as<double>();
    fp.k_ang = p["k_ang"].as<double>();
    fp.deadband_deg = p["deadband_deg"].as<double>();
    fp.full_stop_heading_deg = p["full_stop_heading_deg"].as<double>();
    fp.tau_dist = p["tau_dist"].as<double>();
    fp.tau_heading = p["tau_heading"].as<double>();
    fp.hold = p["hold"].as<double>();
    fp.lin_acc = p["lin_acc"].as<double>();
    fp.lin_dec = p["lin_dec"].as<double>();
    fp.ang_acc = p["ang_acc"].as<double>();
    fp.ang_dec = p["ang_dec"].as<double>();
    fp.block_dist = p["block_dist"].as<double>();
    ac::SmoothFollower sf(fp);
    const double dt = f["dt"].as<double>();
    int k = 0;
    for (const auto & o : f["steps"]) {
      if (o["reset"]) {sf.reset();}
      if (o["stop_dist"]) {sf.stop_dist = o["stop_dist"].as<double>();}
      const auto clear = opt(o["clear"]);
      const auto c = sf.step(o["t"].as<double>(), dt, opt(o["d"]), opt(o["h"]), clear ? *clear : ac::kInf);
      ASSERT_NEAR(c.lin, o["lin"].as<double>(), 1e-12) << "follow " << sc << " step " << k;
      ASSERT_NEAR(c.ang, o["ang"].as<double>(), 1e-12) << "follow " << sc << " step " << k;
      ASSERT_EQ(c.state, o["state"].as<std::string>()) << "follow " << sc << " step " << k;
      ++k;
      ++n_steps;
    }
    ++sc;
  }
  std::printf("[approach golden] follower %d runs, %d steps identical\n", sc, n_steps);
}

// 안전 규칙 직접 (정답 파일이 잘못돼도 잡히게)
TEST(ApproachCore, SafetyRules)
{
  ac::FollowerParams fp;
  fp.block_dist = 0.25;
  ac::SmoothFollower sf(fp);
  double t = 0;
  ac::Cmd c;
  for (int i = 0; i < 40; ++i) {c = sf.step(t += 0.05, 0.05, 2.0, 0.0);}
  EXPECT_GT(c.lin, 0.1);
  c = sf.step(t += 0.05, 0.05, 2.0, 0.0, 0.1);        // 앞에 물체 → 즉시 0 (가속도 제한 무시)
  EXPECT_EQ(c.lin, 0.0);
  EXPECT_EQ(c.state.rfind("BLOCKED", 0), 0u);
  for (int i = 0; i < 40; ++i) {c = sf.step(t += 0.05, 0.05, std::nullopt, std::nullopt);}
  EXPECT_EQ(c.state, "NO_TARGET");                     // 오래 놓치면 멈춤
  EXPECT_NEAR(c.lin, 0.0, 1e-12);
  EXPECT_NEAR(c.ang, 0.0, 1e-12);
  for (int i = 0; i < 200; ++i) {
    c = sf.step(t += 0.05, 0.05, 3.0, 1.0);            // 크게 틀어져도 회전 속도 ≤ max_ang
    EXPECT_LE(std::fabs(c.ang), fp.max_ang + 1e-12);
    EXPECT_LE(c.lin, fp.max_lin + 1e-12);
  }
  EXPECT_TRUE(std::isinf(ac::front_clearance({})));
  EXPECT_FALSE(ac::find_person({}, {0, 0}, 0.0));
}

// 한 번만 오기 (D78): 파이썬 tests/test_approach_golden.py 의 SESSION_TABLE 과 같은 표
TEST(ApproachCore, SessionTable)
{
  struct Row {double t; const char * kind; double ang; const char * want;};
  const Row rows[] = {
    {0.5, "NO_TARGET", 0.0, ""}, {3.0, "APPROACH", 0.1, ""}, {4.0, "ARRIVED", 0.05, ""},
    {4.5, "APPROACH", 0.05, ""}, {5.0, "ARRIVED", 0.04, ""}, {6.9, "ARRIVED", 0.02, ""}, {7.0, "ARRIVED", 0.01, "arrived"}};
  ac::ApproachSession s;
  s.start(0.0);
  for (const auto & r : rows) {EXPECT_EQ(s.update(r.t, r.kind, r.ang), r.want) << r.t;}
  s.start(10.0);
  EXPECT_EQ(s.update(10.1, "ARRIVED", 0.0), "arrived");
  s.start(0.0);
  EXPECT_EQ(s.update(9.9, "NO_TARGET", 0.0), "");
  EXPECT_EQ(s.update(10.1, "NO_TARGET", 0.0), "not_found");
  s.start(0.0);
  EXPECT_EQ(s.update(1.0, "APPROACH", 0.1), "");
  EXPECT_EQ(s.update(3.9, "NO_TARGET", 0.0), "");
  EXPECT_EQ(s.update(4.1, "NO_TARGET", 0.0), "lost");
}
