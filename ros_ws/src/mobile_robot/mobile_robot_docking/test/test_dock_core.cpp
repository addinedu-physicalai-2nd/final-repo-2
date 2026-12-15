// 파이썬 dock_core ↔ C++ dock_core 비교 (12-15 D107, 도킹 C++ 전환).
// 정답 = 파이썬이 만든 test/dock_golden.json (tests/dock_golden.py). 같은 입력 → 같은 출력 (실수 1e-9, 문자열·정수는 똑같이).
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "mobile_robot_docking/dock_core.hpp"
#include "mobile_robot_docking/scan_match.hpp"

namespace md = mobile_robot_docking;

#ifndef GOLDEN_PATH
#define GOLDEN_PATH "test/dock_golden.json"
#endif

namespace
{
constexpr double kTol = 1e-9;

const YAML::Node & golden()
{
  static const YAML::Node g = YAML::LoadFile(GOLDEN_PATH);   // JSON 도 YAML 이라 yaml-cpp 로 읽음
  return g;
}

md::Rec rec(const YAML::Node & n)
{
  md::Rec r;
  r.x = n["x"].as<double>();
  r.y = n["y"].as<double>();
  r.z = n["z"].as<double>();
  r.roll = n["roll"].as<double>();
  r.pitch = n["pitch"].as<double>();
  r.yaw = n["yaw"].as<double>();
  return r;
}

md::SE2 se2(const YAML::Node & n) {return {n[0].as<double>(), n[1].as<double>(), n[2].as<double>()};}
md::Vec3 vec3(const YAML::Node & n) {return {n[0].as<double>(), n[1].as<double>(), n[2].as<double>()};}

// 같은 회전이면 q 와 -q 둘 다 맞음 → 부호를 맞춰 비교
void expect_quat(const md::Quat & a, const YAML::Node & b)
{
  const double s = (a.x * b[0].as<double>() + a.y * b[1].as<double>() + a.z * b[2].as<double>() +
    a.w * b[3].as<double>()) < 0 ? -1.0 : 1.0;
  EXPECT_NEAR(a.x, s * b[0].as<double>(), kTol);
  EXPECT_NEAR(a.y, s * b[1].as<double>(), kTol);
  EXPECT_NEAR(a.z, s * b[2].as<double>(), kTol);
  EXPECT_NEAR(a.w, s * b[3].as<double>(), kTol);
}

void expect_angle(double a, double b)
{
  EXPECT_NEAR(std::atan2(std::sin(a - b), std::cos(a - b)), 0.0, kTol) << a << " vs " << b;
}

void expect_se2(const md::SE2 & a, const YAML::Node & b)
{
  EXPECT_NEAR(a.x, b[0].as<double>(), kTol);
  EXPECT_NEAR(a.y, b[1].as<double>(), kTol);
  expect_angle(a.th, b[2].as<double>());
}

std::optional<double> opt(const YAML::Node & n)
{
  if (!n || n.IsNull()) {return std::nullopt;}
  return n.as<double>();
}
}  // namespace

TEST(DockGolden, CameraQuat)
{
  for (const auto & c : golden()["camera_quat"]) {
    expect_quat(md::camera_quat(c["pitch"].as<double>(), c["up"].as<bool>()), c["q"]);
  }
}

TEST(DockGolden, QuatToRpy)
{
  for (const auto & c : golden()["quat_to_rpy"]) {
    const auto & qn = c["q"];
    const auto r = md::quat_to_rpy({qn[0].as<double>(), qn[1].as<double>(), qn[2].as<double>(), qn[3].as<double>()});
    for (int i = 0; i < 3; ++i) {EXPECT_NEAR(r[i], c["rpy"][i].as<double>(), kTol);}
  }
}

TEST(DockGolden, MarkerInBaseAndDockError)
{
  for (const auto & c : golden()["marker_in_base"]) {
    const auto p = md::marker_in_base(rec(c["rec"]), vec3(c["cam"]), md::camera_quat(c["pitch"].as<double>()));
    for (int i = 0; i < 3; ++i) {EXPECT_NEAR(p.p[i], c["p"][i].as<double>(), kTol);}
    expect_quat(p.q, c["q"]);
  }
  for (const auto & c : golden()["dock_error"]) {
    const auto cq = md::camera_quat(c["pitch"].as<double>());
    const auto cam = vec3(c["cam"]);
    const auto e = md::dock_error(md::marker_in_base(rec(c["a"]), cam, cq), md::marker_in_base(rec(c["b"]), cam, cq));
    EXPECT_NEAR(e[0], c["out"][0].as<double>(), kTol);
    EXPECT_NEAR(e[1], c["out"][1].as<double>(), kTol);
    expect_angle(e[2], c["out"][2].as<double>());
  }
}

TEST(DockGolden, GoalFromMarkerAndFinal)
{
  for (const auto & c : golden()["goal_from_marker"]) {
    const auto g = md::goal_from_marker(se2(c["odom"]), rec(c["now"]), rec(c["taught"]), vec3(c["cam"]),
        md::camera_quat(c["pitch"].as<double>()));
    expect_se2(g, c["out"]);
    expect_se2(md::final_from_mid(g, c["s_mid"].as<double>()), c["final"]);
    expect_se2(md::goal_from_marker_th(se2(c["odom"]), rec(c["now"]), rec(c["taught"]), vec3(c["cam"]),
      md::camera_quat(c["pitch"].as<double>()), c["th"].as<double>()), c["out_th"]);
  }
}

TEST(DockGolden, Se2AndLane)
{
  for (const auto & c : golden()["se2"]) {
    const auto a = se2(c["a"]), b = se2(c["b"]);
    expect_se2(md::se2_compose(a, b), c["compose"]);
    expect_se2(md::se2_inv(a), c["inv"]);
    const auto o = md::lane_offset(a, b);
    EXPECT_NEAR(o[0], c["lane_offset"][0].as<double>(), kTol);
    EXPECT_NEAR(o[1], c["lane_offset"][1].as<double>(), kTol);
    expect_angle(o[2], c["lane_offset"][2].as<double>());
  }
  for (const auto & c : golden()["lane_cmd"]) {
    const auto o = md::lane_cmd(se2(c["pose"]), se2(c["goal"]), c["v"].as<double>(), c["steer"].as<double>());
    EXPECT_NEAR(o[0], c["out"][0].as<double>(), kTol);
    EXPECT_NEAR(o[1], c["out"][1].as<double>(), kTol);
  }
}

TEST(DockGolden, Ramp)
{
  for (const auto & c : golden()["ramp_speed"]) {
    EXPECT_NEAR(md::ramp_speed(c["v_prev"].as<double>(), c["left"].as<double>(), c["v_max"].as<double>(),
      c["dt"].as<double>()), c["out"].as<double>(), kTol);
  }
  for (const auto & c : golden()["ramp_speed_j"]) {
    const auto o = md::ramp_speed_j(c["v_prev"].as<double>(), c["a_prev"].as<double>(), c["left"].as<double>(),
      c["v_max"].as<double>(), c["dt"].as<double>());
    EXPECT_NEAR(o[0], c["out"][0].as<double>(), kTol);
    EXPECT_NEAR(o[1], c["out"][1].as<double>(), kTol);
  }
  for (const auto & c : golden()["ramp_turn"]) {
    EXPECT_NEAR(md::ramp_turn(c["w_prev"].as<double>(), c["err"].as<double>(), c["w_max"].as<double>(),
      c["dt"].as<double>()), c["out"].as<double>(), kTol);
  }
  EXPECT_GE(golden()["ramp_speed"].size(), 100u);
}

TEST(DockGolden, RecStats)
{
  const char * keys[6] = {"x", "y", "z", "roll", "pitch", "yaw"};
  for (const auto & c : golden()["rec_stats"]) {
    std::vector<md::Rec> recs;
    for (const auto & r : c["recs"]) {recs.push_back(rec(r));}
    const auto s = md::rec_stats(recs);
    const double v[6] = {s.x, s.y, s.z, s.roll, s.pitch, s.yaw};
    const double sd[6] = {s.x_std, s.y_std, s.z_std, s.roll_std, s.pitch_std, s.yaw_std};
    for (int k = 0; k < 6; ++k) {
      EXPECT_NEAR(v[k], c["out"][keys[k]].as<double>(), kTol) << keys[k];
      EXPECT_NEAR(sd[k], c["std"][keys[k]].as<double>(), kTol) << keys[k];
    }
    EXPECT_EQ(s.n, c["n"].as<int>());
  }
}

TEST(DockGolden, MidCheckAndPlan)
{
  for (const auto & c : golden()["mid_check"]) {
    const auto m = md::mid_check(se2(c["pose"]), se2(c["goal"]));
    EXPECT_EQ(m.kind, c["kind"].as<std::string>());
    EXPECT_NEAR(m.remain, c["out"][0].as<double>(), kTol);
    EXPECT_NEAR(m.lat, c["out"][1].as<double>(), kTol);
  }
  for (const auto & c : golden()["plan_teach"]) {
    if (c["ok"].as<bool>()) {
      const auto p = md::plan_teach(c["s_lost"].as<double>());
      EXPECT_NEAR(p[0], c["out"][0].as<double>(), kTol);
      EXPECT_NEAR(p[1], c["out"][1].as<double>(), kTol);
    } else {
      EXPECT_THROW(md::plan_teach(c["s_lost"].as<double>()), std::runtime_error);
    }
  }
}

TEST(DockGolden, Gates)
{
  for (const auto & c : golden()["back_gate"]) {
    md::BackGate g(c["max_back"].as<double>(), c["lost_gap"].as<double>());
    for (const auto & o : c["ops"]) {
      EXPECT_EQ(g.update(o["now"].as<double>(), opt(o["det"]), o["s"].as<double>()), o["out"].as<std::string>());
      EXPECT_NEAR(g.last_s(), o["last_s"].as<double>(), kTol);
      EXPECT_EQ(g.n(), o["n"].as<int>());
    }
  }
  for (const auto & c : golden()["forward_gate"]) {
    md::ForwardGate g(c["n"].as<int>(), c["max_dist"].as<double>(), c["gap"].as<double>());
    for (const auto & o : c["ops"]) {
      EXPECT_EQ(g.update(o["now"].as<double>(), opt(o["det"]), o["d"].as<double>()), o["out"].as<std::string>());
      EXPECT_EQ(g.run(), o["run"].as<int>());
    }
  }
}

// ---------- 라이다 점-선 ICP (D108): 파이썬 scan_match.py 정답 ----------
namespace
{
md::Pts pts(const YAML::Node & n)
{
  md::Pts out;
  for (const auto & p : n) {out.push_back({p[0].as<double>(), p[1].as<double>()});}
  return out;
}
}  // namespace

TEST(DockGolden, ScanMatch)
{
  int with_pose = 0;
  for (const auto & c : golden()["scan"]) {
    md::ScanParams sp;
    sp.r = c["r"].as<double>();
    const auto tc = md::trim(pts(c["cur"]), sp.r, sp.max_pts, sp.cell);
    const auto gt = pts(c["trim_cur"]);
    ASSERT_EQ(tc.size(), gt.size());
    for (size_t i = 0; i < tc.size(); ++i) {
      EXPECT_NEAR(tc[i][0], gt[i][0], 1e-12);
      EXPECT_NEAR(tc[i][1], gt[i][1], 1e-12);
    }
    const auto ref = md::prep(pts(c["ref"]), sp);
    if (c["B"]) {
      const auto B = pts(c["B"]), BC = pts(c["BC"]), NB = pts(c["NB"]);
      ASSERT_EQ(ref.B.size(), B.size());
      for (size_t i = 0; i < B.size() && B.size() >= 30; ++i) {
        EXPECT_NEAR(ref.B[i][0], B[i][0], 1e-12);
        EXPECT_NEAR(ref.BC[i][0], BC[i][0], 1e-9);
        EXPECT_NEAR(ref.BC[i][1], BC[i][1], 1e-9);
        // 법선은 부호가 아무거나 (ICP 결과엔 영향 없음)
        EXPECT_NEAR(std::fabs(ref.NB[i][0] * NB[i][0] + ref.NB[i][1] * NB[i][1]), 1.0, 1e-7);
      }
    }
    const auto r = md::icp(pts(c["cur"]), ref, sp);
    const auto & g = c["icp"];
    EXPECT_EQ(r.ok, g["ok"].as<bool>());
    if (g["x"]) {
      ++with_pose;
      ASSERT_TRUE(r.has_pose) << r.why;
      EXPECT_NEAR(r.x, g["x"].as<double>(), 1e-7);
      EXPECT_NEAR(r.y, g["y"].as<double>(), 1e-7);
      EXPECT_NEAR(r.th, g["th"].as<double>(), 1e-7);
      EXPECT_NEAR(r.inlier, g["inlier"].as<double>(), 1e-12);
      EXPECT_NEAR(r.rms, g["rms"].as<double>(), 1e-7);
      EXPECT_EQ(r.n, g["n"].as<int>());
    } else {
      EXPECT_FALSE(r.has_pose);
    }
  }
  EXPECT_GE(with_pose, 3);
}
