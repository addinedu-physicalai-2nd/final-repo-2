// go_area 판단 시험 (ROS 없음). route_core.py 의 pytest(test_navigation_route·areas) 를 옮기고, 도킹 상태·단계를 더함.
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <set>
#include <sstream>

#include "mobile_robot_navigation/go_area.hpp"

using namespace mobile_robot_navigation::goarea;

namespace
{
const char * kAreas = R"(map: test
nodes:
  assembly: {x: -3.809, y: 4.007, yaw: -1.097, dock: assembly}   # 대기 자리
  openarm: {x: 1.0, y: 2.0, yaw: 0.5, dock: openarm}
  workspace: {x: -0.716, y: -4.005, yaw: -1.201}
  node5: {x: -5.082, y: 0.485}
  node6: {x: -3.389, y: -3.311}
  later: {dock: openarm}
)";
const char * kDocks = R"(docks:
  assembly: {package: mobile_robot_docking, exec: dock_assembly, args: ["need_arm:=false"],
             undock_args: ["need_arm:=false", "stop_at_start:=true"]}
  openarm: {package: mobile_robot_navigation, exec: openarm_dock, params_file: config/motion.yaml,
            undock_args: ["undock:=true"]}
)";
Areas A() {return parse_areas(kAreas, kDocks);}
std::string slurp(const std::string & p)
{
  std::ifstream f(p);
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}
}  // namespace

TEST(GoArea, ParseGoalsViasDocks) {
  const Areas a = A();
  ASSERT_EQ(a.nodes.size(), 6u);
  EXPECT_TRUE(a.find("assembly")->has_yaw);
  EXPECT_EQ(a.find("assembly")->dock, "assembly");
  EXPECT_FALSE(a.find("node5")->has_yaw);
  EXPECT_TRUE(a.find("node5")->ready);
  EXPECT_FALSE(a.find("later")->ready);
  EXPECT_EQ(a.dock("openarm")->params_file, "config/motion.yaml");
  EXPECT_TRUE(a.dock("openarm")->args.empty());
}

TEST(GoArea, ParseRejectsUnknownDock) {
  EXPECT_THROW(parse_areas("nodes:\n  a: {x: 1, y: 2, yaw: 0, dock: nope}\n", kDocks), std::runtime_error);
  EXPECT_THROW(parse_areas("nodes:\n  a: {x: 1, yaw: 0}\n", kDocks), std::runtime_error);
  EXPECT_THROW(parse_areas("other: 1\n", kDocks), std::runtime_error);
}

TEST(GoArea, RepoFilesParse) {      // 저장소의 areas.yaml·docks.yaml 이 읽히는지 (자리 이름·도킹 연결)
  const Areas a = parse_areas(slurp(CONFIG_DIR "/areas.yaml"), slurp(CONFIG_DIR "/docks.yaml"));
  ASSERT_NE(a.find("assembly"), nullptr);
  ASSERT_NE(a.find("openarm"), nullptr);
  ASSERT_NE(a.find("workspace"), nullptr);
  EXPECT_EQ(a.find("openarm")->dock, "openarm");
  EXPECT_EQ(a.dock("openarm")->exec, "openarm_dock");
  EXPECT_EQ(a.dock("openarm")->undock_args, std::vector<std::string>{"undock:=true"});
}

TEST(GoArea, StateText) {
  EXPECT_EQ(parse_state("").kind, DockState::UNDOCKED);
  EXPECT_EQ(parse_state("undocked\n").kind, DockState::UNDOCKED);
  auto d = parse_state("docked openarm\n");
  EXPECT_EQ(d.kind, DockState::DOCKED);
  EXPECT_EQ(d.area, "openarm");
  auto old = parse_state("assembly\n");                  // 예전 파이썬 파일 = 자리 이름만
  EXPECT_EQ(old.kind, DockState::DOCKED);
  EXPECT_EQ(old.area, "assembly");
  auto u = parse_state(state_text(DockState{DockState::UNKNOWN, "openarm"}));
  EXPECT_EQ(u.kind, DockState::UNKNOWN);
  EXPECT_EQ(u.area, "openarm");
}

TEST(GoArea, PlanFromUndocked) {
  auto p = plan(A(), DockState{}, "openarm");
  ASSERT_TRUE(p.ok);
  ASSERT_EQ(p.steps.size(), 2u);
  EXPECT_EQ(p.steps[0].kind, Step::NAV);
  EXPECT_EQ(p.steps[1].kind, Step::DOCK);
  EXPECT_EQ(p.steps[1].dock, "openarm");
  auto w = plan(A(), DockState{}, "workspace");           // 도킹 없는 자리 = Nav2 만
  ASSERT_TRUE(w.ok);
  ASSERT_EQ(w.steps.size(), 1u);
  auto nd = plan(A(), DockState{}, "assembly", false);   // dock:=false 시험
  ASSERT_EQ(nd.steps.size(), 1u);
}

TEST(GoArea, PlanUndocksFirst) {
  auto p = plan(A(), DockState{DockState::DOCKED, "openarm"}, "assembly");
  ASSERT_TRUE(p.ok);
  ASSERT_EQ(p.steps.size(), 3u);
  EXPECT_EQ(p.steps[0].kind, Step::UNDOCK);
  EXPECT_EQ(p.steps[0].dock, "openarm");
  EXPECT_EQ(p.steps[1].kind, Step::NAV);
  EXPECT_EQ(p.steps[2].dock, "assembly");
  auto w = plan(A(), DockState{DockState::DOCKED, "openarm"}, "workspace");   // 오픈암(home) → 작업장
  ASSERT_EQ(w.steps.size(), 2u);
  EXPECT_EQ(w.steps[0].kind, Step::UNDOCK);
}

TEST(GoArea, PlanAlreadyDocked) {
  auto p = plan(A(), DockState{DockState::DOCKED, "openarm"}, "openarm");
  EXPECT_TRUE(p.ok);
  EXPECT_TRUE(p.already);
  EXPECT_TRUE(p.steps.empty());
}

TEST(GoArea, PlanRefuses) {
  EXPECT_FALSE(plan(A(), DockState{}, "nowhere").ok);
  EXPECT_FALSE(plan(A(), DockState{}, "node5").ok);           // 경유점은 목적지 아님
  auto l = plan(A(), DockState{}, "later");                   // 좌표 전
  EXPECT_FALSE(l.ok);
  EXPECT_NE(l.why.find("save_area"), std::string::npos);
  auto u = plan(A(), DockState{DockState::UNKNOWN, "openarm"}, "workspace");   // 반쯤 들어갔을 수 있음 → 안 움직임
  EXPECT_FALSE(u.ok);
  EXPECT_NE(u.why.find("mobile_dock_state"), std::string::npos);
  EXPECT_FALSE(plan(A(), DockState{DockState::DOCKED, "workspace"}, "assembly").ok);   // 도킹 정보 없는 자리
}

TEST(GoArea, DockArgv) {
  const Areas a = A();
  auto v = dock_argv(*a.dock("openarm"), false, "/opt/x", "/opt/x/share/mobile_robot_navigation");
  std::vector<std::string> want{"/opt/x/lib/mobile_robot_navigation/openarm_dock", "--ros-args", "--params-file",
    "/opt/x/share/mobile_robot_navigation/config/motion.yaml"};
  EXPECT_EQ(v, want);
  auto u = dock_argv(*a.dock("openarm"), true, "/opt/x", "/s");
  EXPECT_EQ(u.back(), "undock:=true");
  auto s = dock_argv(*a.dock("assembly"), true, "/p", "/s");
  std::vector<std::string> want2{"/p/lib/mobile_robot_docking/dock_assembly", "--ros-args", "-p", "need_arm:=false",
    "-p", "stop_at_start:=true"};
  EXPECT_EQ(s, want2);
}

// route_core.py pytest 와 같은 경우
TEST(GoArea, PickViasInPathOrder) {
  const Areas a = A();
  std::vector<XY> path;
  for (int i = 0; i <= 100; ++i) {                // (-4, 4) → (-5, 0.5) → (-3.4, -3.3) 꺾인 길
    const double t = i / 100.0;
    if (t < 0.5) {
      path.push_back({-4 + (-1) * t * 2, 4 + (-3.5) * t * 2});
    } else {
      path.push_back({-5 + 1.6 * (t - 0.5) * 2, 0.5 + (-3.8) * (t - 0.5) * 2});
    }
  }
  auto n = pick_vias(path, a, path.front(), 1.5, 0.6, XY{-3.389, -3.311});
  ASSERT_EQ(n.size(), 1u);                        // node6 은 목적지 바로 옆이라 뺌
  EXPECT_EQ(n[0], "node5");
  auto n2 = pick_vias(path, a, path.front(), 1.5, 0.6, std::nullopt);
  ASSERT_EQ(n2.size(), 2u);
  EXPECT_EQ(n2[0], "node5");
  EXPECT_EQ(n2[1], "node6");
  EXPECT_TRUE(pick_vias({{10, 10}, {11, 10}}, a, {10, 10}, 1.5, 0.6, std::nullopt).empty());   // 멀리
  EXPECT_TRUE(pick_vias(path, a, {-5.0, 0.5}, 1.5, 0.6, std::nullopt).size() == 1);           // 출발이 node5 옆
}

TEST(GoArea, ThroughPosesFaceNext) {
  const Areas a = A();
  auto p = through_poses({"node5"}, a, *a.find("workspace"));
  ASSERT_EQ(p.size(), 2u);
  EXPECT_NEAR(p[0].yaw, std::atan2(-4.005 - 0.485, -0.716 + 5.082), 1e-9);
  EXPECT_NEAR(p[1].yaw, -1.201, 1e-12);
}

TEST(GoArea, BtPassRadius) {
  const std::string xml = R"(<BehaviorTree><RemovePassedGoals input_goals="{goals}" output_goals="{goals}" radius="0.7"/></BehaviorTree>)";
  auto o = bt_with_pass_radius(xml, 0.3);
  EXPECT_NE(o.find("radius=\"0.3\""), std::string::npos);
  EXPECT_EQ(o.find("0.7"), std::string::npos);
  EXPECT_THROW(bt_with_pass_radius("<a/>", 0.3), std::runtime_error);
  EXPECT_THROW(bt_with_pass_radius(xml + xml, 0.3), std::runtime_error);
}

TEST(GoArea, MeanPoseWrapsAngle) {
  auto m = mean_pose({{0, 0, M_PI - 0.01}, {2, 0, -M_PI + 0.01}});
  EXPECT_NEAR(m.x, 1.0, 1e-12);
  EXPECT_NEAR(std::fabs(m.yaw), M_PI, 1e-9);
  auto b = back_off({1, 1, M_PI / 2}, 0.15);
  EXPECT_NEAR(b.x, 1.0, 1e-12);
  EXPECT_NEAR(b.y, 0.85, 1e-12);
  std::vector<Pose2> still{{1, 1, 0}, {1.01, 1, 0}, {0.99, 1, 0}};
  const Pose2 c = mean_pose(still);
  EXPECT_NEAR(max_spread(still, c), 0.01, 1e-9);           // 뒤로 옮기기 전 평균으로 잼 (back 15 cm 여도 1 cm)
}

TEST(GoArea, SetAreaKeepsDockAndComments) {
  const std::string t = "# 머리\nnodes:\n  assembly: {dock: assembly}\n  workspace: {}   # 옛 주석\n";
  auto o = set_area(t, "assembly", {1.23456, -2, 0.5}, "12-17 저장");
  EXPECT_NE(o.find("  assembly: {x: 1.235, y: -2.000, yaw: 0.500, dock: assembly}   # 12-17 저장\n"), std::string::npos);
  EXPECT_NE(o.find("# 머리\n"), std::string::npos);
  auto w = set_area(o, "workspace", {0, 0, 0});
  EXPECT_NE(w.find("  workspace: {x: 0.000, y: 0.000, yaw: 0.000}\n"), std::string::npos);
  auto n = set_area(w, "node7", {3, 4, 0});
  EXPECT_NE(n.find("  node7: {x: 3.000"), std::string::npos);
  const Areas a = parse_areas(n, kDocks);           // 고친 글이 다시 읽힘
  EXPECT_TRUE(a.find("assembly")->ready);
  EXPECT_EQ(a.find("assembly")->dock, "assembly");
}

TEST(GoArea, LocalizeConverged) {
  auto s = spread_from_cov(0.0025, 0.0004, std::pow(2.0 * M_PI / 180, 2));
  EXPECT_NEAR(s.x_cm, 5.0, 1e-9);
  EXPECT_NEAR(s.y_cm, 2.0, 1e-9);
  EXPECT_NEAR(s.yaw_deg, 2.0, 1e-9);
  EXPECT_TRUE(converged(s, 8, 3));
  EXPECT_FALSE(converged(s, 4, 3));
  EXPECT_FALSE(converged(s, 8, 1.5));
  EXPECT_EQ(spread_from_cov(-1, 0, 0).x_cm, 0.0);         // 음수 공분산(수치 잡음)은 0
}

// 예전 pytest test_navigation_map·areas (D125): 맵 파일 모양, 저장한 자리는 빈 칸이고 몸(64×58 cm, 실측+2 cm, 축 뒤 20 cm 가운데) 테두리가 막힌 칸에서 20 cm 이상
namespace
{
constexpr double HALF_L = 0.32, HALF_W = 0.29, BACK = 0.20, MARGIN = 0.20;   // D150 실측: 폭 54, 바퀴 축 앞 0.12·뒤 0.52 (+2 cm) → 몸 가운데는 축 뒤 0.20
Grid repo_grid()
{
  const std::string y = slurp(MAPS_DIR "/map_1217_clean.yaml");
  return load_grid(y, slurp(MAPS_DIR "/map_1217_clean.pgm"));
}
}  // namespace

TEST(GoArea, RepoMapLoads) {
  const Grid g = repo_grid();
  EXPECT_EQ(g.w, 236);
  EXPECT_EQ(g.h, 325);
  EXPECT_DOUBLE_EQ(g.res, 0.05);
  size_t occ = 0, freec = 0;
  for (auto v : g.px) {
    occ += v == 0;
    freec += v == 254;
  }
  EXPECT_GT(occ, 1000u);
  EXPECT_GT(freec, 10000u);
}

TEST(GoArea, ClearanceMath) {           // 가운데 빈 4×4 m 방, 벽 두께 1칸
  Grid g;
  g.w = g.h = 82;
  g.res = 0.05;
  g.ox = g.oy = 0;
  g.px.assign(82 * 82, 254);
  for (int i = 0; i < 82; ++i) {
    g.px[i] = g.px[81 * 82 + i] = g.px[i * 82] = g.px[i * 82 + 81] = 0;
  }
  EXPECT_NEAR(point_clearance(g, 2.05, 2.05), 2.0, 0.01);   // 벽 칸 가운데 0.025 m · 반 칸 뺌
  EXPECT_NEAR(body_clearance(g, 2.05, 2.05, 0, HALF_L, HALF_W), 2.0 - HALF_L, 0.01);
  EXPECT_LT(body_clearance(g, 0.3, 2.05, 0, HALF_L, HALF_W), 0.0);   // 벽에 걸침
  EXPECT_EQ(g.at_xy(2.0, 2.0), 254);
  EXPECT_EQ(g.at_xy(-1, 2), 205);
}

TEST(GoArea, RepoAreasOnFreeCellsAndClear) {   // save_area 로 저장한 자리마다 (좌표 없는 줄은 건너뜀)
  const Grid g = repo_grid();
  const Areas a = parse_areas(slurp(CONFIG_DIR "/areas.yaml"), slurp(CONFIG_DIR "/docks.yaml"));
  std::set<std::string> pres;
  for (const auto & n : a.nodes) {if (!n.pre.empty()) {pres.insert(n.pre);}}
  for (const auto & n : a.nodes) {
    if (!n.ready) {continue;}
    // home 같은 '켤 때 자리 전용'(goal: false, 누구의 pre 도 아님) = 도킹 칸 안. 지도엔 칸 벽이 몸과 겹쳐 보임 → 맵 검사 안 함
    if (n.approach_only && !pres.count(n.name)) {continue;}
    EXPECT_EQ(g.at_xy(n.x, n.y), 254) << n.name << " 빈 칸 아님";
    if (n.has_yaw) {
      EXPECT_GE(body_clearance(g, n.x - BACK * std::cos(n.yaw), n.y - BACK * std::sin(n.yaw), n.yaw, HALF_L, HALF_W), n.margin >= 0 ? n.margin : MARGIN) << n.name;
    } else {                            // 경유점 = 문틈 가운데 (12-17): 몸이 곧게 지나갈 만큼 = 반 폭 0.29 m (예전 0.46 = 어느 방향이든)
      EXPECT_GE(point_clearance(g, n.x, n.y), HALF_W) << n.name;
    }
  }
}

TEST(GoArea, SetAreaViaHasNoYaw) {      // 문 앞 경유점 (12-17): {x, y} 만 → 경유점으로 읽힘
  const std::string t = "nodes:\n  openarm: {dock: openarm}\n";
  auto o = set_area(t, "door1", {1.0, -7.2, 1.57}, "문 앞", true);
  EXPECT_NE(o.find("  door1: {x: 1.000, y: -7.200}   # 문 앞\n"), std::string::npos);
  const Areas a = parse_areas(o, kDocks);
  ASSERT_NE(a.find("door1"), nullptr);
  EXPECT_FALSE(a.find("door1")->has_yaw);
  EXPECT_TRUE(a.find("door1")->ready);
  EXPECT_FALSE(plan(a, DockState{}, "door1").ok);   // 경유점은 목적지 아님
}

TEST(GoArea, ViaRadiusPerPoint) {        // 12-17: 통로 옆벽 문(door2)은 통로를 따라가기만 해도 0.77 m → 반경 0.5 면 안 들름
  const Areas a = parse_areas("nodes:\n  ws: {x: 0, y: -9, yaw: 0}\n  door2: {x: -1.31, y: -6.635, radius: 0.5}\n"
    "  door3: {x: -2.08, y: -7.21, radius: 0.6}\n", kDocks);
  std::vector<XY> corridor;               // 통로 가운데 (x -2.08) 를 따라 내려감
  for (int i = 0; i <= 60; ++i) {corridor.push_back({-2.08, -4.0 - i * 0.1});}
  auto n = pick_vias(corridor, a, corridor.front(), 1.5, 0.6, XY{0, -9});
  ASSERT_EQ(n.size(), 1u);
  EXPECT_EQ(n[0], "door3");
  std::vector<XY> into{{-2.08, -6.0}, {-1.8, -6.6}, {-1.31, -6.64}, {-0.5, -6.6}};   // door2 를 지나 가운데 방으로
  auto m = pick_vias(into, a, into.front(), 1.5, 0.6, std::nullopt);
  ASSERT_EQ(m.size(), 1u);                 // door2 만 (door3 은 0.67 m 로 반경 0.6 밖)
  EXPECT_EQ(m[0], "door2");
}

// ---------- 정해 둔 길 (12-17) ----------
TEST(GoArea, RepoRoutesForFiveTrips) {   // 저장소 areas.yaml 의 길: 사용자 동선 5가지
  const Areas a = parse_areas(slurp(CONFIG_DIR "/areas.yaml"), slurp(CONFIG_DIR "/docks.yaml"));
  auto via = [&](const char * f, const char * t) {
      const Route * r = a.route(f, t);
      EXPECT_NE(r, nullptr) << f << ">" << t;
      return r ? r->via : std::vector<std::string>{"(없음)"};
    };
  using V = std::vector<std::string>;
  EXPECT_EQ(via("workspace", "openarm"), (V{"door4", "door3", "door1", "door1b"}));   // 오픈암 통로를 거슬러 가지 않음
  EXPECT_EQ(via("home", "assembly"), (V{"home_out", "door2a", "door2", "door1", "door1b"}));   // 12-19: 출구 → 남쪽 곧게 → home_out 에서 서쪽
  EXPECT_EQ(via("home", "workspace"), (V{"home_out", "door2a", "door2", "door3", "door4"}));
  EXPECT_EQ(via("assembly", "workspace"), (V{"door1b", "door1", "door3", "door4"}));
  EXPECT_EQ(via("workspace", "assembly"), (V{"door4", "door3", "door1", "door1b"}));
  EXPECT_TRUE(via("assembly", "openarm").empty());
  EXPECT_EQ(a.dock("openarm")->origin, "home");
}

TEST(GoArea, OriginAndChooseVias) {
  const Areas a = parse_areas(slurp(CONFIG_DIR "/areas.yaml"), slurp(CONFIG_DIR "/docks.yaml"));
  EXPECT_EQ(origin_of(a, "openarm", {9, 9}, 1.5), "home");          // 칸에서 언도킹한 뒤 = home (출구 자리와 상관없이)
  EXPECT_EQ(origin_of(a, "", {0.9, -8.5}, 1.5), "workspace");       // 지금 자리 가장 가까운 저장 자리
  EXPECT_EQ(origin_of(a, "", {-2.0, -3.0}, 1.5), "");               // 통로 한가운데 = 모름
  bool fixed = false;
  std::vector<XY> nav{{0.9, -8.5}, {2.0, -6.0}, {2.3, -2.0}, {2.32, -1.13}};   // Nav2 가 오픈암 통로를 거슬러 올라가는 길
  auto v = choose_vias(a, "workspace", "openarm", nav, 1.5, 0.6, fixed);
  EXPECT_TRUE(fixed);
  EXPECT_EQ(v, (std::vector<std::string>{"door4", "door3", "door1", "door1b"}));      // 정해 둔 길이 이김
  auto w = choose_vias(a, "", "openarm", nav, 1.5, 0.6, fixed);
  EXPECT_FALSE(fixed);                                                     // 출발 모름 → 예전처럼 경로 근처
}

TEST(GoArea, RouteParseErrors) {
  const char * base = "nodes:\n  a: {x: 0, y: 0, yaw: 0}\n  b: {x: 5, y: 0, yaw: 0}\n  d: {x: 2, y: 0}\n";
  EXPECT_NO_THROW(parse_areas(std::string(base) + "routes:\n  \"a>b\": [d]\n", kDocks));
  EXPECT_THROW(parse_areas(std::string(base) + "routes:\n  \"a-b\": [d]\n", kDocks), std::runtime_error);
  EXPECT_THROW(parse_areas(std::string(base) + "routes:\n  \"a>d\": []\n", kDocks), std::runtime_error);   // 도착이 경유점
  EXPECT_THROW(parse_areas(std::string(base) + "routes:\n  \"a>b\": [b]\n", kDocks), std::runtime_error);  // 경유점 아님
  EXPECT_THROW(parse_areas(std::string(base) + "routes:\n  \"a>b\": [zz]\n", kDocks), std::runtime_error);
}

// 12-17 밤 D151 차선책: 문 통과 (door_transit)
TEST(GoArea, DoorLegsSplitAtDoorPairs) {
  const char * y = R"(map: t
nodes:
  w: {x: 5, y: 0, yaw: 0}
  d1: {x: 0, y: 0}
  d3: {x: 1, y: 0}
  d4: {x: 2, y: 0}
doors:
  - [d3, d4]
)";
  const Areas a = parse_areas(y, "");
  EXPECT_TRUE(a.is_door("d3", "d4"));
  EXPECT_TRUE(a.is_door("d4", "d3"));                     // 어느 방향이든
  EXPECT_FALSE(a.is_door("d1", "d3"));
  std::vector<std::string> rest;
  auto legs = door_legs(a, {"d1", "d3", "d4"}, rest);
  ASSERT_EQ(legs.size(), 1u);
  EXPECT_EQ(legs[0].vias, (std::vector<std::string>{"d1"}));
  EXPECT_EQ(legs[0].a, "d3");
  EXPECT_EQ(legs[0].b, "d4");
  EXPECT_TRUE(rest.empty());
  legs = door_legs(a, {"d4", "d3", "d1"}, rest);         // 반대 방향
  ASSERT_EQ(legs.size(), 1u);
  EXPECT_TRUE(legs[0].vias.empty());
  EXPECT_EQ(legs[0].a, "d4");
  EXPECT_EQ(rest, (std::vector<std::string>{"d1"}));
  legs = door_legs(a, {"d1", "d3"}, rest);                // 문 한쪽만 = 보통 경유점
  EXPECT_TRUE(legs.empty());
  EXPECT_EQ(rest, (std::vector<std::string>{"d1", "d3"}));
  EXPECT_THROW(parse_areas(std::string(y) + "  - [d1, w]\n", ""), std::runtime_error);   // 목적지는 문이 아님
}

TEST(GoArea, TransitClearanceMath) {     // 빈 4×4 m 방: 가운데서 돌고 곧게 가면 여유 = 벽까지 - 몸
  Grid g;
  g.w = g.h = 82;
  g.res = 0.05;
  g.px.assign(82 * 82, 254);
  for (int i = 0; i < 82; ++i) {g.px[i] = g.px[81 * 82 + i] = g.px[i * 82] = g.px[i * 82 + 81] = 0;}
  const double c = transit_clearance(g, {2.05, 2.05, 0}, {2.05, 3.0}, 0.12, 0.54, 0.29);
  EXPECT_GT(c, 0.5);
  XY w{};
  EXPECT_LT(transit_clearance(g, {2.05, 2.05, 0}, {2.05, 4.0}, 0.12, 0.54, 0.29, &w), 0.0);   // 앞(축 앞 0.12)이 위 벽에 박음
  EXPECT_NEAR(w.y, 4.0, 0.06);
}

TEST(GoArea, FaceYawAndRotateClearance) {   // 12-18: 먼저 돌기 — 45° 넘게 다르고 0.5 m 넘게 멀 때만, 도는 동안 몸 여유
  const Pose2 p{0, 0, 0};
  EXPECT_FALSE(face_yaw(p, {2, 1}, M_PI / 4).has_value());          // 27° → 안 돎
  ASSERT_TRUE(face_yaw(p, {-2, 0}, M_PI / 4).has_value());           // 뒤 → 180°
  EXPECT_NEAR(std::fabs(*face_yaw(p, {-2, 0}, M_PI / 4)), M_PI, 1e-9);
  EXPECT_FALSE(face_yaw(p, {-0.3, 0}, M_PI / 4).has_value());        // 가까움
  Grid g;
  g.w = g.h = 82;
  g.res = 0.05;
  g.px.assign(82 * 82, 254);
  for (int i = 0; i < 82; ++i) {g.px[i] = g.px[81 * 82 + i] = g.px[i * 82] = g.px[i * 82 + 81] = 0;}
  EXPECT_GT(rotate_clearance(g, {2.05, 2.05, 0}, M_PI, 0.12, 0.54, 0.29), 0.8);
  EXPECT_LT(rotate_clearance(g, {0.4, 2.05, 0}, M_PI, 0.12, 0.54, 0.29), 0.0);   // 왼쪽 벽 가까이: 엉덩이가 벽에
}

TEST(GoArea, DoorGapFromScan) {   // 12-18: 문틀 두 면 (앞 0.6~0.9 m, 옆 +0.30 · -0.59) → 폭 0.89, 가운데 -0.145
  std::vector<XY> pts;
  for (double x = 0.6; x <= 0.9; x += 0.02) {pts.push_back({x, 0.30}); pts.push_back({x, -0.59});}
  for (double y = 0.30; y <= 1.5; y += 0.05) {pts.push_back({0.6, y}); pts.push_back({0.6, -y - 0.29});}   // 문 양옆 벽 면
  for (double y = -2; y <= 2; y += 0.1) {pts.push_back({3.0, y});}                                          // 방 안 먼 벽 (범위 밖)
  const DoorGap g = door_gap(pts, 0.3, 1.2, 0.8, 0.7, 1.1);
  ASSERT_TRUE(g.ok);
  EXPECT_NEAR(g.width, 0.89, 1e-9);
  EXPECT_NEAR(g.center, -0.145, 1e-9);
  pts.push_back({1.0, 0.05});                                     // 문틈 안 사람·물건 → 폭이 좁아져 안 믿음
  EXPECT_FALSE(door_gap(pts, 0.3, 1.2, 0.8, 0.7, 1.1).ok);
  EXPECT_FALSE(door_gap({{0.7, 0.4}}, 0.3, 1.2, 0.8, 0.7, 1.1).ok);   // 한쪽만 보임
}

TEST(GoArea, RepoMapGapWidth) {   // 지도 문틈: 작업장 문 ≈ 0.75, 조립대 방 문 ≈ 0.84 (실측 0.89)
  const Grid g = repo_grid();
  const Areas a = parse_areas(slurp(CONFIG_DIR "/areas.yaml"), slurp(CONFIG_DIR "/docks.yaml"));
  const Area * d1 = a.find("door1"), * d1b = a.find("door1b"), * d3 = a.find("door3"), * d4 = a.find("door4");
  EXPECT_NEAR(map_gap_width(g, {d3->x, d3->y}, {d4->x, d4->y}), 0.75, 0.08);
  EXPECT_NEAR(map_gap_width(g, {d1->x, d1->y}, {d1b->x, d1b->y}), 0.84, 0.08);
}

TEST(GoArea, DoorCenterOneSide) {   // 12-18 실기 door1 기록: 왼쪽 문틀 +0.15 만 보이고 오른쪽은 -0.95 (바깥 벽) → 가운데 = 0.15 - 0.89/2
  std::vector<XY> pts;
  for (double y = 0.15; y <= 0.95; y += 0.05) {pts.push_back({0.8, y});}
  pts.push_back({0.9, -0.95});
  auto c = door_center(pts, 0.89, -0.2, 1.0, 1.0, 0.55);
  ASSERT_TRUE(c.has_value());
  EXPECT_NEAR(*c, 0.15 - 0.445, 1e-9);
  std::vector<XY> both{{0.5, 0.30}, {0.5, -0.59}};                     // 양쪽 다, 폭 0.89 → 가운데
  EXPECT_NEAR(*door_center(both, 0.89, -0.2, 1.0, 1.0, 0.55), -0.145, 1e-9);
  EXPECT_FALSE(door_center({{0.5, 0.9}}, 0.89, -0.2, 1.0, 1.0, 0.55).has_value());   // 먼 것만 → 모름
}

TEST(GoArea, RepoStartTurns) {   // 12-18 실기 자리: 원점(0°) → door1 은 먼저 돌 수 있음, door3 에서 북쪽(door1) 으로도 (작업장 → 나가는 길)
  const Grid g = repo_grid();
  const Areas a = parse_areas(slurp(CONFIG_DIR "/areas.yaml"), slurp(CONFIG_DIR "/docks.yaml"));
  const Area * d1 = a.find("door1"), * d3 = a.find("door3"), * d4 = a.find("door4");
  auto y = face_yaw({0, 0, 0}, {d1->x, d1->y}, M_PI / 4);
  ASSERT_TRUE(y.has_value());
  EXPECT_GE(rotate_clearance(g, {0, 0, 0}, *y, 0.12, 0.54, 0.29), 0.02);
  const double west = std::atan2(d3->y - d4->y, d3->x - d4->x);      // door4 → door3 로 곧게 와서 섬
  y = face_yaw({d3->x, d3->y, west}, {d1->x, d1->y}, M_PI / 4);
  ASSERT_TRUE(y.has_value());
  EXPECT_GE(rotate_clearance(g, {d3->x, d3->y, west}, *y, 0.12, 0.54, 0.29), 0.02);
}

static bool lidar_only(const std::pair<std::string, std::string> & d) {return d.first == "door2a" || d.second == "door2a";}   // D171 가운데 방 입구: 지도 여유 3 cm·도착 방향 좁음 → 라이다로 (곧은 줄만 아래에서)

TEST(GoArea, RepoDoor2LineClear) {   // door2a → door2 서쪽으로 곧게 (가운데 방에서 서쪽을 보고 도착) 지도 여유 ≥ 2 cm, door2 에서 남·북으로 돌 수 있음
  const Grid g = repo_grid();
  const Areas a = parse_areas(slurp(CONFIG_DIR "/areas.yaml"), slurp(CONFIG_DIR "/docks.yaml"));
  const Area * p = a.find("door2a"), * q = a.find("door2");
  EXPECT_GE(transit_clearance(g, {p->x, p->y, M_PI}, {q->x, q->y}, 0.12, 0.54, 0.29), 0.02);
  EXPECT_GE(rotate_clearance(g, {q->x, q->y, M_PI}, -M_PI / 2, 0.12, 0.54, 0.29), 0.08);
  EXPECT_GE(rotate_clearance(g, {q->x, q->y, M_PI}, M_PI / 2, 0.12, 0.54, 0.29), 0.08);
}

TEST(GoArea, RepoHomeOutClear) {   // 12-19: 언도킹 출구(16:39 실기 1.667, -5.109, -96°) → home_out 남쪽 곧게 → 서쪽 돌기 → door2a 곧게
  const Grid g = repo_grid();
  const Areas a = parse_areas(slurp(CONFIG_DIR "/areas.yaml"), slurp(CONFIG_DIR "/docks.yaml"));
  const Area * o = a.find("home_out"), * d = a.find("door2a");
  ASSERT_TRUE(o && d);
  const Pose2 ex{1.667, -5.109, -96.3 * M_PI / 180};
  EXPECT_GE(transit_clearance(g, ex, {o->x, o->y}, 0.12, 0.54, 0.29), 0.03);   // 출구 옆이 원래 좁음 (출구 자리 몸 여유 5 cm)
  EXPECT_GE(rotate_clearance(g, {o->x, o->y, -M_PI / 2}, M_PI, 0.12, 0.54, 0.29), 0.15);
  EXPECT_GE(transit_clearance(g, {o->x, o->y, M_PI}, {d->x, d->y}, 0.12, 0.54, 0.29), 0.15);
}

TEST(GoArea, RepoDoorsTransitClear) {    // 저장소 문마다 두 방향: a 에서 어느 방향으로 와도 돌 수 있고, b 까지 곧게 지나갈 여유
  const Grid g = repo_grid();
  const Areas a = parse_areas(slurp(CONFIG_DIR "/areas.yaml"), slurp(CONFIG_DIR "/docks.yaml"));
  ASSERT_FALSE(a.doors.empty());
  for (const auto & d : a.doors) {
    if (lidar_only(d)) {continue;}
    for (int dir = 0; dir < 2; ++dir) {
      const Area * p = a.find(dir ? d.second : d.first);
      const Area * q = a.find(dir ? d.first : d.second);
      for (int deg = 0; deg < 360; deg += 30) {           // Nav2 가 a 에 어떤 방향으로 서도 (돌 때 몸이 닿지 않음)
        XY w{};
        const double c = transit_clearance(g, {p->x, p->y, deg * M_PI / 180}, {q->x, q->y}, 0.12, 0.54, 0.29, &w);
        EXPECT_GE(c, 0.02) << p->name << "→" << q->name << " 도착 방향 " << deg << "° 에서 여유 " << c << " (" << w.x << ", " << w.y << ")";
      }
    }
  }
}

TEST(GoArea, ApproachStepConverges) {   // 빈 방: 옆 10 cm·15° 틀어져 시작해도 직선에 붙어 2 cm·2° 안에 섬
  Grid g;
  g.w = g.h = 82;
  g.res = 0.05;
  g.px.assign(82 * 82, 254);
  for (int i = 0; i < 82; ++i) {g.px[i] = g.px[81 * 82 + i] = g.px[i * 82] = g.px[i * 82 + 81] = 0;}
  Pose2 end{};
  const double c = approach_clearance(g, {1.0, 2.15, 0.26}, 3.0, 2.05, 0.0, 0.08, 0.35, 0.12, 0.54, 0.29, nullptr, &end);
  EXPECT_GT(c, 0.3);
  EXPECT_NEAR(end.x, 3.0, 0.03);
  EXPECT_NEAR(end.y, 2.05, 0.02);
  EXPECT_NEAR(end.yaw, 0.0, 0.04);
  const ApproachCmd far = approach_step({1.0, 2.05, M_PI}, 3.0, 2.05, 0.0, 0.08, 0.35, false);   // 뒤를 보면 제자리에서 돎
  EXPECT_EQ(far.v, 0.0);
  EXPECT_NE(far.w, 0.0);
}

TEST(GoArea, RepoDoorTransitWithArrivalErrors) {   // 12-18 D170: 문 앞 점에서 5 cm 넘게 떨어지면 먼저 그 점에 올라섬 → 5 cm·10° 어긋나게 서도 (몸 뒤 0.54) 실제 제어 궤적으로 문틀 여유 ≥ 2 cm, 끝 2 cm 안
  const Grid g = repo_grid();
  const Areas a = parse_areas(slurp(CONFIG_DIR "/areas.yaml"), slurp(CONFIG_DIR "/docks.yaml"));
  for (const auto & d : a.doors) {
    if (lidar_only(d)) {continue;}
    for (int dir = 0; dir < 2; ++dir) {
      const Area * p = a.find(dir ? d.second : d.first);
      const Area * q = a.find(dir ? d.first : d.second);
      const double line = std::atan2(q->y - p->y, q->x - p->x);
      for (double ex : {-0.05, 0.0, 0.05}) {
        for (double ey : {-0.05, 0.0, 0.05}) {
          for (double eth : {-10.0, 0.0, 10.0}) {
            XY w{};
            Pose2 end{};
            const double c = approach_clearance(g, {p->x + ex, p->y + ey, line + eth * M_PI / 180}, q->x, q->y, line,
                0.08, 0.35, 0.12, 0.54, 0.29, &w, &end);
            EXPECT_GE(c, 0.02) << p->name << "→" << q->name << " 오차 " << ex << "," << ey << "," << eth << " 여유 " << c
                               << " (" << w.x << ", " << w.y << ")";
            EXPECT_LT(std::hypot(end.x - q->x, end.y - q->y), 0.03) << p->name << "→" << q->name;
          }
        }
      }
    }
  }
}

TEST(GoArea, RepoPreApproachWithArrivalErrors) {   // 오픈암: 서쪽(조립대 방)에서 와서 pre 에 ±10 cm·방향 0~-60° 로 서도 시작점까지 몸 여유 ≥ 5 cm
  const Grid g = repo_grid();                           //   (실기 21:39·21:54: pre 에 x -5·-15 cm, 방향 -32·-46°)
  const Areas a = parse_areas(slurp(CONFIG_DIR "/areas.yaml"), slurp(CONFIG_DIR "/docks.yaml"));
  int n_pre = 0;
  for (const auto & n : a.nodes) {
    if (n.pre.empty() || !n.ready) {continue;}
    ++n_pre;
    const Area * p = a.find(n.pre);
    for (double ex : {-0.15, -0.1, 0.0, 0.1}) {
      for (double ey : {-0.1, 0.0, 0.1}) {
        for (double deg : {-60.0, -30.0, 0.0}) {
          XY w{};
          Pose2 end{};
          const double c = approach_clearance(g, {p->x + ex, p->y + ey, deg * M_PI / 180}, n.x, n.y, n.yaw, 0.08, 0.35,
              0.12, 0.54, 0.29, &w, &end);
          EXPECT_GE(c, 0.05) << n.name << " 오차 " << ex << "," << ey << "," << deg << " 여유 " << c << " (" << w.x << ", " << w.y << ")";
          EXPECT_LT(std::hypot(end.x - n.x, end.y - n.y), 0.05) << n.name;   // 옆 25 cm 에서 0.4 m 만에 붙기라 끝 오차 4 cm 까지 (도킹이 ±60 cm 에서 찾음)
        }
      }
    }
  }
  EXPECT_GE(n_pre, 1);
}

TEST(GoArea, StartPoseFromDock) {   // 켤 때 위치: 오픈암에 도킹해 있으면 home, 그 밖엔 없음
  const Areas a = parse_areas(slurp(CONFIG_DIR "/areas.yaml"), slurp(CONFIG_DIR "/docks.yaml"));
  const auto p = start_pose(a, parse_state("docked openarm"));
  ASSERT_TRUE(p.has_value());
  EXPECT_NEAR(p->x, a.find("home")->x, 1e-9);
  EXPECT_NEAR(p->yaw, a.find("home")->yaw, 1e-9);
  EXPECT_FALSE(start_pose(a, parse_state("undocked")).has_value());
  EXPECT_FALSE(start_pose(a, parse_state("unknown openarm")).has_value());   // 도킹 중 끊김 = 어디인지 모름
  EXPECT_FALSE(start_pose(a, parse_state("docked assembly")).has_value());   // 조립대는 도킹 자리 좌표 없음
}

TEST(GoArea, BtWithoutMotionRecovery) {   // Nav2 Jazzy 기본 BT 모양 (노트북 /opt 파일과 같은 줄)
  const std::string x =
    "<RoundRobin name=\"RecoveryActions\">\n"
    "  <Sequence name=\"ClearingActions\">\n    <ClearEntireCostmap name=\"ClearLocalCostmap-Subtree\"/>\n  </Sequence>\n"
    "  <Spin spin_dist=\"1.57\" error_code_id=\"{spin_error_code}\"/>\n"
    "  <Wait wait_duration=\"5.0\"/>\n"
    "  <BackUp backup_dist=\"0.30\" backup_speed=\"0.15\" error_code_id=\"{backup_error_code}\"/>\n"
    "</RoundRobin>\n";
  const std::string y = bt_without_motion_recovery(x);
  EXPECT_EQ(y.find("Spin"), std::string::npos);
  EXPECT_EQ(y.find("BackUp"), std::string::npos);
  EXPECT_NE(y.find("<Wait wait_duration=\"5.0\"/>"), std::string::npos);
  EXPECT_NE(y.find("ClearEntireCostmap"), std::string::npos);
  EXPECT_THROW(bt_without_motion_recovery(y), std::runtime_error);   // 두 번 빼려 하면 (없으면) 예외
  for (const char * f : {"/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml",
      "/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml"})
  {
    const std::string real = slurp(f);                  // 노트북에서만 (없으면 건너뜀)
    if (real.empty()) {continue;}
    std::string z;
    EXPECT_NO_THROW(z = bt_without_motion_recovery(real)) << f;
    EXPECT_EQ(z.find("<Spin"), std::string::npos) << f;
    EXPECT_NE(z.find("RecoveryActions"), std::string::npos) << f;
  }
}

// 12-18 16:17 실기: openarm_pre 는 15 cm 안이면 도착으로 침 → 그 원 어디서든 openarm 까지 직선 접근·제자리 돌기에 여유
TEST(GoArea, RepoOpenarmPreRadius)
{
  const Grid G = load_grid(slurp(MAPS_DIR "/map_1217_clean.yaml"), slurp(MAPS_DIR "/map_1217_clean.pgm"));
  const Areas A = parse_areas(slurp(CONFIG_DIR "/areas.yaml"), slurp(CONFIG_DIR "/docks.yaml"));
  const Area * pre = A.find("openarm_pre");
  const Area * g = A.find("openarm");
  ASSERT_TRUE(pre && g);
  for (int a = 0; a < 360; a += 15) {
    const double x = pre->x + 0.15 * std::cos(a * M_PI / 180), y = pre->y + 0.15 * std::sin(a * M_PI / 180);
    const double L = std::atan2(g->y - y, g->x - x);
    EXPECT_GE(rotate_clearance(G, {x, y, -0.4}, L, 0.12, 0.54, 0.29), 0.05) << a;
    EXPECT_GE(approach_clearance(G, {x, y, L}, g->x, g->y, g->yaw, 0.08, 0.35, 0.12, 0.54, 0.29), 0.05) << a;
  }
}
