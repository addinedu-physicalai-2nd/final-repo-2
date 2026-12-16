// 가르치기·도킹 상태 머신을 가짜 로봇으로 처음부터 끝까지 (12-15 D107). 파이썬 시뮬(tests/… run_sim) 과 같은 세상:
// 바퀴 = 차동 (회전 1% 미끄럼), odom 33 Hz, 카메라 1280x720 시야 안의 마커만 14 Hz + 잡음, 상태 머신 50 Hz.
// 마커: 최종 (0,0,0) 에서 data/dock_pose_assembly_final.json 처럼 보이는 id10, (-0.6,0,0) 에서 start.json 처럼 보이는 천장.
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "mobile_robot_docking/dock_machine.hpp"

namespace md = mobile_robot_docking;

#ifndef DATA_DIR
#define DATA_DIR "data"
#endif

namespace
{
constexpr double kPi = 3.14159265358979323846;
const md::Vec3 kCam{0.13, 0.0, 0.61};

md::Rec load(const std::string & name)
{
  const YAML::Node n = YAML::LoadFile(std::string(DATA_DIR) + "/" + name);
  md::Rec r;
  r.x = n["x"].as<double>();
  r.y = n["y"].as<double>();
  r.z = n["z"].as<double>();
  r.roll = n["roll"].as<double>();
  r.pitch = n["pitch"].as<double>();
  r.yaw = n["yaw"].as<double>();
  return r;
}

struct World
{
  md::SE2 pose;
  double v{0}, w{0};
  md::Quat cq = md::camera_quat(36.0);
  md::Pose3 mk[2];          // 0 = table, 1 = ceiling (세상 기준)
  std::mt19937 rng{1};
  bool hide_table_after{false};
  double angle_noise{0.005};            // 12-15 실기: 중간점(40 cm) 마커 각도 흔들림 0.28° ≈ 0.005 rad
  double hide_s{0};

  explicit World(md::SE2 p) : pose(p)
  {
    mk[0] = world_marker({0, 0, 0}, load("dock_pose_assembly_final.json"));
    mk[1] = world_marker({-0.6, 0, 0}, load("dock_pose_assembly_start.json"));
  }

  md::Pose3 world_marker(md::SE2 at, const md::Rec & rec) const
  {
    const auto b = md::marker_in_base(rec, kCam, cq);
    const md::Quat qw = md::q_axis('z', at.th);
    const auto p = md::q_rot(qw, b.p);
    return {{p[0] + at.x, p[1] + at.y, p[2]}, md::q_mul(qw, b.q)};
  }

  double ceil_angle_noise{0.015};       // 12-15 실기: 3.7 m 천장 마커 각도 ±0.7~1°
  // 보는 자리마다 다른 방향 치우침 (D114): 멈춰서 여러 장 모아도 안 없어짐 (자리를 옮기면 새로). 0 = 없음 (예전 시험)
  double bias_sd[2]{0.0, 0.0};
  double bias[2]{0.0, 0.0};
  md::SE2 bias_at{1e9, 1e9, 0};
  std::mt19937 brng{11};
  std::optional<md::Rec> seen(int which, double noise)
  {
    if (which == 0 && hide_table_after && std::hypot(pose.x, pose.y) > hide_s) {return std::nullopt;}
    if (std::hypot(pose.x - bias_at.x, pose.y - bias_at.y) > 0.003 || std::fabs(md::wrap(pose.th - bias_at.th)) > 0.003) {
      bias_at = pose;
      for (int i = 0; i < 2; ++i) {bias[i] = std::normal_distribution<double>(0, std::max(1e-12, bias_sd[i]))(brng);}
    }
    const md::Quat qi = md::q_axis('z', -pose.th);
    const auto pb = md::q_rot(qi, {mk[which].p[0] - pose.x, mk[which].p[1] - pose.y, mk[which].p[2]});
    const md::Quat qb = md::q_mul(md::q_axis('z', bias_sd[which] > 0 ? bias[which] : 0.0), md::q_mul(qi, mk[which].q));
    const auto pc = md::q_rot(md::q_inv(cq), {pb[0] - kCam[0], pb[1] - kCam[1], pb[2] - kCam[2]});
    if (pc[2] <= 0.05 || std::fabs(pc[0] / pc[2]) * 748 > 600 || std::fabs(pc[1] / pc[2]) * 746 > 340) {
      return std::nullopt;
    }
    std::normal_distribution<double> np(0, noise * pc[2]), na(0, which == 0 ? angle_noise : ceil_angle_noise);
    const auto r = md::quat_to_rpy(md::q_mul(md::q_inv(cq), qb));
    md::Rec out;
    out.x = pc[0] + np(rng);
    out.y = pc[1] + np(rng);
    out.z = pc[2] + np(rng);
    // 파이썬 시뮬처럼 rpy 에 잡음을 넣고 다시 쿼터니언 → rpy (같은 회전의 표준 표기로)
    const auto rr = md::quat_to_rpy(md::q_rpy(r[0] + na(rng), r[1] + na(rng), r[2] + na(rng)));
    out.roll = rr[0];
    out.pitch = rr[1];
    out.yaw = rr[2];
    return out;
  }
};

// 방: 벽 3개 + 테이블 다리 4개 (세상 좌표, 최종 자리 = 원점). 라이다는 로봇 가운데, 0.5° 마다, 잡음 5 mm
std::vector<std::array<md::Pt, 2>> room()
{
  std::vector<std::array<md::Pt, 2>> s = {{{{-2.5, 1.1}, {1.5, 1.1}}}, {{{1.5, 1.1}, {1.5, -1.2}}}, {{{-2.5, -1.2}, {1.5, -1.2}}}};
  for (auto c : std::vector<md::Pt>{{0.35, 0.45}, {0.35, -0.45}, {1.15, 0.45}, {1.15, -0.45}}) {
    const double h = 0.02;
    s.push_back({{{c[0] - h, c[1] - h}, {c[0] + h, c[1] - h}}});
    s.push_back({{{c[0] + h, c[1] - h}, {c[0] + h, c[1] + h}}});
    s.push_back({{{c[0] + h, c[1] + h}, {c[0] - h, c[1] + h}}});
    s.push_back({{{c[0] - h, c[1] + h}, {c[0] - h, c[1] - h}}});
  }
  return s;
}

md::Pts lidar_scan(const md::SE2 & pose, std::mt19937 & rng, double r_min = 0.30)
{
  static const auto segs = room();
  std::normal_distribution<double> nz(0, 0.005);
  md::Pts out;
  for (int k = 0; k < 720; ++k) {
    const double a = k * 0.5 * kPi / 180, dx = std::cos(pose.th + a), dy = std::sin(pose.th + a);
    double best = 1e9;
    for (const auto & sg : segs) {
      const double ex = sg[1][0] - sg[0][0], ey = sg[1][1] - sg[0][1], den = dx * ey - dy * ex;
      if (std::fabs(den) < 1e-12) {continue;}
      const double t = ((sg[0][0] - pose.x) * ey - (sg[0][1] - pose.y) * ex) / den;
      const double u = ((sg[0][0] - pose.x) * dy - (sg[0][1] - pose.y) * dx) / den;
      if (t > 0.05 && u >= 0 && u <= 1 && t < best) {best = t;}
    }
    if (best < 1e8) {
      const double rr = best + nz(rng);
      if (rr >= r_min) {out.push_back({rr * std::cos(a), rr * std::sin(a)});}   // 노드가 너무 가까운 점(로봇 몸)을 빼는 것과 같게
    }
  }
  return out;
}

struct Sim
{
  World world;
  bool lidar_on{true};
  std::mt19937 lrng{5};
  std::vector<std::string> logs;
  bool odom_on{true};
  double odom_delay{0.15};              // 실기처럼 /odom 이 늦게 옴 (와이파이 0.1~0.2초, 12-15 실기 최대 0.17초)
  double motor_tau{0.10};               // 바퀴가 명령을 따라가는 늦음 (1차 지연)
  double cmd_v{0}, cmd_w{0};
  std::vector<std::pair<double, md::SE2>> odom_hist;
  double odom_off_after_s{-1};          // 이 거리만큼 후진하면 odom 끊김 (시험용)
  std::optional<std::string> arm{"idle"};
  // 천장 정렬 흉내: 시작점 근처로 (앞뒤 ±3 cm, 옆 ±2 cm, ±2°)
  double s_start_for_align{0.6};
  std::mt19937 arng{3};
  // 테이블 아래(x > under_x)에서 줄 방향(under_th)에서 가장 많이 튼 각
  double under_x{1e9}, under_th{0}, worst_under{0};
  std::vector<std::array<double, 3>> cmds;    // 보낸 명령 (t, v, w) — 속도·가속 확인 (D111)
  double cam_hz{-1};                    // 노드가 넘기는 카메라 빠르기 (음수 = 검사 안 함)
  // 회전 보정 (D113): 실제 회전 = yaw_true × 바퀴가 한 회전. wheel_odom 이면 /odom 은 바퀴로 쌓은 값(회전 1배) — 실기처럼 틀림
  double yaw_true{1.01};
  bool wheel_odom{false};
  md::SE2 wodom;
  double cam_drop_after_s{-1};
  // 사진 늦음 (D114): img_delay 초 전 모습의 사진이 지금 도착. stamp 면 찍은 시각(t_cap)도 같이 줌 (노드가 헤더로 하는 것)
  double img_delay{0};
  bool stamp{true};
  std::vector<std::pair<double, md::SE2>> true_hist;          // 시작에서 이 거리만큼 가면 카메라가 1.5장/초로 떨어지고 마커도 거의 안 옴 (12-15 17:08 실기)

  md::SE2 start;
  explicit Sim(md::SE2 p) : world(p), wodom(p), start(p) {}

  md::LogFn logger()
  {
    return [this](const std::string & i, const std::string & t) {logs.push_back(i + " " + t);};
  }

  // 끝날 때까지 (최대 max_t 초). machine 은 MachineBase 파생
  void run(md::MachineBase & m, double max_t = 400.0)
  {
    md::Input in;
    double t = 0;
    std::optional<double> align_done;
    int k = 0;
    while (!m.finished() && t < max_t) {
      t = k * 0.01;
      // 바퀴 (명령을 motor_tau 로 늦게 따라감)
      const double a = motor_tau > 0 ? 0.01 / motor_tau : 1.0;
      world.v += a * (cmd_v - world.v);
      world.w += a * (cmd_w - world.w);
      world.pose = md::se2(world.pose.x + world.v * std::cos(world.pose.th) * 0.01,
          world.pose.y + world.v * std::sin(world.pose.th) * 0.01, world.pose.th + world.w * 0.01 * yaw_true);
      wodom = md::se2(wodom.x + world.v * std::cos(wodom.th) * 0.01, wodom.y + world.v * std::sin(wodom.th) * 0.01,
          wodom.th + world.w * 0.01);
      if (world.pose.x > under_x) {
        worst_under = std::max(worst_under, std::fabs(md::wrap(world.pose.th - under_th)));
      }
      const bool odom_alive = odom_on && !(odom_off_after_s > 0 && std::hypot(world.pose.x, world.pose.y) > odom_off_after_s);
      odom_hist.push_back({t, wheel_odom ? wodom : world.pose});
      if (k % 3 == 0 && odom_alive) {
        md::SE2 seen = odom_hist.back().second;   // odom_delay 초 전의 자세가 지금 도착
        for (auto it = odom_hist.rbegin(); it != odom_hist.rend(); ++it) {
          if (it->first <= t - odom_delay + 1e-9) {seen = it->second; break;}
        }
        in.odom = seen;
        in.odom_rx = t;
      }
      if (k % 10 == 0 && lidar_on) {in.scans.push_back(lidar_scan(world.pose, lrng));}
      const bool cam_bad = cam_drop_after_s > 0 && std::hypot(world.pose.x - start.x, world.pose.y - start.y) > cam_drop_after_s;
      true_hist.push_back({t, world.pose});
      if (k % (cam_bad ? 67 : 7) == 0) {
        const md::SE2 now_pose = world.pose;
        if (img_delay > 0) {
          for (auto it = true_hist.rbegin(); it != true_hist.rend(); ++it) {
            if (it->first <= t - img_delay + 1e-9) {world.pose = it->second; break;}
          }
        }
        const double cap = stamp ? t - img_delay : -1.0;
        if (auto r = world.seen(0, 0.0005)) {in.table.push_back({*r, t, cap});}
        if (auto r = world.seen(1, 0.015)) {in.ceiling.push_back({*r, t, cap});}   // 12-15 실기: 3.7 m 에서 거리 방향 57 mm
        world.pose = now_pose;
      }
      if (align_done && t >= *align_done) {
        in.align_result = std::make_pair(true, 0);
        align_done.reset();
      }
      if (k % 2 == 0) {
        in.now = t;
        in.arm = arm;
        in.cam_hz = cam_bad ? 1.5 : cam_hz;
        const md::Output o = m.step(in);
        cmds.push_back({t, o.send ? o.v : 0.0, o.send ? o.w : 0.0});
        in.table.clear();
        in.ceiling.clear();
        in.scans.clear();
        in.align_result.reset();
        if (o.send) {
          cmd_v = o.v;
          cmd_w = o.w;
        } else {
          cmd_v = cmd_w = 0;               // twist_mux 0.5초 뒤 끊김 ≈ 바로 0 (시험에선 차이 없음)
        }
        if (!o.align_request.empty()) {
          std::uniform_real_distribution<double> u(-1, 1);
          world.pose = md::se2(-s_start_for_align + 0.03 * u(arng), 0.02 * u(arng), 2.0 * kPi / 180 * u(arng));
          align_done = t + 0.3;
        }
      }
      ++k;
    }
  }

  bool logged(const std::string & s) const
  {
    for (const auto & l : logs) {if (l.find(s) != std::string::npos) {return true;}}
    return false;
  }
  void dump() const {for (const auto & l : logs) {std::printf("    %s\n", l.c_str());}}
};

md::Common common(double speed = 0.06, bool need_arm = true)
{
  md::Common c;
  c.speed = speed;
  c.speed_far = std::max(c.speed_far, speed);
  c.speed_enter = std::max(c.speed_enter, speed);
  c.need_arm = need_arm;
  return c;
}

// 가르치기 한 번 → 결과
md::TeachParams teach_params()
{
  md::TeachParams p;
  p.scan.r = 2.0;
  return p;
}

md::TeachResult teach(md::SE2 at = md::se2(0.002, -0.001, 0.2 * kPi / 180))
{
  Sim sim(at);
  md::TeachMachine m(common(), teach_params(), sim.logger());
  sim.run(m);
  EXPECT_TRUE(m.ok()) << m.why();
  if (!m.ok()) {sim.dump();}
  return m.result();
}

md::DockParams dock_params(const md::TeachResult & t, int repeat = 1, bool skip_align = true)
{
  md::DockParams p;
  p.final_rec = t.final_rec;
  p.mid_rec = t.mid;
  p.s_mid = t.s_mid;
  p.s_start = t.s_start;
  p.repeat = repeat;
  p.skip_align = skip_align;
  p.lidar_ref = t.lidar_final;
  p.scan.r = 2.0;
  p.start_ceiling = t.start_ceiling;
  p.has_start_ceiling = true;
  p.side_gain = 1.0;
  p.tol_along = 0.01;         // 예전 시험 기준 (실기 기본은 앞뒤 넉넉히 2 cm)
  p.tol_xy = 0.01;            // 예전 시험 기준 (실기 기본 옆 3 cm)
  p.smooth_approach = false;  // 예전 흐름 시험 (한 번에 들어가기는 아래 Smooth 시험)
  p.mid_tol_along = 0.01;          // 가짜 로봇은 측정이 크게 나오지 않음 (실기 1.3배는 원인 미확정 → 실기 기본값만 0.75)
  return p;
}
}  // namespace

TEST(TeachSim, BacksOutAndFindsMidAndStart)
{
  Sim sim(md::se2(0.002, -0.001, 0.2 * kPi / 180));
  md::TeachMachine m(common(), {}, sim.logger());
  sim.run(m);
  ASSERT_TRUE(m.ok()) << m.why();
  const auto & r = m.result();
  // 파이썬 시뮬: id10 34.7 cm 까지 → 중간점 24.7 cm·시작점 54.7 cm
  EXPECT_NEAR(r.s_lost, 0.34, 0.02);          // odom 이 늦게 와서 '놓친 순간' 거리는 1 cm 쯤 짧게 잡힘 (계획에만 씀)
  EXPECT_NEAR(r.s_mid, r.s_lost - 0.10, 0.006);
  EXPECT_NEAR(r.s_start, r.s_lost + 0.20, 0.006);
  EXPECT_LT(std::fabs(r.mid_lat), 0.002);
  EXPECT_LT(std::fabs(r.start_lat), 0.002);
  EXPECT_TRUE(m.path_ready());
  EXPECT_EQ(m.path_result(), "lost");
  EXPECT_GT(m.path().size(), 100u);
  EXPECT_NEAR(sim.world.pose.x, -r.s_start + 0.002, 0.01);     // 끝나면 시작점에 서 있음
  EXPECT_TRUE(sim.logged("💾") == false);                      // 파일 쓰기는 노드 몫
  EXPECT_TRUE(sim.logged("📍 id10 은"));
}

TEST(DockSim, FromRoughStartToTaughtSpot)
{
  const auto t = teach();
  // 천장 정렬이 대충 끝난 자리: 시작점에서 앞뒤 +3 cm, 옆 2.5 cm, 2° (파이썬 시뮬과 같은 시작)
  Sim sim(md::se2(-t.s_start + 0.03, 0.025, 2.0 * kPi / 180));
  md::DockMachine m(common(), dock_params(t), sim.logger());
  sim.run(m);
  if (!m.ok()) {sim.dump();}
  ASSERT_TRUE(m.ok()) << m.why();
  // 실제 자세 = 가르칠 때 로봇 자리 (0.002, -0.001, 0.2°) 근처 (파이썬 시뮬: 실제 오차 2 mm·0.1°)
  EXPECT_NEAR(sim.world.pose.x, 0.002, 0.004);
  EXPECT_NEAR(sim.world.pose.y, -0.001, 0.004);
  EXPECT_NEAR(sim.world.pose.th, 0.2 * kPi / 180, 0.4 * kPi / 180);
  ASSERT_EQ(m.all_results().size(), 1u);
  const auto & r = m.all_results()[0];
  EXPECT_TRUE(r.has_mid_first && r.has_final);
  EXPECT_GE(r.mid_fixes, 1);                                     // 옆 3.7 cm 로 왔으니 중간점에서 고침
  EXPECT_LT(std::fabs(r.lat_mm), 3.0);
  EXPECT_TRUE(sim.logged("4/5 줄 따라 거의 직진"));
}

TEST(DockSim, EnteringUnderTableNeverTwistsMuch)
{
  // 테이블 아래(중간점보다 2 cm 안쪽부터 최종까지)에서 몸이 튼 최대 각 (D103 실패: 끝에서 옆을 고치려 크게 틂)
  const auto t = teach();
  for (double lat0 : {0.03, -0.04}) {
    Sim sim(md::se2(-t.s_start, lat0, 0.0));
    sim.under_x = -t.s_mid + 0.02;
    sim.under_th = 0.2 * kPi / 180;
    md::DockMachine m(common(), dock_params(t), sim.logger());
    sim.run(m);
    ASSERT_TRUE(m.ok()) << m.why();
    EXPECT_LT(sim.worst_under * 180 / kPi, 1.0) << "옆 " << lat0;   // 중간점에서 옆을 다 고쳐서 아래에선 1° 안
    EXPECT_FALSE(sim.logged("↩️"));                                    // 한 번에 들어감
  }
}

TEST(DockSim, RepeatThreeWithAlignAndUndock)
{
  const auto t = teach();
  Sim sim(md::se2(-t.s_start, 0.0, 0.0));
  sim.s_start_for_align = t.s_start;
  md::DockMachine m(common(0.08), dock_params(t, 3, false), sim.logger());
  sim.run(m);
  if (!m.ok()) {sim.dump();}
  ASSERT_TRUE(m.ok()) << m.why();
  ASSERT_EQ(m.all_results().size(), 3u);
  for (const auto & r : m.all_results()) {
    EXPECT_TRUE(r.ok);
    EXPECT_LT(std::fabs(r.lat_mm), 4.0);
    EXPECT_LT(std::fabs(r.along_mm), 5.0);
  }
  EXPECT_TRUE(sim.logged("📊 3판"));
  EXPECT_TRUE(sim.logged("🧭 1/5"));
  EXPECT_EQ(m.take_results().size(), 3u);
  EXPECT_EQ(m.take_results().size(), 0u);
}

TEST(Safety, NeedArm)
{
  {   // 팔 검사 켬 + 팔 상태 없음 → 거부, 바퀴 안 움직임
    Sim sim(md::se2(0, 0, 0));
    sim.arm.reset();
    md::TeachMachine m(common(0.06, true), {}, sim.logger());
    sim.run(m);
    EXPECT_FALSE(m.ok());
    EXPECT_TRUE(sim.logged("need_arm:=false"));
    EXPECT_NEAR(sim.world.pose.x, 0.0, 1e-9);
  }
  {   // 끔 + 상태 없음 → 진행
    Sim sim(md::se2(0, 0, 0));
    sim.arm.reset();
    md::TeachMachine m(common(0.06, false), {}, sim.logger());
    sim.run(m);
    EXPECT_TRUE(m.ok()) << m.why();
    EXPECT_TRUE(sim.logged("🦾"));
  }
  {   // 끔이어도 팔이 holding 이면 거부
    Sim sim(md::se2(0, 0, 0));
    sim.arm = "holding";
    md::TeachMachine m(common(0.06, false), {}, sim.logger());
    sim.run(m);
    EXPECT_FALSE(m.ok());
    EXPECT_NEAR(sim.world.pose.x, 0.0, 1e-9);
  }
}

TEST(Safety, OdomLostWhileBackingStopsAndKeepsPath)
{
  Sim sim(md::se2(0, 0, 0));
  sim.odom_off_after_s = 0.10;          // 10 cm 후진한 뒤 /odom 끊김
  md::TeachMachine m(common(), {}, sim.logger());
  sim.run(m);
  EXPECT_FALSE(m.ok());
  EXPECT_TRUE(sim.logged("/odom 이"));
  EXPECT_TRUE(m.path_ready());
  EXPECT_EQ(m.path_result().rfind("error:", 0), 0u);
  EXPECT_NEAR(sim.cmd_v, 0.0, 1e-9);    // 바퀴 명령 0
  EXPECT_LT(std::hypot(sim.world.pose.x, sim.world.pose.y), 0.10 + 0.5 * 0.06 + 0.01);   // 끊긴 뒤 0.5초 안에 멈춤
}

TEST(Safety, MarkerLostTooEarlyFails)
{
  Sim sim(md::se2(0, 0, 0));
  sim.world.hide_table_after = true;
  sim.world.hide_s = 0.08;              // 12-15 실기 첫 판처럼 8 cm 에서 안 보임
  md::TeachMachine m(common(), {}, sim.logger());
  sim.run(m);
  EXPECT_FALSE(m.ok());
  EXPECT_TRUE(sim.logged("중간점을 둘 곳이 없음"));
  EXPECT_TRUE(sim.logged("🗂️ 후진 기록"));
}

TEST(Safety, AbortStopsWheelsAndRecordsRun)
{
  const auto t = teach();
  Sim sim(md::se2(-t.s_start, 0.0, 0.0));
  md::DockMachine m(common(), dock_params(t), sim.logger());
  sim.run(m, 4.0);                      // 4초 달리다가
  ASSERT_FALSE(m.finished());
  m.abort("멈춤 (Ctrl+C)");
  const md::Output o = m.step(md::Input{});
  EXPECT_TRUE(o.send);
  EXPECT_EQ(o.v, 0.0);
  EXPECT_EQ(o.w, 0.0);
  ASSERT_EQ(m.all_results().size(), 1u);
  EXPECT_FALSE(m.all_results()[0].ok);
  EXPECT_EQ(m.all_results()[0].why, "멈춤 (Ctrl+C)");
}

TEST(DockSim, MidPointDoesNotSeesawWithLateOdom)
{
  // 12-15 실기: 중간점에서 방향이 −1.14° → +0.72° → −0.87° → +1.22° 로 왔다 갔다 (재기 4번·20초 넘게).
  // 원인: 각도 허용 0.5° ≈ 마커 각도 흔들림, odom 0.15초 늦음 → 제자리 회전이 넘어감. (이 시뮬은 기본으로 늦음·바퀴 늦음·흔들림을 실기처럼)
  const auto t = teach();
  for (double yaw0 : {2.0, -3.0}) {
    Sim sim(md::se2(-t.s_start, 0.0, yaw0 * kPi / 180));
    md::DockMachine m(common(0.03), dock_params(t), sim.logger());
    sim.run(m);
    ASSERT_TRUE(m.ok()) << m.why();
    // 방향이 왔다 갔다 하지 않음: 재는 각도가 매번 작아지고, 제자리 '방향만' 고치기가 없음 (옆은 반씩 줄어 2~3번)
    std::vector<double> yaws;
    for (const auto & l : sim.logs) {
      const auto i = l.find("방향 ");
      if (l.find("3/5 중간점 재기") != std::string::npos && i != std::string::npos) {yaws.push_back(std::fabs(std::stod(l.substr(i + 7))));}
      EXPECT_EQ(l.find("방향만"), std::string::npos) << l;
    }
    ASSERT_FALSE(yaws.empty());
    EXPECT_LE(yaws.size(), 3u) << "yaw0 " << yaw0;
    for (size_t i = 1; i < yaws.size(); ++i) {EXPECT_LT(yaws[i], yaws[i - 1]) << "yaw0 " << yaw0;}
    EXPECT_LT(m.all_results()[0].sec, 65.0);    // 예전 61~63초에 3~4번 재고 왔다 갔다
    EXPECT_LT(std::fabs(m.all_results()[0].yaw_deg), 0.8);
    EXPECT_LT(std::fabs(sim.world.pose.th) * 180 / kPi, 0.8);
  }
}

TEST(DockSim, TurnStopsEarlyForLateOdom)
{
  // 제자리 회전만: odom 이 0.15초 늦어도 목표 각 ±0.4° 안에서 멈춤 (예전: 0.8° 넘게 넘어감)
  struct TurnOnly : md::MachineBase
  {
    using md::MachineBase::MachineBase;
    int step_{0};
    double target{0};
    void tick(const md::Input &) override
    {
      if (step_ == 0) {start_turn(target); step_ = 1;} else {finish(true);}
    }
  };
  for (double target_deg : {3.0, -1.2, 0.7}) {
    Sim sim(md::se2(0, 0, 0));
    TurnOnly m(common(), nullptr);
    m.target = target_deg * kPi / 180;
    sim.run(m, 30.0);
    for (int i = 0; i < 100; ++i) {          // 멈춘 뒤 바퀴가 완전히 설 때까지
      sim.world.w += 0.1 * (0.0 - sim.world.w);
      sim.world.pose.th += sim.world.w * 0.01;
    }
    EXPECT_NEAR(sim.world.pose.th * 180 / kPi, target_deg, 0.4) << target_deg;
  }
}

TEST(Lidar, TeachKeepsReferenceScan)
{
  const auto t = teach();
  EXPECT_GE(t.lidar_scans, 12);                 // 1.5초 × 10 Hz
  EXPECT_GT(t.lidar_final.size(), 300u);
  EXPECT_LE(t.lidar_final.size(), 900u);
  Sim sim(md::se2(0, 0, 0));                    // 라이다가 없어도 가르치기는 됨
  sim.lidar_on = false;
  md::TeachMachine m(common(), teach_params(), sim.logger());
  sim.run(m);
  EXPECT_TRUE(m.ok()) << m.why();
  EXPECT_TRUE(m.result().lidar_final.empty());
  EXPECT_TRUE(sim.logged("라이다 스캔이 안 옴"));
}

TEST(Lidar, OutsideMeasureMatchesWhereRobotReallyStopped)
{
  // 가르친 로봇 자리 = (2 mm, −1 mm, 0.2°). 도킹 뒤 '실제 자세 − 가르친 자세' 를 라이다가 몇 mm 안으로 맞히는지
  const auto t = teach();
  for (double lat0 : {0.025, -0.03}) {
    Sim sim(md::se2(-t.s_start + 0.02, lat0, 1.5 * kPi / 180));
    md::DockMachine m(common(), dock_params(t), sim.logger());
    sim.run(m);
    ASSERT_TRUE(m.ok()) << m.why();
    const auto & r = m.all_results().at(0);
    ASSERT_TRUE(r.has_lidar) << r.lidar_why;
    EXPECT_TRUE(r.lidar_ok) << r.lidar_why;
    const md::SE2 taught = md::se2(0.002, -0.001, 0.2 * kPi / 180);
    const md::SE2 rel = md::se2_compose(md::se2_inv(taught), sim.world.pose);   // 가르친 자리 기준 실제 로봇
    EXPECT_NEAR(r.lidar_along_mm, rel.x * 1000, 3.0);
    EXPECT_NEAR(r.lidar_lat_mm, rel.y * 1000, 3.0);
    EXPECT_NEAR(r.lidar_yaw_deg, rel.th * 180 / kPi, 0.3);
    EXPECT_NEAR(r.along_mm, r.lidar_along_mm, 4.0);                              // 카메라와 라이다가 서로 맞음
    EXPECT_NEAR(r.lat_mm, r.lidar_lat_mm, 4.0);
    EXPECT_TRUE(sim.logged("🛰️ 라이다(바깥 측정)"));
  }
}

TEST(Lidar, CameraMovedIsCaughtByLidar)
{
  // 가르친 뒤 카메라(쐐기)가 2° 움직였다고 치면: 카메라는 '가르친 그림' 에 맞춰 엉뚱한 곳에 서고 ✅ 를 띄움.
  // 라이다는 실제로 선 자리를 맞히고, 카메라와의 차이(위치 또는 각도)로 '카메라가 움직였다' 를 알려 줌.
  // 움직인 방향에 따라 앞뒤(위아래로 기움)·각도(옆으로 돎)·옆(굴림)으로 나타남.
  const auto t = teach();
  const md::SE2 taught = md::se2(0.002, -0.001, 0.2 * kPi / 180);
  for (char ax : {'x', 'y', 'z'}) {
    Sim sim(md::se2(-t.s_start, 0.0, 0.0));
    sim.world.cq = md::q_mul(sim.world.cq, md::q_axis(ax, 2.0 * kPi / 180));   // 시뮬의 실제 카메라만 돌림
    md::DockMachine m(common(), dock_params(t), sim.logger());
    sim.run(m);
    ASSERT_FALSE(m.all_results().empty());
    const auto & r = m.all_results().at(0);
    ASSERT_TRUE(r.has_lidar && r.lidar_ok) << r.lidar_why;
    const md::SE2 rel = md::se2_compose(md::se2_inv(taught), sim.world.pose);
    EXPECT_NEAR(r.lidar_along_mm, rel.x * 1000, 1.5) << ax;     // 라이다 = 실제
    EXPECT_NEAR(r.lidar_lat_mm, rel.y * 1000, 1.5) << ax;
    EXPECT_NEAR(r.lidar_yaw_deg, rel.th * 180 / kPi, 0.2) << ax;
    const double pos_gap = std::hypot(r.along_mm - r.lidar_along_mm, r.lat_mm - r.lidar_lat_mm);
    const double yaw_gap = std::fabs(r.yaw_deg - r.lidar_yaw_deg);
    EXPECT_TRUE(pos_gap > 3.0 || yaw_gap > 0.8) << ax << " 위치 차이 " << pos_gap << " mm, 각도 차이 " << yaw_gap;
  }
}

// ---------- 천장 정렬을 우리 상태 머신으로 (D109) ----------
namespace
{
struct Track
{
  double max_turn{0}, moved{0};
};
}  // namespace

TEST(Align, AtStartDoesNotMove)
{
  // 12-15 실기: 가르치기 끝 = 시작점 위에서 Nav2 도킹 서버를 부르니 좌우로 빠르게 흔들다 실패 → 우리 정렬은 가까우면 안 움직임
  const auto t = teach();
  Sim sim(md::se2(-t.s_start + 0.002, -0.001, 0.2 * kPi / 180));     // 가르치기가 끝난 자리
  md::DockMachine m(common(), dock_params(t, 1, false), sim.logger());
  sim.run(m);
  ASSERT_TRUE(m.ok()) << m.why();
  EXPECT_TRUE(sim.logged("→ 그대로 (가까움)"));
  int moves = 0;
  for (const auto & l : sim.logs) {if (l.find("1/5 시작점에서") != std::string::npos) {++moves;}}
  EXPECT_EQ(moves, 1);
}

TEST(Align, FromOffGetsToStartThenDocks)
{
  const auto t = teach();
  struct Case {double along, lat, yaw_deg;};
  for (const Case c : {Case{-0.10, 0.15, 10.0}, Case{0.05, -0.12, -8.0}, Case{0.12, 0.0, 3.0}, Case{-0.15, 0.04, 0.0}}) {
    // along > 0 = 시작점보다 테이블 쪽 (뒤로 가야 함)
    const md::SE2 start = md::se2(-t.s_start + 0.002, -0.001, 0.2 * kPi / 180);
    Sim sim(md::se2_compose(start, md::se2(c.along, c.lat, c.yaw_deg * kPi / 180)));
    md::DockMachine m(common(), dock_params(t, 1, false), sim.logger());
    double max_turn = 0, th0 = sim.world.pose.th;
    // 정렬 중 가장 많이 돈 각 (180° 돌지 않고 뒤로 가는지)
    sim.under_x = -1e9;
    sim.under_th = th0;
    sim.run(m);
    max_turn = sim.worst_under * 180 / kPi;
    if (!m.ok()) {sim.dump();}
    ASSERT_TRUE(m.ok()) << m.why() << " along " << c.along << " lat " << c.lat;
    EXPECT_TRUE(sim.logged("1/5 시작점에서"));
    // 옆으로 가려고 크게 안 돎 (D109 시뮬: 천장 잡음을 쫓아 81° 돎). D112 부터 중간점 옆 고치기는 빠진 자리에서 중간점을
    // 향해 한 번 돎 (옆 8 cm 면 22°) → 한도 30°
    // (D120) 옆 12 cm 처럼 크면 서서 예전 '돌고 곧게' (빠진 자리에서 중간점 쪽으로 ~27°) → 처음 틀어진 각 + 30°
    EXPECT_LT(max_turn, std::fabs(c.yaw_deg) + 30.0) << "along " << c.along;
    const auto & r = m.all_results().at(0);
    EXPECT_LT(std::fabs(r.lat_mm), 5.0);
    EXPECT_LT(std::fabs(r.along_mm), 5.0);
  }
}

TEST(Align, CeilingHiddenFailsSafely)
{
  const auto t = teach();
  Sim sim(md::se2(-t.s_start, 0, 0));
  sim.world.mk[1].p[2] = -10.0;                                    // 천장 마커가 안 보임 (카메라 뒤로)
  md::DockMachine m(common(), dock_params(t, 1, false), sim.logger());
  sim.run(m);
  EXPECT_FALSE(m.ok());
  EXPECT_TRUE(sim.logged("천장 마커가 안 보임"));
  EXPECT_NEAR(sim.world.pose.x, -t.s_start, 1e-6);                // 안 움직임
}

// ---------------- D111: 빠르게 + 부드럽게, 마무리 방향, 카메라, 반복 계속 ----------------
TEST(Speed, FasterAndSmoothLikePinky)
{
  // 실기 설정(speed 0.03)으로 한 판: 예전(모두 3 cm/s)보다 빠르고, 최고 speed_far, 출발은 가속 0.15 m/s² 안
  const auto t = teach();
  auto run = [&](bool fast) {
      Sim sim(md::se2(-t.s_start + 0.03, 0.025, 2.0 * kPi / 180));
      md::Common c = common(0.03);
      if (!fast) {c.speed_far = c.speed_enter = 0.03; c.accel = 100.0; c.turn_max = 0.2;}
      md::DockMachine m(c, dock_params(t), sim.logger());
      sim.run(m);
      EXPECT_TRUE(m.ok()) << m.why();
      return std::make_pair(m.all_results().empty() ? 1e9 : m.all_results()[0].sec, sim.cmds);
    };
  const auto slow = run(false);
  const auto fast = run(true);
  std::printf("    한 판: 예전 %.1f 초 → 지금 %.1f 초\n", slow.first, fast.first);
  EXPECT_LT(fast.first, slow.first) << "빠르게 " << fast.first << " 초, 예전 " << slow.first << " 초";
  double vmax = 0, wmax = 0, worst_up = 0, worst_wup = 0;
  for (size_t i = 1; i < fast.second.size(); ++i) {
    const auto & a = fast.second[i - 1];
    const auto & b = fast.second[i];
    vmax = std::max(vmax, std::fabs(b[1]));
    wmax = std::max(wmax, std::fabs(b[2]));
    if (a[1] * b[1] > 0) {worst_up = std::max(worst_up, std::fabs(b[1]) - std::fabs(a[1]));}   // 같은 방향으로 빨라짐
    if (a[2] * b[2] > 0 && b[1] == 0.0) {worst_wup = std::max(worst_wup, std::fabs(b[2]) - std::fabs(a[2]));}
  }
  const md::Common dc = common(0.03);
  EXPECT_LE(vmax, dc.speed_far + 1e-9);
  EXPECT_GT(vmax, 0.9 * dc.speed_far);     // 멀리 가는 줄에선 실제로 빨라짐
  EXPECT_LE(wmax, dc.turn_max + 1e-9);
  EXPECT_LE(worst_up, dc.accel * 0.02 + 1e-9);   // 틱(0.02초)마다 가속 한도 넘게 안 올림
  EXPECT_LE(worst_wup, dc.turn_accel * 0.02 + 1e-9);
}

TEST(Speed, FastStillHitsTheSpot)
{
  // 빨라져도 자리 정확도는 그대로 (옆·각도 큰 시작 2가지)
  const auto t = teach();
  for (double lat0 : {0.035, -0.04}) {
    Sim sim(md::se2(-t.s_start, lat0, -1.5 * kPi / 180));
    md::DockMachine m(common(0.03), dock_params(t), sim.logger());
    sim.run(m);
    ASSERT_TRUE(m.ok()) << m.why();
    EXPECT_NEAR(sim.world.pose.x, 0.002, 0.005);
    EXPECT_NEAR(sim.world.pose.y, -0.001, 0.004);
    EXPECT_NEAR(sim.world.pose.th * 180 / kPi, 0.2, 0.6);
  }
}

TEST(FinalFix, FewMillimetresKeepsHeading)
{
  // 12-15 17:08 실기: 최종에서 몇 mm 앞뒤만 고치는데 3° 기울임 줄로 가서, 옆 4 mm 를 쫓아 몸만 돌고 멈춤 → +1.30°.
  // 기울임 0 이면 방향 그대로. (같은 시험을 3° 로 하면 크게 돎 = 원인 확인)
  struct Along : md::MachineBase
  {
    using md::MachineBase::MachineBase;
    int step_{0};
    double steer{0};
    void tick(const md::Input &) override
    {
      if (step_ == 0) {start_lane(md::se2(0.0, 0.0, 0.0), true, 0.0, 1.3, steer); step_ = 1;} else {finish(true);}
    }
  };
  auto turned = [](double steer) {
      Sim sim(md::se2(-0.008, 0.0045, 0.0));      // 8 mm 뒤·옆 4.5 mm·방향 0
      Along m(common(0.03), nullptr);
      m.steer = steer;
      sim.run(m, 10.0);
      return std::fabs(sim.world.pose.th) * 180 / kPi;
    };
  std::printf("    몇 mm 고치며 돈 각: 기울임 0 → %.2f°, 기울임 3° → %.2f°\n", turned(0.0), turned(3.0));
  EXPECT_LT(turned(0.0), 0.05);
  EXPECT_GT(turned(3.0), 0.3);                   // 예전 방식은 짧은 거리에서도 몸을 돎
}

TEST(Safety, CameraSlowsDownStopsWithReason)
{
  const auto t = teach();
  Sim sim(md::se2(-t.s_start, 0.0, 0.0));
  sim.cam_hz = 15.0;
  sim.cam_drop_after_s = 0.15;                   // 중간점 가는 길에 카메라가 느려짐
  md::DockMachine m(common(0.03), dock_params(t), sim.logger());
  sim.run(m);
  EXPECT_FALSE(m.ok());
  EXPECT_TRUE(sim.logged("📷 아래 카메라 영상이")) << m.why();
  EXPECT_NEAR(sim.cmds.back()[1], 0.0, 1e-12);   // 바퀴 0
  ASSERT_EQ(m.all_results().size(), 1u);         // 그 판은 실패로 기록됨
  EXPECT_FALSE(m.all_results()[0].ok);
}

TEST(Repeat, OutOfToleranceIsRecordedAndContinues)
{
  const auto t = teach();
  for (bool keep : {true, false}) {
    Sim sim(md::se2(-t.s_start, 0.0, 0.0));
    auto p = dock_params(t, 3);
    p.tol_yaw_deg = 0.001;                       // 일부러 모든 판이 '목표 밖'
    p.keep_going = keep;
    md::DockMachine m(common(0.03), p, sim.logger());
    sim.run(m, 900.0);
    EXPECT_FALSE(m.ok());
    EXPECT_EQ(m.all_results().size(), keep ? 3u : 1u);
    for (const auto & r : m.all_results()) {EXPECT_TRUE(r.has_final);}
    EXPECT_EQ(sim.logged("다음 판 계속"), keep);
    if (keep) {EXPECT_TRUE(sim.logged("목표 안 0판"));}
  }
}

TEST(MidFix, SideIsFixedInOneGo)
{
  // D112 (핑키 go_to): 중간점에서 옆이 크게 틀려도 한 번 빠졌다 오면 끝 (17:40 실기: +45.9 → +6.3 → +3.2 mm, 3번 잼)
  const auto t = teach();
  for (double lat0 : {0.05, -0.08, 0.012}) {
    Sim sim(md::se2(-t.s_start, lat0, 0.0));
    md::DockMachine m(common(0.03), dock_params(t), sim.logger());
    sim.run(m);
    ASSERT_TRUE(m.ok()) << m.why();
    int n = 0;
    for (const auto & l : sim.logs) {if (l.find("3/5 중간점 재기") != std::string::npos) {++n;}}
    EXPECT_LE(n, 2) << "옆 " << lat0;
    EXPECT_LE(m.all_results()[0].mid_fixes, 1) << "옆 " << lat0;
    EXPECT_LT(std::fabs(m.all_results()[0].lat_mm), 3.0);
  }
}

// ---------------- D113: 회전 보정 (바퀴 회전이 실제와 다름) ----------------
namespace
{
int mid_measures(const Sim & sim)
{
  int n = 0;
  for (const auto & l : sim.logs) {if (l.find("3/5 중간점 재기") != std::string::npos) {++n;}}
  return n;
}
}  // namespace

TEST(YawScale, WrongRotationMakesSideFixOvershootLikeRealRobot)
{
  // 12-15 17:48 실기 재현: 실제 회전이 odom 의 1.45배면 옆 고치기가 매번 반대로 넘어감 (+46 → −13 → +7 → −3 mm)
  const auto t = teach();
  Sim sim(md::se2(-t.s_start, 0.045, 0.0));
  sim.yaw_true = 1.45;
  sim.wheel_odom = true;
  md::DockMachine m(common(0.03), dock_params(t), sim.logger());
  sim.run(m);
  std::vector<double> lats;
  for (const auto & l : sim.logs) {
    const auto i = l.find("옆 ");
    if (l.find("3/5 중간점 재기") != std::string::npos && i != std::string::npos) {lats.push_back(std::stod(l.substr(i + 4)));}
  }
  std::printf("    1.45배 회전, 보정 없음 — 중간점 옆 mm:");
  for (double v : lats) {std::printf(" %+.1f", v);}
  std::printf("\n");
  ASSERT_GE(lats.size(), 3u);
  EXPECT_LT(lats[0] * lats[1], 0.0) << "첫 고치기가 반대로 넘어가야 함";
}

TEST(YawScale, CalibrationMeasuresRatioAndThenFixesInOneGo)
{
  const auto t = teach();
  for (double truth : {1.45, 0.8, 1.01}) {
    Sim sim(md::se2(-t.s_start, 0.045, 0.0));
    sim.yaw_true = truth;
    sim.wheel_odom = true;
    auto p = dock_params(t);
    p.calib_turn_deg = 10.0;
    md::DockMachine m(common(0.03), p, sim.logger());
    sim.run(m);
    if (!m.ok()) {sim.dump();}
    ASSERT_TRUE(m.ok()) << m.why();
    ASSERT_TRUE(m.calib_result().has_value()) << truth;
    std::printf("    실제 %.2f배 → 잰 값 ×%.3f, 중간점 재기 %d번\n", truth, *m.calib_result(), mid_measures(sim));
    EXPECT_NEAR(*m.calib_result(), truth, 0.03) << truth;
    EXPECT_EQ(m.calib_samples().size(), 4u);
    EXPECT_LE(m.all_results()[0].mid_fixes, 1) << truth;     // 보정 뒤 옆 고치기 한 번
    EXPECT_LT(std::fabs(m.all_results()[0].lat_mm), 3.0);
  }
}

TEST(YawScale, GivenScaleFixesSideInOneGo)
{
  const auto t = teach();
  for (double lat0 : {0.045, -0.07}) {
    Sim sim(md::se2(-t.s_start, lat0, 0.0));
    sim.yaw_true = 1.45;
    sim.wheel_odom = true;
    md::Common c = common(0.03);
    c.yaw_scale = 1.45;
    md::DockMachine m(c, dock_params(t), sim.logger());
    sim.run(m);
    ASSERT_TRUE(m.ok()) << m.why();
    EXPECT_LE(mid_measures(sim), 2) << lat0;
    EXPECT_LE(m.all_results()[0].mid_fixes, 1) << lat0;
    EXPECT_NEAR(sim.world.pose.th * 180 / kPi, 0.2, 0.6);
  }
}

// ---------------- D114: 늦게 오는 사진 ----------------
// 사진 늦음만으로는 실기처럼 넘어가지 않음 (가짜 로봇: 0.7초 늦어도 +30 → +0 mm, 1초여도 천장 2번) → 원인 아님.
// 그래도 '멈춘 뒤 찍은 사진만' 세고, 늦으면 로그로 알림 (영상 전달이 막히는 걸 바로 보게)
TEST(LateImages, CaptureTimeFixesItAndSaysSo)
{
  const auto t = teach();
  for (double lat0 : {0.03, -0.05}) {
    Sim sim(md::se2(-t.s_start, lat0, 0.0));
    sim.img_delay = 0.7;
    sim.stamp = true;
    md::DockMachine m(common(0.03), dock_params(t), sim.logger());
    sim.run(m);
    ASSERT_TRUE(m.ok()) << m.why();
    EXPECT_LE(mid_measures(sim), 2) << lat0;
    EXPECT_LE(m.all_results()[0].mid_fixes, 1) << lat0;
    EXPECT_TRUE(sim.logged("📷 사진이 0.70초 늦게 옴"));
    int n = 0;
    for (const auto & l : sim.logs) {if (l.find("📷") != std::string::npos) {++n;}}
    EXPECT_EQ(n, 1);                             // 같은 늦음은 한 번만
  }
}

// ---------------- D114: 마커 방향 치우침 (보는 자리마다 다름) ----------------
TEST(HeadingBias, FlipsLikeRealRobotWithMarkerHeading)
{
  // 실기 18:11: 천장 앞뒤 −11.3 → +9.9 → −10.4 → +10.3 cm, 중간점 옆 +25.5 → −17.4 → +13.3 → −3.9 mm.
  // 마커 방향이 자리마다 1~2° 다르게 나오면 (마커까지 거리 × 방향 오차) 만큼 자리가 튐
  const auto t = teach();
  int total = 0;
  for (int seed = 0; seed < 6; ++seed) {
    Sim sim(md::se2(-t.s_start + 0.05, 0.03, 0.0));
    sim.world.bias_sd[0] = 0.6 * kPi / 180;
    sim.world.bias_sd[1] = 1.5 * kPi / 180;
    sim.world.brng.seed(100 + seed);
    auto p = dock_params(t, 1, false);
    p.heading_hold = false;
    md::DockMachine m(common(0.03), p, sim.logger());
    sim.run(m);
    total += mid_measures(sim);
    for (const auto & l : sim.logs) {if (l.find("1/5 시작점") != std::string::npos) {++total;}}
  }
  std::printf("    방향 치우침, 마커 방향 그대로 — 6판 재기 합 %d번\n", total);
}

TEST(HeadingBias, HoldingHeadingMeasuresPositionOnly)
{
  // 핑키 corridor.match 의 phi_fixed: 방향은 처음 잰 값들의 평균으로 고정, 위치만 마커 위치로 → 안 튐
  const auto t = teach();
  int total = 0, worst = 0;
  for (int seed = 0; seed < 6; ++seed) {
    Sim sim(md::se2(-t.s_start + 0.05, 0.03, 0.0));
    sim.world.bias_sd[0] = 0.6 * kPi / 180;
    sim.world.bias_sd[1] = 1.5 * kPi / 180;
    sim.world.brng.seed(100 + seed);
    md::DockMachine m(common(0.03), dock_params(t, 1, false), sim.logger());
    sim.run(m);
    // 판정(✅/⚠️)은 마커로 잰 값이라 치우침이 섞임 → 실제로 선 자리로 봄
    ASSERT_EQ(m.all_results().size(), 1u);
    EXPECT_TRUE(m.all_results()[0].has_final) << m.why() << " seed " << seed;
    int n = mid_measures(sim);
    for (const auto & l : sim.logs) {if (l.find("1/5 시작점") != std::string::npos) {++n;}}
    total += n;
    worst = std::max(worst, n);
    EXPECT_LT(std::fabs(sim.world.pose.y + 0.001), 0.006) << seed;
    // 최종 방향은 (가까운) 마커 방향으로 맞춤 → 그 자리 치우침(0.6° 표준편차)이 그대로 남음: 3배까지
    EXPECT_LT(std::fabs(sim.world.pose.th * 180 / kPi - 0.2), 1.8) << seed;
  }
  std::printf("    방향 고정 — 6판 재기 합 %d번 (가장 많은 판 %d번)\n", total, worst);
  EXPECT_LE(worst, 5);
}


TEST(LateImages, WaitsLongerWhenCameraIsLate)
{
  // 12-15 19:00 실기: 사진이 0.90~1.14초 늦음 → 찍은 시각으로 거르면 3초 한도에 장수가 모자라 실패했음. 늦은 만큼 더 기다림
  const auto t = teach();
  for (double delay : {0.9, 1.4}) {
    Sim sim(md::se2(-t.s_start, 0.02, 0.0));
    sim.img_delay = delay;
    sim.stamp = true;
    md::DockMachine m(common(0.03), dock_params(t, 1, false), sim.logger());
    sim.run(m);
    if (!m.ok()) {sim.dump();}
    ASSERT_TRUE(m.ok()) << m.why() << " delay " << delay;
    EXPECT_FALSE(sim.logged("안 보임")) << delay;
  }
}


TEST(Entry, NoWiggleAndNoBigTiltWithMarkerHeadingBias)
{
  // 12-15 19:29 실기: 들어가며 바퀴가 좌우로 번갈아 움찔('앙탈'), 끝에서 +3.1~4.1° 틀어져 다시 나감 (3판).
  // 마커 방향이 보는 자리마다 흔들려도: 위치만 따라가고(방향 고정) 회전 변화 제한 → 회전 방향이 거의 안 바뀜, 다시 나가지 않음
  const auto t = teach();
  int flips_total = 0, retreats = 0;
  for (int seed = 0; seed < 6; ++seed) {
    Sim sim(md::se2(-t.s_start, 0.02, 0.0));
    sim.world.bias_sd[0] = 0.8 * kPi / 180;
    sim.world.brng.seed(300 + seed);
    md::DockMachine m(common(0.03), dock_params(t), sim.logger());
    sim.run(m);
    ASSERT_EQ(m.all_results().size(), 1u);
    if (sim.logged("↩️")) {++retreats;}
    int flips = 0;
    double last = 0;
    for (const auto & c : sim.cmds) {                 // 앞으로 가는 동안 회전 방향이 바뀐 횟수
      if (c[1] > 0.005 && std::fabs(c[2]) > 0.01) {
        if (last * c[2] < 0) {++flips;}
        last = c[2];
      }
    }
    flips_total += flips;
  }
  std::printf("    마커 방향 흔들림 0.8° — 6판 회전 방향 바뀜 %d번, 다시 나감 %d판\n", flips_total, retreats);
  EXPECT_EQ(retreats, 0);
  EXPECT_LE(flips_total, 24);
}

// ---------------- D119: 한쪽 바퀴만 도는 휘청거림 없음, 천장 앞뒤는 안 맞춤 ----------------
TEST(Wheels, BothWheelsRollSameWayWhileDriving)
{
  // 19:43 실기 (사용자): 느릴 때 크게 꺾으면 안쪽 바퀴가 서거나 거꾸로 → 한쪽 바퀴를 축으로 휘청. 최소 회전 반경 0.5 m
  const auto t = teach();
  for (double lat0 : {0.03, -0.04}) {
    Sim sim(md::se2(-t.s_start, lat0, 2.0 * kPi / 180));
    md::DockMachine m(common(0.03), dock_params(t), sim.logger());
    sim.run(m);
    ASSERT_TRUE(m.ok()) << m.why();
    const double half_track = 0.2;                 // 바퀴 사이 반 (넉넉히)
    for (const auto & c : sim.cmds) {
      if (std::fabs(c[1]) > 1e-9) {               // 가는 중 (제자리 회전은 따로)
        const double inner = std::fabs(c[1]) - std::fabs(c[2]) * half_track;
        EXPECT_GT(inner, 0.0) << "v " << c[1] << " w " << c[2];
      }
    }
  }
}

TEST(Align, FarAlongStartStillDocksWithoutCeilingAlongMoves)
{
  // 19:46 실기: 천장 앞뒤가 −7.6 → +7.5 → −8.1 → +14.7 cm 로 왔다 갔다 하다 3번 실패. 이제 천장은 방향(·큰 옆)만,
  // 앞뒤는 중간점까지 가는 줄이 맞춤 → 50 cm 뒤에서 시작해도 실패 없이
  const auto t = teach();
  for (double along : {-0.50, 0.10}) {
    const md::SE2 start = md::se2(-t.s_start + 0.002, -0.001, 0.2 * kPi / 180);
    Sim sim(md::se2_compose(start, md::se2(along, 0.02, 1.0 * kPi / 180)));
    md::DockMachine m(common(0.03), dock_params(t, 1, false), sim.logger());
    sim.run(m);
    ASSERT_TRUE(m.ok()) << m.why() << " along " << along;
    int n = 0;
    for (const auto & l : sim.logs) {if (l.find("1/5 시작점에서") != std::string::npos) {++n;}}
    EXPECT_EQ(n, 1) << along;                        // 앞뒤만 틀리면 천장에서 안 움직임
  }
}


// ---------------- D120: 보이면 그대로 들어가기 + 시작점 줄 치우침 학습 ----------------
TEST(LiveApproach, StillWorksWhenChosen)
{
  // D120 방식 (보이면 안 서고, 옆이 크면 서서 고침) — D121 부터 기본은 smooth_approach. 고른 경우 끝까지 되는지만
  const auto t = teach();
  Sim sim(md::se2(-t.s_start, 0.0, 0.0));
  sim.s_start_for_align = t.s_start;
  sim.world.mk[1].p[1] += 0.027;
  auto p = dock_params(t, 3, false);
  p.live_approach = true;
  md::DockMachine m(common(0.03), p, sim.logger());
  sim.run(m, 900.0);
  ASSERT_TRUE(m.ok()) << m.why();
  ASSERT_EQ(m.all_results().size(), 3u);
  EXPECT_TRUE(m.bias_result().has_value());
}

TEST(LiveApproach, BigSideErrorStopsAndFixesOldWay)
{
  const auto t = teach();
  Sim sim(md::se2(-t.s_start, 0.0, 0.0));
  sim.s_start_for_align = t.s_start;
  sim.world.mk[1].p[1] += 0.03;
  auto p = dock_params(t, 1, false);
  p.live_approach = true;
  p.live_max_lat = 0.002;                            // 보일 때 옆이 한도를 넘으면 → 서서 예전 중간점 고치기
  md::DockMachine m(common(0.03), p, sim.logger());
  sim.run(m);
  ASSERT_TRUE(m.ok()) << m.why();
  EXPECT_TRUE(sim.logged("서서 고침"));
  EXPECT_LT(std::fabs(m.all_results()[0].lat_mm), 5.0);
}


// ---------------- D121: 시작점부터 최종까지 한 번에 (멈춤·제자리 회전·후진 없음) ----------------
namespace
{
struct Motion
{
  int stops{0}, pivots{0}, reverses{0};
};
// 시작점 재기 뒤 ~ 최종 재기 전: 가다 멈춤·제자리 회전·후진 수
Motion motion_between(const Sim & sim, double t0, double t1)
{
  Motion m;
  bool moving = false;
  for (const auto & c : sim.cmds) {
    if (c[0] < t0 || c[0] > t1) {continue;}
    if (c[1] < -1e-9) {++m.reverses;}
    if (std::fabs(c[1]) < 1e-9 && std::fabs(c[2]) > 1e-9) {++m.pivots;}
    const bool mv = std::fabs(c[1]) > 1e-9;
    if (moving && !mv) {++m.stops;}
    moving = mv;
  }
  return m;
}
}  // namespace

TEST(Smooth, OneContinuousMotionFromStartToFinal)
{
  // 사용자 (12-15 20:13): 휘청(제자리 회전)·단계 사이 뚝 멈춤·후진이 시연에 안 됨. 옆은 ±3 cm 이상 괜찮고 각도 ±1°.
  const auto t = teach();
  for (double lat0 : {0.0, 0.04, -0.05}) {
    for (double yaw0 : {0.0, 4.0}) {
      Sim sim(md::se2(-t.s_start, lat0, yaw0 * kPi / 180));
      auto p = dock_params(t, 1, false);
      p.smooth_approach = true;
      p.tol_xy = 0.03;
      md::DockMachine m(common(0.03), p, sim.logger());
      sim.run(m);
      if (!m.ok()) {sim.dump();}
      ASSERT_TRUE(m.ok()) << m.why() << " lat0 " << lat0 << " yaw0 " << yaw0;
      // 움직이기 시작한 때 ~ 처음 멈춘 때 = 한 번의 움직임
      double t0 = -1, t1 = -1;
      for (const auto & c : sim.cmds) {
        if (t0 < 0 && std::fabs(c[1]) > 1e-9) {t0 = c[0];}
        if (t0 >= 0 && std::fabs(c[1]) < 1e-9 && std::fabs(c[2]) < 1e-9) {t1 = c[0]; break;}
      }
      const auto mo = motion_between(sim, t0, t1);
      EXPECT_EQ(mo.reverses, 0) << lat0 << " " << yaw0;
      EXPECT_EQ(mo.pivots, 0) << lat0 << " " << yaw0;
      EXPECT_FALSE(sim.logged("↩️")) << lat0 << " " << yaw0;   // 처음부터 다시 안 함
      EXPECT_LT(std::fabs(sim.world.pose.th * 180 / kPi - 0.2), 1.0) << lat0 << " " << yaw0;   // 각도 ±1°
      EXPECT_LT(std::fabs(sim.world.pose.y + 0.001), 0.03) << lat0 << " " << yaw0;            // 옆 ±3 cm
      std::printf("    시작 옆 %+.0f mm·%+.0f° → %.0f초, 실제 옆 %+.1f mm·각도 %+.2f°\n", lat0 * 1000, yaw0,
        m.all_results()[0].sec, (sim.world.pose.y + 0.001) * 1000, sim.world.pose.th * 180 / kPi - 0.2);
    }
  }
}


// ---------------- D122: 속도 줄일 때 뚝 없음 + 최종 옆 치우침 학습 ----------------
TEST(Smooth, NoJoltWhenSlowingAndLearnsSideBias)
{
  // 20:25 실기: id10 이 보일 즈음 최고 속도 0.15 → 0.075 가 한 틱에 적용돼 '뚝'. 최종 옆이 판마다 +27~29 mm (천장 줄 어긋남)
  const auto t = teach();
  Sim sim(md::se2(-t.s_start, 0.0, 0.0));
  sim.s_start_for_align = t.s_start;
  sim.world.mk[1].p[1] += 0.027;                     // 천장 줄이 2.7 cm 어긋남
  auto p = dock_params(t, 8, false);
  p.smooth_approach = true;
  p.tol_xy = 0.03;
  const md::Common c = common(0.03);
  md::DockMachine m(c, p, sim.logger());
  sim.run(m, 1800.0);
  ASSERT_TRUE(m.ok()) << m.why();
  double worst = 0;
  for (size_t i = 1; i < sim.cmds.size(); ++i) {
    const double a = std::fabs(sim.cmds[i - 1][1]), b = std::fabs(sim.cmds[i][1]);
    if (sim.cmds[i][1] > 0.02 && a > 0.02 && sim.cmds[i - 1][1] * sim.cmds[i][1] > 0 && a - b > worst) {   // 앞으로 들어갈 때
      worst = a - b;
      if (worst > 0.003) {std::printf("      t %.2f v %.4f → %.4f\n", sim.cmds[i][0], sim.cmds[i - 1][1], sim.cmds[i][1]);}
    }
  }
  EXPECT_LE(worst, c.accel * 0.02 + 1e-9) << "한 틱에 " << worst * 1000 << " mm/s 줄어듦";
  ASSERT_TRUE(m.bias_result().has_value());
  std::printf("    판별 최종 옆 mm:");
  for (const auto & r : m.all_results()) {std::printf(" %+.1f", r.lat_mm);}
  std::printf(" / 배운 치우침 %+.1f mm, 한 틱 최대 감속 %.1f mm/s\n", *m.bias_result() * 1000, worst * 1000);
  EXPECT_NEAR(std::fabs(*m.bias_result()), 0.027, 0.012);   // 천장 줄 어긋남(2.7 cm)을 배움
  for (const auto & r : m.all_results()) {EXPECT_LT(std::fabs(r.lat_mm), 30.0);}
}


// ---------------- D127: Nav2 가 시작점에서 멀리 내려 줘도 (먼저 시작점으로 → 한 번에 들어가기) ----------------
namespace
{
struct StageCase {double ahead, lat, yaw_deg;};
// 시작점(가르친 자리) 기준: ahead + = 테이블 쪽(앞), lat + = 왼쪽
md::DockMachine * run_stage(Sim & sim, const md::TeachResult &, md::DockParams & p, std::unique_ptr<md::DockMachine> & hold)
{
  p.smooth_approach = true;
  p.tol_xy = 0.03;
  hold = std::make_unique<md::DockMachine>(common(0.03), p, sim.logger());
  sim.run(*hold, 600.0);
  return hold.get();
}
}  // namespace

TEST(Stage, FarFromStartStillDocks)
{
  // 12-16 실기: go_area(Nav2) 도착 자리가 시작점에서 −71.9 cm·옆 −11.8 cm·−6.0° → '최종에서 id10 안 보임',
  //             +51.5 cm(시작점보다 테이블 쪽)·옆 +19.1 cm·+4.3° → '중간점 근처에서 id10 안 잡힘'
  const auto t = teach();
  for (const StageCase c : {StageCase{-0.719, -0.118, -6.0}, StageCase{0.515, 0.191, 4.3}, StageCase{0.20, -0.12, 0.0},
         StageCase{-0.40, 0.15, 8.0}}) {
    Sim sim(md::se2(-t.s_start + c.ahead, c.lat, c.yaw_deg * kPi / 180));
    auto p = dock_params(t, 1, false);
    std::unique_ptr<md::DockMachine> hold;
    auto * m = run_stage(sim, t, p, hold);
    if (!m->ok()) {sim.dump();}
    ASSERT_TRUE(m->ok()) << m->why() << " ahead " << c.ahead << " lat " << c.lat;
    EXPECT_TRUE(sim.logged("먼저 시작점으로")) << c.ahead;
    EXPECT_LT(std::fabs(sim.world.pose.th * 180 / kPi - 0.2), 1.0) << c.ahead;   // 각도 ±1°
    EXPECT_LT(std::fabs(sim.world.pose.y + 0.001), 0.03) << c.ahead;            // 옆 ±3 cm
    std::printf("    시작점에서 %+.0f cm·옆 %+.0f cm·%+.1f° → %.0f초, 실제 옆 %+.1f mm·각도 %+.2f°\n", c.ahead * 100, c.lat * 100,
      c.yaw_deg, m->all_results()[0].sec, (sim.world.pose.y + 0.001) * 1000, sim.world.pose.th * 180 / kPi - 0.2);
  }
}

TEST(Stage, AheadOfStartBacksOutStraightBeforeTurning)
{
  // 시작점보다 테이블 쪽이면 테이블 밑일 수 있음 → 몸 방향 그대로 똑바로 뒤로 빠진 뒤에만 돎 (테이블 근처에서 제자리 회전 금지)
  const auto t = teach();
  Sim sim(md::se2(-t.s_start + 0.515, 0.191, 4.3 * kPi / 180));
  auto p = dock_params(t, 1, false);
  std::unique_ptr<md::DockMachine> hold;
  auto * m = run_stage(sim, t, p, hold);
  ASSERT_TRUE(m->ok()) << m->why();
  // 처음 돌기(제자리, |v|<1 mm/s·|w|>0.05) 전에 이미 시작점 뒤에 있었어야 함
  for (size_t i = 0; i < sim.cmds.size(); ++i) {
    if (std::fabs(sim.cmds[i][1]) < 0.001 && std::fabs(sim.cmds[i][2]) > 0.05) {
      double x_at = 0;
      for (const auto & h : sim.true_hist) {if (h.first <= sim.cmds[i][0]) {x_at = h.second.x;}}
      EXPECT_LT(x_at, -t.s_start + 0.01) << "시작점보다 앞에서 제자리 회전 (t " << sim.cmds[i][0] << ")";
      break;
    }
  }
}

TEST(Stage, NearStartKeepsOneContinuousMotion)
{
  // 평소(시작점 근처, 옆 4 cm·4°)엔 먼저 가기 없이 예전처럼 한 번에 (D121 그대로)
  const auto t = teach();
  Sim sim(md::se2(-t.s_start, 0.04, 4.0 * kPi / 180));
  auto p = dock_params(t, 1, false);
  std::unique_ptr<md::DockMachine> hold;
  auto * m = run_stage(sim, t, p, hold);
  ASSERT_TRUE(m->ok()) << m->why();
  EXPECT_FALSE(sim.logged("먼저 시작점으로"));
}

TEST(Stage, TooFarGivesUp)
{
  // 1.5 m 넘게 떨어지면 도킹으로 메우지 않고 실패 (Nav2 다시 보내기는 위쪽 go_area 몫)
  const auto t = teach();
  Sim sim(md::se2(-t.s_start - 1.6, 0.0, 0.0));
  auto p = dock_params(t, 1, false);
  std::unique_ptr<md::DockMachine> hold;
  auto * m = run_stage(sim, t, p, hold);
  EXPECT_FALSE(m->ok());
  EXPECT_TRUE(sim.logged("시작점에서 너무 멂"));
}

TEST(Stage, StopAtStartEndsAtTaughtStart)
{
  // go_area 자리 저장용 (D127): 테이블 쪽·옆으로 벗어난 데서 시작점까지만 가서 섬 → 그 자리를 save_area 로 저장
  const auto t = teach();
  for (const StageCase c : {StageCase{0.66, 0.05, 2.0}, StageCase{-0.01, 0.287, 10.4}}) {
    Sim sim(md::se2(-t.s_start + c.ahead, c.lat, c.yaw_deg * kPi / 180));
    auto p = dock_params(t, 1, false);
    p.stop_at_start = true;
    std::unique_ptr<md::DockMachine> hold;
    auto * m = run_stage(sim, t, p, hold);
    if (!m->ok()) {sim.dump();}
    ASSERT_TRUE(m->ok()) << m->why();
    EXPECT_TRUE(sim.logged("시작점에 섬"));
    EXPECT_LT(std::hypot(sim.world.pose.x + t.s_start, sim.world.pose.y), 0.06) << c.ahead;   // 시작점 6 cm 안
    EXPECT_LT(std::fabs(sim.world.pose.th * 180 / kPi), 1.5) << c.ahead;
    std::printf("    시작점까지만: %+.0f cm·옆 %+.0f cm → 시작점에서 %.1f cm·%+.2f°\n", c.ahead * 100, c.lat * 100,
      100 * std::hypot(sim.world.pose.x + t.s_start, sim.world.pose.y), sim.world.pose.th * 180 / kPi);
  }
}

TEST(Stage, StopAtStartFromFinalBacksStraightAlongId10Line)
{
  // 사용자 (12-16 13:34): 최종 자리(id10 보임)에서 똑바로 뒤로 빼 천장 id0 이 보이는 시작점까지 → 거기를 assembly 로 저장
  const auto t = teach();
  Sim sim(md::se2(0.004, -0.003, 0.4 * kPi / 180));     // 도킹 끝난 자리
  auto p = dock_params(t, 1, false);
  p.stop_at_start = true;
  std::unique_ptr<md::DockMachine> hold;
  auto * m = run_stage(sim, t, p, hold);
  if (!m->ok()) {sim.dump();}
  ASSERT_TRUE(m->ok()) << m->why();
  EXPECT_TRUE(sim.logged("이 줄 따라 똑바로"));
  EXPECT_TRUE(sim.logged("시작점에 섬"));
  EXPECT_FALSE(sim.logged("먼저 시작점으로"));            // 천장 돌아가기 없이 id10 줄로만
  const auto mo = motion_between(sim, 0.0, 1e9);
  EXPECT_EQ(mo.pivots, 0);                                 // 제자리 회전 없음
  EXPECT_LT(std::hypot(sim.world.pose.x + t.s_start, sim.world.pose.y), 0.02);
  std::printf("    최종 → 시작점: %.1f cm 차이·%+.2f°\n", 100 * std::hypot(sim.world.pose.x + t.s_start, sim.world.pose.y),
    sim.world.pose.th * 180 / kPi);
}
