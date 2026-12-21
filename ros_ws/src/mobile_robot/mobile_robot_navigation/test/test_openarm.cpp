// 오픈암 도킹 판단 시험 (ROS 없음). 마지막 시험 = 가짜 로봇이 실제 길 파일(test/data/openarm_route.txt) 로 끝까지 도킹.
#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <unordered_map>

#include "mobile_robot_navigation/openarm.hpp"

using namespace openarm;

namespace {

Pts room() {  // 3 × 2 m 방 + 가운데 기둥
  Pts P;
  for (double s = 0; s < 3.0; s += 0.01) {
    P.push_back({s, 0});
    P.push_back({s, 2});
  }
  for (double t = 0; t < 2.0; t += 0.01) {
    P.push_back({0, t});
    P.push_back({3, t});
  }
  for (int i = 0; i < 30; ++i) P.push_back({1.5, 0.8 + 0.01 * i});
  return P;
}

Pts seen_from(const Pts& P, const Pose& pose) {
  Pts L = apply_pose(inverse(pose), P);
  Pts o;
  for (auto& q : L)
    if (std::hypot(q[0], q[1]) < 3.0) o.push_back(q);
  return o;
}

Leg line_leg(const char* n, double ax, double ay, double bx, double by, bool gate, bool fin) {
  Leg L;
  L.name = n;
  const int k = static_cast<int>(std::hypot(bx - ax, by - ay) / 0.02);
  for (int i = 0; i <= k; ++i) L.path.push_back({ax + (bx - ax) * i / k, ay + (by - ay) * i / k});
  L.gate = gate;
  L.final = fin;
  return L;
}

std::string data(const char* f) { return std::string(TEST_DATA_DIR) + "/" + f; }

}  // namespace

TEST(Openarm, ComposeInverse) {
  Pose a{0.3, -0.2, 0.7};
  Pose b = compose(a, inverse(a));
  EXPECT_NEAR(b.x, 0, 1e-12);
  EXPECT_NEAR(b.y, 0, 1e-12);
  EXPECT_NEAR(b.th, 0, 1e-12);
}

TEST(Openarm, IcpRecoversOffset) {
  Pts P = room();
  MapRef M(P);
  Pose truth{1.0, 0.6, 10 * M_PI / 180};
  IcpRes r = locate(seen_from(P, truth), M, {1.04, 0.57, 12 * M_PI / 180});
  ASSERT_TRUE(r.valid);
  EXPECT_GT(r.inlier, 0.9);
  Pose e = compose(inverse(truth), r.pose);
  EXPECT_LT(std::abs(e.x), 0.005);
  EXPECT_LT(std::abs(e.y), 0.005);
  EXPECT_LT(std::abs(e.th), 0.2 * M_PI / 180);
}

TEST(Openarm, CoarseFindsFarStart) {
  Pts P = room();
  MapRef M(P);
  Pose truth{0.8, 0.5, 5 * M_PI / 180};
  auto [g, sc] = coarse(seen_from(P, truth), M, {1.0, 0.7, -8 * M_PI / 180});
  EXPECT_GT(sc, 0.8);
  EXPECT_LT(std::hypot(g.x - truth.x, g.y - truth.y), 0.06);
  EXPECT_LT(std::abs(g.th - truth.th), 3 * M_PI / 180);
}

TEST(Openarm, ScanMaskRemovesRearPosts) {
  std::vector<float> r(720, 2.0f);
  const double inc = 2 * M_PI / 720;
  for (double deg : {-157.0, 160.0}) {  // 로봇 기준 각 = 라이다 각 + pi
    int i = static_cast<int>(std::lround((deg * M_PI / 180 - M_PI + M_PI) / inc)) % 720;
    if (i < 0) i += 720;
    r[i] = 0.78f;
  }
  Pts p = scan_pts(-M_PI, inc, r, M_PI, 0.0, 0.15, 5.0);
  for (auto& q : p) EXPECT_GT(std::hypot(q[0], q[1]), 1.0);
}

TEST(Openarm, MarkerYawMatchesPythonModel) {
  // 최종 30장 첫 장 id2 모서리 (12-16 19:51) → 파이썬 모델과 같은 −89.0° 근처
  std::array<P2, 4> c{{{555.33, 667.05}, {506.58, 666.29}, {513.45, 625.23}, {559.53, 625.47}}};
  EXPECT_NEAR(marker_yaw(c, CamModel{}) * 180 / M_PI, -89.0, 0.6);
}

TEST(Openarm, MarkerHeadingFusion) {
  // 라이다가 2° 틀려도 마커(기준값 있음) 8장이 방향을 끌어옴
  Route R;
  R.map = room();
  R.final_pose = {2.3, 1.3, 0};
  R.fpts = seen_from(R.map, R.final_pose);
  R.start = {0.6, 1.3, 0};
  R.legs = {line_leg("D", 0.6, 1.3, 2.3, 1.3, true, true)};
  Params p;
  Docker D(R, p, [](const std::string&, const std::string&) {});
  D.marker_ref["D:2"] = 0.5;  // 마커 방향 + 로봇 방향 = 0.5 rad
  Pose truth{0.6, 1.3, 0.0};
  for (int k = 0; k < 60 && D.state() != St::Drive && !D.done(); ++k) {
    Pts s = seen_from(R.map, truth);
    if (k > 0) D.add_marker(0.1 * k, 2, 0.5 - truth.th);  // 진짜 방향과 맞는 마커
    D.step(0.1 * k, truth, &s);
  }
  // 시작(StartFix) → Turn → Fix(D) 에서 마커 반영, 관문 통과해 Drive
  EXPECT_EQ(D.state(), St::Drive) << D.text();
  EXPECT_NEAR(D.pose_m(truth).th, 0.0, 0.3 * M_PI / 180);
}

TEST(Openarm, PocketWallsOffset) {
  // 왼 0.65·오 0.73 벽 (앞 0~1 m) → 어긋남 −0.04
  Pts p;
  for (double x = 0; x < 1.0; x += 0.01) {
    p.push_back({x, 0.65});
    p.push_back({x, -0.73});
  }
  const Walls w = pocket_walls(p, -0.3, 0.9);
  ASSERT_TRUE(w.ok);
  EXPECT_NEAR(w.offset, -0.04, 1e-6);
  EXPECT_FALSE(pocket_walls(Pts{{0.1, 0.6}}, -0.3, 0.9).ok);
}

TEST(Openarm, LiveResultRejectsJumpAndBlends) {
  Route R;
  R.map = room();
  R.fpts = seen_from(R.map, {2.5, 1.0, 0});
  R.final_pose = {2.5, 1.0, 0};
  R.start = {0.5, 1.0, 0};
  R.legs = {line_leg("A", 0.5, 1.0, 2.5, 1.0, false, true)};
  Params p;
  p.settle = 0.0;
  Docker D(R, p, [](const std::string&, const std::string&) {});
  // 시작 자리 찾기 → Turn → Fix → Drive 까지 진짜로 보내기
  Pose truth{0.5, 1.0, 0};
  for (int k = 0; k < 40 && D.state() != St::Drive; ++k) {
    Pts s = seen_from(R.map, truth);
    D.step(0.1 * k, truth, &s);
  }
  ASSERT_EQ(D.state(), St::Drive) << D.text();
  Pose odom{0.6, 1.0, 0};
  Pose before = D.pose_m(odom);
  IcpRes far;
  far.valid = true;
  far.inlier = 0.9;
  far.rms = 0.01;
  far.pose = {before.x + 0.2, before.y, before.th};  // 20 cm 튐 → 버림
  D.live_request(100.0, odom);
  D.live_result(far, false, odom);
  EXPECT_NEAR(D.pose_m(odom).x, before.x, 1e-9);
  IcpRes near = far;
  near.pose = {before.x + 0.02, before.y, before.th};  // 2 cm → 반만
  D.live_result(near, false, odom);
  EXPECT_NEAR(D.pose_m(odom).x, before.x + 0.01, 1e-6);
}

TEST(Openarm, GateRefusesOffset) {
  Route R;
  R.map = room();
  R.final_pose = {2.3, 1.3, 0};
  R.fpts = seen_from(R.map, R.final_pose);
  R.start = {0.6, 1.3, 0};
  R.legs = {line_leg("D", 0.6, 1.3, 2.3, 1.3, true, true)};
  Params p;
  Docker D(R, p, [](const std::string&, const std::string&) {});
  Pose truth{0.6, 1.4, 0};  // 선에서 10 cm 옆
  std::array<double, 2> c{1, 1};
  for (int k = 0; k < 60 && !D.done(); ++k) {
    Pts s = seen_from(R.map, truth);
    c = D.step(0.1 * k, truth, &s);
  }
  ASSERT_TRUE(D.done());
  EXPECT_FALSE(D.ok());
  EXPECT_NE(D.text().find("관문"), std::string::npos) << D.text();
  EXPECT_EQ(c[0], 0.0);
  EXPECT_EQ(c[1], 0.0);
}

// 대기 자리 합류 (12-17): Nav2 가 넓은 곳에 12 cm·8° 어긋나게 놓아도 곡선으로 길에 붙고 입구 검사 통과
TEST(Openarm, JoinFromStagingOffset) {
  Route R;
  R.map = room();
  R.final_pose = {2.5, 1.5, 0};
  R.fpts = seen_from(R.map, R.final_pose);
  R.start = {0.6, 1.5, 0};
  R.legs = {line_leg("A", 0.6, 1.5, 2.3, 1.5, false, false), line_leg("D", 2.3, 1.5, 2.5, 1.5, true, true)};
  Params p;
  p.settle = 0.0;
  std::string log;
  Docker D(R, p, [&](const std::string& a, const std::string& b) { log += a + b + "\n"; });
  Pose truth{0.62, 1.38, 8.0 * M_PI / 180};
  double worst = 0;
  for (int k = 0; k < 900 && !D.done() && D.leg() == 0; ++k) {
    Pts s = seen_from(R.map, truth);
    auto c = D.step(k / 15.0, truth, &s);
    truth.x += c[0] / 15.0 * std::cos(truth.th);
    truth.y += c[0] / 15.0 * std::sin(truth.th);
    truth.th = wrap(truth.th + c[1] / 15.0);
    if (D.state() == St::Drive) worst = std::max(worst, std::abs(along(D.legs()[0].path, truth.x, truth.y).lat));
  }
  EXPECT_FALSE(D.done() && !D.ok()) << D.text();
  EXPECT_EQ(D.leg(), 1) << log;
  EXPECT_NE(log.find("길에 붙기"), std::string::npos) << log;
  EXPECT_NE(log.find("통로 입구 통과"), std::string::npos) << log;
  EXPECT_LT(worst, 0.03) << "합류 곡선을 잘 못 따라감";
  EXPECT_NEAR(D.legs()[0].path.front()[0], 0.62, 0.02);
  EXPECT_NEAR(D.legs()[0].path.front()[1], 1.38, 0.02);
}

// 합류 곡선에서 몸이 지도 벽(기둥)에 닿으면 움직이지 않고 멈춤 (재시도 없음)
TEST(Openarm, JoinRefusesWhenBodyHitsMap) {
  Route R;
  R.map = room();
  R.final_pose = {2.5, 1.5, 0};
  R.fpts = seen_from(R.map, R.final_pose);
  R.start = {1.2, 1.5, 0};
  R.legs = {line_leg("A", 1.2, 1.5, 2.3, 1.5, false, false), line_leg("D", 2.3, 1.5, 2.5, 1.5, true, true)};
  Params p;
  p.settle = 0.0;
  Docker D(R, p, [](const std::string&, const std::string&) {});
  Pose truth{0.9, 1.12, 0};  // 붙는 곡선이 기둥(1.5, 0.8~1.1) 옆을 지나며 몸이 걸침
  std::array<double, 2> c{1, 1};
  for (int k = 0; k < 30 && !D.done(); ++k) {
    Pts s = seen_from(R.map, truth);
    c = D.step(0.1 * k, truth, &s);
  }
  ASSERT_TRUE(D.done());
  EXPECT_FALSE(D.ok());
  EXPECT_NE(D.text().find("지도 벽에 닿음"), std::string::npos) << "[" << D.text() << "]";
  EXPECT_EQ(c[0], 0.0);
  EXPECT_EQ(c[1], 0.0);
}

// ---------- 가짜 로봇: 실제 길 파일 · 광선 · odom 오차 · 바퀴 지연 ----------
class World {
 public:
  explicit World(const Route& R, const Pose& fshift = {0, 0, 0}) {
    // 세상 = 깎은 지도(사람 뺌) 중 최종 30장 근처를 뺀 것 + 최종 30장 (두 겹 벽 막기). fshift = 진짜 칸이 지도 칸 자리에서 어긋난 만큼
    Pts F = vox(apply_pose(compose(R.final_pose, fshift), R.fpts), 0.02);
    Pts P;
    for (auto& q : R.stat) {
      bool near = false;
      for (auto& f : F)
        if ((q[0] - f[0]) * (q[0] - f[0]) + (q[1] - f[1]) * (q[1] - f[1]) < 0.12 * 0.12) {
          near = true;
          break;
        }
      if (near) continue;
      if (std::hypot(q[0] - R.start.x, q[1] - R.start.y) < 0.6) continue;  // 입구 옆에 서 있던 사람
      // 길 위 몸 자리(+10 cm)에 찍힌 점 = 녹화 때 잠깐 있던 것 (로봇이 실제로 지나갔음: 칸 안 왼쪽에 80 초까지 보이던 것 등)
      bool on_path = false;
      for (const auto& L : R.legs) {
        for (size_t i = 1; i < L.path.size() && !on_path; i += 2) {
          const double h = std::atan2(L.path[i][1] - L.path[i - 1][1], L.path[i][0] - L.path[i - 1][0]);
          const Pose bp{L.path[i][0], L.path[i][1], h};
          const P2 lq = apply_pose(inverse(bp), Pts{q})[0];
          on_path = std::abs(lq[0]) < HALF_L + 0.10 && std::abs(lq[1]) < HALF_W + 0.10;
        }
        if (on_path) break;
      }
      if (on_path) continue;
      P.push_back(q);
    }
    P.insert(P.end(), F.begin(), F.end());
    pts_ = vox(P, CELL);
    for (size_t i = 0; i < pts_.size(); ++i) g_[key(pts_[i][0], pts_[i][1])] = static_cast<int>(i);
  }
  Pts scan(const Pose& pose, std::mt19937& rng) const {
    std::normal_distribution<double> nz(0, 0.01);
    Pts o;
    for (int b = 0; b < 720; ++b) {
      const double a = -M_PI + b * 2 * M_PI / 720, ang = pose.th + a;
      const double c = std::cos(ang), s = std::sin(ang);
      for (double r = 0.15; r < 5.0; r += CELL * 0.7) {
        auto it = g_.find(key(pose.x + r * c, pose.y + r * s));
        if (it == g_.end()) continue;
        const auto& q = pts_[it->second];
        const double d = (q[0] - pose.x) * c + (q[1] - pose.y) * s + nz(rng);
        o.push_back({d * std::cos(a), d * std::sin(a)});
        break;
      }
    }
    return o;
  }
  double clearance(const Pose& pose) const {
    double m = 1e9;
    for (auto& q : apply_pose(inverse(pose), pts_)) {
      const double dx = std::abs(q[0]) - HALF_L, dy = std::abs(q[1]) - HALF_W;
      m = std::min(m, (dx < 0 && dy < 0) ? std::max(dx, dy) : std::hypot(std::max(dx, 0.0), std::max(dy, 0.0)));
    }
    return m;
  }

 private:
  static constexpr double CELL = 0.015;
  static long long key(double x, double y) {
    return (static_cast<long long>(std::floor(x / CELL)) << 32) ^ (static_cast<long long>(std::floor(y / CELL)) & 0xffffffffLL);
  }
  Pts pts_;
  std::unordered_map<long long, int> g_;
};

struct SimOut {
  bool ok;
  std::string text;
  Pose err;
  double min_clear, out_of_path, time, d_swing;
  double trk_lat{0}, trk_head{0};  // 길 따라갈 때 (칸 길 빼고) 옆·방향 최대 어긋남 (12-17 11:23 실기: 4.9 cm, 6~9°)
  int reheads{0};                  // 서서 맞출 때 다시 돈 횟수 (2번 곡선 끝 7.8° → 7 초)
};

// 로봇 몸 네 모서리가 '길 위 몸 자리' 또는 '제자리 회전 원' 밖으로 얼마나 나갔나 (m). 사람 길 = 지나가 본 곳 (D134)
double outside_route(const Route& R, const Pose& p) {
  // 사람이 몬 자세(keyframe, 5 cm·5° 마다)마다 몸 상자 + 제자리 회전 곳 원 = 지나가 본 곳. 로봇 몸 네 모서리가 그 밖으로 얼마나
  double worst = 0;
  for (double sx : {-1.0, 1.0})
    for (double sy : {-1.0, 1.0}) {
      const Pose c = compose(p, {sx * HALF_L, sy * HALF_W, 0});
      double best = 1e9;
      for (size_t i = 0; i < R.human.size(); ++i) {
        const P2 q = apply_pose(inverse(R.human[i]), Pts{{c.x, c.y}})[0];
        best = std::min(best, std::hypot(std::max(0.0, std::abs(q[0]) - HALF_L), std::max(0.0, std::abs(q[1]) - HALF_W)));
        if (i + 1 < R.human.size()) {  // 이웃 두 자세 사이 (5 cm 사이도 지나감)
          const Pose m{(R.human[i].x + R.human[i + 1].x) / 2, (R.human[i].y + R.human[i + 1].y) / 2,
                       R.human[i].th + wrap(R.human[i + 1].th - R.human[i].th) / 2};
          const P2 r = apply_pose(inverse(m), Pts{{c.x, c.y}})[0];
          best = std::min(best, std::hypot(std::max(0.0, std::abs(r[0]) - HALF_L), std::max(0.0, std::abs(r[1]) - HALF_W)));
        }
      }
      {  // 최종 자리는 사람이 손으로 놓은 곳 (station_snap) = 지나가 본 곳
        const P2 q = apply_pose(inverse(R.final_pose), Pts{{c.x, c.y}})[0];
        best = std::min(best, std::hypot(std::max(0.0, std::abs(q[0]) - HALF_L), std::max(0.0, std::abs(q[1]) - HALF_W)));
      }
      for (size_t li = 1; li < R.legs.size(); ++li)
        if (R.legs[li].turn && R.legs[li].fix) {  // 사람이 제자리에서 크게 돈 곳만 원으로 인정
          const double r = std::hypot(c.x - R.legs[li].path[0][0], c.y - R.legs[li].path[0][1]);
          best = std::min(best, std::max(0.0, r - std::hypot(HALF_L, HALF_W)));
        }
      worst = std::max(worst, best);
    }
  return worst;
}

SimOut sim(const Route& R, unsigned seed, const Pose& fshift = {0, 0, 0}, std::array<double, 2> off = {0, 0},
           std::array<double, 2>* learned = nullptr, bool undock = false, Pose* end = nullptr, bool transit = false,
           Pose cell_off = {0, 0, 0}) {  // 칸 안에서 실제로 선 자리 (언도킹, 칸 기준)
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(-1, 1);
  World w(R, fshift);
  Pose truth = undock ? compose(compose(compose(R.final_pose, fshift), cell_off), {0.01 * u(rng), 0.01 * u(rng), 0.005 * u(rng)})  // 칸(충전) 안
                      : compose(R.start, {0.04 * u(rng), 0.04 * u(rng), 0.05 * u(rng)});  // 손으로 놓은 자리 (12-16 21:11 실기: −2 cm·−2 cm·+2.7°)
  Pose odom{0, 0, 0};
  const double sv = 1.015, sw = 1.0 / 1.06, drift = 0.3 * M_PI / 180 / 60;
  Params p;
  p.undock = undock;
  p.transit = transit;
  Docker D(R, p, [](const std::string& a, const std::string& b) { if (getenv("TRK")) std::printf("    %s %s\n", a.c_str(), b.c_str()); });
  D.apply_final_offset(off[0], off[1]);
  const double dt = 1.0 / 15;
  double t = 0, va = 0, wa = 0, min_clear = 9, out_of_path = 0;
  Pose where, op_where;
  int where_st = 0, op_st = 0;
  double op_t = 0, d_lo = 0, d_hi = 0;
  bool has_d = false;
  double trk_lat = 0, trk_head = 0;
  int reheads = 0;
  St prev_st = St::StartFix;
  std::array<double, 2> qcmd{0, 0};
  for (int k = 0; !D.done() && t < 400; ++k) {
    Pts s;
    const Pts* sp = nullptr;
    Pose o_scan = odom;
    if (k % 2 == 0) {
      s = w.scan(truth, rng);
      sp = &s;
    }
    std::optional<std::pair<IcpRes, bool>> pend;
    if (sp) {
      auto rq = D.live_request(t, o_scan);
      if (rq) pend = std::make_pair(locate(s, rq->final ? D.fref() : D.map(), rq->guess, 3.0, 2), rq->final);
    }
    auto c = D.step(t, odom, sp);
    if (prev_st == St::Fix && D.state() == St::Turn) ++reheads;
    prev_st = D.state();
    if (D.state() == St::Drive && !R.legs[D.leg()].final && va > 0.05) {
      const auto& P = D.legs()[D.leg()].path;
      const Along a = along(P, truth.x, truth.y);
      if (a.s > 0.05 && a.s < D.legs()[D.leg()].length() - 0.05) {
        trk_lat = std::max(trk_lat, std::abs(a.lat));
        const P2 pa = point_at(P, std::max(0.0, a.s - 0.06)), pb = point_at(P, a.s + 0.06);  // 길 점 지그재그 거른 방향
        const double he = std::abs(wrap(truth.th - std::atan2(pb[1] - pa[1], pb[0] - pa[0])));
        if (he > trk_head && getenv("TRK")) std::printf("    방향 %.1f° @ 구간 %d s %.2f (%.2f, %.2f) v %.2f\n", he * 180 / M_PI, D.leg(), a.s, truth.x, truth.y, va);
        trk_head = std::max(trk_head, he);
      }
    }
    if (pend) D.live_result(pend->first, pend->second, o_scan);
    // 바퀴: 한 칸 늦게, 시정수 0.15 s
    const double a = dt / 0.15;
    va += a * (qcmd[0] - va);
    wa += a * (qcmd[1] - wa);
    qcmd = c;
    truth.x += va * dt * std::cos(truth.th);
    truth.y += va * dt * std::sin(truth.th);
    truth.th = wrap(truth.th + wa * dt);
    odom.x += va * sv * dt * std::cos(odom.th);
    odom.y += va * sv * dt * std::sin(odom.th);
    odom.th = wrap(odom.th + (wa * sw + drift) * dt);
    if (k % 5 == 0) {
      // 시작은 손으로 놓은 자리(±8 cm) → 처음 0.5 m 는 넓은 통로 안에서 길로 모이는 중이라 뺌
      const bool near_start = D.leg() == 0 && std::hypot(truth.x - R.start.x, truth.y - R.start.y) < 0.5;
      // 마지막 구간(관문 → 칸)은 흰 판 벽 사이라 라이다가 다 봄 (옆 8 cm 멈춤·칸 옆 6 cm 멈춤) → 칸 선으로 곧게 들어가려고
      // 사람 길에서 벗어나는 것 허용. 위로 튀어나온 것(책상 상판)이 문제인 곳은 그 앞 구간들 (12-16 1번 코너).
      const bool in_pocket_leg = D.state() == St::Drive && R.legs[D.leg()].final;
      bool near_arc = false;  // 2번 코너 만든 곡선 (사용자 12-17: 여유 주고 곡선) 근처는 사람 길 밖 허용
      for (const auto& lg : R.legs)
        for (size_t i = 0; i < lg.path.size() && i < lg.vcap.size(); ++i)
          if (lg.vcap[i] > 0 && std::hypot(truth.x - lg.path[i][0], truth.y - lg.path[i][1]) < 0.5) near_arc = true;
      // L2 는 일부러 사람 길보다 왼쪽 8 cm (12-17 사용자: 2→3 오른쪽 여유, 왼쪽은 비어 있음 확인) → 벽 최소 여유로만 검사
      const bool shifted_l2 = D.leg() == 1;
      const double op = (near_start || in_pocket_leg || near_arc || shifted_l2) ? 0.0 : outside_route(R, truth);
      if (D.state() == St::Drive && R.legs[D.leg()].final &&
          std::hypot(truth.x - R.final_pose.x, truth.y - R.final_pose.y) < 0.7) {  // 칸 안 (끝 0.7 m): 방향 흔들림 (12-17 실기 ±6°)
        if (!has_d) {
          d_lo = d_hi = truth.th;
          has_d = true;
        }
        d_lo = std::min(d_lo, truth.th);
        d_hi = std::max(d_hi, truth.th);
      }
      if (op > out_of_path) {
        out_of_path = op;
        op_where = truth;
        op_st = static_cast<int>(D.state()) * 10 + D.leg();
        op_t = t;
      }
      const double cl = w.clearance(truth);
      if (cl < min_clear) {
        min_clear = cl;
        where = truth;
        where_st = static_cast<int>(D.state()) * 10 + D.leg();
      }
    }
    t += dt;
  }
  std::printf("  사람 길 밖 최대 자리 (%.2f, %.2f, %.0f°) 단계 %d, %.0f 초\n", op_where.x, op_where.y, op_where.th * 180 / M_PI, op_st, op_t);
  std::printf("  벽 최소 자리 (%.2f, %.2f, %.0f°) 단계 %d\n", where.x, where.y, where.th * 180 / M_PI, where_st);
  if (learned) *learned = D.learned_offset();
  if (end) *end = truth;
  return {D.ok(), D.text(), compose(inverse(compose(R.final_pose, fshift)), truth), min_clear, out_of_path, t, d_hi - d_lo, trk_lat, trk_head, reheads};
}

TEST(Openarm, FakeRobotDocksOnRealRoute) {
  Route R = load_route(data("openarm_route.txt"));
  ASSERT_GE(R.legs.size(), 3u);
  ASSERT_GT(R.human.size(), 100u);
  for (unsigned seed : {1u, 2u}) {
    SimOut o = sim(R, seed);
    EXPECT_TRUE(o.ok) << o.text;
    EXPECT_LT(std::abs(o.err.x), 0.02) << o.text;
    EXPECT_LT(std::abs(o.err.y), 0.03) << o.text;
    EXPECT_LT(std::abs(o.err.th), 1.5 * M_PI / 180) << o.text;
    EXPECT_GT(o.min_clear, 0.08);
    // 사람 자세는 5 cm·5° 마다 한 장이라 '지나가 본 곳' 은 성긴 근사 → 4.5 cm. 21:43 실기(1번 코너 무사)와 같은 코너 값(curve_w 0.08)
    EXPECT_LT(o.out_of_path, 0.045) << "사람이 지나간 몸 자리 밖으로 나감";
    EXPECT_LT(o.d_swing, 2.0 * M_PI / 180) << "칸 길에서 방향이 흔들림";
    // 길 따라가기 (12-17 11:23 실기 옆 4.9 cm·방향 6~9° / 예전 pure pursuit 가짜 로봇 3.4 cm·11°). 곡선 끝 다시 돌기 없음 (관문 1번은 허용)
    EXPECT_LT(o.trk_lat, 0.035) << "길에서 옆으로 흔들림";
    EXPECT_LT(o.trk_head, 7.0 * M_PI / 180) << "곡선에서 몸이 늦음 (1번 코너 사람 곡선, 0.24 m/s)";
    EXPECT_LE(o.reheads, 1) << "서서 맞출 때 다시 돌기";
    EXPECT_LT(o.time, 65.0) << "곡선도 빠르게 (12-17 사용자)";
    std::printf("  따라가기: 옆 최대 %.1f cm, 방향 최대 %.1f°, 다시 돈 횟수 %d\n", o.trk_lat * 100, o.trk_head * 180 / M_PI, o.reheads);
    std::printf("seed %u: 진짜 오차 앞뒤 %+.1f cm 옆 %+.1f cm 방향 %+.2f°, 벽 최소 %.0f cm, 사람 길 밖 %.1f cm, 칸 길 방향 폭 %.2f°, %.0f 초 | %s\n", seed,
                o.err.x * 100, o.err.y * 100, o.err.th * 180 / M_PI, o.min_clear * 100, o.out_of_path * 100, o.d_swing * 180 / M_PI, o.time, o.text.c_str());
  }
}

// 지도 칸 자리와 진짜 칸이 어긋남 (12-17 12:50 실기: 오른 3 cm·앞 3 cm). ① 최종 30장 측정이 연달아 같으면 받아들여 앞뒤를 맞춤
// ② 끝 오차의 반으로 칸 자리를 옮겨 다음 실기에서 옆도 맞음
TEST(Openarm, FakeRobotLearnsPocketOffset) {
  Route R = load_route(data("openarm_route.txt"));
  const Pose fshift{-0.03, 0.03, 0};  // 진짜 칸이 지도 칸 자리보다 뒤 3 cm·왼 3 cm (실기: 앞 +3.3·옆 −3.1 에 섬)
  std::array<double, 2> o1{0, 0}, o2{0, 0};
  SimOut a = sim(R, 3u, fshift, {0, 0}, &o1);
  std::printf("1회: 앞뒤 %+.1f cm 옆 %+.1f cm → 학습 앞 %+.1f 왼 %+.1f cm | %s\n", a.err.x * 100, a.err.y * 100, o1[0] * 100, o1[1] * 100, a.text.c_str());
  SimOut b = sim(R, 4u, fshift, o1, &o2);
  std::printf("2회: 앞뒤 %+.1f cm 옆 %+.1f cm → 학습 앞 %+.1f 왼 %+.1f cm | %s\n", b.err.x * 100, b.err.y * 100, o2[0] * 100, o2[1] * 100, b.text.c_str());
  // 가짜 세상에서는 칸 벽이 일찍 보여 1회에도 거의 맞음 (실기처럼 못 고치는 경우는 아래 LiveResultAcceptsConsistentFinal 로)
  EXPECT_LT(std::abs(a.err.x), 0.02);
  EXPECT_LT(std::abs(a.err.y), 0.03);
  EXPECT_LT(std::abs(b.err.x), 0.02);
  EXPECT_LT(std::abs(b.err.y), 0.025);
  EXPECT_GE(o1[1], 0.0) << "오른쪽에 섰으면 칸 자리를 왼쪽으로";
  EXPECT_GT(b.min_clear, 0.08);
}

// 마커 기준값이 3° 틀리면 (길·찍는 자리 바뀜) 안 쓰고, 기준값을 라이다 쪽으로 고침 (12-17 id1)
TEST(Openarm, MarkerMismatchIgnoredAndRelearned) {
  Route R;
  R.map = room();
  R.final_pose = {2.3, 1.3, 0};
  R.fpts = seen_from(R.map, R.final_pose);
  R.start = {0.6, 1.3, 0};
  R.legs = {line_leg("D", 0.6, 1.3, 2.3, 1.3, true, true)};
  Params p;
  std::string log;
  Docker D(R, p, [&](const std::string& a, const std::string& b) { log += a + b + "\n"; });
  D.marker_ref["D:2"] = 0.5 + 3.0 * M_PI / 180;  // 3° 틀린 기준값
  Pose truth{0.6, 1.3, 0.0};
  for (int k = 0; k < 60 && D.state() != St::Drive && !D.done(); ++k) {
    Pts s = seen_from(R.map, truth);
    if (k > 0) D.add_marker(0.1 * k, 2, 0.5 - truth.th);
    D.step(0.1 * k, truth, &s);
  }
  EXPECT_EQ(D.state(), St::Drive) << D.text() << log;
  EXPECT_NEAR(D.pose_m(truth).th, 0.0, 0.5 * M_PI / 180) << "틀린 마커로 방향이 끌려가면 안 됨";
  EXPECT_NE(log.find("불일치"), std::string::npos) << log;
  // 관문(D) 기준값은 라이다로 안 고침 — 끝 방향 오차로만 (12-17 14:00)
  EXPECT_NEAR(D.marker_ref["D:2"], 0.5 + 3.0 * M_PI / 180, 1e-9);
}

TEST(Openarm, ApplyFinalOffsetMovesLineAndGate) {
  Route R;
  R.map = room();
  R.final_pose = {2.5, 1.5, 0};
  R.fpts = seen_from(R.map, R.final_pose);
  R.start = {0.6, 1.5, 0};
  R.legs = {line_leg("A", 0.6, 1.5, 2.3, 1.5, false, false), line_leg("D", 2.3, 1.5, 2.5, 1.5, true, true)};
  Params p;
  Docker D(R, p, [](const std::string&, const std::string&) {});
  D.apply_final_offset(-0.01, 0.02);
  EXPECT_NEAR(D.legs()[1].path.back()[0], 2.49, 1e-9);
  EXPECT_NEAR(D.legs()[1].path.back()[1], 1.52, 1e-9);
  // 앞 구간과 칸 직선이 나란하면 관문 = 옮긴 칸 직선 시작, 앞 구간 끝 = 관문
  EXPECT_NEAR(D.legs()[0].path.back()[0], D.legs()[1].path.front()[0], 1e-9);
  EXPECT_NEAR(D.legs()[0].path.back()[1], D.legs()[1].path.front()[1], 1e-9);
  D.apply_final_offset(0.5, 0.5);                       // 한도 6 cm
  EXPECT_NEAR(D.final_offset()[1], 0.06, 1e-9);
}

// 최종 30장 측정: 한 번 4 cm 튀면 버리고, 연달아 3번 같게 4 cm 면 받아들임 (12-17 12:50 실기: 다 버려서 앞 +3.3·옆 −3.1)
TEST(Openarm, LiveResultAcceptsConsistentFinal) {
  Route R;
  R.map = room();
  R.final_pose = {2.5, 1.0, 0};
  R.fpts = seen_from(R.map, R.final_pose);
  R.start = {0.5, 1.0, 0};
  R.legs = {line_leg("A", 0.5, 1.0, 2.5, 1.0, false, true)};
  Params p;
  p.settle = 0.0;
  Docker D(R, p, [](const std::string&, const std::string&) {});
  Pose truth{0.5, 1.0, 0};
  for (int k = 0; k < 40 && D.state() != St::Drive; ++k) {
    Pts s = seen_from(R.map, truth);
    D.step(0.1 * k, truth, &s);
  }
  ASSERT_EQ(D.state(), St::Drive) << D.text();
  const Pose odom{0.6, 1.0, 0};
  const Pose before = D.pose_m(odom);
  IcpRes m;
  m.valid = true;
  m.inlier = 0.9;
  m.rms = 0.01;
  m.pose = compose(inverse(R.final_pose), {before.x, before.y + 0.04, before.th});
  D.live_result(m, true, odom);
  EXPECT_NEAR(D.pose_m(odom).y, before.y, 1e-9) << "한 번은 버림";
  IcpRes other = m;
  other.pose = compose(inverse(R.final_pose), {before.x, before.y - 0.04, before.th});
  D.live_result(other, true, odom);  // 반대쪽 → 연속 끊김
  D.live_result(m, true, odom);
  D.live_result(m, true, odom);
  EXPECT_NEAR(D.pose_m(odom).y, before.y, 1e-9) << "연달아 3번 전에는 버림";
  D.live_result(m, true, odom);
  EXPECT_NEAR(D.pose_m(odom).y, before.y + 0.7 * 0.04, 2e-3) << "연달아 3번 같으면 받아들임";
}

// 학습으로 칸 자리가 옮겨져도 관문을 지나쳐 기어가지 않음 (12-17 13:12 실기)
TEST(Openarm, FakeRobotWithLearnedOffset) {
  Route R = load_route(data("openarm_route.txt"));
  SimOut o = sim(R, 5u, {-0.0165, 0.0155, 0}, {-0.0165, 0.0155});  // 진짜 칸도 그만큼 옮긴 세상
  std::printf("학습값 적용: 앞뒤 %+.1f cm 옆 %+.1f cm 방향 %+.2f°, %.0f 초 | %s\n", o.err.x * 100, o.err.y * 100, o.err.th * 180 / M_PI, o.time, o.text.c_str());
  EXPECT_TRUE(o.ok) << o.text;
  EXPECT_LT(std::abs(o.err.x), 0.02);
  EXPECT_LT(std::abs(o.err.y), 0.02);
  EXPECT_LT(o.time, 65.0);
}

// 작업장 쪽: transit 이면 관문에서 그 방향 그대로 exit_len 더 가서 끝 (Nav2 로 넘김, 12-17)
TEST(Openarm, TransitExitsStraightPastGate) {
  Route R;
  R.map = room();
  R.final_pose = {2.0, 1.6, M_PI / 2};
  R.fpts = seen_from(R.map, R.final_pose);
  R.start = {0.6, 1.5, 0};
  R.legs = {line_leg("A", 0.6, 1.5, 2.0, 1.5, false, false), line_leg("D", 2.0, 1.5, 2.0, 1.6, true, true)};
  Params p;
  p.settle = 0.0;
  p.transit = true;
  p.exit_len = 0.4;
  std::string log;
  Docker D(R, p, [&](const std::string& a, const std::string& b) { log += a + b + "\n"; });
  Pose truth{0.6, 1.5, 0};
  for (int k = 0; k < 900 && !D.done(); ++k) {
    Pts s = seen_from(R.map, truth);
    auto c = D.step(k / 15.0, truth, &s);
    truth.x += c[0] / 15.0 * std::cos(truth.th);
    truth.y += c[0] / 15.0 * std::sin(truth.th);
    truth.th = wrap(truth.th + c[1] / 15.0);
  }
  EXPECT_TRUE(D.ok()) << D.text() << log;
  EXPECT_NEAR(truth.x, 2.4, 0.03) << log;
  EXPECT_NEAR(truth.y, 1.5, 0.03);
  EXPECT_NE(D.text().find("출구 도착"), std::string::npos) << D.text();
}

// 언도킹 (12-17 사용자: 칸 = 충전·home → 3번까지 뒤로 → L2 방향으로 돌고 → 0.5 m 직진 → Nav2)
TEST(Openarm, FakeRobotUndocksToExit) {
  Route R = load_route(data("openarm_route.txt"));
  Pose end;
  SimOut o = sim(R, 6u, {0, 0, 0}, {0, 0}, nullptr, true, &end);
  // 기대 출구 = 관문 + L2 끝 방향 × 0.5
  const Leg& Q = R.legs.back();
  const Leg& P = R.legs[R.legs.size() - 2];
  const P2 g = Q.path.front(), b = point_at(P.path, P.length() - 0.10), a = P.path.back();
  const double dx = a[0] - b[0], dy = a[1] - b[1], n = std::hypot(dx, dy);
  const Pose want{g[0] + dx / n * 0.5, g[1] + dy / n * 0.5, std::atan2(dy, dx)};
  std::printf("언도킹: 끝 (%.3f, %.3f, %.1f°) 기대 (%.3f, %.3f, %.1f°), 벽 최소 %.0f cm, %.0f 초 | %s\n", end.x, end.y, end.th * 180 / M_PI, want.x,
              want.y, want.th * 180 / M_PI, o.min_clear * 100, o.time, o.text.c_str());
  EXPECT_TRUE(o.ok) << o.text;
  // 출구는 관문에서 0.5 m, L2 방향에서 오른쪽으로 0~25° (칸 판 여유 10 cm 되는 첫 방향)
  EXPECT_NEAR(std::hypot(end.x - g[0], end.y - g[1]), 0.5, 0.05);
  const double dd = wrap(end.th - want.th);
  EXPECT_LT(dd, 3.0 * M_PI / 180);
  EXPECT_GT(dd, -28.0 * M_PI / 180);
  EXPECT_GT(o.min_clear, 0.08);
  EXPECT_LT(o.time, 40.0);
}

// 12-19 16:20 실기: 칸 안에서 4~6 cm 옆에 서 있을 때 언도킹이 '칸 직선에서 옆으로 +6 cm' 로 멈춤.
// 뒤로 갈 때 옆 고치기 방향이 거꾸로였음 (길 왼쪽 = 뒤로 가는 몸의 오른쪽) → 옆이 줄어야 함
// 16:32 실기: 손으로 넣어 6.2 cm 옆 → 시작하자마자 멈춤 → 뒤로 갈 길을 지금 자리로 나란히 옮김
TEST(Openarm, UndockFromSideOffsetConverges) {
  Route R = load_route(data("openarm_route.txt"));
  for (double off : {0.045, -0.045, -0.065}) {  // -6.5 cm = 16:32 실기 (오른쪽 6.2 cm). 왼쪽 6.5 cm 는 시뮬 칸에서 벽 8 cm 안이라 '가까움' 멈춤이 맞음
    Pose end;
    SimOut o = sim(R, 9u, {0, 0, 0}, {0, 0}, nullptr, true, &end, false, {0, off, 0});
    std::printf("언도킹 옆 %+.0f cm: %s\n", off * 100, o.text.c_str());
    EXPECT_TRUE(o.ok) << off << " " << o.text;
    EXPECT_EQ(o.text.find("옆으로"), std::string::npos) << o.text;
  }
}

// 시작 → 관문 → 출구 직진 (transit, 칸 판 피해 비낌) 실제 길
TEST(Openarm, FakeRobotTransitExit) {
  Route R = load_route(data("openarm_route.txt"));
  Pose end;
  SimOut o = sim(R, 7u, {0, 0, 0}, {0, 0}, nullptr, false, &end, true);
  std::printf("출구 직진: 끝 (%.3f, %.3f, %.1f°), 벽 최소 %.0f cm, %.0f 초 | %s\n", end.x, end.y, end.th * 180 / M_PI, o.min_clear * 100, o.time, o.text.c_str());
  EXPECT_TRUE(o.ok) << o.text;
  EXPECT_NE(o.text.find("출구 도착"), std::string::npos);
  EXPECT_GT(o.min_clear, 0.08);
}

// 15:03 실기처럼 대기 자리에서 26 cm 뒤·14° 비뚤게: 제자리에서 먼저 돌고 곧게 붙어 입구 검사 통과
TEST(Openarm, JoinFromSkewedStaging) {
  Route R;
  for (double x = 0; x < 4.0; x += 0.01) {  // 4 × 3 m 방 + 기둥 둘 (넓은 대기 자리)
    R.map.push_back({x, 0});
    R.map.push_back({x, 3});
  }
  for (double y = 0; y < 3.0; y += 0.01) {
    R.map.push_back({0, y});
    R.map.push_back({4, y});
  }
  for (int i = 0; i < 30; ++i) {
    R.map.push_back({2.0, 0.4 + 0.01 * i});
    R.map.push_back({3.2, 2.3 + 0.01 * i});
  }
  R.final_pose = {3.2, 1.5, 0};
  R.fpts = seen_from(R.map, R.final_pose);
  R.start = {1.2, 1.5, 0};
  R.legs = {line_leg("A", 1.2, 1.5, 3.0, 1.5, false, false), line_leg("D", 3.0, 1.5, 3.2, 1.5, true, true)};
  Params p;
  p.settle = 0.0;
  if (getenv("OLDJ")) p.join_turn = 20.0 * M_PI / 180;  // 예전 규칙 확인용
  std::string log;
  Docker D(R, p, [&](const std::string& a, const std::string& b) { log += a + b + "\n"; });
  Pose truth{0.94, 1.55, 14.0 * M_PI / 180};  // START 뒤 26 cm, 왼 5 cm, 14°
  for (int k = 0; k < 900 && !D.done() && D.leg() == 0; ++k) {
    Pts s = seen_from(R.map, truth);
    auto c = D.step(k / 15.0, truth, &s);
    truth.x += c[0] / 15.0 * std::cos(truth.th);
    truth.y += c[0] / 15.0 * std::sin(truth.th);
    truth.th = wrap(truth.th + c[1] / 15.0);
  }
  EXPECT_NE(log.find("통로 입구 통과"), std::string::npos) << log;
  EXPECT_FALSE(D.done() && !D.ok()) << D.text() << log;
}

// ---------- 이어 가기 (12-22): 통로 안에서 멈춘 뒤 다시 켜면 멈춘 자리부터 ----------
namespace {
// 가짜 로봇 한 판: stop(D, truth) 가 true 면 거기서 끊음 (멈춤 흉내). 반환 = 끝난(또는 끊긴) 진짜 자세
Pose run_until(const Route& R, Docker& D, const World& w, Pose truth, std::mt19937& rng,
               const std::function<bool(const Docker&, const Pose&)>& stop, double t_max = 200) {
  Pose odom{0, 0, 0};
  const double dt = 1.0 / 15, sv = 1.015, sw = 1.0 / 1.06;
  double t = 0, va = 0, wa = 0;
  std::array<double, 2> qcmd{0, 0};
  for (int k = 0; !D.done() && t < t_max; ++k) {
    if (stop && stop(D, truth)) break;
    Pts s;
    const Pts* sp = nullptr;
    if (k % 2 == 0) {
      s = w.scan(truth, rng);
      sp = &s;
    }
    std::optional<std::pair<IcpRes, bool>> pend;
    if (sp) {
      auto rq = D.live_request(t, odom);
      if (rq) pend = std::make_pair(locate(s, rq->final ? D.fref() : D.map(), rq->guess, 3.0, 2), rq->final);
    }
    auto c = D.step(t, odom, sp);
    if (pend) D.live_result(pend->first, pend->second, odom);
    const double a = dt / 0.15;
    va += a * (qcmd[0] - va);
    wa += a * (qcmd[1] - wa);
    qcmd = c;
    truth.x += va * dt * std::cos(truth.th);
    truth.y += va * dt * std::sin(truth.th);
    truth.th = wrap(truth.th + wa * dt);
    odom.x += va * sv * dt * std::cos(odom.th);
    odom.y += va * sv * dt * std::sin(odom.th);
    odom.th = wrap(odom.th + wa * sw * dt);
    t += dt;
  }
  return truth;
}
}  // namespace

TEST(Openarm, ResumeFromWhereItStopped) {
  Route R = load_route(data("openarm_route.txt"));
  World w(R);
  const auto quiet = [](const std::string&, const std::string&) {};
  // 구간 0 중간 · 구간 1 중간 · 관문 직전 (마지막 앞 구간 끝 20 cm 전) 에서 멈췄다 이어 가기
  const int n = static_cast<int>(R.legs.size());
  struct Case { int leg; double frac; };
  for (const Case cs : {Case{0, 0.5}, Case{1, 0.5}, Case{n - 2, 0.85}, Case{n - 1, 0.4}}) {
    std::mt19937 rng(11 + cs.leg);
    Params p;
    const Pose t0 = compose(R.start, {0.02, -0.02, 0.02});
    std::optional<Docker::ResumePt> rp;
    Docker D1b(R, p, quiet);
    const Pose stopped2 = run_until(R, D1b, w, t0, rng, [&](const Docker& D, const Pose& tr) {
      if (D.state() != St::Drive || D.leg() != cs.leg) return false;
      const auto& P = D.legs()[D.leg()].path;
      return along(P, tr.x, tr.y).s > cs.frac * D.legs()[D.leg()].length();
    }, 200);
    rp = D1b.resume_point();
    ASSERT_TRUE(rp.has_value()) << "멈춘 자리가 없음 (구간 " << cs.leg << ")";
    EXPECT_EQ(rp->leg, cs.leg);
    EXPECT_LT(std::hypot(rp->pose.x - stopped2.x, rp->pose.y - stopped2.y), 0.05) << "저장한 자리가 진짜와 다름";
    // 다시 켬 (odom 새로 0 부터), 바퀴는 그 자리에 서 있음
    Docker D2(R, p, quiet);
    D2.set_resume(*rp);
    const Pose end = run_until(R, D2, w, stopped2, rng, nullptr, 200);
    ASSERT_TRUE(D2.done()) << "구간 " << cs.leg;
    EXPECT_TRUE(D2.ok()) << "구간 " << cs.leg << ": " << D2.text();
    const Pose e = compose(inverse(R.final_pose), end);
    EXPECT_LT(std::abs(e.x), 0.02) << "구간 " << cs.leg;
    EXPECT_LT(std::abs(e.y), 0.03) << "구간 " << cs.leg;
    EXPECT_LT(std::abs(e.th), 1.5 * M_PI / 180) << "구간 " << cs.leg;
    std::printf("이어 가기 구간 %d %.0f%%: 끝 오차 앞뒤 %+.1f cm 옆 %+.1f cm %+.2f° | %s\n", cs.leg, cs.frac * 100, e.x * 100, e.y * 100,
                e.th * 180 / M_PI, D2.text().c_str());
  }
}

TEST(Openarm, ResumeFallsBackToStartWhenFar) {
  // 저장한 자리가 지금과 멀면 (사람이 로봇을 입구로 옮김) 입구에서 처음부터
  Route R = load_route(data("openarm_route.txt"));
  World w(R);
  std::mt19937 rng(5);
  Params p;
  Docker D(R, p, [](const std::string&, const std::string&) {});
  const auto& L = R.legs[1].path;
  const P2 mid = point_at(L, 0.5 * R.legs[1].length());
  D.set_resume({{mid[0], mid[1], heading_at(L, 0.5 * R.legs[1].length())}, 1});
  run_until(R, D, w, compose(R.start, {0.01, 0.01, 0.01}), rng, nullptr, 200);
  ASSERT_TRUE(D.done());
  EXPECT_TRUE(D.ok()) << D.text();
}

TEST(Openarm, ResumeRefusesBigTurnMidCorridor) {
  // 통로 중간에서 길 방향과 크게 틀어져 있으면 좁은 곳에서 돌지 않고 멈춤 (입구로 빼라고 알림)
  Route R = load_route(data("openarm_route.txt"));
  World w(R);
  std::mt19937 rng(6);
  Params p;
  Docker D(R, p, [](const std::string&, const std::string&) {});
  const auto& L = R.legs[1].path;
  const double s = 0.5 * R.legs[1].length();
  const P2 mid = point_at(L, s);
  const Pose here{mid[0], mid[1], heading_at(L, s) + 25.0 * M_PI / 180};
  D.set_resume({here, 1});
  std::array<double, 2> c{1, 1};
  for (int k = 0; k < 60 && !D.done(); ++k) {
    Pts sc = w.scan(here, rng);
    c = D.step(k / 15.0, {0, 0, 0}, &sc);
  }
  ASSERT_TRUE(D.done());
  EXPECT_FALSE(D.ok());
  EXPECT_NE(D.text().find("돌지 않음"), std::string::npos) << D.text();
  EXPECT_EQ(c[0], 0.0);
  EXPECT_EQ(c[1], 0.0);
}
