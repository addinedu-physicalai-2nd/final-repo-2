#include "assembly_robot_arm/cell.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <numeric>
#include <stdexcept>

namespace arm_core
{

namespace
{

constexpr double kDeg = kPi / 180.0;

std::string fmt(const char * f, ...)
{
  char buf[512];
  va_list ap;
  va_start(ap, f);
  std::vsnprintf(buf, sizeof(buf), f, ap);
  va_end(ap);
  return buf;
}

// 오른팔 line_points: d1 이 없으면 d0 → d0 (Python 과 같이 d_mix 로 정규화)
Traj rline(const Vec5 & q, const Vec3 & p0, const Vec3 & p1, const Vec3 & d0, double roll, double speed,
  std::optional<Vec3> d1 = std::nullopt)
{
  return line_points(q, p0, p1, d0, roll, speed, d1 ? *d1 : d0);
}

// 직선 (min-jerk): 공구 방향 d0 → d1, 손목 회전 roll0 → roll1 을 같이 바꿈 (배달 직선). cart 에 검사용 점
Traj sline(const Vec5 & q_from, const Vec3 & p0, const Vec3 & p1, const Vec3 & d0, const Vec3 & d1, double roll0,
  double roll1, double speed, std::vector<Vec3> * cart, double step_t = 0.1)
{
  const double T = std::max(0.6, 1.875 * (p1 - p0).norm() / speed);
  const int n = std::max(3, static_cast<int>(std::lround(T / step_t)));
  Traj out;
  Vec5 q = q_from;
  for (int i = 1; i <= n; ++i) {
    const double u = minjerk(static_cast<double>(i) / n);
    const Vec3 p = p0 + (p1 - p0) * u;
    const IkResult r = ik(p, d_mix(d0, d1, u), q, roll0 + (roll1 - roll0) * u);
    if (r.err > 1e-3 || r.ang > 2.0) {
      throw PathError(fmt("직선 IK 실패 (손끝 %.0f, %.0f, %.0f mm, 오차 %.1f mm)", p(0) * 1000, p(1) * 1000,
        p(2) * 1000, r.err * 1000));
    }
    q = r.q;
    out.push_back({q, T / n});
    if (cart) {
      cart->push_back(p);
    }
  }
  return out;
}

double clip1(double v) {return std::max(-1.0, std::min(1.0, v));}

double th_of(const Vec3 & p) {return polar(p).second;}

}  // namespace

double RightPose::tilt_deg() const
{
  return std::acos(clip1(-d(2))) / kDeg;
}

// ---------------------------------------------------------------- 티칭 파일
std::map<std::string, TeachEntry> load_teach_file(const std::string & path)
{
  YAML::Node root = YAML::LoadFile(path);
  std::map<std::string, TeachEntry> out;
  for (const auto & kv : root) {
    const YAML::Node e = kv.second;
    if (!e.IsMap() || !e["joints_rad"]) {
      continue;
    }
    TeachEntry t;
    for (int j = 0; j < 5; ++j) {
      t.q(j) = e["joints_rad"][kArmJoints[j]].as<double>();
    }
    if (e["gripper_rad"] && !e["gripper_rad"].IsNull()) {
      t.grip = e["gripper_rad"].as<double>();
    }
    out[kv.first.as<std::string>()] = t;
  }
  return out;
}

static const TeachEntry & need(const std::map<std::string, TeachEntry> & t, const std::string & key,
  const std::string & path)
{
  const auto it = t.find(key);
  if (it == t.end()) {
    throw std::runtime_error(path + " 에 " + key + " 이 없음");
  }
  return it->second;
}

// ---------------------------------------------------------------- solve_up
UpPose solve_up(const RightPose & p, double z_target, double minimum, const Vec3 & d_end, double step)
{
  double z = std::max(z_target, p.G(2) + minimum);
  while (z >= p.G(2) + minimum - 1e-9) {
    const Vec3 up(p.G(0), p.G(1), z);
    try {
      const Traj pts = line_points(p.q, p.G, up, p.gd, p.roll, 0.05, d_end);
      return {up, pts.back().q};
    } catch (const PathError &) {
      z -= step;
    }
  }
  throw PathError(fmt("%s: 위로 %.0f mm 도 못 올라감", p.name.c_str(), minimum * 1000));
}

// ---------------------------------------------------------------- 계획
CellPlan make_plan(const CellConfig & cfg, std::vector<std::string> * log)
{
  auto say = [&](const std::string & s) {if (log) {log->push_back(s);}};
  CellPlan P;
  P.cfg = cfg;
  reset_limits();

  // ---- 왼팔: 칸, 받침대 영역, ready_L (ready_poses)
  const auto tl = load_teach_file(cfg.teach_left);
  for (int i = 1; i <= 5; ++i) {
    const Vec5 q = need(tl, "slot" + std::to_string(i) + "_grip", cfg.teach_left).q;
    const Vec3 G = fk(q).tip;
    P.l_slots.push_back({"slot" + std::to_string(i), G, q, q(4), radial(G)});
  }
  std::vector<Vec3> g0;
  for (const auto & s : P.l_slots) {
    g0.push_back(s.G);
  }
  P.stand.configure(g0);                  // 받침대 영역은 보정 전 쥐는 점으로
  P.qLM = need(tl, "M_hold", cfg.teach_left).q;
  {
    const Fk f = fk(P.qLM);
    const Vec3 x = f.x / f.x.norm();
    const auto [rM, thM] = polar(f.tip);
    const double pM = std::asin(clip1(-x(2)));
    double mean_th = 0;
    for (const auto & s : P.l_slots) {
      mean_th += th_of(s.G);
    }
    mean_th /= P.l_slots.size();
    const int side = mean_th > thM ? 1 : -1;
    const double th = thM + side * cfg.ready_dth_l * kDeg;
    const IkResult r = ik(xyz(rM, th, f.tip(2)), dvec(th, pM), P.qLM, P.qLM(4));
    if (r.err > 1e-3 || r.ang > 2.0) {
      throw std::runtime_error("ready_L IK 실패");
    }
    P.qL = r.q;
    P.pL = fk(P.qL).tip;
  }

  // ---- 오른팔: 티칭 (joint5 한계 넓힘), 트레이 영역, 위 자세, M (omx_right_pickplace.plan)
  P.off(3) = cfg.j4_offset;
  const auto tr = load_teach_file(cfg.teach_right);
  double j5max = 0;
  for (const auto & kv : tr) {
    j5max = std::max(j5max, std::abs(kv.second.q(4)));
  }
  const double lim5 = std::max(1.57, j5max + 0.05);
  limits()[4] = {-lim5, lim5};
  auto pose = [&](const std::string & name) {
      const TeachEntry & e = need(tr, name, cfg.teach_right);
      RightPose p;
      p.name = name;
      p.q = e.q + P.off;
      const Fk f = fk(p.q);
      p.G = f.tip;
      p.d = f.x / f.x.norm();
      p.roll = p.q(4);
      p.gd = p.d;
      p.grip = e.grip;
      return p;
    };
  for (int i = 1; i <= 5; ++i) {
    P.plugs.push_back(pose("plug" + std::to_string(i) + "_grip"));
    P.prods.push_back(pose("product" + std::to_string(i) + "_place"));
  }
  P.m = pose("M_insert");
  {
    bool all = tr.count("deliver_drop") > 0;
    for (int i = 1; i <= 5; ++i) {
      all = all && tr.count("product" + std::to_string(i) + "_grip") > 0;
    }
    if (all) {
      for (int i = 1; i <= 5; ++i) {
        P.pgrips.push_back(pose("product" + std::to_string(i) + "_grip"));
      }
      // 쥐는 높이: 티칭마다 깊이가 달라서(1·2번이 얕음) 가장 깊게 잡은 칸 높이로 맞춤
      double zmin = 1e9;
      for (const auto & p : P.pgrips) {
        zmin = std::min(zmin, p.G(2));
      }
      for (auto & p : P.pgrips) {
        if (p.G(2) - zmin > 0.0005) {
          say(fmt("(참고) %s: 쥐는 높이 %.1f → %.1f mm (가장 깊은 칸에 맞춤)", p.name.c_str(),
            p.G(2) * 1000, zmin * 1000));
        }
        p.G(2) = zmin;
      }
      P.drop = pose("deliver_drop");
    } else {
      say("(참고) 티칭에 product1~5_grip / deliver_drop 이 다 있지 않음 → 배달 기술 없음");
    }
  }
  RightParams & ra = P.ra;
  ra.transit_z = cfg.r_transit_z;
  ra.r_in = cfg.r_in;
  ra.min_up = cfg.min_up;
  ra.plug_below = cfg.plug_below;
  ra.product_below = P.m.G(2) - cfg.left_socket_bottom;

  auto make_zone = [&](const std::string & name, const std::vector<RightPose> & ps, double top, double below) {
      TrayZone z;
      z.name = name;
      double zmax = -1e9, zmin = 1e9;
      for (const auto & p : ps) {
        z.pts.push_back(p.G.head<2>());
        zmax = std::max(zmax, p.G(2));
        zmin = std::min(zmin, p.G(2));
      }
      z.top_full = zmax + top;
      z.top_empty = zmin - below;
      z.r_buf = cfg.zone_r;
      z.occ.assign(ps.size(), true);
      return z;
    };
  P.zones_all = {make_zone("플러그 트레이", P.plugs, cfg.plug_top, cfg.plug_below),
    make_zone("완성품 트레이", P.prods, cfg.product_top, ra.product_below)};

  if (!cfg.teach_tilt) {                  // 수직으로 쥘 수 있으면 수직
    std::vector<RightPose> drop_l;
    if (P.drop) {
      drop_l.push_back(*P.drop);
    }
    for (auto * lst : {&P.plugs, &P.prods, &P.pgrips, &drop_l}) {
      for (auto & p : *lst) {
        const IkResult r = ik(p.G, down(), p.q, p.roll);
        if (r.err < 1e-3 && r.ang < 2.0) {
          p.gd = down();
        } else {
          say(fmt("(참고) %s: 수직으로 못 쥠 → 티칭 기울기 %.0f° 그대로", p.name.c_str(), p.tilt_deg()));
        }
      }
    }
    if (P.drop) {
      P.drop = drop_l.front();
    }
  }
  const std::array<std::pair<std::vector<RightPose> *, std::vector<std::optional<UpPose>> *>, 3> up_lists = {{
    {&P.plugs, &P.plug_up}, {&P.prods, &P.prod_up}, {&P.pgrips, &P.pgrip_up}}};
  for (const auto & [lst, ups] : up_lists) {
    for (const auto & p : *lst) {
      try {
        ups->push_back(solve_up(p, ra.transit_z, ra.min_up));
      } catch (const PathError & e) {
        ups->push_back(std::nullopt);
        say(std::string("!! ") + e.what());
      }
    }
  }
  {
    const Vec3 above = P.m.G + Vec3(0, 0, cfg.insert_dz);
    P.m_above = {above, rline(P.m.q, P.m.G, above, P.m.d, P.m.roll, 0.05).back().q};
    P.m_lift = solve_up(P.m, ra.transit_z, 0.01, down(), 0.002);
  }
  {
    const double thR = th_of(P.m.G);
    P.pR = xyz(ra.r_in, thR + cfg.ready_dth_r * kDeg, ra.transit_z);
    const IkResult r = ik(P.pR, down(), P.m.q, P.m.roll);
    if (r.err > 1e-3 || r.ang > 2.0) {
      throw std::runtime_error("ready_R IK 실패");
    }
    P.qR_raw = P.to_raw(r.q);
  }

  // ---- 셀 설정 (omx_cell_infer: 속도 배율, 소켓·플러그 높이 보정)
  LeftParams & la = P.la;
  la.ready_dth = cfg.ready_dth_l;
  la.pull_lift = cfg.pull_lift;
  la.slow_speed *= cfg.ik_speed;
  la.mid_speed *= cfg.ik_fast;
  la.arc_vel *= cfg.ik_fast;
  la.fast_vel *= cfg.ik_fast;
  if (cfg.socket_z != "teach") {
    std::vector<double> zt;
    for (const auto & s : P.l_slots) {
      zt.push_back(s.G(2));
    }
    double zs;
    if (cfg.socket_z == "median") {
      std::vector<double> v = zt;
      std::sort(v.begin(), v.end());
      const size_t n = v.size();
      zs = n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
    } else if (cfg.socket_z == "mean") {
      zs = std::accumulate(zt.begin(), zt.end(), 0.0) / zt.size();
    } else {
      zs = std::stod(cfg.socket_z) / 1000.0;
    }
    say(fmt("소켓 쥐는 높이 → %.1f mm", zs * 1000));
    for (auto & s : P.l_slots) {
      s.G(2) = zs;
    }
  }
  for (size_t k = 0; k < P.l_slots.size(); ++k) {
    P.l_slots[k].G += Vec3(0, 0, cfg.grip_dz_l + cfg.socket_slot_dz[k] / 1000.0);
  }
  for (size_t k = 0; k < P.l_slots.size(); ++k) {
    P.l_slots[k].G += cfg.socket_slot_dr[k] / 1000.0 * P.l_slots[k].d;
  }
  ra.slow_speed *= cfg.ik_speed;
  ra.mid_speed *= cfg.ik_fast;
  ra.arc_vel *= cfg.ik_fast;
  ra.fast_vel *= cfg.ik_fast;
  const bool plug_slot_adj = std::any_of(cfg.plug_slot_dz.begin(), cfg.plug_slot_dz.end(), [](double v) {return v != 0.0;});
  if (cfg.plug_z != "teach" || cfg.plug_dz != 0.0 || plug_slot_adj) {
    std::vector<double> zs;
    for (const auto & p : P.plugs) {
      zs.push_back(p.G(2));
    }
    if (cfg.plug_z == "mean") {
      const double m = std::accumulate(zs.begin(), zs.end(), 0.0) / zs.size();
      std::fill(zs.begin(), zs.end(), m);
    } else if (cfg.plug_z != "teach") {
      std::fill(zs.begin(), zs.end(), std::stod(cfg.plug_z) / 1000.0);
    }
    for (size_t k = 0; k < P.plugs.size(); ++k) {
      P.plugs[k].G(2) = zs[k] + (cfg.plug_dz + cfg.plug_slot_dz[k]) / 1000.0;
      try {
        P.plug_up[k] = solve_up(P.plugs[k], ra.transit_z, ra.min_up);
      } catch (const PathError & e) {
        say(std::string("!! ") + e.what());
        P.plug_up[k] = std::nullopt;
      }
    }
    say(fmt("플러그 쥐는 높이 보정 %+.1f mm (칸별 %+.1f %+.1f %+.1f %+.1f %+.1f)", cfg.plug_dz,
      cfg.plug_slot_dz[0], cfg.plug_slot_dz[1], cfg.plug_slot_dz[2], cfg.plug_slot_dz[3], cfg.plug_slot_dz[4]));
  }
  for (const auto & z : P.zones_all) {
    if (cfg.product_zone || z.name != "완성품 트레이") {
      P.zones.push_back(z);
    }
    TrayZone h = z;
    if (z.name == "완성품 트레이") {
      h.top_full += 0.008;
    }
    P.zones_hop.push_back(h);
  }
  P.ra_place = ra;
  P.ra_place.transit_z = cfg.place_transit_z;
  P.ra_place.r_in = cfg.place_r_in;
  for (const auto & z : P.zones_all) {
    TrayZone zp = z;
    if (z.name == "완성품 트레이") {
      zp.top_full += cfg.place_zone_margin;
    }
    P.zones_place.push_back(zp);
  }
  P.insert_E = (fk(P.m.q).tip + kTRight) - fk(P.qLM).tip;
  return P;
}

// ---------------------------------------------------------------- DryArm
void DryArm::send_points(const Traj & p, const std::string &, bool)
{
  for (const auto & pt : p) {
    pts.push_back(pt.q);
  }
  cmd_ = p.back().q;
}

void DryArm::move(const Vec5 & q, std::optional<double>, const std::string &, std::optional<double>)
{
  for (int k = 1; k <= 10; ++k) {
    pts.push_back(cmd_ + (q - cmd_) * (k == 10 ? 1.0 : k * 0.1));
  }
  cmd_ = q;
}

// ---------------------------------------------------------------- 스킬
CellSkills::CellSkills(const CellPlan & plan, Logger log)
: P_(plan), log_(std::move(log)) {}

void CellSkills::far_from(const Vec5 & other, const Traj & pts, bool left) const
{
  for (const auto & pt : pts) {
    const double d = left ? arm_distance(pt.q, P_.to_model(other)) : arm_distance(other, P_.to_model(pt.q));
    if (d < P_.cfg.min_dist) {
      throw PathError(fmt("%s 경로가 다른 팔과 %.0f mm 까지 가까워짐", left ? "left" : "right", d * 1000));
    }
  }
}

std::vector<std::pair<std::string, Traj>> CellSkills::pull_route(const LeftSlot & s, const Vec5 & q_grip,
  Vec3 * ready)
{
  const LeftParams & a = P_.la;
  const StandZone & Z = P_.stand;
  const Fk fm = fk(P_.qLM);
  const Vec3 PM = fm.tip, xM = fm.x / fm.x.norm();
  const auto [rM, thM] = polar(PM);
  const double pM = std::asin(clip1(-xM(2)));
  const auto [rs, ths] = polar(s.G);
  const double ps = std::asin(clip1(-s.d(2)));
  const Vec3 A = s.G + Vec3(0, 0, a.pull_lift);
  const Vec3 B = xyz(rM, ths, PM(2));
  const double dth = wrap_pi(thM - ths);
  double th_r = thM - std::copysign(a.ready_dth * kDeg, dth);
  if (std::abs(dth) < a.ready_dth * kDeg) {
    th_r = ths;
  }
  const std::vector<Vec3> corridor = {s.G, xyz((rs + Z.r0) / 2, ths, s.G(2)), xyz(Z.r0, ths, s.G(2))};

  Vec5 q = q_grip;
  auto seg = [&](const std::function<std::pair<Vec3, Vec3>(double)> & f, double T,
      const std::vector<Vec3> & allow) {
      const int n = std::max(3, py_round(T / 0.1));
      Traj out;
      Vec5 prev = q;
      for (int i = 1; i <= n; ++i) {
        const auto [Pp, d] = f(minjerk(static_cast<double>(i) / n));
        const IkResult r = ik(Pp, d, q, s.roll);
        q = r.q;
        if (r.err > 1e-3 || r.ang > 2.0) {
          throw PathError(fmt("당겨오기 경로 IK 실패 (r %.0f, z %.0f mm)", polar(Pp).first * 1000, Pp(2) * 1000));
        }
        Vec3 bad;
        if (!Z.joint_path_ok(prev, q, true, allow, &bad)) {
          throw PathError(fmt("당겨오기 경로가 받침대 영역을 지남 (%.0f, %.0f, %.0f mm)", bad(0) * 1000, bad(1) * 1000,
            bad(2) * 1000));
        }
        out.push_back({q, T / n});
        prev = q;
      }
      return out;
    };

  std::vector<std::pair<std::string, Traj>> segs;
  segs.emplace_back("수직으로 살짝 들기", seg([&](double u) {
      return std::make_pair(Vec3(s.G + (A - s.G) * u), dvec(ths, ps));
    }, std::max(0.5, 1.875 * a.pull_lift / a.slow_speed), corridor));
  const double Lab = norm3(B - A);
  segs.emplace_back("몸 쪽으로 당기기", seg([&](double u) {
      return std::make_pair(Vec3(A + (B - A) * u), dvec(ths, ps + (pM - ps) * u));
    }, std::max(0.6, 1.875 * Lab / a.mid_speed), corridor));
  const double d1 = wrap_pi(th_r - ths);
  if (std::abs(d1) > 1e-3) {
    segs.emplace_back("원호 따라 준비 자세로", seg([&](double u) {
        return std::make_pair(xyz(rM, ths + d1 * u, PM(2)), dvec(ths + d1 * u, pM));
      }, std::max(0.6, 1.875 * std::abs(d1) / a.arc_vel), {}));
  }
  if (ready) {
    *ready = xyz(rM, th_r, PM(2));
  }
  const double d2 = wrap_pi(thM - th_r);
  segs.emplace_back("M 으로", seg([&](double u) {
      return std::make_pair(xyz(rM, th_r + d2 * u, PM(2)), dvec(th_r + d2 * u, pM));
    }, std::max(0.8, 1.875 * std::abs(d2) / (a.arc_vel * 0.5)), {}));
  return segs;
}

void CellSkills::left_pick(int i, ArmIface & arm, const std::optional<Vec5> & other_q)
{
  const LeftSlot & s = P_.l_slots.at(i);
  const LeftParams & la = P_.la;
  const CellConfig & c = P_.cfg;
  auto chk = [&](const Traj & pts) {if (other_q) {far_from(*other_q, pts, true);}};
  const auto [r_g, th_g] = polar(s.G);
  (void)r_g;
  const Vec3 inner = xyz(la.inner_r, th_g, std::min(s.G(2), la.inner_z));
  const Vec3 approach = s.G - la.approach * s.d;

  if (c.grip_fast) {
    arm.set_grip_target(c.g_open_l);
  } else {
    arm.grip(c.g_open_l, "왼팔 열기");
  }
  const Vec5 q0 = arm.cmd_or_js();
  const Vec3 p0 = fk(q0).tip;
  const double th0 = th_of(p0), th1 = th_of(inner);
  const Vec3 p_in = xyz(la.inner_r, th0, inner(2));
  try {
    const Traj pts = line_points(q0, p0, p_in, radial(p_in), q0(4), la.mid_speed);
    chk(pts);
    arm.send_points(pts, s.name + ": 안쪽 원으로");
  } catch (const PathError &) {
    Vec5 seed = s.seed;
    seed(0) = th0;
    const IkResult r = ik(p_in, radial(p_in), seed, s.roll);
    if (r.err > 1e-3 || r.ang > 2.0) {
      throw PathError("왼팔 " + s.name + ": 안쪽 원 IK 실패");
    }
    if (!P_.stand.joint_path_ok(q0, r.q, false)) {
      arm.move((Vec5() << q0(0), -1.55, 1.45, 1.45, 0.0).finished(), std::nullopt, "왼팔 접기");
    }
    arm.move(r.q, std::nullopt, s.name + ": 안쪽 원으로");
  }
  Vec5 q = arm.cmd_or_js();
  if (std::abs(th1 - th0) > 0.5 * kDeg) {
    const Traj pts = arc_points(q, th0, th1, la.inner_r, inner(2), s.roll, la.arc_vel);
    chk(pts);
    arm.send_points(pts, s.name + ": 안쪽 원 따라");
  }
  q = arm.cmd_or_js();
  arm.send_points(line_points(q, inner, approach, s.d, s.roll, la.mid_speed), "접근점으로");
  q = arm.cmd_or_js();
  arm.send_points(line_points(q, approach, s.G, s.d, s.roll, la.slow_speed), "반지름 방향 진입", true);
  const double g = arm.grip_hold(c.g_close_l, c.squeeze, "소켓 쥐기");
  if (g < c.g_miss_l) {
    arm.grip(c.g_open_l, "헛잡음 → 열기");
    q = arm.cmd_or_js();
    arm.send_points(line_points(q, s.G, approach, s.d, s.roll, la.slow_speed), "빠지기");
    throw GripMiss(fmt("왼팔 %s 헛잡음 (닿은 값 %.3f < %.3f)", s.name.c_str(), g, c.g_miss_l));
  }
  for (const auto & [lab, pts] : pull_route(s, arm.cmd_or_js(), nullptr)) {
    if (lab == "M 으로") {
      break;                               // 준비 자세에서 멈춤 (M 은 정책이 감)
    }
    chk(pts);
    arm.send_points(pts, lab);
  }
  arm.move(P_.qL, std::nullopt, "ready_L 맞추기");
}

std::optional<Traj> CellSkills::hop_points(const Vec5 & cur_raw, const Vec5 & target_raw, double below,
  double z_min, std::string * why)
{
  const Vec5 qm = P_.to_model(cur_raw);
  const Fk f0 = fk(qm);
  Traj pts;
  Vec5 q_l = qm;
  if (f0.tip(2) < z_min) {
    double z_top = -1e9;
    for (const auto & z : P_.zones_hop) {
      z_top = std::max(z_top, z.top_full);
    }
    z_top += 0.015;
    const double dz_l = std::max(P_.cfg.hop_lift, z_top - f0.tip(2));
    Traj lift;
    try {
      lift = rline(qm, f0.tip, f0.tip + Vec3(0, 0, dz_l), f0.x / f0.x.norm(), qm(4), P_.ra.mid_speed, down());
    } catch (const PathError &) {
      if (why) {*why = "출발점에서 위로 올라가기 IK 실패";}
      return std::nullopt;
    }
    for (const auto & p : lift) {
      pts.push_back({P_.to_raw(p.q), p.dt});
    }
    q_l = lift.back().q;
  }
  const Vec5 qt = P_.to_model(target_raw);
  const ZoneHit h = tray_joint_path_ok(q_l, qt, below, P_.zones_hop);
  if (!h.ok) {
    if (why) {
      *why = fmt("%s 영역을 지남 (%.0f, %.0f, %.0f mm)", h.zone.c_str(), h.p(0) * 1000, h.p(1) * 1000, h.p(2) * 1000);
    }
    return std::nullopt;
  }
  const double dq = (qt - q_l).cwiseAbs().maxCoeff();
  const double T = std::max(0.5, 1.875 * dq / (0.6 * P_.cfg.ik_fast));
  const int N = std::max(5, static_cast<int>(T / 0.05));      // Python int() = 버림
  for (int k = 1; k <= N; ++k) {
    pts.push_back({P_.to_raw(q_l + (qt - q_l) * minjerk(static_cast<double>(k) / N)), T / N});
  }
  return pts;
}

Traj CellSkills::right_route_to(const Vec5 & q_raw, const Vec5 & target_raw, double below,
  const std::vector<TrayZone> & zones, const RightParams * ra_override)
{
  const RightParams & ra = ra_override ? *ra_override : P_.ra;
  const Vec5 q = P_.to_model(q_raw);
  const Fk f0 = fk(q);
  const Vec3 p0 = f0.tip, x0 = f0.x / f0.x.norm();
  const Vec5 qt = P_.to_model(target_raw);
  const Vec3 pt = fk(qt).tip;
  Traj lift;
  double z = std::max(ra.transit_z, p0(2));
  while (z >= p0(2) - 1e-9) {
    try {
      lift = z - p0(2) > 1e-3 ?
        rline(q, p0, Vec3(p0(0), p0(1), z), x0, q(4), ra.slow_speed * 1.5, down()) : Traj{};
      break;
    } catch (const PathError &) {
      z -= 0.01;
    }
  }
  const Vec3 up(p0(0), p0(1), z);
  const Vec5 q_up = lift.empty() ? q : lift.back().q;
  std::vector<Vec3> cart;
  const Traj pts = route_points(q_up, up, pt, ra.r_in, q_up(4), qt(4), ra.mid_speed, ra.arc_vel, &cart,
    std::nullopt, ra.transit_z);
  SkipMap skip;
  for (const auto & zz : zones) {
    for (size_t k = 0; k < zz.pts.size(); ++k) {
      if ((zz.pts[k] - p0.head<2>()).norm() < 0.045) {
        skip[zz.name].insert(static_cast<int>(k));
      }
    }
  }
  const ZoneHit h = tray_cart_path_ok(cart, below, zones, skip);
  if (!h.ok) {
    throw PathError(fmt("%s 를 지남 (%.0f, %.0f, %.0f mm)", h.zone.c_str(), h.p(0) * 1000, h.p(1) * 1000,
      h.p(2) * 1000));
  }
  Traj out;
  for (const auto & p : concat(lift, pts)) {
    out.push_back({P_.to_raw(p.q), p.dt});
  }
  return out;
}

void CellSkills::right_pick(int i, ArmIface & arm, const std::optional<Vec5> & other_q)
{
  const RightPose & p = P_.plugs.at(i);
  const RightParams & ra = P_.ra;
  const CellConfig & c = P_.cfg;
  if (!P_.plug_up.at(i)) {
    throw PathError(p.name + ": 위 자세 IK 없음");
  }
  auto chk = [&](const Traj & pts) {if (other_q) {far_from(*other_q, pts, false);}};
  auto raw = [&](const Traj & t) {
      Traj o;
      for (const auto & x : t) {
        o.push_back({P_.to_raw(x.q), x.dt});
      }
      return o;
    };
  UpPose up = *P_.plug_up[i];
  const Vec5 cur = arm.cmd_or_js();
  std::optional<Traj> pts;
  if (c.hop) {
    std::vector<std::string> whys;
    for (double h : {c.hop_up, c.hop_up + 0.03, c.hop_up + 0.06}) {
      if (p.G(2) + h > up.p(2) - 0.005) {
        break;
      }
      UpPose uh;
      try {
        uh = solve_up(p, p.G(2) + h, ra.min_up);
      } catch (const PathError & e) {
        whys.push_back(fmt("%.0fmm: %s", h * 1000, e.what()));
        continue;
      }
      std::string why;
      pts = hop_points(cur, P_.to_raw(uh.q), 0.0, p.G(2) + h, &why);
      if (pts) {
        up = uh;
        if (h > c.hop_up) {
          say(fmt("(낮은 이동: 플러그 위 %.0f mm 로)", h * 1000));
        }
        break;
      }
      whys.push_back(fmt("%.0fmm: %s", h * 1000, why.c_str()));
    }
    if (!pts && !whys.empty() && !arm.dry()) {
      std::string s = "(낮은 이동 안 됨 → 예전 경로:";
      for (const auto & w : whys) {
        s += " " + w;
      }
      say(s + ")");
    }
  }
  if (!pts) {
    pts = right_route_to(cur, P_.to_raw(up.q), 0.0, P_.zones);
  }
  chk(*pts);
  if (c.merge_ik) {
    arm.set_grip_target(c.g_open_r);
    arm.send_points(*pts, p.name + " 위로 (가면서 열기)");
  } else {
    arm.send_points(*pts, p.name + " 위로");
    arm.grip(c.g_open_r, "오른팔 열기");
  }
  const double zs = c.plug_slow_zone;
  const Vec3 mid = p.G + Vec3(0, 0, zs);
  const bool fast = zs > 0 && up.p(2) - mid(2) > 0.005;
  if (fast) {
    arm.send_points(raw(rline(P_.to_model(arm.cmd_or_js()), up.p, mid, down(), p.roll, ra.mid_speed)),
      p.name + " 빠르게 내려가기");
  }
  arm.send_points(raw(rline(P_.to_model(arm.cmd_or_js()), fast ? mid : up.p, p.G, down(), p.roll, ra.slow_speed,
    p.gd)), p.name + " 내려가기", true);
  const double g = arm.grip_hold(c.g_close_r, c.squeeze, "플러그 쥐기");
  Traj lp = rline(P_.to_model(arm.cmd_or_js()), p.G, fast ? mid : up.p, p.gd, p.roll, ra.slow_speed, down());
  if (g < c.g_miss_r) {
    arm.grip(c.g_open_r, "헛잡음 → 열기");
    arm.send_points(raw(lp), "위로");
    throw GripMiss(fmt("오른팔 %s 헛잡음 (닿은 값 %.3f < %.3f)", p.name.c_str(), g, c.g_miss_r));
  }
  if (fast) {
    lp = concat(lp, rline(lp.back().q, mid, up.p, down(), p.roll, ra.mid_speed));
  }
  const Traj lift = raw(lp);
  std::optional<Traj> back;
  if (c.hop) {
    std::string why;
    back = hop_points(lift.back().q, P_.qR_raw, ra.plug_below, -1.0, &why);
    if (!back && !arm.dry()) {
      say("(ready_R 낮은 이동 안 됨 → 예전 경로: " + why + ")");
    }
  }
  if (back) {
    chk(*back);
    arm.send_points(concat(lift, *back), p.name + " 들어올려 바로 ready_R 로");
    return;
  }
  arm.send_points(lift, p.name + " 들어올리기");
  const Traj r = right_route_to(arm.cmd_or_js(), P_.qR_raw, ra.plug_below, P_.zones);
  chk(r);
  arm.send_points(r, "플러그 들고 ready_R 로");
}

void CellSkills::left_to_ready(ArmIface & left, const Vec5 & other_r)
{
  const CellConfig & c = P_.cfg;
  Vec5 cur = left.wait_js();
  const double vel = 0.6 * c.ik_fast;
  if (!c.left_via_home) {
    const bool ok = P_.stand.joint_path_ok(cur, P_.qL, false);
    double dmin = 1e9;
    for (int k = 0; k < 21; ++k) {
      const double u = k == 20 ? 1.0 : k * 0.05;
      dmin = std::min(dmin, arm_distance(cur + (P_.qL - cur) * u, P_.to_model(other_r)));
    }
    if (ok && dmin >= c.min_dist) {
      left.move(P_.qL, c.g_open_l, "ready_L 로 (바로)", vel);
      return;
    }
    say(ok ? fmt("(왼팔 바로 못 감: 오른팔과 %.0f mm → 홈 거쳐서)", dmin * 1000) :
      std::string("(왼팔 바로 못 감: 받침대 영역 → 홈 거쳐서)"));
  }
  Vec5 tuck = c.home_l;
  tuck(0) = P_.qL(0);
  const std::vector<std::pair<Vec5, std::string>> steps = {{c.home_l, "홈"}, {tuck, "1축 돌리기"},
    {P_.qL, "ready_L 로"}};
  for (const auto & [tgt, lab] : steps) {
    Vec3 bad;
    if (!P_.stand.joint_path_ok(cur, tgt, false, {}, &bad) && lab != "홈") {
      throw PathError(fmt("왼팔 %s: 받침대 영역 (%.0f, %.0f, %.0f mm)", lab.c_str(), bad(0) * 1000, bad(1) * 1000,
        bad(2) * 1000));
    }
    left.move(tgt, c.g_open_l, lab, vel);
    cur = tgt;
  }
}

void CellSkills::right_to_ready(ArmIface & right)
{
  const CellConfig & c = P_.cfg;
  const Vec5 cur = right.wait_js();
  const ZoneHit h = tray_joint_path_ok(P_.to_model(cur), P_.to_model(P_.qR_raw), 0.0, P_.zones);
  if (h.ok) {
    right.move(P_.qR_raw, c.g_open_r, "ready_R 로", 0.6 * c.ik_fast);
  } else {
    right.send_points(right_route_to(cur, P_.qR_raw, 0.0, P_.zones), "위로 들고 돌아 ready_R 로");
    right.grip(c.g_open_r, "열기");
  }
}

// ---------------------------------------------------------------- 플러그 도로 내려놓기 (omx_right_pickplace place_back)
void CellSkills::right_place_back(int i, ArmIface & arm, const std::optional<Vec5> & other_q)
{
  const RightPose & p = P_.plugs.at(i);
  const RightParams & ra = P_.ra;
  const CellConfig & c = P_.cfg;
  if (!P_.plug_up.at(i)) {
    throw PathError(p.name + ": 위 자세 IK 없음");
  }
  const UpPose & up = *P_.plug_up[i];
  auto chk = [&](const Traj & pts) {if (other_q) {far_from(*other_q, pts, false);}};
  auto raw = [&](const Traj & t) {
      Traj o;
      for (const auto & x : t) {
        o.push_back({P_.to_raw(x.q), x.dt});
      }
      return o;
    };
  std::vector<TrayZone> zones = P_.zones;
  for (auto & z : zones) {
    if (z.name == "플러그 트레이") {
      z.occ.assign(z.pts.size(), true);
      z.occ[i] = false;                     // 내려놓을 칸만 비어 있음
    }
  }
  const Traj r = right_route_to(arm.cmd_or_js(), P_.to_raw(up.q), ra.plug_below, zones);
  chk(r);
  arm.send_points(r, p.name + " 위로 (플러그 들고)");
  const Vec3 rel = p.G + Vec3(0, 0, 0.002);
  arm.send_points(raw(rline(P_.to_model(arm.cmd_or_js()), up.p, rel, down(), p.roll, ra.slow_speed, p.gd)),
    p.name + " 내려놓기", true);
  arm.grip(c.g_open_r, "놓기");
  arm.send_points(raw(rline(P_.to_model(arm.cmd_or_js()), rel, up.p, p.gd, p.roll, ra.slow_speed, down())),
    "위로 빠지기");
}

// ---------------------------------------------------------------- 배달 (omx_right_pickplace --mode deliver)
void CellSkills::deliver_pick(int k, ArmIface & arm, const std::array<bool, 5> & filled,
  const std::optional<Vec5> & other_q)
{
  const RightParams & ra = P_.ra;
  const CellConfig & c = P_.cfg;
  if (P_.pgrips.empty() || !P_.drop) {
    throw PathError("배달 티칭 없음 (product1~5_grip, deliver_drop)");
  }
  const RightPose & p = P_.pgrips.at(k);
  if (!P_.pgrip_up.at(k)) {
    throw PathError(p.name + ": 위 자세 IK 없음");
  }
  const UpPose & up = *P_.pgrip_up[k];
  auto chk = [&](const Traj & pts) {if (other_q) {far_from(*other_q, pts, false);}};
  auto raw = [&](const Traj & t) {
      Traj o;
      for (const auto & x : t) {
        o.push_back({P_.to_raw(x.q), x.dt});
      }
      return o;
    };
  std::vector<TrayZone> zones = P_.zones_all;
  for (auto & z : zones) {
    if (z.name == "완성품 트레이") {
      z.occ.assign(filled.begin(), filled.end());
    }
  }
  const Vec5 qm = P_.to_model(arm.cmd_or_js());
  const Fk f0 = fk(qm);
  if ((f0.tip - up.p).norm() > 0.005) {              // 칸 위로: 직선 (안 되면 돌아서)
    std::optional<Traj> pts;
    std::vector<Vec3> cart;
    try {
      pts = raw(sline(qm, f0.tip, up.p, f0.x / f0.x.norm(), down(), qm(4), p.roll, c.deliver_speed, &cart));
      const ZoneHit h = tray_cart_path_ok(cart, 0.0, zones, {{"완성품 트레이", {k}}});
      if (!h.ok) {
        say(fmt("(%s 위로 직선 안 됨: %s → 돌아서)", p.name.c_str(), h.zone.c_str()));
        pts.reset();
      }
    } catch (const PathError & e) {
      say(fmt("(%s 위로 직선 안 됨: %s → 돌아서)", p.name.c_str(), e.what()));
    }
    if (!pts) {
      pts = right_route_to(arm.cmd_or_js(), P_.to_raw(up.q), 0.0, zones);
    }
    chk(*pts);
    arm.set_grip_target(c.g_open_r);
    arm.send_points(*pts, p.name + " 위로 (가면서 열기)");
  } else {
    arm.grip(c.g_open_r, "오른팔 열기");
  }
  arm.send_points(raw(rline(P_.to_model(arm.cmd_or_js()), up.p, p.G, down(), p.roll, ra.slow_speed, p.gd)),
    p.name + " 내려가기", true);
  const double g = arm.grip_hold(c.g_close_r, c.squeeze, "완성품 쥐기");
  const Traj lift = raw(rline(P_.to_model(arm.cmd_or_js()), p.G, up.p, p.gd, p.roll, ra.slow_speed, down()));
  if (g < c.g_miss_r) {
    arm.grip(c.g_open_r, "헛잡음 → 열기");
    arm.send_points(lift, "위로");
    throw GripMiss(fmt("오른팔 %s 헛잡음 (닿은 값 %.3f < %.3f)", p.name.c_str(), g, c.g_miss_r));
  }
  arm.send_points(lift, p.name + " 뽑아 올리기 (수직)");
}

void CellSkills::deliver_drop(ArmIface & arm, const std::array<bool, 5> & filled, int next,
  const std::optional<Vec5> & other_q)
{
  const RightParams & ra = P_.ra;
  const CellConfig & c = P_.cfg;
  if (!P_.drop) {
    throw PathError("배달 티칭 없음 (deliver_drop)");
  }
  const RightPose & d = *P_.drop;
  auto chk = [&](const Traj & pts) {if (other_q) {far_from(*other_q, pts, false);}};
  auto raw = [&](const Traj & t) {
      Traj o;
      for (const auto & x : t) {
        o.push_back({P_.to_raw(x.q), x.dt});
      }
      return o;
    };
  std::vector<TrayZone> zones = P_.zones_all;
  for (auto & z : zones) {
    if (z.name == "완성품 트레이") {
      z.occ.assign(filled.begin(), filled.end());
    }
  }
  // 완성품 든 채 드롭 자세까지 직선 (매달린 완성품 바닥까지 검사)
  const Vec5 qm = P_.to_model(arm.cmd_or_js());
  const Fk f0 = fk(qm);
  std::vector<Vec3> cart;
  std::optional<Traj> go;
  std::string why;
  try {
    go = raw(sline(qm, f0.tip, d.G, f0.x / f0.x.norm(), d.gd, qm(4), d.roll, c.deliver_speed, &cart));
    const ZoneHit h = tray_cart_path_ok(cart, ra.product_below, zones);
    if (!h.ok) {
      why = fmt("%s 를 지남 (%.0f, %.0f, %.0f mm)", h.zone.c_str(), h.p(0) * 1000, h.p(1) * 1000, h.p(2) * 1000);
      go.reset();
    }
  } catch (const PathError & e) {
    why = e.what();
  }
  if (go) {
    chk(*go);
    arm.send_points(*go, "드롭 자세로 (완성품 들고, 직선)", true);
  } else {
    // 직선이 안 될 때 (결합 끝 자리는 1축 반대편이라 바로 못 감): ready_R 거쳐서 → 드롭 (직선, 안 되면 돌아서)
    say("(드롭으로 직선 안 됨: " + why + " → ready_R 거쳐서)");
    const Traj r1 = right_route_to(arm.cmd_or_js(), P_.qR_raw, ra.product_below, zones);
    const Vec5 qr = r1.back().q;
    std::optional<Traj> r2;
    cart.clear();
    try {
      const Vec5 qrm = P_.to_model(qr);
      r2 = raw(sline(qrm, fk(qrm).tip, d.G, down(), d.gd, qrm(4), d.roll, c.deliver_speed, &cart));
      if (!tray_cart_path_ok(cart, ra.product_below, zones).ok) {
        r2.reset();
      }
    } catch (const PathError &) {
    }
    if (!r2) {
      r2 = right_route_to(qr, P_.to_raw(d.q), ra.product_below, zones);
    }
    chk(r1);
    chk(*r2);
    arm.send_points(r1, "ready_R 로 (완성품 들고)");
    arm.send_points(*r2, "드롭 자세로 (완성품 들고)", true);
  }
  arm.grip(c.g_open_r, "떨어뜨리기");
  // 빈손으로: 다음 칸 위 또는 ready_R 까지 직선 (안 되면 돌아서)
  const Vec5 q1 = P_.to_model(arm.cmd_or_js());
  Vec3 tgt;
  Vec5 q_tgt;
  double roll1;
  std::string lab;
  SkipMap skip;
  if (next >= 0) {
    if (!P_.pgrip_up.at(next)) {
      throw PathError(P_.pgrips.at(next).name + ": 위 자세 IK 없음");
    }
    tgt = P_.pgrip_up[next]->p;
    q_tgt = P_.pgrip_up[next]->q;
    roll1 = P_.pgrips[next].roll;
    lab = P_.pgrips[next].name + " 위로 (직선)";
    skip = {{"완성품 트레이", {next}}};
  } else {
    tgt = P_.pR;
    q_tgt = P_.to_model(P_.qR_raw);
    roll1 = q_tgt(4);
    lab = "ready_R 로 (직선)";
  }
  std::optional<Traj> back;
  cart.clear();
  try {
    back = raw(sline(q1, d.G, tgt, d.gd, down(), q1(4), roll1, c.deliver_speed, &cart));
    const ZoneHit hb = tray_cart_path_ok(cart, 0.0, zones, skip);
    if (!hb.ok) {
      say(fmt("(드롭 → %s 직선 안 됨: %s → 돌아서)", lab.c_str(), hb.zone.c_str()));
      back.reset();
    }
  } catch (const PathError & e) {
    say(fmt("(드롭 → %s 직선 안 됨: %s → 돌아서)", lab.c_str(), e.what()));
  }
  if (!back) {
    back = right_route_to(arm.cmd_or_js(), P_.to_raw(q_tgt), 0.0, zones);
  }
  chk(*back);
  arm.send_points(*back, lab);
}

PlaceNearPlan CellSkills::plan_place_near(int target, const std::array<bool, 5> & filled,
  const Vec5 & cur_right_raw)
{
  const CellConfig & c = P_.cfg;
  const RightParams & ra = P_.ra;
  std::vector<TrayZone> zones = P_.zones_place;
  for (auto & z : zones) {
    if (z.name == "완성품 트레이") {
      z.occ.assign(filled.begin(), filled.end());
    }
  }
  const RightPose & pd = P_.prods.at(target - 1);
  const double dz0 = ra.product_below + c.product_top + c.near_clear;
  const double dz_min = ra.product_below + c.product_top;
  double dz = dz0;
  std::optional<Vec5> q_near;
  while (dz >= dz_min - 1e-9) {
    const IkResult r = ik(pd.G + Vec3(0, 0, dz), down(), pd.q, pd.roll);
    if (r.err < 1e-3 && r.ang < 2.0) {
      q_near = P_.to_raw(r.q);
      break;
    }
    dz -= 0.005;
  }
  if (!q_near) {
    throw PathError(fmt("product%d 위 IK 실패", target));
  }
  PlaceNearPlan out;
  out.q_near = *q_near;
  out.dz_extra = dz - dz_min;
  Vec5 cur = cur_right_raw;
  const Vec5 qm0 = P_.to_model(cur);
  const Fk f0 = fk(qm0);
  const Vec3 p0 = f0.tip;
  Traj down_pts;
  if (p0(2) > P_.ra_place.transit_z + 0.005) {     // 결합 끝 자리가 이동 높이보다 높으면 먼저 수직으로 내리기
    for (const auto & p : rline(qm0, p0, Vec3(p0(0), p0(1), P_.ra_place.transit_z), f0.x / f0.x.norm(), qm0(4),
      ra.slow_speed * 1.5, down()))
    {
      down_pts.push_back({P_.to_raw(p.q), p.dt});
      out.t_down += p.dt;
    }
    cur = down_pts.back().q;
    out.lowered = true;
  }
  const Traj route = right_route_to(cur, *q_near, ra.product_below, zones, &P_.ra_place);
  out.pts = concat(down_pts, route);
  if (down_pts.empty() && c.bi_cut_release) {
    double t = 0;
    for (const auto & p : route) {
      t += p.dt;
      const Vec3 pq = fk(P_.to_model(p.q)).tip;
      if (pq(2) - p0(2) >= c.bi_lift_wait || (pq - p0).norm() >= c.bi_lift_wait * 1.5) {
        break;
      }
    }
    out.t_clear = t + 0.15;
  }
  const size_t stride = std::max<size_t>(1, route.size() / 30);
  for (size_t k = 0; k < route.size(); k += stride) {
    out.check.push_back(route[k].q);
  }
  out.check.push_back(route.back().q);
  if (!down_pts.empty()) {
    out.check.push_back(down_pts.back().q);
  }
  return out;
}

double CellSkills::min_distance(const std::vector<Vec5> & left_q, const std::vector<Vec5> & right_raw) const
{
  double dmin = 1e9;
  for (const auto & a : left_q) {
    for (const auto & b : right_raw) {
      dmin = std::min(dmin, arm_distance(a, P_.to_model(b)));
    }
  }
  return dmin;
}

double CellSkills::dry_pick_distance(int si, int pi, const Vec5 & ql_raw, const Vec5 & qr_raw)
{
  DryArm dl(ql_raw), dr(qr_raw);
  left_pick(si, dl);
  right_pick(pi, dr);
  double dmin = 1e9;
  for (size_t a = 0; a < dl.pts.size(); a += 2) {
    for (size_t b = 0; b < dr.pts.size(); b += 2) {
      dmin = std::min(dmin, arm_distance(dl.pts[a], P_.to_model(dr.pts[b])));
    }
  }
  return dmin;
}

}  // namespace arm_core
