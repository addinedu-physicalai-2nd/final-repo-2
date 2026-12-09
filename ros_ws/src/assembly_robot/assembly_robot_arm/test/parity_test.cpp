// Python 원본과 숫자 비교: tests/parity/py_ref.py 로 만든 ref.json 과 같은 티칭 파일로 C++ 계산을 돌려 관절값 차이를 봄
// 사용: arm_parity_test <teach_left> <teach_right> <ref.json> [허용 오차 rad, 기본 1e-6]
#include "assembly_robot_arm/cell.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace arm_core;

static int g_fail = 0;
static int g_edge = 0;
static double g_tol = 1e-6;

static Vec5 v5(const YAML::Node & n)
{
  Vec5 v;
  for (int i = 0; i < 5; ++i) {
    v(i) = n[i].as<double>();
  }
  return v;
}

static Vec3 v3(const YAML::Node & n)
{
  return Vec3(n[0].as<double>(), n[1].as<double>(), n[2].as<double>());
}

static void check(const std::string & what, double err, double tol)
{
  const bool ok = err <= tol;
  std::printf("  %-34s 최대 차이 %.2e %s\n", what.c_str(), err, ok ? "OK" : "!! 다름");
  if (!ok) {
    ++g_fail;
  }
}

static void check_path(const std::string & what, const YAML::Node & ref, const std::vector<Vec5> & pts,
  const std::string & err)
{
  if (ref.IsScalar()) {                    // Python 이 실패한 경우: C++ 도 실패해야 함
    const bool ok = !err.empty();
    std::printf("  %-34s Python 실패 / C++ %s %s\n", what.c_str(), ok ? "실패" : "성공", ok ? "OK" : "!! 다름");
    g_fail += ok ? 0 : 1;
    return;
  }
  if (!err.empty()) {
    std::printf("  %-34s !! C++ 실패: %s\n", what.c_str(), err.c_str());
    ++g_fail;
    return;
  }
  if (ref.size() != pts.size()) {
    // 구간 시간이 정확히 x.5 스텝이면 (예: 진입 30 mm / 45 mm/s = 1.25 s) 마지막 자리 반올림 차이로 점이 하나 늘거나 줆.
    // 이때는 끝 자세가 같은지만 봄
    const long dn = static_cast<long>(pts.size()) - static_cast<long>(ref.size());
    const double ee = (v5(ref[ref.size() - 1]) - pts.back()).cwiseAbs().maxCoeff();
    const bool ok = std::abs(dn) == 1 && ee <= g_tol;
    std::printf("  %-34s 점 %zu/%zu (경계 반올림), 끝 자세 차이 %.2e %s\n", what.c_str(), ref.size(), pts.size(), ee,
      ok ? "OK*" : "!! 다름");
    g_fail += ok ? 0 : 1;
    g_edge += ok ? 1 : 0;
    return;
  }
  double e = 0;
  for (size_t k = 0; k < pts.size(); ++k) {
    e = std::max(e, (v5(ref[k]) - pts[k]).cwiseAbs().maxCoeff());
  }
  check(what + " (" + std::to_string(pts.size()) + "점)", e, g_tol);
}

int main(int argc, char ** argv)
{
  if (argc < 4) {
    std::fprintf(stderr, "사용: %s teach_left teach_right ref.json [tol]\n", argv[0]);
    return 2;
  }
  if (argc > 4) {
    g_tol = std::stod(argv[4]);
  }
  CellConfig cfg;
  cfg.teach_left = argv[1];
  cfg.teach_right = argv[2];
  const YAML::Node ref = YAML::LoadFile(argv[3]);
  const CellPlan P = make_plan(cfg);
  CellSkills S(P);

  std::printf("[계획]\n");
  check("ready_L qL", (P.qL - v5(ref["qL"])).cwiseAbs().maxCoeff(), g_tol);
  check("ready_R qR", (P.qR_raw - v5(ref["qR_raw"])).cwiseAbs().maxCoeff(), g_tol);
  const auto st = ref["stand"];
  check("받침대 영역", std::max({std::abs(P.stand.r0 - st[0].as<double>()), std::abs(P.stand.r1 - st[1].as<double>()),
    std::abs(P.stand.top - st[2].as<double>()), std::abs(P.stand.th0 - st[3].as<double>()),
    std::abs(P.stand.th1 - st[4].as<double>())}), 1e-12);
  check("joint5 한계", std::abs(limits()[4][1] - ref["lim5"][1].as<double>()), 1e-12);
  double e = 0;
  for (int i = 0; i < 5; ++i) {
    e = std::max(e, (P.l_slots[i].G - v3(ref["slots_G"][i])).cwiseAbs().maxCoeff());
    e = std::max(e, (P.plugs[i].G - v3(ref["plugs_G"][i])).cwiseAbs().maxCoeff());
  }
  check("소켓·플러그 쥐는 점 (보정 후)", e, 1e-12);
  for (const char * key : {"plug_up", "prod_up"}) {
    const auto & ups = std::string(key) == "plug_up" ? P.plug_up : P.prod_up;
    double eu = 0;
    int mism = 0;
    for (int i = 0; i < 5; ++i) {
      const YAML::Node r = ref[key][i];
      if (r.IsNull() != !ups[i]) {
        ++mism;
      } else if (ups[i]) {
        eu = std::max(eu, (ups[i]->q - v5(r[1])).cwiseAbs().maxCoeff());
        eu = std::max(eu, (ups[i]->p - v3(r[0])).cwiseAbs().maxCoeff());
      }
    }
    check(std::string(key) + (mism ? " (!! 성공 여부 다름)" : ""), mism ? 1.0 : eu, g_tol);
  }
  check("m_above / m_lift", std::max((P.m_above.q - v5(ref["m_above"])).cwiseAbs().maxCoeff(),
    (P.m_lift.q - v5(ref["m_lift"])).cwiseAbs().maxCoeff()), g_tol);

  const Vec5 home = cfg.home_l;
  std::printf("[왼팔 소켓 집기]\n");
  for (int i = 0; i < 5; ++i) {
    for (const auto & [name, q0] : {std::make_pair(std::string("ready"), P.qL), std::make_pair(std::string("home"), home)}) {
      DryArm d(q0);
      std::string err;
      try {
        S.left_pick(i, d);
      } catch (const std::exception & ex) {
        err = ex.what();
      }
      check_path("slot" + std::to_string(i + 1) + " (" + name + " 에서)", ref["left_pick"][std::to_string(i) + "_" + name],
        d.pts, err);
    }
  }
  std::printf("[오른팔 플러그 집기]\n");
  for (int i = 0; i < 5; ++i) {
    for (const auto & [name, q0] : {std::make_pair(std::string("ready"), P.qR_raw), std::make_pair(std::string("home"), home)}) {
      DryArm d(q0);
      std::string err;
      try {
        S.right_pick(i, d);
      } catch (const std::exception & ex) {
        err = ex.what();
      }
      check_path("plug" + std::to_string(i + 1) + " (" + name + " 에서)", ref["right_pick"][std::to_string(i) + "_" + name],
        d.pts, err);
    }
  }
  std::printf("[두 팔 동시 집기 최소 거리]\n");
  for (int i = 0; i < 5; ++i) {
    const YAML::Node r = ref["dmin"][std::to_string(i)];
    double dm = -1;
    try {
      dm = S.dry_pick_distance(i, i, P.qL, P.qR_raw);
    } catch (const std::exception &) {
    }
    check("칸 " + std::to_string(i + 1) + " (Python " + r.as<std::string>().substr(0, 6) + " m)",
      std::abs(dm - r.as<double>()), 1e-4);
  }
  std::printf(g_fail ? "\n결과: %d 건 다름\n" : "\n결과: 모두 같음\n", g_fail);
  if (g_edge) {
    std::printf("  (* %d 건은 시간이 딱 x.5 스텝인 구간이라 0.1 s 점 하나 차이, 끝 자세는 같음)\n", g_edge);
  }
  return g_fail ? 1 : 0;
}
