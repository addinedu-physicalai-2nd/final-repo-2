// 조립 셀 계획 + 집기 스킬 (omx_bi_record.ready_poses + omx_right_pickplace.plan + omx_cell_infer 의 auto-pick 이식)
// ROS 없음. 팔 입출력은 ArmIface 로 받아서 실제 팔(SagArm)·미리 계산(DryArm) 모두 같은 코드로 돌림.
#pragma once

#include "assembly_robot_arm/kinematics.hpp"
#include "assembly_robot_arm/paths.hpp"
#include "assembly_robot_arm/zones.hpp"

#include <array>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace arm_core
{

// 헛잡음 (mission 에서 다시 시도할 수 있게 따로 구분)
struct GripMiss : std::runtime_error
{
  using std::runtime_error::runtime_error;
};

// ---------------------------------------------------------------- 설정 (omx_cell_infer 기본값)
struct CellConfig
{
  std::string teach_left = "teach_left.yaml";
  std::string teach_right = "teach_right.yaml";
  // 준비 자세
  double ready_dth_l = 12.0;         // deg
  double ready_dth_r = -35.0;        // deg
  Vec5 home_l = (Vec5() << 0.0, -1.55, 1.45, 1.45, 0.0).finished();
  Vec5 home_r = (Vec5() << 0.0, -1.55, 1.45, 1.45, 0.0).finished();
  // 그리퍼
  double g_open_l = 0.28, g_open_r = 0.88;
  double g_close_l = 0.0, g_close_r = 0.0;
  double squeeze = 0.03;
  double g_miss_l = 0.06, g_miss_r = 0.05;
  // 소켓 (왼팔) 쥐는 높이: "teach" / "median" / "mean" / mm 숫자
  std::string socket_z = "75";
  double grip_dz_l = 0.0;
  std::array<double, 5> socket_slot_dz{{0.0, 0.0, 2.0, 0.0, 0.0}};   // mm
  std::array<double, 5> socket_slot_dr{{0.0, 0.0, 0.0, 0.0, 0.0}};   // mm (+ 바깥)
  // 플러그 (오른팔) 쥐는 높이: "teach" / "mean" / mm 숫자, + 보정 mm
  std::string plug_z = "teach";
  double plug_dz = -3.0;
  std::array<double, 5> plug_slot_dz{{0.0, 0.0, 0.0, 0.0, 0.0}};   // mm, plug_dz 에 더함
  // 속도 배율
  double ik_fast = 2.2, ik_speed = 1.5;
  // 동작 선택
  bool merge_ik = true, hop = true, grip_fast = true, left_via_home = false, pick_sequential = false;
  bool product_zone = false;
  double plug_slow_zone = 0.025, hop_up = 0.05, hop_lift = 0.04;
  double min_dist = 0.045;
  // 완성품 놓기 (near: IK 로 목표 칸 위까지, 그다음 정책)
  double place_transit_z = 0.165, place_r_in = 0.135, near_clear = 0.015, place_zone_margin = 0.008;
  bool bi_cut_release = true;        // 결합 끝: 오른팔이 bi_lift_wait 만큼 뽑아 올린 뒤 왼팔이 옆으로 비킴
  double bi_lift_wait = 0.025, carry_margin = 0.025;
  bool place_parallel = true;
  std::optional<double> g_min_l, g_min_r = 0.0;   // 그리퍼 절대 하한
  bool sag_comp = true;
  double sag_gain = 0.8;
  double pull_lift = 0.012;          // 왼팔 소켓 쥔 뒤 수직으로 드는 높이 (m) — 낮으면 당길 때 트레이 턱에 걸림
  // 오른팔 기하 (omx_right_pickplace 기본값)
  double j4_offset = 0.0;
  double r_transit_z = 0.155, r_in = 0.12, min_up = 0.03, insert_dz = 0.02;
  double plug_below = 0.015, plug_top = 0.012, product_top = 0.012, zone_r = 0.025;
  double left_socket_bottom = 0.0675;
  bool teach_tilt = false;
  // 배달: 완성품 칸 위 ↔ deliver_drop 직선 최고 속도 (m/s, 배율 안 곱함). 칸에서 수직 집기는 slow_speed
  double deliver_speed = 0.25;
};

// ---------------------------------------------------------------- 티칭
struct TeachEntry
{
  Vec5 q;
  std::optional<double> grip;
};
std::map<std::string, TeachEntry> load_teach_file(const std::string & path);

struct LeftSlot
{
  std::string name;
  Vec3 G;       // 쥐는 점
  Vec5 seed;
  double roll;
  Vec3 d;       // 반지름 방향 (수평)
};

struct RightPose
{
  std::string name;
  Vec5 q;       // 모델 관절값
  Vec3 G;
  Vec3 d;
  double roll;
  Vec3 gd;      // 집기·놓기 공구 방향
  std::optional<double> grip;
  double tilt_deg() const;
};

struct UpPose
{
  Vec3 p;
  Vec5 q;       // 모델
};

struct LeftParams
{
  double approach = 0.030, release = 0.003, inner_r = 0.160, inner_z = 0.058;
  double slow_speed = 0.030, mid_speed = 0.060, fast_vel = 0.9, arc_vel = 0.8;
  double pull_lift = 0.012, ready_dth = 12.0;
};

struct RightParams
{
  double slow_speed = 0.03, mid_speed = 0.06, arc_vel = 0.8, fast_vel = 0.8;
  double transit_z = 0.155, r_in = 0.12, min_up = 0.03, plug_below = 0.015, product_below = 0.0;
};

// ---------------------------------------------------------------- 계획 결과
struct CellPlan
{
  CellConfig cfg;
  // 왼팔
  LeftParams la;
  StandZone stand;
  std::vector<LeftSlot> l_slots;
  Vec5 qLM;            // 티칭 M_hold
  Vec5 qL;             // ready_L
  Vec3 pL;
  // 오른팔
  RightParams ra;
  Vec5 off = Vec5::Zero();            // raw ↔ model (model = raw + off)
  std::vector<RightPose> plugs, prods;
  RightPose m;
  std::vector<std::optional<UpPose>> plug_up, prod_up;
  UpPose m_above, m_lift;
  Vec5 qR_raw;         // ready_R
  Vec3 pR;
  std::vector<TrayZone> zones_all;     // 플러그 + 완성품 트레이 (모두 차 있음)
  std::vector<TrayZone> zones;         // 오른팔 돌아가는 경로 검사 (완성품 트레이는 product_zone 일 때만)
  std::vector<TrayZone> zones_hop;     // 낮은 관절 이동 검사 (완성품 트레이 +8 mm)
  RightParams ra_place;                // 완성품 들고 갈 때 (이동 높이·원 반지름을 녹화와 같게)
  std::vector<TrayZone> zones_place;   // 완성품 트레이 +place_zone_margin
  Vec3 insert_E;       // 결합 기준: 오른팔 손끝 - 왼팔 손끝 (티칭)
  // 배달 (티칭에 product1~5_grip, deliver_drop 이 있을 때만)
  std::vector<RightPose> pgrips;                 // 완성품 트레이에서 쥔 자세
  std::vector<std::optional<UpPose>> pgrip_up;   // 그 칸 위 (수직으로 뽑아 올린 점)
  std::optional<RightPose> drop;                 // 빅핑키 트레이 위 놓는 자세

  Vec5 to_model(const Vec5 & raw) const {return raw + off;}
  Vec5 to_raw(const Vec5 & model) const {return model - off;}
};

// 티칭 두 파일과 설정으로 계획 (Python 순서 그대로: ready_L IK 는 오른팔 티칭이 joint5 한계를 넓히기 전에)
CellPlan make_plan(const CellConfig & cfg, std::vector<std::string> * log = nullptr);

// 오른팔: 지지점에서 수직으로 올라간 점 (solve_up)
UpPose solve_up(const RightPose & p, double z_target, double minimum, const Vec3 & d_end = down(), double step = 0.01);

// ---------------------------------------------------------------- 팔 인터페이스
class ArmIface
{
public:
  virtual ~ArmIface() = default;
  virtual std::optional<Vec5> arm_cmd() const = 0;               // 마지막으로 보낸 관절 (raw)
  virtual Vec5 wait_js() = 0;                                    // 현재 관절 (raw, 5)
  virtual void send_points(const Traj & pts, const std::string & label, bool settle = false) = 0;
  virtual void move(const Vec5 & q, std::optional<double> grip, const std::string & label,
    std::optional<double> vel = std::nullopt) = 0;
  virtual void grip(double g, const std::string & label) = 0;
  virtual void set_grip_target(double g) = 0;
  virtual double grip_hold(double g_close, double squeeze, const std::string & label) = 0;
  virtual bool dry() const {return false;}
  Vec5 cmd_or_js() {auto c = arm_cmd(); return c ? *c : wait_js();}
};

// 미리 계산용: 보내지 않고 관절 점만 모음
class DryArm : public ArmIface
{
public:
  explicit DryArm(const Vec5 & q0) : cmd_(q0) {pts.push_back(q0);}
  std::vector<Vec5> pts;
  std::optional<Vec5> arm_cmd() const override {return cmd_;}
  Vec5 wait_js() override {return cmd_;}
  void send_points(const Traj & p, const std::string &, bool) override;
  void move(const Vec5 & q, std::optional<double>, const std::string &, std::optional<double>) override;
  void grip(double, const std::string &) override {}
  void set_grip_target(double) override {}
  double grip_hold(double, double, const std::string &) override {return 1.0;}
  bool dry() const override {return true;}

private:
  Vec5 cmd_;
};

// 완성품 든 오른팔을 목표 칸 위로 (place_go_near 의 오른팔 부분)
struct PlaceNearPlan
{
  Traj pts;                 // 내리기 + 돌아가기 (raw)
  double t_down = 0;        // 앞부분 수직 내리기 시간 (그동안 왼팔 정지)
  double t_clear = 0;       // release: 오른팔이 소켓을 뽑아 올릴 때까지 왼팔 대기
  std::vector<Vec5> check;  // 왼팔 출발 뒤 오른팔 자세들 (거리 검사용, raw)
  Vec5 q_near;              // 도착 자세 (raw)
  double dz_extra = 0;      // 완성품 바닥이 옆 칸 윗면보다 위 (m)
  bool lowered = false;
};

// ---------------------------------------------------------------- 스킬
using Logger = std::function<void(const std::string &)>;

class CellSkills
{
public:
  CellSkills(const CellPlan & plan, Logger log = nullptr);

  // 왼팔: 소켓 칸 i(0~4) 집어서 ready_L 까지. other_q = 그동안 멈춰 있는 오른팔(raw) → 거리 검사
  void left_pick(int i, ArmIface & arm, const std::optional<Vec5> & other_q = std::nullopt);
  // 오른팔: 플러그 칸 i(0~4) 집어서 ready_R 까지. other_q = 왼팔(raw)
  void right_pick(int i, ArmIface & arm, const std::optional<Vec5> & other_q = std::nullopt);
  // 왼팔만 ready_L 로 (other_r: 멈춰 있는 오른팔 raw)
  void left_to_ready(ArmIface & left, const Vec5 & other_r);
  // 오른팔 ready_R 로 (바로 가거나 돌아서)
  void right_to_ready(ArmIface & right);

  // 두 팔 미리 계산: 동시에 해도 되는지 (최소 거리)
  double dry_pick_distance(int si, int pi, const Vec5 & ql_raw, const Vec5 & qr_raw);

  // 오른팔 낮은 이동 (실패하면 nullopt, why 에 이유)
  std::optional<Traj> hop_points(const Vec5 & cur_raw, const Vec5 & target_raw, double below, double z_min,
    std::string * why);
  // 오른팔: 위로 들고 안쪽 원으로 돌아 목표로
  Traj right_route_to(const Vec5 & q_raw, const Vec5 & target_raw, double below,
    const std::vector<TrayZone> & zones, const RightParams * ra = nullptr);
  // 완성품: 목표 칸(1~5) 위까지 오른팔 경로. filled = 지금 차 있는 칸 (목표 칸은 false)
  PlaceNearPlan plan_place_near(int target, const std::array<bool, 5> & filled, const Vec5 & cur_right_raw);
  // 오른팔: 쥔 플러그를 플러그 칸 i(0~4) 에 도로 내려놓고 칸 위로 (배달이 결합 전에 끼어들 때)
  void right_place_back(int i, ArmIface & arm, const std::optional<Vec5> & other_q = std::nullopt);
  // 배달: 완성품 칸 k(0~4) 위로 가서 수직으로 쥐고 뽑아 올림 (칸 위에서 끝). filled = 지금 차 있는 칸 (k 포함)
  void deliver_pick(int k, ArmIface & arm, const std::array<bool, 5> & filled,
    const std::optional<Vec5> & other_q = std::nullopt);
  // 배달: 완성품 든 채 드롭 자세까지 직선 → 놓기 → next(0~4) 칸 위까지 직선 (-1 이면 ready_R).
  // filled = 지금 차 있는 칸 (방금 꺼낸 칸은 false)
  void deliver_drop(ArmIface & arm, const std::array<bool, 5> & filled, int next,
    const std::optional<Vec5> & other_q = std::nullopt);
  // 왼팔 경로가 오른팔 자세들과 떨어진 최소 거리
  double min_distance(const std::vector<Vec5> & left_q, const std::vector<Vec5> & right_raw) const;
  // 왼팔 당겨오기 (pull_route)
  std::vector<std::pair<std::string, Traj>> pull_route(const LeftSlot & s, const Vec5 & q_grip, Vec3 * ready);

  const CellPlan & plan() const {return P_;}

private:
  void far_from(const Vec5 & other, const Traj & pts, bool left) const;
  void say(const std::string & s) const {if (log_) {log_(s);}}
  const CellPlan & P_;
  Logger log_;
};

}  // namespace arm_core
