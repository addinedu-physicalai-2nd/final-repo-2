// go_area 판단 (ROS 없음, 12-17 C++ 전환). 노드(go_area_server)는 이걸 부르고 Nav2·도킹 자식만 다룸.
//
// 하는 일: "자리 이름" → 할 단계 [빠지기(언도킹) → Nav2 이동 → 도킹].  Nav2 opennav_docking 의 DockRobot
// (대기 자리까지 이동 → 도킹 하나의 액션)·UndockRobot 과 같은 모양. 도킹 자체는 자리마다 다른 실행 파일 (docks.yaml 표).
//
// 도킹 상태 (~/.ros/mobile_dock_state, 한 줄 "<docked|undocked|unknown> <자리>"):
//   도킹 시작·언도킹 시작 = unknown (칸에 반쯤 들어갔을 수 있음) → 성공하면 docked / undocked.
//   unknown 이면 움직이지 않고 FAILED (사람이 칸 밖으로 옮긴 뒤 파일을 지움). 예전(파이썬)은 실패해도 예전 값이 남아
//   칸 안에서 Nav2 로 출발할 수 있었음.
// 경유점: 방향 없는 자리(node…)는 Nav2 경로가 그 부근을 지나갈 때만 찍고 감 (route_core.py 그대로, D125).
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace mobile_robot_navigation::goarea
{

struct Area
{
  std::string name;
  double x = 0, y = 0, yaw = 0;
  bool has_yaw = false;            // 방향 없음 = 경유점
  bool ready = false;              // 좌표가 정해졌는지 (새 맵에서 save_area 전이면 false)
  std::string dock;                // 도킹 이름 (docks.yaml), "" = 도킹 없음
  double margin = -1;              // 맵 검사 몸 여유 m (-1 = 기본 0.20). 좁은 곳에 일부러 둔 자리만 (이유를 주석으로)
  double radius = -1;              // 경유점: 경로가 이 안으로 지나가야 들름 m (-1 = 노드 파라미터 via_radius)
  std::string pre;                 // 먼저 서서 방향을 맞출 넓은 자리 (좁은 곳에서 제자리 회전 금지, 12-17 밤). "" = 없음
  bool approach_only = false;      // 다른 자리의 pre 로만 쓰임 (출발 자리 판단에서 뺌)
};

struct Dock
{
  std::string name, package, exec;
  std::string origin;              // 빠진 뒤 출발 이름 (routes 키). 오픈암 = home (칸에서 언도킹 → 출구). "" = 자리 이름
  std::string params_file;         // 패키지 share 안 상대 경로 ("" = 없음), 예 config/motion.yaml
  std::vector<std::string> args, undock_args;   // "이름:=값"
};

// 자리 사이 정해 둔 길 (12-17 사용자): "출발>도착" → 들를 경유점 순서. 빈 목록 = 바로 (경유점 없음).
// 없는 쌍은 예전처럼 Nav2 경로가 지나가는 경유점을 고름. Open-RMF 길 그래프와 같은 생각 (오픈암 통로를 Nav2 가 거슬러 가지 않게).
struct Route
{
  std::string from, to;
  std::vector<std::string> via;
};

struct Areas
{
  std::vector<Area> nodes;
  std::vector<Dock> docks;
  std::vector<Route> routes;
  // 문 (12-17 밤 D151 차선책): 이 두 경유점 사이는 Nav2 대신 'a 에 서서 b 를 보고 → 직선 따라 곧게' (어느 방향이든)
  std::vector<std::pair<std::string, std::string>> doors;
  bool is_door(const std::string & a, const std::string & b) const;
  const Route * route(const std::string & from, const std::string & to) const;
  const Area * find(const std::string & n) const;
  const Dock * dock(const std::string & n) const;
};

// areas.yaml (nodes:) + docks.yaml (docks:) 글 → Areas. 틀리면 예외 (무엇이 틀렸는지)
Areas parse_areas(const std::string & areas_yaml, const std::string & docks_yaml);

// 도킹 상태
struct DockState
{
  enum Kind { UNDOCKED, DOCKED, UNKNOWN } kind = UNDOCKED;
  std::string area;                // DOCKED·UNKNOWN 일 때 어느 자리
};
DockState parse_state(const std::string & text);      // 빈 글 = UNDOCKED. 예전 형식(자리 이름만) = DOCKED
std::string state_text(const DockState & s);

// 할 단계
struct Step
{
  enum Kind { UNDOCK, NAV, DOCK } kind;
  std::string area;                // UNDOCK: 빠질 자리, NAV·DOCK: 목적지
  std::string dock;                // UNDOCK·DOCK: 도킹 이름
};
struct Plan
{
  bool ok = false;
  bool already = false;            // 이미 그 자리에 도킹해 있음 → 바로 성공
  std::string why;                 // ok=false 일 때 이유 (사람 말)
  std::vector<Step> steps;
};
// use_dock=false: 도킹 자리라도 Nav2 도착까지만 (시험용, 예전 -p dock:=false)
Plan plan(const Areas & a, const DockState & s, const std::string & target, bool use_dock = true);

// 자식 실행 인자: [실행 파일 경로, --ros-args, (--params-file 경로), -p a:=b …]
std::vector<std::string> dock_argv(const Dock & d, bool undock, const std::string & pkg_prefix,
  const std::string & pkg_share);

// 경유점 (route_core.py 와 같음)
struct XY { double x, y; };
// 출발 이름: 이번에 빠진 도킹이 있으면 그 origin (오픈암 = home), 아니면 지금 자리에서 max_d 안의 가장 가까운 목적지 이름 ("" = 모름)
std::string origin_of(const Areas & a, const std::string & undocked_from, XY now, double max_d);
// 들를 경유점: 정해 둔 길이 있으면 그 순서 (fixed=true), 없으면 pick_vias
std::vector<std::string> choose_vias(const Areas & a, const std::string & origin, const std::string & to,
  const std::vector<XY> & path, double radius, double skip, bool & fixed);
// 경로가 radius(경유점에 radius 가 있으면 그것) 안으로 지나가는 경유점 이름을 경로 순서대로 (출발점·목적지가 그 점 skip 안이면 뺌)
std::vector<std::string> pick_vias(const std::vector<XY> & path, const Areas & a, XY start,
  double radius, double skip, std::optional<XY> goal);
struct Pose2 { double x, y, yaw; };
// 경유점들 + 목적지 → 자세들. 경유점 방향 = 다음 점을 향함
std::vector<Pose2> through_poses(const std::vector<std::string> & names, const Areas & a, const Area & goal);

// Nav2 기본 navigate_through_poses BT 의 RemovePassedGoals radius 만 바꿈 (1곳이 아니면 예외)
std::string bt_with_pass_radius(const std::string & xml, double radius);
// Nav2 기본 BT 의 복구 동작 중 '몸을 움직이는' Spin(1.57 rad)·BackUp(0.30 m) 을 뺌 (12-17 밤 D151).
//   엉덩이가 축 뒤 0.52 m 라 좁은 문·통로에서 제자리 돌기·뒤로 가기는 박는 동작. 남는 복구 = 지도 지우기·기다리기 → 다시 계획.
//   두 노드가 각각 정확히 1곳이 아니면 예외 (Nav2 판이 바뀐 것 — 모르고 지나가지 않게)
std::string bt_without_motion_recovery(const std::string & xml);

// save_area: [(x, y, yaw)] 평균 (각은 원 평균), 뒤로 back m 옮김
Pose2 mean_pose(const std::vector<Pose2> & p);
Pose2 back_off(const Pose2 & p, double back);
// 재는 동안 움직인 양: 평균(뒤로 옮기기 전)에서 가장 먼 점까지 m. (예전 파이썬은 뒤로 옮긴 뒤 재서 back>5 cm 면 늘 거절)
double max_spread(const std::vector<Pose2> & p, const Pose2 & mean);
// areas.yaml 글에서 name 줄만 새 자리로 (dock 등 다른 값·주석은 그대로). 없으면 nodes: 끝에 추가.
// via=true: 경유점 = {x, y} 만 (방향 없음 → Nav2 경로가 그 부근을 지날 때만 찍음, 문 앞 등)
std::string set_area(const std::string & text, const std::string & name, const Pose2 & p, const std::string & note = "",
  bool via = false);

// 문 통과로 경유점 끊기 (door_transit 켰을 때): 정해 둔 경유점 순서에서 연속한 문 쌍 (a, b) 마다
//   [a 전 경유점들] → a 에 섬 → b 로 곧게. 남은 경유점은 rest 로 (그 뒤 목적지까지 보통 Nav2)
struct Transit
{
  std::vector<std::string> vias;   // a 까지 가며 지나갈 경유점
  std::string a, b;
};
// 켤 때 위치 (12-17 밤): 도킹해 있고 그 도킹의 origin 자리(오픈암 = home)가 저장돼 있으면 그 자세. 아니면 없음 (원점·2D Pose Estimate)
std::optional<Pose2> start_pose(const Areas & A, const DockState & s);

std::vector<Transit> door_legs(const Areas & A, const std::vector<std::string> & names, std::vector<std::string> & rest);

// 맵 (map_server 의 pgm + yaml): 자리 검사용. 막힌 칸 = 0, 빈 칸 = 254
struct Grid
{
  int w = 0, h = 0;
  double res = 0.05, ox = 0, oy = 0;
  std::vector<uint8_t> px;          // 위 줄부터 (pgm 순서)
  uint8_t at_xy(double x, double y) const;   // 지도 좌표 → 칸 값 (밖이면 205)
};
Grid load_grid(const std::string & map_yaml_text, const std::string & pgm_bytes);
// 몸 직사각형(반 길이 hl·반 폭 hw) 테두리 ~ 가장 가까운 막힌 칸 m (안에 걸치면 음수)
double body_clearance(const Grid & g, double x, double y, double yaw, double hl, double hw);
// 점 ~ 가장 가까운 막힌 칸 m
double point_clearance(const Grid & g, double x, double y);
// 바퀴 축 기준 몸 (축 앞 front·뒤 back, 반 폭 hw) 의 여유 m
double axle_body_clearance(const Grid & g, double x, double y, double yaw, double front, double back, double hw);
// 문 통과 미리 보기: start 자리에서 (start.yaw → a→b 직선 방향) 제자리로 돌고, b 까지 곧게 가는 동안 몸 여유의 최솟값 m
//   (5° · 5 cm 간격으로 봄). 어디서 가장 좁았는지 worst 에 (x, y)
double transit_clearance(const Grid & g, const Pose2 & start, XY b, double front, double back, double hw, XY * worst = nullptr);

// 먼저 돌기 (12-18 실기, D153): Nav2 구간을 시작하기 전, 다음 점 t 쪽과 지금 방향이 min_turn 넘게 다르면 돌 방향(rad).
//   (DWB 는 길이 뒤에 있으면 아주 작은 회전만 내며 머뭇거리고, Smac(앞으로만)은 좁은 곳에서 크게 꺾지 못함). t 가 min_dist 안이면 없음
std::optional<double> face_yaw(const Pose2 & p, XY t, double min_turn, double min_dist = 0.5);
// 제자리에서 p.yaw → to_yaw (짧은 쪽) 로 도는 동안 몸 여유 최솟값 m (5° 간격)
double rotate_clearance(const Grid & g, const Pose2 & p, double to_yaw, double front, double back, double hw);

// 문틈 찾기 (12-18 실기 D156): 라이다 점(몸 좌표, 앞 +x·왼쪽 +y) 중 앞 x0~x1 m·옆 ±ymax m 안에서 가장 안쪽의 왼쪽·오른쪽 점 = 문틀 안쪽 면.
//   폭이 wmin~wmax 면 ok, center = 문틈 가운데의 옆 위치 (왼쪽 +). 긴 통로에서 amcl 앞뒤 오차(10~15 cm)로 문틀에 닿던 것 → 실제 문을 보고 맞춤
struct DoorGap { bool ok = false; double center = 0, width = 0, left = 0, right = 0; };
DoorGap door_gap(const std::vector<XY> & pts, double x0, double x1, double ymax, double wmin, double wmax);
// 문 가운데 (12-18 D166, 문은 라이다로 넘음): 몸 좌표 점 중 앞 x0~x1·옆 ±ymax 안의 가장 안쪽 왼쪽(l)·오른쪽(r) 점.
//   둘 다 있고 폭이 실제 문 폭 W 에 맞으면 (l+r)/2, 아니면 몸에 가까운(near 안) 한쪽만 믿고 l - W/2 또는 r + W/2. 못 찾으면 nullopt.
//   (12-18 실기: 문틀 옆면이 비스듬해 한쪽은 늘 안 보이거나 바깥 벽이 잡힘 → 양쪽을 요구하면 늘 실패)
std::optional<double> door_center(const std::vector<XY> & pts, double W, double x0, double x1, double ymax, double near);
// 지도에서 a→b 선분을 따라 옆으로 빈 칸 폭의 최솟값 m (= 문틈 폭). 라이다 문틈을 믿을지 비교용 (12-18 D158)
double map_gap_width(const Grid & g, XY a, XY b, double max_half = 1.0);

// 직선 따라 붙기 (go_area approach, 12-17 밤): 목적지 (gx, gy) 를 지나는 gyaw 방향 직선을 따라감. 한 번의 명령 (20 Hz 로 부름)
//   직선 위 앞 점(0.15~0.25 m, 직선과 ±0.7 rad 까지)을 봄, 방향이 20° 넘게 틀어졌으면 제자리에서 천천히 돎, 도착하면 gyaw 로 2° 안까지 맞춤
struct ApproachCmd
{
  double v = 0, w = 0;
  bool done = false;
  bool aligning = false;     // 도착해서 방향만 맞추는 중 (다음 부를 때 넘김)
};
ApproachCmd approach_step(const Pose2 & p, double gx, double gy, double gyaw, double speed, double wmax, bool aligning);
// 위 제어를 바퀴 모델로 흉내 (dt 0.05, velocity_smoother 가감속 1.8 m/s²·2.0 rad/s²) → 가는 동안 몸 여유 최솟값 m.
//   문 통과 전 미리 보기: 곧은 줄만 보면 도착 오차 10 cm 에서 괜히 멈춤 (실제는 직선으로 붙으며 감, 12-17 밤 오프라인 비교)
double approach_clearance(const Grid & g, const Pose2 & start, double gx, double gy, double gyaw, double speed, double wmax,
  double front, double back, double hw, XY * worst = nullptr, Pose2 * end = nullptr);

// localize: amcl 공분산 → 흔들림 (x·y cm, 방향 °), 모였나 (x·y ±xy_ok_cm 안, 방향 ±yaw_ok_deg 안)
struct Spread { double x_cm, y_cm, yaw_deg; };
Spread spread_from_cov(double cxx, double cyy, double cyawyaw);
bool converged(const Spread & s, double xy_ok_cm, double yaw_ok_deg);

}  // namespace mobile_robot_navigation::goarea
