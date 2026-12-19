// 가르치기·도킹 상태 머신 (ROS 없음) — 12-15 D107 C++ 전환. 파이썬 dock_teach.py·dock_assembly.py 와 같은 순서·숫자.
// 노드는 매 틱(50 Hz)마다 Input 을 채워 step() → Output(바퀴 명령·로그·도킹 서버 요청)을 내보내기만 함.
// 시간은 초(노드의 steady 시계). 시뮬레이션 시험: test/test_dock_machine.cpp
#pragma once

#include <array>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mobile_robot_docking/dock_core.hpp"
#include "mobile_robot_docking/scan_match.hpp"

namespace mobile_robot_docking
{

struct Frame
{
  Rec rec;
  double t{0};      // 받은 시각
  // 찍은 시각 (같은 시계로 바꾼 사진 헤더 시각, 음수 = 모름 → 받은 시각으로). D114: 사진이 늦게 오면 멈춘 뒤 받은 사진도
  // 움직이기 전 모습일 수 있음 (12-15 18:11 실기: 천장 앞뒤가 매번 2배, 중간점 옆이 1.3배 넘어감 + 마커 노드 영상 10초에 1~5장)
  double t_cap{-1};
};

struct Input
{
  double now{0};
  std::optional<SE2> odom;            // 마지막 /odom (없으면 nullopt)
  double odom_rx{-1e9};               // 마지막 /odom 받은 시각
  std::optional<std::string> arm;     // /arm/state (없으면 nullopt)
  std::vector<Frame> table, ceiling;  // 지난 틱 뒤로 새로 받은 사진 전부
  std::vector<Pts> scans;             // 지난 틱 뒤로 새로 받은 라이다 스캔 (로봇 좌표, 노드가 거름)
  std::optional<std::pair<bool, int>> align_result;   // 도킹 서버 결과가 이번 틱에 왔으면
  double cam_hz{-1};                  // 아래 카메라 영상이 들어오는 빠르기 (장/초, 음수 = 모름 → 검사 안 함, D111)
};

struct Output
{
  bool send{false};
  double v{0}, w{0};
  std::string align_request;          // 비어 있지 않으면 이 dock_id 로 도킹 서버를 부름
  bool cancel_align{false};
};

using LogFn = std::function<void(const std::string & icon, const std::string & text)>;

struct Common
{
  Vec3 cam{0.13, 0.0, 0.61};
  double cam_pitch{36.0};
  double speed{0.03};                 // 가까이서 맞추기·가르치기 후진 (기록하며 천천히)
  // 속도 3단 (D111, 12-15 실기 "느리다"): 멀리 가는 줄(시작점↔중간점·빠지기)은 빠르게, 들어가는 줄은 중간, 마무리는 speed.
  // 모두 핑키(ros-repo-2) 식으로 출발은 가속 제한, 끝은 남은 거리에 비례해 줄임 (ramp_speed)
  // 12-15 17:40 실기 뒤 사용자 "50% 더" (D112): 0.08·0.05 → 0.12·0.075, 회전 0.3 → 0.45
  // D117 (사진 늦음을 없앤 뒤 사용자 '실무처럼 더'): 멀리 0.12 → 0.2, 가속 0.15 → 0.25 + 가속도 변화 제한(jerk 1.0 m/s³, S자),
  // 회전 0.45 → 0.6 rad/s·각가속 0.8 → 1.2. 들어가는 줄(테이블 아래, 실시간 보정)은 0.075 그대로
  // D120 (사용자: 돌 때·빠르게 갈 때 휘청) 0.2 → 0.15, 가속 0.25 → 0.15, jerk 1.0 → 0.5, 회전 0.6 → 0.35·각가속 1.2 → 0.6.
  // 들어가기는 speed_enter = 멀리의 절반 (사용자: id10 이 보이면 50% 줄여 부드럽게)
  double speed_far{0.15}, speed_enter{0.075};
  double accel{0.15};                 // m/s²
  double jerk{0.5};                   // m/s³ (S자 출발·멈춤)
  double turn_max{0.35};              // rad/s
  double turn_accel{0.6};             // rad/s²
  // 최소 회전 반경 (D119): |w| ≤ |v| / min_radius → 두 바퀴가 늘 같은 방향으로 굴러감. 느릴 때 크게 꺾으면 안쪽 바퀴가 서거나
  // 거꾸로 돌아 한쪽 바퀴를 축으로 휘청 (12-15 19:43 실기, 사용자). 실무: Nav2 Regulated Pure Pursuit 의 최소 회전 반경. 0 = 끔
  double min_radius{0.5};
  // 아래 카메라가 이보다 느리게 1초 넘게 들어오면 멈춤 (12-15 17:08 실기: 15 → 1.5장/초로 떨어지다 죽음, D111)
  double cam_min_hz{5.0};
  // 회전 보정 (D113): 실제로 돈 각 = yaw_scale × odom 이 말한 각. 12-15 17:48 실기: 중간점 옆 고치기가 매번 1.3~1.5배 넘어감
  // (+46.4 → −13.3 → +6.6 → −3.2 mm), 앞뒤(곧게)는 정확 → 회전만 틀림 = 바퀴 사이 거리(유효 폭) 오차 (UMBmark 의 회전 오차).
  // odom 을 받을 때마다 '로봇 기준 움직임'의 각만 이만큼 키워 다시 쌓음. 1.0 = 그대로
  double yaw_scale{1.0};
  bool need_arm{true};
  double odom_stale{0.5};
  double rate{50.0};
  // 명령이 odom 에 보이기까지 늦음 = /odom 와이파이(0.1~0.2초) + 바퀴가 따라가는 늦음. 그만큼 미리 멈춤 (D108)
  // 12-15 실기: 최저 회전 0.05 rad/s 에서 0.72° 넘어감 → 약 0.25초
  double lead{0.25};
};

// 한 번에 들어가기 (D121): 남은 거리에 따라 기울임·속도를 바꾸고, id10 이 보이면 안 서고 목표를 서서히 갱신
struct SmoothCfg
{
  double s_mid{0.365};          // 여기까지 id10 을 못 보면 서서 예전처럼 찾기 (안 보인 채 테이블 밑으로 안 감)
  double far{0.45}, near{0.35}; // 남은 거리 > far: 기울임 steer_far, near~far: steer_mid, < near (테이블 밑): steer_near
  double steer_far{12.0}, steer_mid{4.0}, steer_near{0.7};
  double slow_at{0.55};         // 남은 거리가 이보다 작으면 speed_enter 로 (jerk 제한으로 부드럽게 줄임)
  double th_rate_deg{0.5};      // id10 평균 방향으로 줄 방향을 옮기는 빠르기 (°/s) — 방향 흔들림을 쫓지 않게
  double pos_alpha{0.2};        // id10 위치로 목표를 옮기는 비율 (사진마다)
  double pos_step{0.002};       // 사진 한 장에 목표를 옮기는 최대 (m) = 15 Hz 면 3 cm/s
};

// 공통: 멈춰 재기·줄 따라 가기·제자리 돌기·odom 끊김 확인
class MachineBase
{
public:
  MachineBase(Common c, LogFn log);
  virtual ~MachineBase() = default;
  bool finished() const {return finished_;}
  bool ok() const {return ok_;}
  const std::string & stage() const {return stage_;}       // 'ceiling' 이면 노드가 천장 마커를 도킹 서버로 넘김
  const std::string & why() const {return why_;}
  double odom_gap() const {return odom_gap_;}
  int odom_n() const {return odom_n_;}
  Output step(const Input & in);
  void abort(const std::string & why);                      // Ctrl+C·에러: 바퀴 0 + 끝

protected:
  virtual void tick(const Input & in) = 0;
  virtual void on_abort(const std::string &) {}             // 에러·Ctrl+C 때 기록 남기기 (가르치기 경로·도킹 jsonl)
  std::optional<double> last_table_t_;                      // 테이블 마커가 마지막으로 잡힌 시각
  bool arm_ok_now_{false};                                  // 이번 틱의 팔 판단 (반복 사이 확인용)
  std::string arm_text_{"None"};
  void finish(bool ok, const std::string & why = "");
  void say(const std::string & icon, const std::string & text) {if (log_) {log_(icon, text);}}
  SE2 pose() const;                                         // 끊겼으면 예외 (std::runtime_error)
  bool arm_ok(const Input & in) const;
  bool ready_check(const Input & in);                       // 준비 (최대 3초). true = 계속 기다림/끝남 판단은 안에서

  // ---- 멈춰 재기 ----
  void start_measure(const std::string & which, int frames, double timeout, double settle = 0.3);
  bool measuring() const {return meas_.active;}
  std::optional<Rec> measure_result() const {return meas_.result;}

  // ---- 줄 따라 ----
  // v_max 음수 = c_.speed (가까이서 맞추기)
  void start_lane(const SE2 & goal, bool forward, double stop_at, double max_dist = 1.3, double steer_deg = 6.0,
    std::optional<Rec> live = std::nullopt, double v_max = -1.0, double k_lat = 3.0);
  bool driving() const {return lane_.active;}
  // 보이면 그대로 들어가기 (D120): 줄 가다 id10 을 n 장 보면 안 서고 끝냄 / 모은 사진 / 속도 이어 받기
  void lane_until_frames(int n) {lane_.until_frames = n;}
  void lane_smooth(const SmoothCfg & c) {lane_.smooth = true; lane_.sc = c;}
  bool lane_blind() const {return lane_.blind;}
  int lane_seen_n() const {return lane_.n_seen;}
  int lane_until() const {return lane_.until_frames;}
  const std::vector<std::pair<Rec, SE2>> & lane_seen() const {return lane_.seen;}
  std::array<double, 3> lane_carry() const {return {lane_.v_prev, lane_.a_prev, lane_.w_prev};}
  void lane_restore(const std::array<double, 3> & c) {lane_.v_prev = c[0]; lane_.a_prev = c[1]; lane_.w_prev = c[2];}
  SE2 lane_goal() const {return lane_.goal;}

  // ---- 라이다 모으기 (멈춘 채 secs 초) ----
  void start_scans(double secs);
  bool scanning() const {return scan_.active;}
  const Pts & scan_points() const {return scan_.acc;}
  int scan_count() const {return scan_.n;}

  // ---- 제자리 ----
  void start_turn(double heading, double tol_deg = 0.15, double timeout = 8.0);   // 예측으로 넘어감을 없애서 0.3 → 0.15° (D108)
  bool turning() const {return turn_.active;}

  void stop_wheels() {stop_ticks_ = 5;}
  void drive(double v, double w) {out_.send = true; out_.v = v; out_.w = w;}
  // 지난 lead 초 동안 보낸 명령으로 간 거리·돈 각 (odom 이 아직 못 보여 준 만큼, D108)
  std::pair<double, double> unseen_motion() const;

  Common c_;
  Quat cam_q_;
  std::optional<SE2> raw_odom_;                             // /odom 그대로 (회전 보정 전)
  std::vector<std::pair<double, SE2>> pose_hist_;           // 지난 3초 자세 (늦게 온 사진을 '찍을 때 자세' 와 짝지음, D115)
  std::optional<SE2> pose_at(double t) const;
  double told_lag_{0};                                      // 늦음 로그는 처음 한 번 + 0.3초 넘게 달라질 때만
  SE2 raw_pose() const {pose(); return *raw_odom_;}         // 끊김 확인은 pose() 와 같이
  Output out_;
  std::string stage_;
  double now_{0};
  std::optional<SE2> odom_;
  double odom_rx_{-1e9};

private:
  void run_measure(const Input & in);
  void run_lane(const Input & in);
  void run_turn(const Input & in);
  void run_scans(const Input & in);

  struct Meas
  {
    bool active{false};
    std::string which;
    int frames{0};
    double t_collect{0}, t_end{0};
    std::vector<Rec> recs;
    std::vector<double> ages;                               // 쓴 사진들의 늦음 (받은 시각 − 찍은 시각)
    double lag{0};                                          // 이번에 받은 사진 중 가장 큰 늦음 (그만큼 더 기다림, 최대 2초)
    std::optional<Rec> result;
  } meas_;
  struct Lane
  {
    bool active{false};
    SE2 goal, p0;
    bool forward{true};
    double stop_at{0}, max_dist{1.3}, steer{6.0};
    std::optional<Rec> live;
    double v_max{0.03}, v_prev{0}, a_prev{0}, k_lat{3.0}, w_prev{0};
    int until_frames{0};                                    // > 0: id10 을 이만큼 보면 바퀴를 세우지 않고 줄을 끝냄 (D120)
    bool smooth{false}, blind{false};                       // 한 번에 들어가기 (D121) / id10 을 못 본 채 s_mid 에 옴
    SmoothCfg sc;
    int n_seen{0};
    double th_sx{0}, th_sy{0};
    std::vector<std::pair<Rec, SE2>> seen;                  // 그 사진들과 찍을 때 자세
  } lane_;
  struct Scans
  {
    bool active{false};
    double t_end{0};
    Pts acc;
    int n{0};
  } scan_;
  struct Turn
  {
    bool active{false};
    double heading{0}, tol{0}, t_end{0}, w_prev{0};
  } turn_;
  LogFn log_;
  bool finished_{false}, ok_{false};
  std::string why_;
  int stop_ticks_{0};
  struct Cmd {double t, v, w;};
  std::vector<Cmd> cmd_hist_;                               // 보낸 명령 (늦음 보상)
  std::optional<double> ready_t0_;
  double odom_gap_{0};
  int odom_n_{0};
  double last_odom_rx_{-1e9};
  std::optional<double> cam_low_since_;                     // 카메라가 느려진 시각
};

// ---------------- 가르치기 ----------------
struct TeachParams
{
  double max_back{1.2}, mid_margin{0.10}, start_extra{0.20};
  double min_mid{0.10};               // 12-18: 아래 카메라가 틀어져 id10 이 짧게만 보일 때 낮춤 (예 0.05)
  ScanParams scan;                    // 라이다 정답 스캔 (r 반지름 안)
  double lidar_secs{1.5};
};

struct PathPoint
{
  double t, s, lat, dth;
  std::string m;
  double x, y, z, yaw;
};

struct TeachResult
{
  Rec final_rec, mid, start_ceiling;
  std::optional<Rec> final_ceiling, mid_ceiling;
  double s_lost{0}, s_mid{0}, s_start{0};
  double mid_lat{0}, mid_dth{0}, start_lat{0}, start_dth{0};
  Pts lidar_final;                    // 최종 자리 라이다 (정답 스캔, trim 한 것). 비면 라이다 없음
  int lidar_scans{0};
};

class TeachMachine : public MachineBase
{
public:
  TeachMachine(Common c, TeachParams p, LogFn log);
  const TeachResult & result() const {return res_;}
  const std::vector<PathPoint> & path() const {return path_;}
  // 후진이 끝났을 때 (성공·실패) 한 번 true → 노드가 _path.json 을 씀
  bool path_ready() const {return path_ready_;}
  const std::string & path_result() const {return path_result_;}
  int gate_n() const {return gate_.n();}
  double gate_last_s() const {return gate_.last_s();}

protected:
  void tick(const Input & in) override;

private:
  enum class S {Ready, Final, FinalCeil, FinalLidar, Back, ToMid, Mid, MidCeil, ToStart, Start, Done};
  void back_done(const std::string & st);
  TeachParams p_;
  S s_{S::Ready};
  TeachResult res_;
  SE2 p0_;
  void on_abort(const std::string & why) override;
  BackGate gate_;
  std::vector<PathPoint> path_;
  double t_back_{0};
  bool path_ready_{false};
  std::string path_result_;
  double t0_{0};
};

// ---------------- 도킹 ----------------
struct DockParams
{
  Rec final_rec, mid_rec;
  double s_mid{0.3}, s_start{0.6};
  double tol_xy{0.03}, tol_yaw_deg{1.0}, mid_tol_lat{0.005}, side_back{0.20}, entry_steer{3.0};
  // 중간점에서 방향은 느슨하게 (D108): 들어가는 줄(3° 한도 직진)이 방향을 맞춤. 0.5° 는 40 cm 마커 각도 흔들림(0.28°)과 비슷해 왔다 갔다 함
  double mid_tol_yaw_deg{1.5};
  bool skip_align{false};
  int repeat{1};
  // 천장 정렬 (D109): 우리 상태 머신이 천장 마커 15장으로 시작점까지 얼마나 벗어났나 → 가까우면 그대로, 멀면 돌기·곧게·돌기.
  // Nav2 도킹 서버는 목표가 바로 밑이면 좌우로 빠르게 흔듦(12-15 실기) → 지도로 멀리서 올 때만 (use_dock_server)
  Rec start_ceiling;
  bool has_start_ceiling{false};
  bool use_dock_server{false};
  // 천장(3.7 m)은 옆이 잡음으로 몇 cm 씩 흔들림 → 천장으로는 앞뒤·방향만 맞추고, 옆은 10 cm 넘을 때만 (빠졌다 다시).
  // 나머지 옆은 중간점까지 줄(최대 6°)과 중간점 옆 고치기가 맞춤. 90° 돌아 옆으로 가지 않음 (12-15 시뮬: 잡음 6.6 cm 를 쫓아 81° 돎)
  double align_tol_xy{0.05}, align_tol_lat{0.10}, align_tol_yaw_deg{3.0}, align_side_back{0.20};
  int align_tries{3};
  // 회전 보정 재기 (D113): 0 이 아니면 첫 중간점에서 멈춘 채 id10 을 보며 ±이 각만큼 돌아 '마커로 본 실제 각 / odom 각' 을 잼
  // (라이다 안 씀: 공장은 사람이 지나다님). 잰 값을 바로 써서 그 판을 계속 도킹
  double calib_turn_deg{0.0};
  // 방향 고정 (D114, 핑키 corridor.match 의 phi_fixed): 천장·중간점에서 '자리' 는 마커 위치로만, 방향은 이번 판에 잰 값들의 평균.
  // 마커 방향은 보는 자리마다 1~2° 다르게 나와 (마커까지 거리 × 그 각) 만큼 자리가 튐 → 천장 3 m 면 ±5~10 cm (18:11 실기 6판 앞뒤 ±10 cm 왔다 갔다)
  bool heading_hold{true};
  // 재기 짧게 (D117): 사진이 늦지 않게 된 뒤 (compose) 테이블 마커는 10장·멈춘 뒤 0.15초 (천장·회전 보정은 15장 그대로)
  int table_frames{10};
  // 옆 고치기 = 이어진 곡선 (D117, 독립 검토: 'Z' = 뒤로 가며 줄 쪽으로 틀고 → 앞으로 줄 따라, 제자리 회전 없음).
  // 기울임 한도 side_steer°, 옆 이득 side_k_lat (1/m: 1/8 = 12.5 cm 마다 옆 오차가 e 분의 1). side_pivot_lat 넘게 크면 예전 '돌고 곧게 돌기' (D112)
  double side_steer{15.0}, side_k_lat{8.0}, side_pivot_lat{0.045};   // 가짜 로봇: 4.5 cm 까지 한 번에·도착 방향 0.3° 안, 5.3 cm 는 도착 방향 2.1° 남음
  // 중간점 옆 측정이 실제보다 크게 나옴 (12-15 실기 고칠 때마다 1.25~1.48배, 원인 미확정 — 사진 늦음·회전·마커 크기는 확인해서 아님).
  // 고칠 목표를 (1 − side_gain) 만큼 덜 옮김. 1.0 = 그대로. 원인을 찾으면 1.0 으로
  double side_gain{0.75};
  double fin_turn_max_deg{5.0};
  // 앞뒤는 넉넉히 (D119, 사용자: 테이블과 평행·옆이 중요하고 앞뒤는 cm 단위로 넉넉해도 됨). 최종 앞뒤 한도·마무리 앞뒤 고치기 기준.
  // 중간점 앞뒤는 들어가는 줄이 거리로 맞추니 거의 상관없음 → mid_tol_along
  double tol_along{0.02}, mid_tol_along{0.03};
  // 보이면 그대로 들어가기 (D120, 사용자 + 독립 검토 '더 나은 변형', Nav2 도킹과 같은 흐름): 시작점 줄을 따라 가다 id10 이
  // live_frames 장 보이면 안 서고, 옆 live_max_lat 안이면 속도 절반(speed_enter)으로 마커 위치를 보며 곡선으로 테이블 밑까지.
  // 옆이 크면 서서 예전 중간점 고치기. 예전 중간점(s_mid)까지 안 보이면 예전처럼 천천히 찾기
  bool live_approach{true};
  int live_frames{5};
  double live_max_lat{0.03}, live_max_yaw_deg{5.0}, live_steer{6.0}, live_k_lat{5.0};
  // 시작점 줄의 옆 치우침 학습 (D120): 12-15 실기 중간점 처음 옆이 늘 +2.7±0.3 cm (천장으로 잡은 줄이 테이블 줄과 어긋남).
  // 처음 보였을 때 옆 차이의 60% 씩 더해 다음 판에 씀. 노드가 ~/dock_snaps/dock_bias_<자리>.json 으로 남김
  double approach_bias{0.0};
  // 한 번에 들어가기 (D121, 기본): 시작점에서 멈춘 채 천장 ceil_frames 장 → (방향이 smooth_turn_deg 넘게 틀렸을 때만 제자리 회전) →
  // 시작점부터 최종까지 한 번의 이어진 움직임 (멈춤·옆 고치기·후진 없음). 옆은 사용자 허용 ±3 cm 라 테이블 밑에선 방향(평행)만 맞춤.
  // 실패(옆 tol_xy 넘음 등)면 시작점으로 곧게 빠져 처음부터 한 번 더 (Nav2 재시도와 같음, 평소엔 안 씀). 독립 검토 2건 (D117·D121)
  bool smooth_approach{true};
  SmoothCfg smooth;
  int ceil_frames{30};
  double smooth_turn_deg{15.0}, smooth_k_lat{4.0}, finish_turn_min_deg{0.7};
  int smooth_tries{2};       // 최종에서 옆이 맞으면 이 각까지 제자리 회전으로 마무리 (D118)
  // 먼저 시작점으로 (D127): Nav2(go_area) 도착은 지도 위치(amcl) 오차만큼 시작점에서 벗어남 (12-16 실기 −72 cm·+52 cm, 옆 12~19 cm).
  // 한 번에 들어가기는 시작점 근처(옆 4~10 cm)를 가정 → 천장으로 잰 시작점에서 이만큼 넘게 벗어나면 먼저 시작점으로 간 뒤 다시 잼.
  // 시작점보다 테이블 쪽이면 테이블 밑일 수 있어 몸 방향 그대로 똑바로 stage_back 뒤까지 빠진 뒤에만 돎 (Nav2 opennav_docking 의
  // staging pose 와 같은 생각: 지도로는 대충, 마지막은 표식 기준으로)
  double stage_ahead{0.05}, stage_behind{0.30}, stage_lat{0.10}, stage_back{0.25}, stage_max{1.5};
  int stage_tries{2};
  // 시작점까지만 (D127, save_area 로 go_area 자리를 저장할 때): 최종 자리(id10 보임)면 id10 으로 줄을 잡고 그 줄 따라 똑바로
  // 천천히 s_start 만큼 뒤로 → 천장 id0 로 확인하고 섬 (가르치기 후진과 같은 길). id10 이 안 보이면 천장으로 먼저 시작점으로
  bool stop_at_start{false};
  double bias_gain{0.3};     // 줄 치우침 학습 반영 비율 (D123: 0.6 은 판마다 ±14 mm 우연 오차까지 따라가 -50→-39→-53 mm 로 출렁임)
  double table_settle{0.15};
  // 반복 측정 중 '목표 밖'(위치는 잼)이면 기록만 하고 다음 판 계속 (D111). 마커를 못 본 실패는 위치를 몰라 멈춤
  bool keep_going{true};
  Pts lidar_ref;                      // 가르칠 때 최종 자리 라이다 (없으면 라이다 비교 안 함)
  ScanParams scan;
  double lidar_secs{1.0};
  std::string align_dock_id{"assembly_align"};
};

struct RunResult
{
  int run{0};
  bool ok{false};
  std::string why;
  bool has_mid_first{false};
  double mid_along_mm{0}, mid_lat_mm{0}, mid_yaw_deg{0};
  int mid_fixes{0}, entries{0};
  bool has_final{false};
  double along_mm{0}, lat_mm{0}, yaw_deg{0}, sec{0};
  // 라이다 바깥 측정 (D108): 가르친 자리 기준 지금 로봇 (카메라 값과 같은 방향: 앞 +, 왼쪽 +)
  bool has_lidar{false}, lidar_ok{false};
  double lidar_along_mm{0}, lidar_lat_mm{0}, lidar_yaw_deg{0}, lidar_inlier{0}, lidar_rms_mm{0};
  std::string lidar_why;
};

class DockMachine : public MachineBase
{
public:
  DockMachine(Common c, DockParams p, LogFn log);
  // 한 판이 끝날 때마다 하나씩 (노드가 jsonl 에 씀). take 하면 비움
  std::vector<RunResult> take_results();
  const std::vector<RunResult> & all_results() const {return all_;}
  std::optional<double> calib_result() const {return calib_k_;}   // 회전 보정을 쟀으면 (노드가 파일로 남김)
  std::optional<double> bias_result() const {return bias_out_;}   // 시작점 줄 옆 치우침을 새로 배웠으면 (D120)
  const std::vector<std::array<double, 2>> & calib_samples() const {return calib_pairs_;}   // (odom 각, 실제 각) rad

protected:
  void tick(const Input & in) override;

private:
  enum class S {Ready, UndockMeasure, UndockBack, UndockCeil, Align, AlignMeasure, AlignMove, Stage, ToMid, Seek, MidMeasure, MidFix, Calib, Enter, FinMeasure, Retreat, FinishTurn,
    FinishAlong, RetryBack,
    Verify, VerifyLidar, Undock, Pause, Done};
  void on_abort(const std::string & why) override;
  void begin_run();
  void start_to_mid();
  void start_mid();
  void mid_next();
  void start_enter();
  void finish_along();
  void start_verify();
  void end_run(bool ok, const std::string & why);
  void summary();
  std::string fix_kind_;
  int fix_step_{0};
  double side_h_{0};                                        // 옆 고치기: 중간점을 향한 방향
  SE2 side_goal_;
  SE2 pred_;                                                // 보이면 들어가기: 천장 시작점 + 학습한 치우침으로 예상한 최종 자리
  double bias_{0};
  std::optional<double> bias_out_;
  void approach_decide();                                           // 옆 고치기 목표 줄 (측정 배율만큼 덜 옮긴 줄, D117)
  bool side_pivot_{false};
  // 회전 보정 재기 (D113)
  int calib_step_{0};
  bool calib_meas_{false};
  double calib_raw0_{0}, calib_g0_{0}, calib_target_{0};
  std::vector<std::array<double, 2>> calib_pairs_;
  std::optional<double> calib_k_;
  std::vector<double> ceil_th_, mid_th_;                    // 이번 판에 잰 방향들 (방향 고정의 평균)
  SE2 held_goal(const SE2 & p, const Rec & now, const Rec & taught, std::vector<double> & ths);
  void calib_next();
  double fx_{0};
  bool run_open_{false};
  DockParams p_;
  S s_{S::Ready};
  int run_{0}, k_{0}, entry_{0};
  RunResult cur_;
  std::vector<RunResult> pending_, all_;
  double t_run0_{0}, pause_until_{0};
  SE2 final_, fin_;
  ForwardGate seek_{5, 0.15};
  SE2 seek_p0_;
  bool align_wait_{false};
  bool verify_good_{false};
  std::optional<SE2> start_goal_;     // 천장으로 잰 시작점 (odom). 있으면 중간점까지 이 줄로
  int align_try_{0}, align_step_{0};
  int stage_try_{0}, stage_step_{0};   // 먼저 시작점으로 (D127)
  double stage_h_{0};
  bool align_turn_{false}, align_side_{false}, align_along_{false}, align_fwd_{true};
  ScanRef lidar_ref_;
  bool has_lidar_ref_{false};
};

}  // namespace mobile_robot_docking
