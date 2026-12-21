// 오픈암 도킹 판단 (ROS 없음, 12-16 밤 C++). 노드(src/openarm_dock_node.cpp)와 gtest(가짜 로봇 포함)가 같이 씀.
// 길: 사람이 한 번 몬 bag → 지역 지도 → 곧은 ⊐ 길 (scripts/build_openarm_route, 파이썬 · 노트북에서 한 번).
//   통로 입구 START → A → 오른 90° → B → 왼 90° → C → 왼 ~91.7° (3번 = 칸 앞 관문) → D 칸 안 → FINAL
// 사용자 결정 (12-16 19:57~20:02): '부드럽지만 정확하게', 다시 시도 없음, 칸 안 회전 없음. 허용 앞뒤 ±2 cm·옆 ±3 cm·±1.5°.
// 자세 (x, y, th) = 지도 좌표. T = odom → 지도 (지도 자세 = T ∘ odom). 점은 로봇 기준 (x 앞, y 왼쪽).
#pragma once

#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace openarm {

struct Pose {
  double x{0}, y{0}, th{0};
};
using P2 = std::array<double, 2>;
using Pts = std::vector<P2>;

double wrap(double a);
Pose compose(const Pose& a, const Pose& b);
Pose inverse(const Pose& a);
Pts apply_pose(const Pose& p, const Pts& pts);
Pose blend(const Pose& T, const Pose& M, double g);
Pts vox(const Pts& P, double cell);

// ---------- 로봇 몸 (예전 teach_core.py 와 같음) ----------
constexpr double HALF_L = 0.35, HALF_W = 0.30;
double side_gap(const Pts& p);
double front_gap(const Pts& p, double margin = 0.02);
double back_gap(const Pts& p, double margin = 0.02);  // 몸 뒤 (언도킹)
double turn_gap(const Pts& p);
// 줄 따라 앞으로 (예전 teach_core.fwd_cmd): 반환 {v, w}
std::array<double, 2> fwd_cmd(double U, double V, double h, double yaw, double goal, double v_prev, double v_max,
                              double dt, double k_lat = 3.0, double steer_max = 0.10471975511965977,
                              double w_max = 0.25, double acc = 0.25);

// 라이다 → 로봇 기준 점. 로봇 뒤 기둥 (12-16 bag: -159~-155°, 158~163°, 0.78 m) + 예전 마스크 둘 다 뺌.
Pts scan_pts(double angle_min, double angle_inc, const std::vector<float>& ranges, double laser_yaw, double laser_x,
             double r_min, double r_max);

// ---------- 지도 겹치기 (점-선 ICP, Huber) ----------
class MapRef {
 public:
  explicit MapRef(const Pts& pts, double cell = 0.02, int k = 10);
  Pts B, C, N;  // 점, 벽 조각 중심, 법선
  std::vector<int> crop(double cx, double cy, double r) const;
};

struct IcpRes {
  bool valid{false};
  Pose pose;
  double inlier{0}, rms{1};
  int n{0};
};
// fix_th: 방향은 guess 그대로 두고 앞뒤·옆만 (마커로 방향을 정한 뒤, D136)
IcpRes icp(const Pts& cur, const MapRef& ref, const Pose& guess, double r = 3.0, int nmax = 450, bool fix_th = false);
IcpRes locate(const Pts& cur, const MapRef& ref, const Pose& guess, double r = 3.0, int rounds = 2, bool fix_th = false);

// ---------- 아래 카메라 천장 마커 → 로봇 기준 마커 방향 (D136) ----------
// 카메라: 바퀴 축 앞 fwd, 높이 h, 위로 tilt 기울고 거꾸로 달림. 천장 높이 ceil. 마커 네 모서리 → 천장면에 내려 로봇 기준 c0→c1 방향.
// 크기는 안 맞음 (25 cm 마커가 18 cm 로 나옴, 12-17) → 방향만 씀. 마커 방향 + 로봇 방향 = 자리마다 거의 일정 (기준값).
struct CamModel {
  double fx{748.0}, fy{746.0}, cx{618.8}, cy{372.1};
  double tilt{36.0 * M_PI / 180}, h{0.61}, fwd{0.13}, ceil{3.16};
};
double marker_yaw(const std::array<P2, 4>& corners, const CamModel& cam);
// 대충 놓은 시작 자리: 격자 탐색 → {자세, 점수 0~1}
std::pair<Pose, double> coarse(const Pts& cur, const MapRef& ref, const Pose& guess, double xy = 0.4,
                               double xy_step = 0.05, double th = 0.3490658503988659, double th_step = 0.03490658503988659,
                               double r = 3.0, double cell = 0.04);

// ---------- 길 ----------
// 구간 = 사람이 간 길(2 cm 점, 곧은 곳은 폄). 앞에서 제자리 회전(turn)은 사람이 제자리에서 돈 곳에서만 (D134).
struct Leg {
  std::string name;
  Pts path;
  std::vector<double> vcap;  // 점마다 최대 속도 (0 = 없음 → 곡률 규칙). 만든 곡선(2번 코너)
  bool gate{false}, final{false}, turn{true}, fix{true};  // fix: 돈 뒤 서서 맞춤 (작은 꺾임은 odom 으로만 돌고 바로 감)
  double length() const;
  double start_heading() const;  // 처음 10 cm 방향
};
// 길 위 가장 가까운 곳: 간 거리 s, 옆 (+ = 길 왼쪽), 그곳 길 방향
// 칸 양옆 벽 (라이다, 앞 x0~x1, 옆 0.42~1.0 m): 왼·오 거리, 가운데 어긋남 = (왼 − 오)/2. 둘 다 보일 때만
struct Walls {
  bool ok{false};
  double left{0}, right{0}, offset{0};
};
Walls pocket_walls(const Pts& p, double x0, double x1);
struct Along {
  double s{0}, lat{0}, heading{0};
};
Along along(const Pts& path, double x, double y);
double heading_at(const Pts& path, double s);
P2 point_at(const Pts& path, double s);
struct Route {
  Pose start, final_pose;
  double front_gap{0.1};
  std::vector<Leg> legs;
  Pts map, fpts, stat;
  std::vector<Pose> human;  // 사람이 몬 자세 (시험용: 지나가 본 몸 자리)
};
Route load_route(const std::string& path);  // 못 읽으면 std::runtime_error

// ---------- 도킹 ----------
struct Params {
  // 동작 종류별 공통 값 (config/motion.yaml 과 같게, D135). 12-16 21:43 첫 완주: 0.05·0.04 m/s, 162 초
  double speed{0.25}, speed_d{0.06}, turn_speed{0.6};   // 12-17 두 배   // 접근(곧은·굽은 길) · 정밀 진입(칸 안) · 제자리 회전
  double accel{0.25}, decel{0.25}, curve_w{0.45};  // curve_w 0.08 = 21:43 실기에서 1번 코너 지나간 값       // 가속·감속 m/s², 굽은 길 회전 한도 rad/s (속도는 곡률로 자동)
  double turn_scale{1.06};
  // 달릴 때도 odom 회전에 곱함 (12-17 12:15 실기: 길 왼쪽 1.5~4 cm 에 계속 머묾 = 겹치기가 odom 보다 덜 돈 쪽으로 계속 밀어냄). 1.0 = 예전
  double drive_yaw_scale{1.06};                              // 실제 회전 / odom 회전 (12-16 실기: 90° 에 +5.6°, 98° 에 +5.9°)
  double side_stop{0.08}, front_stop{0.08}, turn_room{0.03};
  double head_tol{0.8 * M_PI / 180}, gate_lat{0.06}, gate_head{3.0 * M_PI / 180};  // 12-17: 관문 1° 는 라이다 흔들림(±2°)보다 작아 멈춤 → 3°, 더 돌기는 0.8° 넘을 때 (겹치기 20% 버림·관문 5장과 같이)
  double fix_inlier{0.45}, fix_rms{0.02};
  int marker_min{6};  // 12-17 12:15 실기: 서서 2 초에 7 장 → 8 장 기준이면 못 씀                     // 서서 맞출 때 마커 방향을 쓰려면 사진 몇 장 (못 모으면 2 초 기다리고 라이다만)
  double marker_wait{2.0};
  double lidar_sd{1.5 * M_PI / 180};     // 라이다 겹치기 방향 흔들림 (12-17 실기 ±2°)
  double marker_sd_model{0.5 * M_PI / 180};
  double marker_learn{0.5};              // 끝 방향 오차로 관문 마커 기준값을 고치는 비율  // 겹침 = 점-선 1.5 cm 안 비율. 실기 12-16 21:38 맞게 겹쳐도 52% → 55% 는 빡빡함
  double live_inlier{0.4}, live_jump{0.06}, live_jump_th{2.0 * M_PI / 180}, live_gain{0.5}, live_period{0.25};
  int live_reject_max{5};
  double final_trust{0.70};   // 12-20: 최종 겹침이 이보다 낮으면 최종 겹치기를 안 믿고 길 끝 값(옆·방향)으로 판정
  double final_near{0.60}, final_inlier{0.35}, final_jump{0.025}, final_jump_th{1.5 * M_PI / 180}, final_freeze{0.05};
  double straight_end{0.15}, pocket_len{0.75}, wall_gain{1.0}, steer_max{3.0 * M_PI / 180}, steer_max_d{3.0 * M_PI / 180}, stop_lead{0.0}, look{0.10}, pursuit{0.25};
  double turn_min{0.05}, settle{0.3}, still_v{0.003}, still_w{0.3 * M_PI / 180};
  // 길 따라가기 (12-17 11:23 실기 분석: 앞 점만 보는 pure pursuit → 곡선에서 몸이 6~9° 늦고 곧은 길 ±5~7° 흔들림)
  // 회전 = 속도 × 길 곡률 (미리 넣기) + k_head × (길 방향 − atan(k_lat × 옆) − 몸 방향) (되먹임). Nav2 RPP·Stanley 와 같은 생각
  double k_head{2.0}, k_lat{2.0}, ff_lag{0.25}, w_max{0.6};
  bool use_vcap{false};  // 12-17 사용자: 곡선도 직선처럼 빠르게 → 곡률 규칙 하나 (curve_w 0.45: 반지름 0.4 m 곡선 0.18 m/s)
  double decel_stop{0.10};  // 서는 곳 앞 감속 m/s² (0.25 m/s 에서 0.31 m 동안 스르륵)
  double head_tol_mid{2.0 * M_PI / 180};  // 관문 아닌 곳(id1)은 이보다 클 때만 다시 돎 (달리며 되먹임이 고침)  // 길 파일의 곡선 속도 (2번 곡선 0.10). false = 곡률 규칙(curve_w) 하나로
  double wall_ramp{0.15};  // 칸 벽을 처음 본 뒤 이 거리(m) 동안 벽 옆 값을 0 → 1 로 천천히 (갑자기 꺾이며 2.6° 흔들림)
  // 대기 자리 합류 (Nav2 가 통로 밖 넓은 곳에 대충 놓은 자리 → 가르친 길로 곡선으로 붙음, 12-17)
  double join_len{0.6}, join_turn{4.0 * M_PI / 180}, join_margin{0.03}, entry_lat{0.04}, entry_head{4.0 * M_PI / 180};
  double final_jump_max{0.06};   // 최종 30장 측정이 연달아 3번 서로 1 cm 안이면 이 만큼까지 받아들임 (12-17 12:50: 3~4 cm 어긋남을 다 버림)
  double marker_gate{2.0 * M_PI / 180};  // 마커와 라이다가 이보다 다르면 마커 안 씀 (기준값을 라이다 쪽으로 고침)
  double learn_gain{0.5}, learn_step{0.03}, learn_max{0.06}, learn_head_max{1.0 * M_PI / 180};  // 칸 자리(지도 좌표) 고치기: 끝 오차의 반, 한 번 3 cm, 모두 6 cm
  int reheading{1};
  bool transit{false};
  double exit_len{0.5};
  // 언도킹 (12-17 사용자: 칸 = 충전·home → 3번까지 뒤로 곧게 → L2 방향으로 돌고 → exit_len 직진 → Nav2)
  bool undock{false};
  double speed_back{0.15}, rear_stop{0.08};
  double exit_margin{0.10};  // 출구 직진 몸 여유 (지도+칸 판). 안 되면 L2 방향에서 오른쪽으로 5° 씩 최대 25° 비낌 (12-17: 칸 오른쪽 판 끝 4 cm)  // transit: 관문에서 L2 방향 그대로 더 직진 (출구 대기 자리 → Nav2, 12-17 사용자). 지도 몸 여유 검사  // 관문 앞(마지막 회전 전)까지만 가고 끝 (작업장 쪽 길 가르치기, 12-17)
  double tol_x{0.02}, tol_y{0.03}, tol_th{1.5 * M_PI / 180};
  double start_xy{0.6}, start_th{30.0 * M_PI / 180}, start_score{0.6};  // Nav2 가 넘겨줄 때 오차까지
  // 이어 가기 (12-22): 통로 안에서 멈춘 뒤 다시 켜면, 저장한 자리 주변에서 찾아 그 구간·그 지점부터 이어 감
  double resume_lat{0.10};                       // 길에서 옆으로 이만큼 안이어야 이어 감 (달릴 때 멈추는 기준과 같음)
  double resume_turn{10.0 * M_PI / 180};         // 길 방향과 이만큼 안이면 제자리에서 맞추고 이어 감 (더 크면 안 돎 → 입구로 빼기)
  int fix_scans{3}, final_scans{10};
  double dt{1.0 / 15.0};
};

enum class St { StartFix, Turn, Fix, Drive, Final, Back };

struct LiveReq {
  Pose guess;
  bool final{false};
};

class Docker {
 public:
  using Say = std::function<void(const std::string&, const std::string&)>;
  Docker(const Route& route, const Params& p, Say say);
  // 15 Hz. odom = 지금 odom 자세, pts = 새 스캔 (없으면 nullptr). 반환 {v, w}
  std::array<double, 2> step(double t, const Pose& odom, const Pts* pts);
  std::optional<LiveReq> live_request(double t, const Pose& odom_at_scan);
  // 마커 한 장: t = 사진 찍힌 때 (step 의 t 와 같은 시계), yaw = marker_yaw
  void add_marker(double t, int id, double yaw);
  // 자리마다 마커 기준값 "자리:id" → 마커 방향 + 로봇 방향 (rad). 파일로 읽고 끝나면 저장 (스스로 고침)
  std::map<std::string, double> marker_ref;
  void live_result(const IcpRes& res, bool final, const Pose& odom_at_scan);
  bool done() const { return has_result_; }
  bool ok() const { return ok_; }
  const std::string& text() const { return text_; }
  St state() const { return st_; }
  int leg() const { return leg_; }
  const std::vector<Leg>& legs() const { return legs_; }  // 합류 곡선이 붙은 지금 길
  bool has_T() const { return has_T_; }
  // odom (바퀴) → 회전을 drive_yaw_scale 배로 고친 odom 을 거쳐 지도 자세
  Pose pose_m(const Pose& odom) const { return compose(T_, corr(odom)); }
  Pose corr(const Pose& odom) const;
  std::optional<Pose> final_err() const { return final_err_; }
  const MapRef& map() const { return map_; }
  const MapRef& fref() const { return fref_; }
  // 서서 맞출 때 쓴 점·짐작·결과를 기록에 남김 (12-17: 3번 관문 흔들림을 나중에 다시 돌려 보려고)
  using Dump = std::function<void(const std::string&, const Pts&, const Pose&, const IcpRes&)>;
  void set_dump(Dump d) { dump_ = std::move(d); }
  // 칸 자리 학습 (12-17): 지도 좌표의 칸 자리를 최종 좌표로 (dx 앞, dy 왼) 옮김 → L3 직선·관문도 같이. 시작 전에 부름
  void apply_final_offset(double dx, double dy);
  // 끝난 뒤: 다음 실기에 쓸 옮김 (지금 옮김 − 끝 오차 × learn_gain, 한도 안). 끝 오차를 못 쟀으면 지금 값 그대로
  std::array<double, 2> learned_offset() const;
  std::array<double, 2> final_offset() const { return {off_x_, off_y_}; }
  // 이어 가기 (12-22): 멈춘 자리(지도 좌표)와 그때 구간. 시작 전에 set_resume, 끝난 뒤 resume_point 로 저장
  struct ResumePt {
    Pose pose;
    int leg{0};
  };
  void set_resume(const ResumePt& r) { resume_ = r; }
  // 실패로 끝났고 위치를 알고 있었으면 (통로 안에서 섬) 그 자리. 언도킹·시작 전 실패는 없음
  std::optional<ResumePt> resume_point() const;

 private:
  std::array<double, 2> fail(const std::string& why);
  void lane(int i, const Pose& pm, double& U, double& V, double& H, double& L) const;  // H = 길 방향 (look 앞)
  bool collect(const Pts* pts, int k, Pts& out, const std::string& tag);
  // 서서 맞춘 라이다 방향을 보이는 마커와 섞음 → 새 방향, 쓴 마커 설명
  double fuse_heading(const std::string& tag, double h_lidar, std::string& info, double& marker_w);
  void goto_(St s, double t);
  void reject(bool final);
  std::array<double, 2> st_start(double t, const Pose& odom, const Pts* pts);
  std::array<double, 2> st_turn(double t, const Pose& odom, const Pts* pts);
  std::array<double, 2> st_fix(double t, const Pose& odom, const Pts* pts);
  std::array<double, 2> st_drive(double t, const Pose& odom, const Pts* pts);
  std::array<double, 2> st_final(double t, const Pose& odom, const Pts* pts);
  std::array<double, 2> st_undock_start(double t, const Pose& odom, const Pts* pts);
  std::array<double, 2> st_back(double t, const Pose& odom, const Pts* pts);
  Pts back_path_;
  Pts fpts_raw_;  // 최종 30장 점 (칸 기준) → 몸 검사 때 지금 칸 자리로 옮겨 씀
  bool exit_path(const P2& g, double dir, Pts& out, double& used_deg);  // 언도킹: 칸 끝 → 관문 (뒤로)

  Params p_;
  Say say_;
  Dump dump_;
  std::vector<Leg> legs_;
  MapRef map_, fref_;
  Pose final_, start_;
  double front_stop_, front_gap_;
  Pose T_;
  bool has_T_{false};
  St st_{St::StartFix};
  int leg_{0};
  double t0_{-1}, now_{0};
  std::vector<Pts> buf_;
  double w_prev_{0}, v_prev_{0};
  int turns_{0}, rejects_{0};
  bool has_result_{false}, ok_{false};
  std::string text_;
  double live_t_{-1e9};
  std::optional<Pose> final_err_;
  bool has_prev_{false};
  double prev_t_{0};
  Pose prev_odom_;
  double still_t_{-1};
  double turn_gap0_{-1};
  struct Mk {
    double t;
    int id;
    double yaw;
  };
  std::vector<Mk> mk_;          // 지금 서서 모으는 동안 본 마커
  double collect_t0_{-1};
  std::string gate_key_;
  Walls wall_ref_;            // 최종 30장의 칸 벽 (목표)
  double wall_d_{0};          // 칸 벽으로 잰 옆 어긋남 (걸러서)
  bool has_wall_d_{false};
  double wall_s0_{0};             // 칸 벽을 처음 쓴 곳 (U)
  double join_end_{-1};           // 합류 곡선 끝 (0 번 구간 s). 지나갈 때 입구 검사
  double end_lat_{0}, end_head_{0};   // 마지막 구간 끝 옆·방향 (최종 겹침이 낮을 때 판정)
  Pts map_pts_;                   // 지도 점 (합류 곡선 몸 여유 검사)
  bool join(const Pose& p0);
  bool body_hits(const Pts& path, double margin) const;  // 길 위 몸 상자가 지도 점에 닿나      // 0 번 구간 앞을 지금 자리 → 길 합류 곡선으로 바꿈. 몸이 지도에 닿으면 false        // 관문에서 쓴 마커 기준값 (끝 방향 오차로 고침)
  double gate_w_{0};
  bool has_turn_tgt_{false};
  double turn_tgt_{0};
  double off_x_{0}, off_y_{0};
  std::optional<ResumePt> resume_;   // 이번에 쓸 이어 가기 자리
  bool resume_mid_{false};           // 구간 중간에서 이어 감: 돈 뒤 서서 맞추지 않고 바로 달림
  double resume_h_{0};               // 그때 맞출 방향 (그 지점의 길 방향)
  bool try_resume(double t, const Pose& odom, const Pts& P);
  std::vector<Pose> fcand_;  // 버린 최종 30장 고침 (지금 자세 기준) 연달아
  bool has_raw_{false};
  Pose raw_last_, c_last_;  // 마지막 바퀴 odom 과 그 고친 odom  // 이번 회전의 odom 목표 방향 (turn_scale 반영)
};

}  // namespace openarm
