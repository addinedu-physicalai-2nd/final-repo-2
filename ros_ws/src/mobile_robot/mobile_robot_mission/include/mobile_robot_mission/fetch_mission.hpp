// 가져와줘·넣어줘·정리 임무 상태 머신 (ROS 없음) — 파이썬 fetch_mission.py 를 그대로 옮김 (12-14 C++ 전환 ⑤).
// 실제 동작은 MissionIO 가 함 (노드 = ROS·팔·정책·바퀴, 시험 = 파이썬이 남긴 호출 기록을 되돌려 줌).
// 상태 흐름·규칙·이유는 fetch_mission.py 의 설명과 docs/ENGINEERING_LOG.md (D22·D40·D51·D54·D55·D60) 그대로.
#pragma once

#include <functional>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "mobile_robot_mission/handover.hpp"
#include "mobile_robot_mission/json.hpp"

namespace mobile_robot_mission
{

constexpr double GRASP_MIN = 48.2;
constexpr int P3 = 3;          // pick_slot<N> 의 칸 위 점 (모방학습 시작)
constexpr int RESUME = 6;      // 정책이 쥐고 위로 뺀 뒤 이어 갈 점

std::string tool_name(const std::string & tool);         // driver → 드라이버 (모르면 그대로)

struct PolicyResult
{
  bool success = false;
  std::string reason, message;
};

// 임무가 부르는 것 (파이썬 io 객체와 같은 이름·뜻)
class MissionIO
{
public:
  virtual ~MissionIO() = default;
  virtual void set_state(const std::string & s) = 0;
  virtual void say(const std::string & text) = 0;
  virtual void log(const std::string & text) = 0;
  virtual void event(const std::string & icon, const std::string & text) = 0;
  virtual std::string arm_state() = 0;
  virtual bool has_path(const std::string & name) = 0;
  // extra = 파이썬 **extra (start·end·qs·grip·open_here 중 준 것만). (받아들여졌나, 이유)
  virtual std::pair<bool, std::string> arm_run(const std::string & seq, const std::string & after, bool reverse,
    const Json & extra) = 0;
  virtual std::string arm_wait() = 0;
  virtual bool cancelled() = 0;
  virtual std::optional<PolicyResult> run_policy(const std::string & name, const std::string & tool,
    std::optional<int> slot) = 0;
  // 'pull' / 'confirm' / 'timeout' / 'cancel' / 'hot' / 'slip'. remind_at 초 뒤 remind() 를 한 번
  virtual std::string wait_take(double timeout, double remind_at, const std::function<void()> & remind) = 0;
  virtual Json path_q(const std::string & name) = 0;       // [q dict]
  virtual std::vector<bool> path_slow(const std::string & name) = 0;
  virtual Json hand_calib() = 0;                           // 없으면 null
  virtual Json arm_pose() = 0;                             // q dict 또는 null
  virtual Json arm_sense() = 0;                            // {grip_pos, q, cur, grip_temp}
  virtual Json hand_frame() = 0;                           // /person/wrists 한 장 또는 null
  virtual double now() = 0;
  virtual void sleep(double sec) = 0;
  virtual bool hand_camera_ok() = 0;
  virtual bool hand_camera_paused() = 0;
  virtual bool front_sees_person() = 0;
  virtual std::optional<double> person_dist() = 0;
  virtual std::pair<bool, std::string> drive_to(double target) = 0;
  virtual bool turn(double deg) = 0;
  virtual bool follow_off() = 0;
  virtual void record(const std::string & cmd) = 0;
  virtual void mission_record(const Json & rec) = 0;
  virtual Json slot_put(int slot) = 0;
  virtual void set_slot_put(int slot, const std::string & how) = 0;
  virtual bool use_pull() const = 0;
  virtual double dist_tol() const = 0;
  virtual double dist_max_move() const = 0;
  virtual double last_drive_yaw() const = 0;
  virtual std::string last_said() const = 0;
  virtual std::string strftime(const char * fmt) = 0;     // 기록 시각 (시험에선 고정 값)
};

// 손 건네기 설정 (파이썬 hand dict, 노드 파라미터)
struct HandCfg
{
  double hfov = 70.0, deadband = 4.0, max_turn = 20.0, turn_sign = 1.0, look_sec = 6.0;
  double grace_sec = 2.0, dir_tol = 20.0, settle_sec = 0.3, peek_sec = 1.0, react_sec = 1.5, min_give_dist = 0.6;
  std::vector<double> search_offsets{30.0, -30.0};
};

struct Cancelled : std::exception {};

struct MissionOptions
{
  double take_timeout = 30.0, grasp_min = GRASP_MIN;
  int pick_retry = 1;
  std::optional<HandCfg> hand;
  std::string pick;                                       // "" = pick_<tool>
  std::optional<int> slot;
  bool policy = false;
  int policy_retry = 1;
  double approach_up = 0.3, start_up = 0.1;
};

class FetchMission
{
public:
  FetchMission(MissionIO & io, const std::string & tool, const MissionOptions & o = {});
  virtual ~FetchMission() = default;
  virtual std::string run();                              // 'DONE' / 'FAILED' / 'STOPPED'

  // 멈춘 뒤 정리(recover)에 넘길 것
  std::string tool, pick, name, gave;                     // gave: "" / "give" / "pose"
  std::optional<int> slot;
  double hand_yaw = 0.0, target_off = 0.0;
  bool by_policy = false, policy_mid = false, near_slot = false;
  Json log_rec;

  std::string put_back();
  void begin_rec(const std::string & kind);
  void end_rec(const std::string & result);
  void state(const std::string & s) {io_.set_state(s);}

protected:
  MissionIO & io_;
  double take_timeout_, grasp_min_;
  int pick_retry_;
  std::optional<HandCfg> hand_;
  Json hand_target_;                                      // 내민 자세 (null = 고정 give)
  std::optional<std::string> hand_side_;
  bool policy_;
  int policy_retry_;
  double approach_up_, start_up_;
  std::optional<std::string> ask_hand_;

  void ev(const std::string & icon, const std::string & text);
  void slot_put(const std::string & how);
  bool arm(const std::string & seq, const std::string & after, bool reverse = false, const Json & extra = Json::object());
  void check_cancel();
  void rec(const std::string & cmd);
  virtual std::string run_body();
  bool pick_by_path(int start = 1);
  std::string pick_by_policy();
  bool approach_p3();
  Json above_p3(const Json & pts, double k);
  bool to_start();
  bool home_from_p3();
  std::string release();
  bool grasped();
  void turn_back();
  void turn_by(double deg);
  std::optional<bool> present();                         // true 내밂 / false 고정 give / nullopt 뻗지 않음
  std::optional<std::pair<double, double>> look(std::pair<double, double> ref, double sec);
  double target_dir() const {return target_off - hand_yaw;}
  double person_dir(const Json & msg, const Json & p) const;
  bool in_target_dir(const Json & msg) const;
  bool person_here(double sec = 1.0);
  std::optional<double> person_u();
  bool search_person();
  bool room_to_give();
  bool dist_ready(const Json & calib);
  bool fit_once(double D);
  std::string fail();
  std::string done_tail(const std::string & r);           // run() 의 마무리 (Cancelled → STOPPED)
};

class StoreMission : public FetchMission
{
public:
  StoreMission(MissionIO & io, const std::string & tool, int slot, const std::string & pick, MissionOptions o = {});
  std::string run() override;

protected:
  static constexpr int RECEIVE_RETRY = 1;
  std::string run_body() override;
  Json give_pose();
  std::string back_empty();
  std::string go_home_empty(const Json & pts);
};

// 칸 → 칸 옮기기 (12-17, 반납: OMX 가 1번(주슬롯) → 2번(보조슬롯), 오픈암 오른팔이 2번에서 집어 감).
// 집기 = 가져와줘와 같음 (정책이 켜진 칸이면 정책으로 쥐고 RESUME 부터, 아니면 pick_slot<from> 좌표) → pick_slot<from> 끝 자세.
// 넣기 = pick_slot<to> 를 거꾸로 (끝 자세 → 칸 위 → 그리퍼 열기 → home, 넣기는 좌표 D49).
// 두 경로의 끝 자세가 같아야만 함 (tray_seq.json: pick_slot1·2 의 7번 점이 같은 '나르는 자세') — 다르면 팔이 경로 밖으로
// 곧게 가므로 시작하지 않음. 멈춘 뒤 "됐어": 넣는 중이었으면 to 칸에, 집는 중이었으면 from 칸에 넣음 (place_pick·place_slot).
class MoveMission : public FetchMission
{
public:
  MoveMission(MissionIO & io, const std::string & tool, int from, int to, MissionOptions o = {});
  std::string run() override;
  bool placing = false;                                   // 넣는 중 (멈추면 to 칸으로 정리)
  int from_slot, to_slot;
  static constexpr double SAME_POSE_DEG = 2.0;            // 끝 자세가 같다고 보는 관절 차이 (그리퍼 빼고)

protected:
  std::string run_body() override;
};
// 오픈암 트레이에서 받기 (12-19). 오픈암이 공구를 담은 트레이를 고정 자세로 들고 있고 핑키는 openarm 에 도킹.
// 1) pick_slot<from>(=3, 3점: home·최고점·트레이 위) 로 트레이 위 → 정책(칸+공구별 모델)으로 쥐고 칸 위 높이로 듦
// 2) 쥔 채 최고점(경로 2번 점)으로 올라가 WAIT_CLEAR — 메인이 오픈암에 트레이를 치우게 한 뒤 confirm 을 보냄
// 3) confirm → pick_slot<to>(=1) 의 끝 점(나르는 자세)으로 천천히 → 그 경로를 거꾸로 = 칸 위 → 열기 → home (넣기는 좌표, D49)
//    최고점과 나르는 자세는 둘 다 몸 위 높은 자세, 관절 차이 ≈25° (12-19 tray_seq 확인) → 경로 없이 곧게 이음
// wait_sec 안에 confirm 이 없으면: 트레이 위로 돌아가 정책 place(쥐었던 자리에 내려놓기) → home → FAILED (오래 들면 어깨 과부하)
class TakeMission : public FetchMission
{
public:
  TakeMission(MissionIO & io, const std::string & tool, int from, int to, double wait_sec, MissionOptions o = {});
  std::string run() override;
  bool placing = false;                                   // 1번 칸으로 가는 중 (멈추면 to 칸으로 정리)
  bool held_high = false;                                 // 쥐고 최고점까지 올라옴 (멈추면 to 칸에 좌표로 넣기)
  int from_slot, to_slot;
  double wait_sec;
  static constexpr int HIGH = 2;                          // pick_slot<from> 의 최고점 (1부터 센 점 번호)

protected:
  std::string run_body() override;
  std::string put_back_to_tray(const std::string & why);
};

// 두 경로의 끝 자세 관절 차이 중 가장 큰 값 (그리퍼 빼고, 도). 경로가 비면 nullopt
std::optional<double> end_pose_gap(const Json & a, const Json & b);

// STOPPED 뒤 "됐어": 공구를 제자리에
std::string recover(MissionIO & io, const std::string & tool, const std::string & gave, double yaw,
  const std::string & pick, std::optional<int> slot, bool by_policy, bool policy_mid, bool near_slot);

// 공구 → (칸, 집기 경로 이름)
std::pair<std::optional<int>, std::string> pick_path(const std::string & tool, const std::vector<std::string> & slots,
  const std::function<bool(const std::string &)> & has_path);

std::string fmt(const char * f, double v);               // printf 한 값 (파이썬 f'{v:.2f}' 등)

}  // namespace mobile_robot_mission
