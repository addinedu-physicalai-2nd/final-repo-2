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

// STOPPED 뒤 "됐어": 공구를 제자리에
std::string recover(MissionIO & io, const std::string & tool, const std::string & gave, double yaw,
  const std::string & pick, std::optional<int> slot, bool by_policy, bool policy_mid, bool near_slot);

// 공구 → (칸, 집기 경로 이름)
std::pair<std::optional<int>, std::string> pick_path(const std::string & tool, const std::vector<std::string> & slots,
  const std::function<bool(const std::string &)> & has_path);

std::string fmt(const char * f, double v);               // printf 한 값 (파이썬 f'{v:.2f}' 등)

}  // namespace mobile_robot_mission
