// 팔 동작 판단 (ROS 없음) — 파이썬 mobile_robot_arm/arm_core.py + arm_node.py 의 판단 부분을 그대로 옮김 (12-14 C++ 전환 ④).
// 정답 = 파이썬. tests/arm_golden.py 가 만든 test/arm_golden.json 과 gtest 로 비교 (같은 입력 → 같은 출력).
// 단위는 LeRobot (팔 −100~100, 그리퍼 0~100). 라디안은 to_rad.
#pragma once

#include <array>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace mobile_robot_arm
{

constexpr int N_ARM = 5;
constexpr int GRIP = 5;                                  // Pose 의 그리퍼 자리
extern const std::array<const char *, 6> MOTORS;          // shoulder_pan … wrist_roll, gripper
extern const std::array<const char *, 6> JOINT_NAMES;     // joint1 … joint5, gripper_joint_1

constexpr double VEL_NORMAL = 20.0, VEL_FINE = 5.0;
constexpr double MIN_SEG = 0.6;
constexpr double GRIP_FIRM = 10.0, GRIP_OPEN = 58.0, GRIP_OPEN_SEC = 0.4, GRIP_SETTLE = 1.0;
constexpr double HOME_TOL = 10.0;
constexpr double FLIP = 70.0, MAX_JUMP = 120.0;
constexpr double DIRECT_MARGIN = 3.0, JOINT_HARD = 98.5, CLAMP_TOL = 1.2, PAN_HARD = 103.0;
constexpr double HOME_NEAR = 25.0, SETUP_REACH = 60.0;

using Pose = std::array<double, 6>;                     // 팔 5 + 그리퍼
struct WP
{
  Pose q{};
  bool slow = false;
};
using Path = std::vector<WP>;

// ~/tray_seq.json 의 점 하나: {"q": {...}, "grip": "close"/"open", "slow": true}
struct SeqPoint
{
  Pose q{};
  std::string grip;
  bool slow = false;
  bool has_q = true;
};
struct Seq
{
  std::string name;
  std::vector<SeqPoint> pts;
};
// 파일 순서 그대로 (파이썬 dict 순서 = 고르는 순서에 영향)
struct TraySeq
{
  std::vector<Seq> seqs;
  const std::vector<SeqPoint> * get(const std::string & name) const;   // 없으면 nullptr
};

TraySeq load(const std::string & path);                 // 못 읽으면 빈 것 (파이썬 load 와 같음)
TraySeq parse(const std::string & text);

double hard(int m);
// 12-20: 팔 통신 오류로 ros2_control 이 팔을 끈 뒤 다시 켜기 시도 간격 (1, 2, 4, 8, 8 … 초)
double recover_delay(int tries);
bool firm(const Pose & q);
Path build(const std::vector<SeqPoint> & pts, bool reverse = false, bool start_closed = false);
std::optional<Path> load_path(const TraySeq & d, const std::string & name, bool reverse = false, bool holding = false);
std::optional<Pose> home_pose(const TraySeq & d);
bool at_home(const Pose & q, const TraySeq & d);
std::vector<std::string> wrap_risk(const Pose & cur, const Pose & target);

using Env = std::array<std::pair<double, double>, N_ARM>;
std::optional<Env> envelope(const TraySeq & d, const Pose * cur = nullptr);
std::optional<Env> setup_envelope(const TraySeq & d, const Pose & cur);

struct Waypoint
{
  std::array<double, N_ARM> q{};
  std::optional<double> gripper;                       // 없음 = 지금 그리퍼 목표 그대로
  bool slow = false;
};
struct PathResult
{
  std::optional<Path> path;
  std::string err;                                      // "" / "already" / 거절 이유
};
PathResult direct_path(const TraySeq & d, const Pose & cur, const std::vector<Waypoint> & wps, double grip_cmd,
  bool setup = false);
PathResult home_path(const TraySeq & d, const Pose & cur, std::optional<double> grip_cmd,
  const std::string & seq_name = "cycle", int support_end = 6);

struct Step
{
  enum Kind { TRAJ, GRIP, WAIT } kind = TRAJ;
  std::vector<std::pair<Pose, double>> seg;             // TRAJ: (자세, 도착 s)
  Pose q{};                                             // GRIP
  double sec = 0.0;                                     // GRIP·WAIT
};
std::vector<Step> plan(const Pose & cur, const Path & path, std::optional<double> grip_cmd, double speed = 1.0);

double lerobot_to_rad(int m, double u);
double rad_to_lerobot(int m, double rad);
std::array<double, 6> to_rad(const Pose & q);
std::vector<std::string> check_limits(const Path & path);
double dist(const Pose & a, const Pose & b);
Path slice_path(const Path & path, int start = 1, int end = 0);
std::string lend_refusal(const std::string & state, bool busy, const std::string & kind = "");
double lend_grip_cmd(double grip_pos);
bool held(const std::string & state, const std::string & kind, std::optional<double> grip_cmd);
double round_to(double x, int digits);                  // 파이썬 round(x, digits) 와 같은 값

// ---------- 노드 쪽 판단 (arm_node.py 의 메서드에서 떼어 냄) ----------
bool holding_tool(const Pose * q, std::optional<double> grip_cmd);

// arm_node.begin: 명령을 받아도 되나 + 무엇을 할지
struct Request
{
  std::string seq;
  bool reverse = false;
  int start = 1, end = 0;
  std::string after = "holding";
  bool open_here = false, setup = false;
  std::vector<Waypoint> waypoints;
};
struct BeginIn
{
  std::string cmd;                                      // support / done / home / run
  Request req;
  std::string state, kind = "tray", seq_name = "cycle";
  int support_end = 6;
  bool busy = false, release_at_home = true;
  std::optional<double> grip_cmd;
  std::optional<Pose> hold_q;
  std::optional<Pose> cur;                              // 잰 자세 (없음 = 안 옴)
};
struct BeginOut
{
  bool ok = false;
  Path path;
  std::string moving, after, why;
  bool set_idle = false;                                // 'already' + 상태가 idle 이 아니었음 → idle 로
  bool torque_off = false;                              // 그때 힘 끄기 (home, 공구 안 쥠)
};
BeginOut begin(const TraySeq & d, const BeginIn & in);

// arm_node.on_connect: 처음 / 다시 연결될 때 어떤 상태로
struct ConnectOut
{
  std::string state, msg;
  bool torque_off = false;
  bool held = false;                                    // 쥔 것으로 봄 → grip_cmd = 꽉, hold_q = 지금(그리퍼 꽉)
  bool send_firm = false;                               // 힘이 켜져 있으면 그리퍼만 꽉으로 보냄
};
ConnectOut connect(const TraySeq & d, const Pose & q, const std::string & resume, bool release_at_home,
  std::optional<bool> torque, std::optional<bool> torque_any, std::optional<double> grip_cmd);

// arm_node.send_traj 의 점 손보기 (컨트롤러에 보내기 전)
std::vector<std::pair<Pose, double>> prepare_points(const std::vector<std::pair<Pose, double>> & seg,
  bool gripper_only, bool hold_only, std::optional<double> grip_cmd, const std::optional<Pose> & cur);

// arm_bridge.arm_event / SAY
std::optional<std::pair<std::string, std::string>> arm_event(const std::string & prev, const std::string & state);
std::string say_for(const std::string & state);

// builtin_interfaces/Duration 나누기 (파이썬 sec=int(t), nanosec=int((t % 1) * 1e9))
std::pair<int, unsigned> to_duration(double t);

}  // namespace mobile_robot_arm
