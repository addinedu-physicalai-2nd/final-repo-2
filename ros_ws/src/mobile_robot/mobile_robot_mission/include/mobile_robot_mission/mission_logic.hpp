// 임무 노드 쪽 판단 (ROS 없음) — 파이썬 mission_node.py 의 steer·Stall·wait_take·on_request 판단을 그대로 (12-14 C++ 전환 ⑤).
#pragma once

#include <functional>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "mobile_robot_mission/json.hpp"

namespace mobile_robot_mission
{

// 사람 위치(base_link) → (전진, 회전). 많이 틀어질수록 전진을 줄이고 35° 넘으면 제자리에서 돌기만
std::pair<double, double> steer(std::pair<double, double> pos, double speed, double k = 1.0, double max_ang = 0.3,
  double deadband_deg = 3.0, double full_stop_deg = 35.0);

// 바퀴에 계속 명령하는데 window 초 동안 min_move 만큼도 안 움직이면 '막힘'
class Stall
{
public:
  explicit Stall(double window = 1.5, double min_move = 1.0) : window_(window), min_move_(min_move) {}
  void pause() {has_ = false;}
  bool stuck(double now, double value);

private:
  double window_, min_move_, t0_ = 0, v0_ = 0;
  bool has_ = false;
};

// wait_take: 사람이 당기거나 "됐어" 할 때까지 (파이썬 mission_node.wait_take 와 같은 순서·기준)
struct PullParams
{
  bool use_pull = true;
  double pull_delta = 0.6, cur_delta = 25, grip_delta = 1.0, hot_temp = 60, pull_hold = 0.25, grasp_min = 48.2;
};
struct TakeHooks
{
  std::function<double()> now;
  std::function<bool()> cancelled;
  std::function<bool(double)> confirm_wait;               // "됐어" 를 기다림 (최대 초) → 받았나
  std::function<Json()> sense;                            // {grip_pos, q, cur, grip_temp}
  std::function<void(const std::string &)> log, info, diag;
};
std::string wait_take(const PullParams & p, const TakeHooks & h, double timeout, double remind_at,
  const std::function<void()> & remind);

// on_request 판단 (무엇을 할지). 실제 시작·말하기는 노드가
struct Decision
{
  std::string act;            // "" / "cancel" / "confirm" / "recover" / "fetch" / "store" / "move" / "take" / "home" / "bad" / "unknown"
  std::string say, log;
  std::string tool, pick;
  std::optional<int> slot;
  std::optional<int> to;      // move: 옮길 칸 (12-17) / take: 넣을 칸 (12-19)
  bool policy = false;
};
Decision decide(const std::string & data, const std::string & cur, bool busy, const std::vector<std::string> & slots,
  const std::set<int> & policy_slots, const std::function<bool(const std::string &)> & has_path);

// policy_slots 파라미터 ('2' / '1,2' / '[1, 2]' / 숫자) → 칸 번호들
std::set<int> parse_policy_slots(const std::string & s);

}  // namespace mobile_robot_mission
