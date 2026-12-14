// ACT 잡기 실행 루프 (ROS 없음) — il_grasp.grasp 의 루프 부분을 C++ 로 그대로 옮김 (12-10, C++ 전환 ②, D70 (A)).
// 파이썬 정책 노드는 추론만 하고, 정책 스텝마다 '지금 동작 + 앞으로 할 동작'(ActionChunk)을 보냄.
// 이 루프는 45 Hz(배속 곱) 로 돌며 지금 시각의 동작을 목표로 삼고, 파이썬과 같은 안전 검사 후 한 점씩 보냄.
// 파이썬이 잠깐 멈춰도 받아 둔 '앞으로 할 동작'을 제때 실행 → 팔이 끊기지 않음. 묶음이 끝나면 마지막 목표에서 섬.
// 파이썬과 같은지는 test/grasp_golden.json (파이썬 il_grasp.grasp 가 만든 정답)으로 gtest 가 확인.
#pragma once

#include <array>
#include <string>
#include <vector>

namespace mobile_robot_policy_executor
{

using Arm = std::array<double, 5>;       // joint1..joint5 [rad]
using Action = std::array<double, 6>;    // joint1..joint5 + gripper [rad]

struct Params
{
  Arm p3{}, p4{};               // 칸 위(3번)·4번 점 [rad]
  Arm start{};                  // 실제로 선 자세 (3번보다 조금 위일 수 있음, D55)
  double deep{1.4};             // 깊이 기준: 여기까지 잘라서 보냄 (D45)
  double deep_stop{0.3};        // 기준 + 이만큼 넘게 가려 하면 멈춤
  double far{40 * 3.14159265358979323846 / 100};   // 칸 위에서 이만큼 넘게 멀어지면 멈춤
  double run_max{20.0};         // 시간 초과
  double grip_open{0.0}, grip_firm{0.0};
  int latch_n{3};               // '닫기' 연달아 이만큼 → 쥠 고정
  double after_grip{1.0};       // 쥐고 이만큼 뒤 끝
  double step{12 * 3.14159265358979323846 / 100};   // 정책 한 스텝당 관절 최대 이동 (il_core.STEP)
  int sub{3};                   // 정책 한 스텝당 틱 수 (il_core.SUB)
  double fps{15.0};             // 녹화 속도 (il_core.FPS)
  double speed{1.0};            // 재생 배속 (0.5~1.5)
  double grace{1.0};            // 새 묶음이 이만큼 넘게 없으면 'slow' (il_grasp.GRACE)
  double period() const;        // 한 틱 = 1 / (fps * sub * speed)
  double step_dt() const;       // 정책 한 스텝 = 1 / (fps * speed)
};

struct Tick
{
  Arm sent{};          // 이번 틱에 보낼 팔 자세 (why 가 있으면 보내지 않음)
  double grip{0.0};    // 보낼 그리퍼
  std::string why;     // '' = 계속 / too_deep / too_far / timeout / slow / stopped / held(쥐고 1초 지남, 보낸 뒤 끝)
  bool send{false};    // 이번 틱에 팔에 보내나
};

struct Stats
{
  int n_actions{0};        // 적용한 정책 동작 수
  int clamped{0};          // 깊이 자르기 횟수
  double depth_max{0.0};
  double depth_stop{0.0};  // too_deep 때 깊이
  int chunks{0};
  int future_used{0};      // 새 묶음 없이 '앞으로 할 동작'으로 넘어간 스텝 수 (파이썬이 늦었던 정도)
};

double depth(const Arm & q, const Arm & p3, const Arm & p4);
Arm follow_step(const Arm & sent, const Arm & target, double step);

class GraspCore
{
public:
  GraspCore(const Params & p, double t0);
  // 정책 묶음: t0 = actions[0] 의 시각, dt = 스텝 간격. 옛 묶음(t0 가 더 이른 것)은 무시
  void on_chunk(double t0, double dt, const std::vector<Action> & actions);
  // 한 틱. follower = 지금 팔 자세 (쥠 고정 순간의 자세 기록용), stop = 사람의 "멈춰"·취소
  Tick tick(double now, const Arm & follower, bool stop);
  bool latched() const { return latched_; }
  double latched_t() const { return latched_t_; }
  const Arm & q_grasp() const { return q_grasp_; }
  const Stats & stats() const { return stats_; }
  double last_chunk_t() const { return last_chunk_rx_; }

private:
  Params p_;
  double t0_;
  Arm sent_{}, target_{};
  double grip_;
  std::vector<Action> plan_;
  double plan_t0_{-1e9}, plan_dt_{1.0};
  long plan_id_{0}, applied_plan_{-1}, applied_idx_{-1};
  double last_chunk_rx_;
  int closes_{0};
  bool latched_{false};
  double latched_t_{0.0};
  Arm q_grasp_{};
  Stats stats_;
};

}  // namespace mobile_robot_policy_executor
