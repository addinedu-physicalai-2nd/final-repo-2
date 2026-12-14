// il_grasp.grasp 루프와 한 줄씩 같은 순서 (주석의 '파이썬' = mobile_robot_arm/scripts/il_grasp.py)
#include "mobile_robot_policy_executor/grasp_core.hpp"

#include <algorithm>
#include <cmath>

namespace mobile_robot_policy_executor
{

namespace
{
constexpr int kDown[3] = {1, 2, 3};   // joint2·3·4 = 내려가기 (il_core.DOWN)
}

double Params::period() const {return 1.0 / (fps * sub * speed);}
double Params::step_dt() const {return 1.0 / (fps * speed);}

double depth(const Arm & q, const Arm & p3, const Arm & p4)
{
  double vv = 0.0, d = 0.0;
  for (int m : kDown) {
    const double v = p4[m] - p3[m];
    vv += v * v;
    d += (q[m] - p3[m]) * v;
  }
  if (vv == 0.0) {
    vv = 1e-9;   // 파이썬 'or 1e-9'
  }
  return d / vv;
}

Arm follow_step(const Arm & sent, const Arm & target, double step)
{
  Arm out{};
  for (int m = 0; m < 5; ++m) {
    out[m] = sent[m] + std::max(-step, std::min(step, target[m] - sent[m]));
  }
  return out;
}

GraspCore::GraspCore(const Params & p, double t0)
: p_(p), t0_(t0), sent_(p.start), target_(p.start), grip_(p.grip_open), last_chunk_rx_(t0)
{
  p_.speed = std::min(1.5, std::max(0.5, p_.speed));   // 파이썬과 같은 범위
}

void GraspCore::on_chunk(double t0, double dt, const std::vector<Action> & actions)
{
  if (actions.empty() || t0 < plan_t0_) {
    return;
  }
  plan_ = actions;
  plan_t0_ = t0;
  plan_dt_ = dt > 0 ? dt : p_.step_dt();
  ++plan_id_;
  ++stats_.chunks;
  last_chunk_rx_ = t0;
}

Tick GraspCore::tick(double now, const Arm & follower, bool stop)
{
  Tick out;
  // 1) 지금 시각의 정책 동작 (새 스텝이면 목표를 바꾸고 '닫기' 셈) — 파이썬: tick % SUB == 0 에서 추론 결과로 target
  if (!plan_.empty() && now + 1e-9 >= plan_t0_) {
    long idx = static_cast<long>(std::floor((now - plan_t0_) / plan_dt_ + 1e-6));
    if (idx >= static_cast<long>(plan_.size())) {
      idx = static_cast<long>(plan_.size()) - 1;   // 묶음 끝: 마지막 동작에서 섬 (새 스텝 아님)
    }
    if (plan_id_ != applied_plan_ || idx != applied_idx_) {
      const bool new_step = !(plan_id_ == applied_plan_ && idx <= applied_idx_);
      if (new_step) {
        if (plan_id_ == applied_plan_) {
          stats_.future_used += static_cast<int>(idx - applied_idx_);   // 새 묶음 없이 앞으로 할 동작으로 넘어감
        }
        const Action & a = plan_[idx];
        for (int m = 0; m < 5; ++m) {target_[m] = a[m];}
        ++stats_.n_actions;
        if (!latched_) {
          const double mid = (p_.grip_open + p_.grip_firm) / 2;
          const bool closed_is_low = p_.grip_firm < p_.grip_open;
          const bool want_close = closed_is_low ? (a[5] < mid) : (a[5] > mid);
          closes_ = want_close ? closes_ + 1 : 0;
          if (closes_ >= p_.latch_n) {
            latched_ = true;
            latched_t_ = now;
            q_grasp_ = follower;
          }
        }
        grip_ = latched_ ? p_.grip_firm : p_.grip_open;
      }
      applied_plan_ = plan_id_;
      applied_idx_ = idx;
    }
  }
  // 2) 안전 검사 (보낼 값 기준, 파이썬과 같은 순서)
  const double dep = depth(target_, p_.p3, p_.p4);
  stats_.depth_max = std::max(stats_.depth_max, dep);
  double far = 0.0;
  for (int m = 0; m < 5; ++m) {far = std::max(far, std::fabs(target_[m] - p_.p3[m]));}
  if (dep > p_.deep + p_.deep_stop) {
    out.why = "too_deep";
    stats_.depth_stop = dep;
  } else if (dep > p_.deep) {   // 시연 최대 근처: 기준 깊이까지만 (내려가기 방향으로만 되돌림)
    for (int m : kDown) {target_[m] -= (dep - p_.deep) * (p_.p4[m] - p_.p3[m]);}
    ++stats_.clamped;
  } else if (far > p_.far) {
    out.why = "too_far";
  } else if (now - t0_ > p_.run_max) {
    out.why = "timeout";
  } else if (now - last_chunk_rx_ > p_.grace) {
    out.why = "slow";            // 새 묶음이 1초 넘게 없음 (파이썬 정책 노드가 멈췄거나 매우 느림)
  } else if (stop) {
    out.why = "stopped";
  }
  out.grip = grip_;
  if (!out.why.empty()) {
    out.sent = sent_;
    return out;
  }
  sent_ = follow_step(sent_, target_, p_.step / p_.sub);
  out.sent = sent_;
  out.send = true;
  if (latched_ && now - latched_t_ > p_.after_grip) {
    out.why = "held";            // 보낸 뒤 끝 (파이썬: stream 다음 break)
  }
  return out;
}

}  // namespace mobile_robot_policy_executor
