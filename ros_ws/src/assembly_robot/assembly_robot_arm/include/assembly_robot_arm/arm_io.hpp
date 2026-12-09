// 팔로워 한 대 입출력 (omx_bi_record.ArmIO 이식): 팔로워 도메인(96/97) 전용 rclcpp Context 를 따로 만듦
// - /joint_states 구독, FollowJointTrajectory 로 궤적 보내고 끝날 때까지 기다림
// - 명령 토픽(/leader/joint_trajectory)을 구독만 함: 정책·텔레옵이 보내면 명령 기준을 측정값으로 돌림 (sync)
#pragma once

#include "assembly_robot_arm/cell.hpp"

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include <atomic>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace arm_core
{

struct ArmIOOptions
{
  std::string name;              // 로그용 (왼팔/오른팔)
  std::string key;               // left / right (노드 이름)
  int domain = 96;
  std::string js_topic = "/joint_states";
  std::string action = "/arm_controller/follow_joint_trajectory";
  std::string cmd_topic = "/leader/joint_trajectory";
  bool smooth = true;            // 점마다 속도도 보냄
  bool grip_fast = true;
  std::optional<double> g_min;   // 그리퍼 절대 하한
};

class ArmIO : public ArmIface
{
public:
  using FJT = control_msgs::action::FollowJointTrajectory;
  ArmIO(const ArmIOOptions & o, Logger log);
  ~ArmIO() override;

  std::optional<Vec5> arm_cmd() const override;
  Vec5 wait_js() override;
  double grip_js();
  void send_points(const Traj & pts, const std::string & label, bool settle = false) override;
  void move(const Vec5 & q, std::optional<double> grip, const std::string & label,
    std::optional<double> vel = std::nullopt) override;
  void grip(double g, const std::string & label) override;
  void set_grip_target(double g) override;
  double grip_hold(double g_close, double squeeze, const std::string & label) override;

  // min-jerk 로 지금 명령 → 목표 (q 없으면 팔 그대로, grip 없으면 그리퍼 그대로)
  void send(std::optional<Vec5> q, std::optional<double> grip, double T, const std::string & label);
  void sync();                   // 다음 궤적은 측정값에서 시작 (그리퍼는 마지막 명령 유지)
  void cancel();                 // 진행 중인 궤적 취소 (정지)
  std::optional<double> grip_cmd() const;
  std::optional<double> g_floor() const;
  void set_arm_cmd(const Vec5 & q);
  bool has_js() const;
  const ArmIOOptions & opts() const {return o_;}

private:
  void run_goal(trajectory_msgs::msg::JointTrajectory traj, const std::string & label, double T);
  std::vector<std::string> joint_names() const;

  ArmIOOptions o_;
  Logger log_;
  rclcpp::Context::SharedPtr ctx_;
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> exec_;
  std::thread spin_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr cmd_sub_;
  rclcpp_action::Client<FJT>::SharedPtr ac_;

  mutable std::mutex m_;
  std::optional<Eigen::Matrix<double, 6, 1>> js_;
  std::optional<Vec5> arm_cmd_;
  std::optional<double> grip_cmd_;
  std::optional<double> g_floor_;
  rclcpp_action::ClientGoalHandle<FJT>::SharedPtr active_;
  std::atomic<bool> cancelled_{false};
};

// 집기용 처짐 보정 (cell_infer.SagArm): 궤적 끝에서 '목표 - 실제' 를 재서 누적, 다음 궤적부터 서서히 더해 보냄
class SagArm : public ArmIface
{
public:
  SagArm(ArmIO & arm, std::function<double(const Vec5 &)> tip_z, const CellConfig & cfg, Logger log);
  void begin();
  std::optional<Vec5> arm_cmd() const override {return cmd_;}
  Vec5 wait_js() override {return arm_.wait_js();}
  void send_points(const Traj & pts, const std::string & label, bool settle = false) override;
  void move(const Vec5 & q, std::optional<double> grip, const std::string & label,
    std::optional<double> vel = std::nullopt) override;
  void grip(double g, const std::string & label) override {arm_.grip(g, label);}
  void set_grip_target(double g) override {arm_.set_grip_target(g);}
  double grip_hold(double g_close, double squeeze, const std::string & label) override
  {
    return arm_.grip_hold(g_close, squeeze, label);
  }

private:
  ArmIO & arm_;
  std::function<double(const Vec5 &)> tip_z_;
  const CellConfig & cfg_;
  Logger log_;
  Vec5 bias_ = Vec5::Zero(), applied_ = Vec5::Zero();
  std::optional<Vec5> cmd_;
};

}  // namespace arm_core
