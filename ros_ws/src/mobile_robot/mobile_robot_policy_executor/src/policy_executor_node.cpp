// policy_executor: ACT 잡기 실행 노드 (12-10, C++ 전환 ②, D70 (A)).
// 파이썬 정책 노드는 추론만 → /arm/policy_chunk (ActionChunk). 이 노드가 45 Hz(배속 곱)로 지금 동작을 따라가며
// 안전 검사·쥠 고정 후 팔 컨트롤러(JTC) 토픽에 한 점씩 보냄. 판단은 grasp_core (파이썬 il_grasp 와 gtest 로 같음 확인).
// 이 노드가 따로 하는 안전 (파이썬과 겹쳐서 = 한쪽이 멈춰도 팔은 멈춤):
//   - "멈춰"(/robot/stop_lock) 를 직접 구독, 액션 취소, arm_node 가 팔을 거둬 감(/arm/state ≠ moving_policy)
//   - 관절 값(/omx/joint_states)이 0.5초 넘게 끊김
//   - 파이썬이 멈춰 새 묶음이 grace(1초) 넘게 없음 → slow
//   멈추면 그 자리 유지 한 점만 보냄 (팔 힘은 절대 빼지 않음). 들기·정리는 파이썬이 이어서 함.
#include <atomic>
#include <chrono>
#include <cmath>
#include <ctime>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "builtin_interfaces/msg/duration.hpp"
#include "mobile_robot_interfaces/action/policy_exec.hpp"
#include "mobile_robot_interfaces/msg/action_chunk.hpp"
#include "mobile_robot_policy_executor/grasp_core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace pe = mobile_robot_policy_executor;
using PolicyExec = mobile_robot_interfaces::action::PolicyExec;
using GoalHandle = rclcpp_action::ServerGoalHandle<PolicyExec>;
using ActionChunk = mobile_robot_interfaces::msg::ActionChunk;

namespace
{
const char * kArm[5] = {"joint1", "joint2", "joint3", "joint4", "joint5"};
const char * kGrip = "gripper_joint_1";

double wall()   // 파이썬 time.time() 과 같은 시계 (묶음 시각 비교)
{
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

void say(const char * icon, const std::string & text)   // 파이썬 노드들과 같은 한 줄 (시각 + 아이콘)
{
  std::time_t t = std::time(nullptr);
  char buf[16];
  std::strftime(buf, sizeof(buf), "%H:%M:%S", std::localtime(&t));
  std::printf("%s %s %s\n", buf, icon, text.c_str());
  std::fflush(stdout);
}

std::string fmt(const char * f, double a, double b = 0, double c = 0)
{
  char buf[256];
  std::snprintf(buf, sizeof(buf), f, a, b, c);
  return buf;
}
}  // namespace

class PolicyExecutor : public rclcpp::Node
{
public:
  PolicyExecutor()
  : Node("policy_executor")
  {
    ns_ = declare_parameter<std::string>("ns", "/omx");
    lost_sec_ = declare_parameter<double>("joint_state_timeout", 0.5);
    point_dt_ = declare_parameter<double>("point_dt", 0.01);   // 파이썬 arm.stream(dt=0.01) 과 같음
    start_tol_ = declare_parameter<double>("start_tol", 0.3);   // 목표의 start 와 실제 자세 차이 [rad] 넘으면 시작 안 함

    cb_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions so;
    so.callback_group = cb_;
    pub_arm_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(ns_ + "/arm_controller/joint_trajectory", 10);
    pub_grip_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(ns_ + "/gripper_controller/joint_trajectory", 10);
    sub_js_ = create_subscription<sensor_msgs::msg::JointState>(
      ns_ + "/joint_states", 20, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {on_js(*m);}, so);
    sub_chunk_ = create_subscription<ActionChunk>(
      "/arm/policy_chunk", 10, [this](ActionChunk::ConstSharedPtr m) {on_chunk(*m);}, so);
    sub_stop_ = create_subscription<std_msgs::msg::Bool>(
      "/robot/stop_lock", rclcpp::QoS(1).transient_local(),
      [this](std_msgs::msg::Bool::ConstSharedPtr m) {stop_lock_ = m->data;}, so);
    sub_state_ = create_subscription<std_msgs::msg::String>(
      "/arm/state", 10, [this](std_msgs::msg::String::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mu_);
        arm_state_ = m->data;
      }, so);
    server_ = rclcpp_action::create_server<PolicyExec>(
      this, "/arm/policy_exec",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const PolicyExec::Goal> g) {
        if (busy_) {
          say("⚠️", "실행 목표 거절: 이미 도는 중");
          return rclcpp_action::GoalResponse::REJECT;
        }
        if (g->p3.size() != 5 || g->p4.size() != 5 || g->start.size() != 5) {
          say("⚠️", "실행 목표 거절: p3·p4·start 는 관절 5개");
          return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<GoalHandle> gh) {
        busy_ = true;
        std::thread([this, gh]() {execute(gh);}).detach();
      },
      rcl_action_server_get_default_options(), cb_);
    say("✅", "policy_executor 준비됨 (C++, " + ns_ + " 팔, 정책 묶음 /arm/policy_chunk)");
  }

private:
  void on_js(const sensor_msgs::msg::JointState & m)
  {
    std::lock_guard<std::mutex> lk(mu_);
    int found = 0;
    for (size_t i = 0; i < m.name.size() && i < m.position.size(); ++i) {
      for (int k = 0; k < 5; ++k) {
        if (m.name[i] == kArm[k]) {
          q_[k] = m.position[i];
          ++found;
        }
      }
    }
    if (found == 5) {
      js_t_ = wall();
    }
  }

  void on_chunk(const ActionChunk & m)
  {
    // 이름 순서를 확인하고 joint1~5 + gripper 로 맞춤 (보내는 쪽 순서가 바뀌어도 안전)
    const size_t w = m.joint_names.size();
    if (w == 0 || m.data.size() % w != 0 || !(m.dt > 0.0)) {
      return;
    }
    int col[6];
    for (int k = 0; k < 6; ++k) {
      col[k] = -1;
      const std::string want = k < 5 ? kArm[k] : kGrip;
      for (size_t j = 0; j < w; ++j) {
        if (m.joint_names[j] == want) {col[k] = static_cast<int>(j);}
      }
      if (col[k] < 0) {return;}
    }
    std::vector<pe::Action> acts;
    for (size_t r = 0; r < m.data.size() / w; ++r) {
      pe::Action a{};
      for (int k = 0; k < 6; ++k) {
        a[k] = m.data[r * w + col[k]];
        if (!std::isfinite(a[k])) {return;}   // NaN 묶음은 통째로 버림
      }
      acts.push_back(a);
    }
    const double t0 = m.stamp.sec + m.stamp.nanosec * 1e-9;
    std::lock_guard<std::mutex> lk(mu_);
    if (core_) {
      core_->on_chunk(t0, m.dt, acts);
    }
  }

  trajectory_msgs::msg::JointTrajectory jt(const std::vector<std::string> & names, const std::vector<double> & pos, double dt)
  {
    trajectory_msgs::msg::JointTrajectory m;
    m.joint_names = names;
    trajectory_msgs::msg::JointTrajectoryPoint p;
    p.positions = pos;
    p.time_from_start.sec = static_cast<int32_t>(dt);
    p.time_from_start.nanosec = static_cast<uint32_t>((dt - std::floor(dt)) * 1e9);
    m.points.push_back(p);
    return m;
  }

  void stream(const pe::Arm & q, double grip, double dt)
  {
    pub_arm_->publish(jt({kArm[0], kArm[1], kArm[2], kArm[3], kArm[4]}, {q[0], q[1], q[2], q[3], q[4]}, dt));
    pub_grip_->publish(jt({kGrip}, {grip}, dt));
  }

  void execute(const std::shared_ptr<GoalHandle> gh)
  {
    auto res = std::make_shared<PolicyExec::Result>();
    auto fb = std::make_shared<PolicyExec::Feedback>();
    const auto g = gh->get_goal();
    pe::Params p;
    for (int k = 0; k < 5; ++k) {
      p.p3[k] = g->p3[k];
      p.p4[k] = g->p4[k];
      p.start[k] = g->start[k];
    }
    p.deep = g->deep;
    p.deep_stop = g->deep_stop;
    p.far = g->far;
    p.run_max = g->run_max;
    p.speed = g->speed;
    p.grip_open = g->grip_open;
    p.grip_firm = g->grip_firm;
    p.step = g->step;
    p.sub = std::max(1, g->sub);
    p.fps = g->fps > 0 ? g->fps : 15.0;
    p.latch_n = std::max(1, g->latch_n);
    p.after_grip = g->after_grip;
    p.grace = g->grace > 0 ? g->grace : 1.0;

    pe::Arm follower{};
    double js_t;
    {
      std::lock_guard<std::mutex> lk(mu_);
      follower = q_;
      js_t = js_t_;
    }
    auto finish = [&](const std::string & reason, const std::string & msg) {
        res->reason = reason;
        res->message = msg;
        busy_ = false;
        if (gh->is_canceling()) {
          gh->canceled(res);
        } else if (reason == "held") {
          gh->succeed(res);
        } else {
          gh->abort(res);
        }
      };
    // 시작 전 확인: 관절 값이 살아 있고, 정말 start 근처에 있음 (아니면 움직이지 않음)
    if (wall() - js_t > lost_sec_) {
      say("⚠️", "관절 값(" + ns_ + "/joint_states)이 없음 → 움직이지 않음");
      return finish("error", "관절 값 없음");
    }
    double off = 0.0;
    for (int k = 0; k < 5; ++k) {off = std::max(off, std::fabs(follower[k] - p.start[k]));}
    if (off > start_tol_) {
      say("⚠️", fmt("실제 자세가 시작 자세와 %.2f rad 다름 → 움직이지 않음", off));
      return finish("error", "시작 자세가 다름");
    }

    const double t0 = wall();
    {
      std::lock_guard<std::mutex> lk(mu_);
      core_ = std::make_unique<pe::GraspCore>(p, t0);
    }
    say("🧠", fmt("C++ 실행 시작: 재생 %.2f배, 한 틱 %.1fms", std::min(1.5, std::max(0.5, p.speed)), p.period() * 1000));
    const auto period = std::chrono::duration<double>(p.period());
    auto next = std::chrono::steady_clock::now();
    double tick_max = 0.0, late_max = 0.0, last_fb = 0.0;
    pe::Tick tk;
    std::string why, src;
    while (rclcpp::ok()) {
      const auto tic = std::chrono::steady_clock::now();
      const double now = wall();
      bool stop = false;
      {
        std::lock_guard<std::mutex> lk(mu_);
        follower = q_;
        js_t = js_t_;
        if (gh->is_canceling()) {
          stop = true, src = "취소";
        } else if (stop_lock_) {
          stop = true, src = "멈춰";
        } else if (now - t0 > 0.5 && arm_state_ != "moving_policy" && !arm_state_.empty()) {
          stop = true, src = "팔을 거둬 감 (" + arm_state_ + ")";
        } else if (now - js_t > lost_sec_) {
          stop = true, src = "관절 값 끊김";
        }
        tk = core_->tick(now, follower, stop);
      }
      if (tk.send) {
        stream(tk.sent, tk.grip, point_dt_);
      }
      if (!tk.why.empty()) {
        why = tk.why;
        break;
      }
      if (now - last_fb > 0.1) {
        last_fb = now;
        std::lock_guard<std::mutex> lk(mu_);
        fb->latched = core_->latched();
        fb->n_actions = core_->stats().n_actions;
        fb->elapsed_sec = static_cast<float>(now - t0);
        gh->publish_feedback(fb);
      }
      tick_max = std::max(tick_max, std::chrono::duration<double>(std::chrono::steady_clock::now() - tic).count());
      next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
      if (next < std::chrono::steady_clock::now()) {
        next = std::chrono::steady_clock::now();   // 늦었으면 따라잡지 않음 (몰아서 보내지 않게)
      }
      std::this_thread::sleep_until(next);
      late_max = std::max(late_max, std::chrono::duration<double>(std::chrono::steady_clock::now() - next).count());
    }
    if (why.empty()) {   // ROS 가 꺼짐
      why = "stopped", src = "종료";
    }
    if (why != "stopped") {
      src.clear();   // 멈춤 이유는 stopped 일 때만 (다른 안전 멈춤이 먼저 걸렸으면 그쪽)
    }
    if (why != "held") {   // 그 자리 유지 한 점 (파이썬이 죽었어도 팔은 지금 자리에서 힘 유지, 힘은 절대 안 뺌)
      {
        std::lock_guard<std::mutex> lk(mu_);
        follower = (wall() - js_t_ > lost_sec_) ? tk.sent : q_;   // 관절 값이 끊겼으면 마지막으로 보낸 자세 (옛 값 대신)
      }
      stream(follower, tk.grip, 0.3);
    }
    {
      std::lock_guard<std::mutex> lk(mu_);
      const auto & s = core_->stats();
      res->latched = core_->latched();
      if (core_->latched()) {
        res->q_grasp.assign(core_->q_grasp().begin(), core_->q_grasp().end());
      }
      res->n_actions = s.n_actions;
      res->chunks = s.chunks;
      res->future_used = s.future_used;
      res->clamped = s.clamped;
      res->depth_max = s.depth_max;
      res->depth_stop = s.depth_stop;
      res->tick_max_ms = tick_max * 1000;
      res->late_max_ms = late_max * 1000;
      char buf[256];
      std::snprintf(buf, sizeof(buf), "%s%s%s: 동작 %d (묶음 %d, 앞당겨 씀 %d), 가장 긴 틱 %.1fms, 늦게 깸 %.1fms",
        why.c_str(), src.empty() ? "" : "(", src.empty() ? "" : (src + ")").c_str(), s.n_actions, s.chunks, s.future_used,
        tick_max * 1000, late_max * 1000);
      say(why == "held" ? "✊" : (why == "stopped" ? "🛑" : "⚠️"), std::string("C++ 실행 끝 ") + buf);
      core_.reset();
    }
    finish(why, src);
  }

  std::string ns_;
  double lost_sec_, point_dt_, start_tol_;
  rclcpp::CallbackGroup::SharedPtr cb_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_arm_, pub_grip_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js_;
  rclcpp::Subscription<ActionChunk>::SharedPtr sub_chunk_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_stop_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_state_;
  rclcpp_action::Server<PolicyExec>::SharedPtr server_;
  std::mutex mu_;
  pe::Arm q_{};
  double js_t_{0.0};
  std::string arm_state_;
  std::atomic<bool> stop_lock_{false}, busy_{false};
  std::unique_ptr<pe::GraspCore> core_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PolicyExecutor>();
  rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 2);
  ex.add_node(node);
  ex.spin();
  say("✅", "종료 완료");   // 파이썬 노드들과 같게 끝난 줄 (Ctrl+C 때 rclcpp 의 signal_handler 줄 다음)
  rclcpp::shutdown();
  return 0;
}
