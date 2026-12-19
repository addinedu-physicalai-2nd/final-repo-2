// ② 임무층: 공구 적재 (LoadTool action 서버 ~/load_tool). orchestrator.py 1~8단계 이식.
//
//  1 picking   왼팔 forward → policy_node(Python) 로 ACT 집기
//  2 handover  왼팔 left_handover + 오른팔 right_receive (parallel 이면 동시)
//  4 release   왼팔 그리퍼 크게 열기 → left_release_exit (없으면 관절 하나 빼기)
//              left_handover · left_release_exit 는 공구별 자세 <이름>_<모델> (예: left_handover_hammer) 가 있으면 그것
//  5 to_cart   오른팔 right_receive → right_cart_above (Cartesian, 서빙판 기울기 유지)
//  6           왼팔 left_start (parallel 이면 오른팔 Cartesian 이 left_after_cart 만큼 지난 뒤 겹쳐서)
//  7 pouring   오른팔 right_decline 만큼 기울였다 되돌리기 (없으면 tilt_joint/tilt_deg)
//  8 returning 오른팔 right_standby (없으면 시작 때 자세), 왼팔 forward 로
// 기록: log_file (CSV: task_id, request_time, tool_id, status, start_time, end_time)
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <future>
#include <cmath>
#include <ctime>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "openarm_robot_interfaces/action/arm_move.hpp"
#include "openarm_robot_interfaces/action/load_tool.hpp"
#include "openarm_robot_interfaces/action/policy_run.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

using namespace std::chrono_literals;
using ArmMove = openarm_robot_interfaces::action::ArmMove;
using LoadTool = openarm_robot_interfaces::action::LoadTool;
using PolicyRun = openarm_robot_interfaces::action::PolicyRun;
using GH = rclcpp_action::ServerGoalHandle<LoadTool>;

namespace
{
struct Fail : std::runtime_error
{
  using std::runtime_error::runtime_error;
};
struct Canceled
{
};

std::string now_iso()
{
  std::time_t t = std::time(nullptr);
  char b[32];
  std::strftime(b, sizeof(b), "%Y-%m-%dT%H:%M:%S", std::localtime(&t));
  return b;
}
std::string expand(const std::string & p)
{
  if (!p.empty() && p[0] == '~') {
    const char * h = std::getenv("HOME");
    return std::string(h ? h : "") + p.substr(1);
  }
  return p;
}
}  // namespace

class MissionNode : public rclcpp::Node
{
public:
  MissionNode()
  : Node("mission_node")
  {
    parallel_ = declare_parameter("parallel", true);
    left_after_ = declare_parameter("left_after_cart", 0.6);
    left_delay_ = declare_parameter("left_delay_s", 1.0);
    check_grasp_ = declare_parameter("check_grasp", false);
    cmin_ = declare_parameter("closed_min", 0.002);
    cmax_ = declare_parameter("closed_max", 0.015);
    open_ = declare_parameter("release_open", 0.04);
    release_wait_ = declare_parameter("release_wait_s", 0.5);
    exit_joint_ = declare_parameter("exit_joint", 4);
    exit_deg_ = declare_parameter("exit_deg", -10.0);
    exit_vel_ = declare_parameter("exit_vel", 0.3);
    yaw_dir_ = declare_parameter("yaw_dir", std::string("-"));
    lift_ = declare_parameter("lift", 0.05);
    cart_speed_ = declare_parameter("cart_speed", 0.2);
    pour_hold_ = declare_parameter("pour_hold_s", 1.5);
    pour_vel_ = declare_parameter("pour_vel", 0.3);
    tilt_joint_ = declare_parameter("tilt_joint", 7);
    tilt_deg_ = declare_parameter("tilt_deg", 45.0);
    ckpt_ = declare_parameter("ckpt", std::string("last"));
    policy_timeout_ = declare_parameter("policy_timeout_s", 60.0);
    auto_stop_ = declare_parameter("auto_stop", true);
    until_ = declare_parameter("until_step", 8);
    log_file_ = expand(declare_parameter("log_file", std::string("~/openarm_task_log.csv")));
    // 공구 id → 모델 이름 ("driver:screwdriver"). 표에 없는 id 는 그대로 모델 이름
    for (auto & s : declare_parameter("tool_models", std::vector<std::string>{"driver:screwdriver"})) {
      auto i = s.find(':');
      if (i != std::string::npos) {tool_map_[s.substr(0, i)] = s.substr(i + 1);}
    }

    cb_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions so;
    so.callback_group = cb_;
    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(js_mtx_);
        for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) {pos_[m->name[i]] = m->position[i];}
      }, so);
    arm_ = rclcpp_action::create_client<ArmMove>(this, "arm_node/move", cb_);
    policy_ = rclcpp_action::create_client<PolicyRun>(this, "policy_node/run", cb_);
    server_ = rclcpp_action::create_server<LoadTool>(
      this, "~/load_tool",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const LoadTool::Goal>) {
        bool expected = false;  // 한 번에 하나
        return busy_.compare_exchange_strong(expected, true) ?
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
      },
      [this](std::shared_ptr<GH>) {
        cancel_subs();
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<GH> gh) {std::thread([this, gh] {execute(gh);}).detach();},
      rcl_action_server_get_default_options(), cb_);
    RCLCPP_INFO(get_logger(), "mission_node 준비 (LoadTool ~/load_tool)");
  }

private:
  // ---------------------------------------------------------------- 하위 action
  void check_cancel()
  {
    if (gh_ && gh_->is_canceling()) {throw Canceled{};}
  }

  void sleep(double t)
  {
    auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(t);
    while (std::chrono::steady_clock::now() < end) {check_cancel(); std::this_thread::sleep_for(20ms);}
  }

  std::vector<double> q_right()
  {
    std::lock_guard<std::mutex> lk(js_mtx_);
    std::vector<double> v;
    for (int i = 1; i <= 7; ++i) {
      auto it = pos_.find("openarm_right_joint" + std::to_string(i));
      v.push_back(it == pos_.end() ? 0.0 : it->second);
    }
    return v;
  }

  void cancel_subs()
  {
    std::lock_guard<std::mutex> lk(sub_mtx_);
    for (auto & h : arm_handles_) {arm_->async_cancel_goal(h);}
    for (auto & h : policy_handles_) {policy_->async_cancel_goal(h);}
  }

  template<class A>
  typename rclcpp_action::ClientGoalHandle<A>::SharedPtr send(
    typename rclcpp_action::Client<A>::SharedPtr cli, const typename A::Goal & goal,
    std::vector<typename rclcpp_action::ClientGoalHandle<A>::SharedPtr> & list, const std::string & name,
    const typename rclcpp_action::Client<A>::SendGoalOptions & opt = {})
  {
    if (!cli->wait_for_action_server(5s)) {throw Fail(name + " 서버 없음 (openarm.launch.xml 확인)");}
    auto f = cli->async_send_goal(goal, opt);
    if (f.wait_for(5s) != std::future_status::ready || !f.get()) {
      throw Fail(name + " 거절 (같은 팔이 다른 동작 중?)");
    }
    auto h = f.get();
    std::lock_guard<std::mutex> lk(sub_mtx_);
    list.push_back(h);
    return h;
  }

  template<class A>
  typename A::Result::SharedPtr wait_result(
    typename rclcpp_action::Client<A>::SharedPtr cli,
    typename rclcpp_action::ClientGoalHandle<A>::SharedPtr h,
    std::vector<typename rclcpp_action::ClientGoalHandle<A>::SharedPtr> & list, bool check = true)
  {
    return wait_future<A>(cli->async_get_result(h), h, list, check);
  }

  // async_get_result 는 goal 하나에 한 번만: 결과를 받으면 client 가 handle 을 잊어서
  // 두 번째 호출은 "Goal handle is not known to this client." 예외. 받은 future 를 다시 쓴다.
  template<class A>
  typename A::Result::SharedPtr wait_future(
    std::shared_future<typename rclcpp_action::ClientGoalHandle<A>::WrappedResult> f,
    typename rclcpp_action::ClientGoalHandle<A>::SharedPtr h,
    std::vector<typename rclcpp_action::ClientGoalHandle<A>::SharedPtr> & list, bool check = true)
  {
    while (f.wait_for(20ms) != std::future_status::ready) {if (check) {check_cancel();}}
    {
      std::lock_guard<std::mutex> lk(sub_mtx_);
      list.erase(std::remove(list.begin(), list.end(), h), list.end());
    }
    auto r = f.get();
    if (!check) {return r.result;}
    if (!r.result || !r.result->ok) {
      if (gh_->is_canceling()) {throw Canceled{};}
      throw Fail(r.result ? r.result->message : std::string("결과 없음"));
    }
    return r.result;
  }

  using ArmH = rclcpp_action::ClientGoalHandle<ArmMove>::SharedPtr;

  ArmH arm_send(const ArmMove::Goal & g) {return send<ArmMove>(arm_, g, arm_handles_, "arm_node/move");}
  ArmMove::Result::SharedPtr arm_wait(ArmH h) {return wait_result<ArmMove>(arm_, h, arm_handles_);}
  ArmMove::Result::SharedPtr arm_do(const ArmMove::Goal & g) {return arm_wait(arm_send(g));}

  bool has_pose(const std::string & name)
  {
    ArmMove::Goal g;
    g.skill = "has_pose";
    g.pose = name;
    auto r = wait_result<ArmMove>(arm_, arm_send(g), arm_handles_, false);
    return r && r->ok;
  }

  static ArmMove::Goal G(const std::string & skill, const std::string & arm, const std::string & pose = "")
  {
    ArmMove::Goal g;
    g.skill = skill;
    g.arm = arm;
    g.pose = pose;
    return g;
  }

  // ---------------------------------------------------------------- action 서버
  void execute(std::shared_ptr<GH> gh)
  {
    gh_ = gh;
    const auto & g = *gh->get_goal();
    auto res = std::make_shared<LoadTool::Result>();
    std::map<std::string, std::string> row{
      {"task_id", g.task_id}, {"request_time", now_iso()}, {"tool_id", g.tool},
      {"status", "picking"}, {"start_time", now_iso()}, {"end_time", ""}};
    try {
      run(g, row);
      res->ok = true;
      res->state = "done";
      row["status"] = "done";
      gh->succeed(res);
    } catch (const Canceled &) {
      res->state = "canceled";
      res->message = "취소";
      row["status"] = "cancelled";
      gh->canceled(res);
    } catch (const std::exception & e) {
      res->state = "failed";
      res->message = e.what();
      row["status"] = "failed";
      RCLCPP_ERROR(get_logger(), "실패: %s — 팔은 마지막 명령 위치에서 정지", e.what());
      gh->abort(res);
    }
    row["end_time"] = now_iso();
    log(row);
    {
      std::lock_guard<std::mutex> lk(sub_mtx_);
      arm_handles_.clear();
      policy_handles_.clear();
    }
    gh_.reset();
    busy_ = false;
  }

  void log(std::map<std::string, std::string> & row)
  {
    const std::vector<std::string> keys{"task_id", "request_time", "tool_id", "status", "start_time", "end_time"};
    bool fresh = !std::ifstream(log_file_).good();
    std::ofstream f(log_file_, std::ios::app);
    if (fresh) {
      for (size_t i = 0; i < keys.size(); ++i) {f << keys[i] << (i + 1 < keys.size() ? "," : "\n");}
    }
    for (size_t i = 0; i < keys.size(); ++i) {f << row[keys[i]] << (i + 1 < keys.size() ? "," : "\n");}
  }

  // ---------------------------------------------------------------- 시나리오
  void run(const LoadTool::Goal & goal, std::map<std::string, std::string> & row)
  {
    // 시험용 값은 goal 마다 다시 읽음 → `ros2 param set /mission_node until_step 4` 로 재시작 없이 바꿀 수 있음
    until_ = get_parameter("until_step").as_int();
    parallel_ = get_parameter("parallel").as_bool();
    left_after_ = get_parameter("left_after_cart").as_double();
    left_delay_ = get_parameter("left_delay_s").as_double();
    RCLCPP_INFO(get_logger(), "until_step %ld, parallel %s, left_after_cart %.2f",
      static_cast<long>(until_), parallel_ ? "true" : "false", left_after_);
    auto fb = std::make_shared<LoadTool::Feedback>();
    auto stage = [&](int step, const std::string & name, double prog) {
        check_cancel();
        row["status"] = name;
        fb->step = step;
        fb->stage = name;
        fb->progress = static_cast<float>(prog);
        gh_->publish_feedback(fb);
        RCLCPP_INFO(get_logger(), "[%d] %s", step, name.c_str());
      };

    // 공구별 자세: <기본 이름>_<모델 이름> (예: left_handover_hammer) 이 있으면 그것, 없으면 기본 이름
    const std::string model = tool_map_.count(goal.tool) ? tool_map_[goal.tool] : goal.tool;
    auto per_tool = [&](const std::string & base) {
        const std::string n = base + "_" + model;
        return has_pose(n) ? n : base;
      };
    const std::string handover = per_tool("left_handover");
    const std::string release_exit = per_tool("left_release_exit");
    RCLCPP_INFO(get_logger(), "%s: 전달 자세 %s, 빼기 자세 %s", model.c_str(), handover.c_str(),
      has_pose(release_exit) ? release_exit.c_str() : "(없음)");
    for (const std::string n : {std::string("left_start"), handover, std::string("right_receive"),
        std::string("right_cart_above")})
    {
      if (!has_pose(n)) {throw Fail("저장 자세 없음: " + n);}
    }
    std::vector<double> right_home;
    if (!has_pose("right_standby")) {right_home = q_right();}  // 없으면 시작 때 오른팔 자세로 복귀

    // 1 집기
    stage(1, "picking", 0.0);
    auto m = G("mode", "left");
    m.controller = "forward";
    arm_do(m);
    PolicyRun::Goal pg;
    pg.tool = model;
    pg.ckpt = ckpt_;
    pg.timeout_sec = static_cast<float>(policy_timeout_);
    pg.auto_stop = auto_stop_;
    auto pr = wait_result<PolicyRun>(policy_, send<PolicyRun>(policy_, pg, policy_handles_, "policy_node/run"),
        policy_handles_);
    if (check_grasp_ && !(cmin_ < pr->finger && pr->finger < cmax_)) {
      throw Fail("잡기 실패로 판단 (finger=" + std::to_string(pr->finger) + ")");
    }

    // 2·3 전달 자세
    stage(2, "handover", 0.15);
    if (parallel_) {
      auto b = G("both", "", handover);
      b.pose2 = "right_receive";
      arm_do(b);
    } else {
      arm_do(G("joint", "left", handover));
      arm_do(G("joint", "right", "right_receive"));
    }

    // 4 놓기 → 팔 빼기
    stage(4, "release", 0.3);
    auto gr = G("grip", "left");
    gr.value = static_cast<float>(open_);
    gr.fast = true;
    arm_do(gr);
    sleep(release_wait_);
    if (has_pose(release_exit)) {
      auto e = G("joint", "left", release_exit);
      e.vel = static_cast<float>(exit_vel_);
      arm_do(e);
    } else if (exit_joint_ > 0) {
      auto e = G("offset", "left");
      e.joint = static_cast<int32_t>(exit_joint_);
      e.value = static_cast<float>(exit_deg_);
      e.vel = static_cast<float>(exit_vel_);
      arm_do(e);
    }
    if (until_ < 5) {return;}

    // 5 카트 위로 (+ 6 왼팔 복귀 겹치기)
    stage(5, "to_cart", 0.45);
    auto c = G("cartesian", "right", "right_cart_above");
    c.ref_pose = "right_receive";
    c.yaw_dir = yaw_dir_;
    c.lift = static_cast<float>(lift_);
    c.speed = static_cast<float>(cart_speed_);
    // arm_node cartesian 피드백 progress: 0~0.15 시작 자세 맞추기, 0.15~0.9 Cartesian 경로, 0.9~1 마무리
    // → 경로를 left_after_cart(0~1) 만큼 지난 뒤 left_delay_s 기다렸다가 왼팔 복귀 (팔끼리 부딪힘 방지)
    auto prog = std::make_shared<std::atomic<double>>(0.0);
    rclcpp_action::Client<ArmMove>::SendGoalOptions opt;
    opt.feedback_callback = [prog](ArmH, const std::shared_ptr<const ArmMove::Feedback> f) {
        prog->store(f->progress);
      };
    auto ch = send<ArmMove>(arm_, c, arm_handles_, "arm_node/move", opt);
    auto rf = arm_->async_get_result(ch);
    ArmH lh;
    if (parallel_) {
      while (rf.wait_for(50ms) != std::future_status::ready) {
        check_cancel();
        if ((prog->load() - 0.15) / 0.75 >= left_after_) {break;}
      }
      if (rf.wait_for(0s) != std::future_status::ready) {
        RCLCPP_INFO(get_logger(), "오른팔 Cartesian %.0f%% 지남 → %.1fs 뒤 왼팔 복귀",
          std::min(100.0, std::max(0.0, (prog->load() - 0.15) / 0.75 * 100)), left_delay_);
        sleep(left_delay_);
        lh = arm_send(G("joint", "left", "left_start"));
      }
    }
    wait_future<ArmMove>(rf, ch, arm_handles_);
    if (lh) {
      arm_wait(lh);
    } else {
      stage(6, "returning_left", 0.6);
      arm_do(G("joint", "left", "left_start"));
    }
    if (until_ < 7) {return;}

    // 7 붓기
    stage(7, "pouring", 0.7);
    if (has_pose("right_decline")) {
      auto t = G("tilt", "right", "right_decline");
      t.ref_pose = "right_cart_above";
      t.vel = static_cast<float>(pour_vel_);
      t.hold = static_cast<float>(pour_hold_);
      auto r = arm_do(t);
      RCLCPP_INFO(get_logger(), "%s", r->message.c_str());
    } else {
      auto t = G("offset", "right");
      t.joint = static_cast<int32_t>(tilt_joint_);
      t.value = static_cast<float>(tilt_deg_);
      t.vel = static_cast<float>(pour_vel_);
      arm_do(t);
      sleep(pour_hold_);
      t.value = static_cast<float>(-tilt_deg_);
      t.vel = 0.0f;
      arm_do(t);
    }

    // 8 복귀
    stage(8, "returning", 0.9);
    if (right_home.empty()) {
      arm_do(G("joint", "right", "right_standby"));
    } else {
      auto h = G("joint", "right");
      h.values = right_home;
      arm_do(h);
    }
    auto f = G("mode", "left");
    f.controller = "forward";
    arm_do(f);
  }

  // ---------------------------------------------------------------- 멤버
  bool parallel_, check_grasp_, auto_stop_;
  double left_after_, left_delay_, cmin_, cmax_, open_, release_wait_, exit_deg_, exit_vel_;
  double lift_, cart_speed_, pour_hold_, pour_vel_, tilt_deg_, policy_timeout_;
  int64_t exit_joint_, tilt_joint_, until_;
  std::string yaw_dir_, ckpt_, log_file_;
  std::map<std::string, std::string> tool_map_;

  rclcpp::CallbackGroup::SharedPtr cb_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  std::mutex js_mtx_, sub_mtx_;
  std::map<std::string, double> pos_;
  std::atomic<bool> busy_{false};
  std::shared_ptr<GH> gh_;
  rclcpp_action::Client<ArmMove>::SharedPtr arm_;
  rclcpp_action::Client<PolicyRun>::SharedPtr policy_;
  std::vector<ArmH> arm_handles_;
  std::vector<rclcpp_action::ClientGoalHandle<PolicyRun>::SharedPtr> policy_handles_;
  rclcpp_action::Server<LoadTool>::SharedPtr server_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MissionNode>();
  rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 4);
  ex.add_node(node);
  ex.spin();
  rclcpp::shutdown();
  return 0;
}
