// ③ 기술층: 팔 기술 (ArmMove action 서버 ~/move). Python arm_node + tools/cartesian.py 이식.
//
// skill: joint / both / cartesian / tilt / offset / grip / mode / has_pose (ArmMove.action 주석 참고)
//  - 관절 이동: JTC(follow_joint_trajectory)에 smoothstep 궤적 직접 전송 (충돌 검사 없음)
//  - cartesian: move_group 의 /compute_fk, /compute_cartesian_path 서비스를 직접 부르고,
//               나온 궤적을 속도 배율로 늘려 JTC 로 실행. 기울기 유지·yaw 방향은 cartesian.py 와 같은 계산
//  - 팔마다 따로 잠금: 왼팔 goal 과 오른팔 goal 은 동시에 실행 가능 (both 는 두 팔 다 잠금)
//  - 저장 자세 파일은 goal 마다 다시 읽음 (자세를 고쳐도 재빌드·재시작 불필요)
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <future>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "control_msgs/action/gripper_command.hpp"
#include "controller_manager_msgs/srv/configure_controller.hpp"
#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "controller_manager_msgs/srv/load_controller.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "moveit_msgs/msg/move_it_error_codes.hpp"
#include "moveit_msgs/srv/get_cartesian_path.hpp"
#include "moveit_msgs/srv/get_position_fk.hpp"
#include "openarm_robot_interfaces/action/arm_move.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

using namespace std::chrono_literals;
using ArmMove = openarm_robot_interfaces::action::ArmMove;
using GH = rclcpp_action::ServerGoalHandle<ArmMove>;
using FJT = control_msgs::action::FollowJointTrajectory;
using Grip = control_msgs::action::GripperCommand;
namespace cm = controller_manager_msgs::srv;
using Vec = std::vector<double>;
using Quat = std::array<double, 4>;  // x, y, z, w

namespace
{
struct Fail : std::runtime_error
{
  using std::runtime_error::runtime_error;
};
struct Canceled
{
};

const char * ARMS[] = {"left", "right"};

std::vector<std::string> joints(const std::string & arm)
{
  std::vector<std::string> v;
  for (int i = 1; i <= 7; ++i) {v.push_back("openarm_" + arm + "_joint" + std::to_string(i));}
  return v;
}
std::string fwd(const std::string & arm) {return arm + "_forward_position_controller";}
std::string jtc(const std::string & arm) {return arm + "_joint_trajectory_controller";}
double deg(double r) {return r * 180.0 / M_PI;}
double rad(double d) {return d * M_PI / 180.0;}
builtin_interfaces::msg::Duration dur(double t)
{
  builtin_interfaces::msg::Duration d;
  d.sec = static_cast<int32_t>(std::floor(t));
  d.nanosec = static_cast<uint32_t>((t - std::floor(t)) * 1e9);
  return d;
}
double secs(const builtin_interfaces::msg::Duration & d) {return d.sec + d.nanosec * 1e-9;}

// ---------------------------------------------------------------- 쿼터니언 (cartesian.py 와 같음)
Quat qmul(const Quat & a, const Quat & b)
{
  return {a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
    a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
    a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
    a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]};
}
Quat q_of(const geometry_msgs::msg::Quaternion & o) {return {o.x, o.y, o.z, o.w};}
geometry_msgs::msg::Quaternion to_msg(const Quat & q)
{
  geometry_msgs::msg::Quaternion o;
  o.x = q[0]; o.y = q[1]; o.z = q[2]; o.w = q[3];
  return o;
}
// 손끝 프레임 x/y/z 축 (베이스 좌표)
std::array<std::array<double, 3>, 3> axes_of(const Quat & q)
{
  const double x = q[0], y = q[1], z = q[2], w = q[3];
  return {{{1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)},
    {2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)},
    {2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)}}};
}
// 수평에 가장 가까운 손끝 축 (짐벌락 때문에 오일러 yaw 대신 이 축의 수평 방향으로 heading 을 잼)
int flat_axis(const Quat & q)
{
  auto ax = axes_of(q);
  int best = 0;
  for (int k = 1; k < 3; ++k) {if (std::abs(ax[k][2]) < std::abs(ax[best][2])) {best = k;}}
  return best;
}
double heading(const Quat & q, int k)
{
  auto v = axes_of(q)[k];
  return std::atan2(v[1], v[0]);
}
// 베이스 z(수직)축으로 ang 만큼 돌림 — 기울기는 그대로
Quat rotz(const Quat & q, double ang) {return qmul({0.0, 0.0, std::sin(ang / 2), std::cos(ang / 2)}, q);}
double quat_angle_deg(const Quat & a, const Quat & b)
{
  double dot = std::abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
  return deg(2.0 * std::acos(std::min(1.0, dot)));
}
}  // namespace

class ArmNode : public rclcpp::Node
{
public:
  ArmNode()
  : Node("arm_node")
  {
    poses_file_ = expand(declare_parameter("poses_file", std::string("~/openarm_poses.yaml")));
    vel_ = declare_parameter("vel", 0.4);
    settle_ = declare_parameter("settle_s", 0.3);
    max_err_ = declare_parameter("max_err_deg", 8.0);
    grip_step_ = declare_parameter("grip_step", 0.003);
    grip_dt_ = declare_parameter("grip_dt", 0.15);
    min_frac_ = declare_parameter("cart_min_frac", 0.97);
    max_step_ = declare_parameter("cart_max_step", 0.01);
    yaw_steps_ = declare_parameter("cart_yaw_steps", 6);
    base_frame_ = declare_parameter("base_frame", std::string("world"));
    for (auto a : ARMS) {
      std::string s(a);
      group_[s] = declare_parameter("group_" + s, s + "_arm");
      tcp_[s] = declare_parameter("tcp_" + s, "openarm_" + s + "_hand_tcp");
    }

    cb_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions so;
    so.callback_group = cb_;
    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(js_mtx_);
        for (size_t i = 0; i < m->name.size(); ++i) {
          if (i < m->position.size()) {pos_[m->name[i]] = m->position[i];}
          if (i < m->effort.size()) {eff_[m->name[i]] = m->effort[i];}
        }
      }, so);

    const std::string c = "/controller_manager/";
    c_list_ = create_client<cm::ListControllers>(c + "list_controllers", rclcpp::ServicesQoS(), cb_);
    c_load_ = create_client<cm::LoadController>(c + "load_controller", rclcpp::ServicesQoS(), cb_);
    c_conf_ = create_client<cm::ConfigureController>(c + "configure_controller", rclcpp::ServicesQoS(), cb_);
    c_sw_ = create_client<cm::SwitchController>(c + "switch_controller", rclcpp::ServicesQoS(), cb_);
    fk_ = create_client<moveit_msgs::srv::GetPositionFK>("/compute_fk", rclcpp::ServicesQoS(), cb_);
    cart_ = create_client<moveit_msgs::srv::GetCartesianPath>("/compute_cartesian_path", rclcpp::ServicesQoS(), cb_);
    for (auto a : ARMS) {
      std::string s(a);
      traj_[s] = rclcpp_action::create_client<FJT>(this, "/" + jtc(s) + "/follow_joint_trajectory", cb_);
      grip_[s] = rclcpp_action::create_client<Grip>(this, "/" + s + "_gripper_controller/gripper_cmd", cb_);
    }

    server_ = rclcpp_action::create_server<ArmMove>(
      this, "~/move",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const ArmMove::Goal> g) {return on_goal(*g);},
      [](std::shared_ptr<GH>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](std::shared_ptr<GH> gh) {std::thread([this, gh] {execute(gh);}).detach();},
      rcl_action_server_get_default_options(), cb_);
    RCLCPP_INFO(get_logger(), "arm_node 준비 (자세 파일 %s)", poses_file_.c_str());
  }

private:
  // ---------------------------------------------------------------- 공통
  static std::string expand(const std::string & p)
  {
    if (!p.empty() && p[0] == '~') {
      const char * h = std::getenv("HOME");
      return std::string(h ? h : "") + p.substr(1);
    }
    return p;
  }

  void check_cancel(const std::shared_ptr<GH> & gh)
  {
    if (gh->is_canceling()) {throw Canceled{};}
  }

  void sleep(double t, const std::shared_ptr<GH> & gh)
  {
    auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(t);
    while (std::chrono::steady_clock::now() < end) {
      check_cancel(gh);
      std::this_thread::sleep_for(20ms);
    }
  }

  template<class S>
  typename S::Response::SharedPtr call(
    typename rclcpp::Client<S>::SharedPtr cli, typename S::Request::SharedPtr req, double timeout = 10.0)
  {
    if (!cli->wait_for_service(5s)) {throw Fail(std::string(cli->get_service_name()) + " 없음 (bringup·moveit 확인)");}
    auto f = cli->async_send_request(req);
    if (f.future.wait_for(std::chrono::duration<double>(timeout)) != std::future_status::ready) {
      throw Fail(std::string(cli->get_service_name()) + " 응답 없음");
    }
    return f.future.get();
  }

  std::pair<std::string, Vec> pose(const std::string & name, const std::string & arm = "")
  {
    YAML::Node root;
    try {
      root = YAML::LoadFile(poses_file_);
    } catch (const std::exception &) {
      throw Fail("자세 파일 없음: " + poses_file_);
    }
    auto p = root[name];
    if (!p) {throw Fail("저장 자세 없음: " + name + " (save_pose.py " + name + " --arm ...)");}
    std::string a = p["arm"] ? p["arm"].as<std::string>() : "";
    if (!arm.empty() && a != arm) {throw Fail(name + " 은 " + a + " 팔 자세 (" + arm + " 팔로 요청)");}
    auto v = p["positions"].as<Vec>();
    if (v.size() < 7) {throw Fail(name + " 관절값이 7개보다 적음");}
    v.resize(7);
    return {a, v};
  }

  bool has_pose(const std::string & name)
  {
    try {
      return static_cast<bool>(YAML::LoadFile(poses_file_)[name]);
    } catch (const std::exception &) {
      return false;
    }
  }

  Vec q(const std::string & arm)
  {
    std::lock_guard<std::mutex> lk(js_mtx_);
    Vec v;
    for (auto & j : joints(arm)) {
      auto it = pos_.find(j);
      if (it == pos_.end()) {throw Fail("/joint_states 에 " + arm + " 관절 없음");}
      v.push_back(it->second);
    }
    return v;
  }

  double state_of(const std::string & name, double dflt)
  {
    std::lock_guard<std::mutex> lk(js_mtx_);
    auto it = pos_.find(name);
    return it == pos_.end() ? dflt : it->second;
  }

  double mean_effort(const std::string & name, double t = 0.5)
  {
    double sum = 0.0;
    int n = 0;
    auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(t);
    while (std::chrono::steady_clock::now() < end) {
      {
        std::lock_guard<std::mutex> lk(js_mtx_);
        auto it = eff_.find(name);
        if (it != eff_.end()) {sum += it->second; ++n;}
      }
      std::this_thread::sleep_for(10ms);
    }
    return n ? sum / n : std::nan("");
  }

  // ---------------------------------------------------------------- 컨트롤러
  std::map<std::string, std::string> controllers()
  {
    auto r = call<cm::ListControllers>(c_list_, std::make_shared<cm::ListControllers::Request>());
    std::map<std::string, std::string> m;
    for (auto & c : r->controller) {m[c.name] = c.state;}
    return m;
  }

  void use(const std::string & arm, const std::string & mode)
  {
    std::lock_guard<std::mutex> lk(cm_mtx_);  // 양팔 스레드가 동시에 전환하지 않게
    const std::string on = mode == "jtc" ? jtc(arm) : fwd(arm);
    const std::string off = mode == "jtc" ? fwd(arm) : jtc(arm);
    auto st = controllers();
    if (st[on] == "active") {return;}
    if (st.find(on) == st.end() || st[on].empty()) {
      auto r = std::make_shared<cm::LoadController::Request>();
      r->name = on;
      if (!call<cm::LoadController>(c_load_, r)->ok) {throw Fail(on + " load 실패");}
      st[on] = "unconfigured";
    }
    if (st[on] == "unconfigured") {
      auto r = std::make_shared<cm::ConfigureController::Request>();
      r->name = on;
      if (!call<cm::ConfigureController>(c_conf_, r)->ok) {throw Fail(on + " configure 실패");}
    }
    auto r = std::make_shared<cm::SwitchController::Request>();
    r->activate_controllers = {on};
    if (st[off] == "active") {r->deactivate_controllers = {off};}
    r->strictness = cm::SwitchController::Request::STRICT;
    r->activate_asap = true;
    r->timeout = dur(5.0);
    if (!call<cm::SwitchController>(c_sw_, r)->ok || controllers()[on] != "active") {
      throw Fail(arm + " 컨트롤러 전환 실패 (" + off + " → " + on + ")");
    }
    RCLCPP_INFO(get_logger(), "%s: %s → %s", arm.c_str(), off.c_str(), on.c_str());
  }

  // ---------------------------------------------------------------- JTC
  struct Item
  {
    std::string arm;
    Vec goal;
    std::string label;
    double vel;
  };

  // 궤적들을 동시에 보내고 모두 끝날 때까지 기다림 (fb: 0~1 진행률)
  using FJTHandle = rclcpp_action::ClientGoalHandle<FJT>;
  struct Sent
  {
    std::string arm;
    FJTHandle::SharedPtr handle;
    std::shared_future<FJTHandle::WrappedResult> result;
  };

  void run_traj(
    const std::vector<std::pair<std::string, trajectory_msgs::msg::JointTrajectory>> & trajs,
    double T, const std::shared_ptr<GH> & gh, const std::function<void(double)> & fb)
  {
    std::vector<Sent> sent;
    for (const auto & tr : trajs) {
      auto cli = traj_[tr.first];
      if (!cli->wait_for_action_server(5s)) {throw Fail("/" + jtc(tr.first) + "/follow_joint_trajectory 없음");}
      FJT::Goal g;
      g.trajectory = tr.second;
      auto f = cli->async_send_goal(g);
      if (f.wait_for(5s) != std::future_status::ready || !f.get()) {
        throw Fail(tr.first + " 궤적 거부 (관절 한계/컨트롤러 확인)");
      }
      auto h = f.get();
      sent.push_back({tr.first, h, cli->async_get_result(h)});
    }
    auto t0 = std::chrono::steady_clock::now();
    for (auto & s : sent) {
      while (s.result.wait_for(50ms) != std::future_status::ready) {
        double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        if (gh->is_canceling()) {
          for (auto & c : sent) {traj_[c.arm]->async_cancel_goal(c.handle);}  // 그 자리에서 멈춤
          throw Canceled{};
        }
        if (el > T + 10.0) {throw Fail("궤적 시간 초과");}
        fb(std::min(el / std::max(T, 1e-3), 1.0));
      }
      auto r = s.result.get();
      if (r.code != rclcpp_action::ResultCode::SUCCEEDED) {
        throw Fail(s.arm + " 궤적 실행 실패 (error_code " + std::to_string(r.result->error_code) + ")");
      }
    }
  }

  double move_many(const std::vector<Item> & items, const std::shared_ptr<GH> & gh,
    const std::function<void(double)> & fb)
  {
    std::vector<std::pair<std::string, trajectory_msgs::msg::JointTrajectory>> trajs;
    double Tmax = 0.0;
    for (auto & it : items) {
      use(it.arm, "jtc");
      Vec cur = q(it.arm);
      double dmax = 0.0;
      for (int i = 0; i < 7; ++i) {dmax = std::max(dmax, std::abs(it.goal[i] - cur[i]));}
      double T = std::max(dmax / (it.vel > 0 ? it.vel : vel_), 1.0);
      Tmax = std::max(Tmax, T);
      trajectory_msgs::msg::JointTrajectory jt;
      jt.joint_names = joints(it.arm);
      for (double t = 0.05; t <= T + 1e-9; t += 0.05) {
        double s = t / T;
        s = 3 * s * s - 2 * s * s * s;
        trajectory_msgs::msg::JointTrajectoryPoint p;
        for (int i = 0; i < 7; ++i) {p.positions.push_back(cur[i] + (it.goal[i] - cur[i]) * s);}
        p.time_from_start = dur(t);
        jt.points.push_back(p);
      }
      if (jt.points.empty() || secs(jt.points.back().time_from_start) < T - 1e-6) {
        trajectory_msgs::msg::JointTrajectoryPoint p;
        p.positions = it.goal;
        p.time_from_start = dur(T);
        jt.points.push_back(p);
      }
      jt.points.back().velocities.assign(7, 0.0);
      RCLCPP_INFO(get_logger(), "%s → %s: 최대 %.1f°, %.1fs", it.arm.c_str(), it.label.c_str(), deg(dmax), T);
      trajs.emplace_back(it.arm, jt);
    }
    run_traj(trajs, Tmax, gh, fb);
    sleep(settle_, gh);
    double worst = 0.0;
    for (auto & it : items) {
      Vec now = q(it.arm);
      double err = 0.0;
      int ji = 0;
      for (int i = 0; i < 7; ++i) {
        double e = std::abs(deg(it.goal[i] - now[i]));
        if (e > err) {err = e; ji = i;}
      }
      worst = std::max(worst, err);
      RCLCPP_INFO(get_logger(), "%s 도착 오차 %.2f° (J%d)", it.arm.c_str(), err, ji + 1);
      if (err > max_err_) {
        throw Fail(it.label + " 도착 오차 " + std::to_string(err) + "° > " + std::to_string(max_err_) + "°");
      }
    }
    return worst;
  }

  // ---------------------------------------------------------------- 그리퍼
  void gripper(const std::string & arm, double target, bool fast, const std::shared_ptr<GH> & gh)
  {
    auto cli = grip_[arm];
    if (!cli->wait_for_action_server(3s)) {throw Fail("/" + arm + "_gripper_controller/gripper_cmd 없음");}
    double cur = state_of("openarm_" + arm + "_finger_joint1", target);
    int steps = fast ? 1 : std::max(1, static_cast<int>(std::abs(target - cur) / grip_step_));
    for (int i = 1; i <= steps; ++i) {
      Grip::Goal g;
      g.command.position = cur + (target - cur) * i / steps;
      g.command.max_effort = 10.0;
      cli->async_send_goal(g);
      sleep(grip_dt_, gh);
    }
    sleep(0.3, gh);
  }

  // ---------------------------------------------------------------- Cartesian
  geometry_msgs::msg::Pose fk_pose(const std::string & arm, const Vec & qv)
  {
    auto req = std::make_shared<moveit_msgs::srv::GetPositionFK::Request>();
    req->header.frame_id = base_frame_;
    req->fk_link_names = {tcp_[arm]};
    req->robot_state.joint_state.name = joints(arm);
    req->robot_state.joint_state.position = qv;
    auto r = call<moveit_msgs::srv::GetPositionFK>(fk_, req);
    if (r->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS || r->pose_stamped.empty()) {
      throw Fail("FK 실패 (tcp_" + arm + " = " + tcp_[arm] + ", base_frame = " + base_frame_ + " 확인)");
    }
    return r->pose_stamped[0].pose;
  }

  std::string cartesian(const ArmMove::Goal & g, const std::shared_ptr<GH> & gh,
    const std::function<void(double)> & fb)
  {
    const std::string arm = g.arm.empty() ? "right" : g.arm;
    auto [a0, start_j] = pose(g.ref_pose, arm);
    auto [a1, goal_j] = pose(g.pose, arm);
    (void)a0; (void)a1;

    // 1) 시작 자세로 (관절 이동)
    move_many({{arm, start_j, g.ref_pose, 0.0}}, gh, [&](double p) {fb(p * 0.15);});

    // 2) 손끝 Pose — 둘 다 저장값(reference)으로 (실측은 처진 값이라 섞으면 기울기가 어긋남)
    auto sp = fk_pose(arm, start_j);
    auto gp = fk_pose(arm, goal_j);
    Quat q0 = q_of(sp.orientation), qg = q_of(gp.orientation);
    int k = flat_axis(q0);
    double d = heading(qg, k) - heading(q0, k);
    double dyaw = std::atan2(std::sin(d), std::cos(d));
    if (g.yaw_dir == "+" && dyaw < 0) {dyaw += 2 * M_PI;}
    if (g.yaw_dir == "-" && dyaw > 0) {dyaw -= 2 * M_PI;}
    Quat q_end = rotz(q0, dyaw);
    double tilt = quat_angle_deg(q_end, qg);
    RCLCPP_INFO(get_logger(), "yaw %+.1f° (기준 손끝 %c축), 목표 자세와 기울기 차이 %.1f°",
      deg(dyaw), "xyz"[k], tilt);
    if (tilt > 10.0) {RCLCPP_WARN(get_logger(), "두 저장 자세 중 하나가 수평이 아님. 도착 자세가 저장값과 다를 수 있음");}

    // 3) 경유점: 들기 → 수평 이동하며 yaw 나눠 회전 → 목표
    auto lift = sp;
    lift.position.z += g.lift;
    auto goal = gp;
    goal.orientation = to_msg(q_end);
    double zh = std::max(goal.position.z, lift.position.z);
    std::vector<geometry_msgs::msg::Pose> wps{lift};
    int n = std::max<int64_t>(1, yaw_steps_);
    for (int i = 1; i <= n; ++i) {
      double f = static_cast<double>(i) / n;
      auto w = lift;
      w.position.x = lift.position.x + (goal.position.x - lift.position.x) * f;
      w.position.y = lift.position.y + (goal.position.y - lift.position.y) * f;
      w.position.z = zh;
      w.orientation = to_msg(rotz(q0, dyaw * f));
      wps.push_back(w);
    }
    wps.push_back(goal);

    // 4) 계획
    auto req = std::make_shared<moveit_msgs::srv::GetCartesianPath::Request>();
    req->header.frame_id = base_frame_;
    req->start_state.is_diff = true;
    req->start_state.joint_state.name = joints(arm);
    req->start_state.joint_state.position = start_j;
    req->group_name = group_[arm];
    req->link_name = tcp_[arm];
    req->waypoints = wps;
    req->max_step = max_step_;
    req->avoid_collisions = true;
    auto r = call<moveit_msgs::srv::GetCartesianPath>(cart_, req, 30.0);
    auto jt = r->solution.joint_trajectory;
    RCLCPP_INFO(get_logger(), "Cartesian 달성률 %.2f%% (기준 %.1f%%), 점 %zu개",
      r->fraction * 100, min_frac_ * 100, jt.points.size());
    if (r->fraction < min_frac_ || jt.points.empty()) {
      throw Fail("Cartesian 경로를 끝까지 못 감 (" + std::to_string(r->fraction * 100).substr(0, 5) +
               "%) — lift 를 바꾸거나 목표 자세(손목 J6 특이점)를 다시 잡을 것");
    }
    check_cancel(gh);

    // 5) 속도 배율만큼 시간을 늘려 JTC 로 실행
    double sp_scale = g.speed > 0 ? g.speed : 0.2;
    for (auto & p : jt.points) {
      p.time_from_start = dur(secs(p.time_from_start) / sp_scale);
      for (auto & v : p.velocities) {v *= sp_scale;}
      for (auto & a : p.accelerations) {a *= sp_scale * sp_scale;}
      p.effort.clear();
    }
    jt.header.stamp = rclcpp::Time(0);
    double T = secs(jt.points.back().time_from_start);
    use(arm, "jtc");
    run_traj({{arm, jt}}, T, gh, [&](double p) {fb(0.15 + p * 0.75);});

    // 6) 남은 짧은 구간은 저장 목표로 관절 이동. 7자유도라 관절 구성은 저장값과 달라도 손끝은 맞음
    if (r->fraction < 0.9999) {
      move_many({{arm, goal_j, g.pose + " (나머지 관절 이동)", 0.0}}, gh, [&](double p) {fb(0.9 + p * 0.1);});
    } else {
      sleep(settle_, gh);
    }
    auto ep = fk_pose(arm, q(arm));
    double off = quat_angle_deg(q_end, q_of(ep.orientation));
    char buf[160];
    std::snprintf(buf, sizeof(buf), "Cartesian 도착, 달성률 %.2f%%, 예정 방향과 차이 %.1f°",
      r->fraction * 100, off);
    return buf;
  }

  // ---------------------------------------------------------------- 붓기
  std::string tilt(const ArmMove::Goal & g, const std::shared_ptr<GH> & gh,
    const std::function<void(double)> & fb)
  {
    const std::string arm = g.arm.empty() ? "right" : g.arm;
    Vec a = pose(g.pose, arm).second, b = pose(g.ref_pose, arm).second;
    Vec base = q(arm), tilted(7);
    int ji = 0;
    for (int i = 0; i < 7; ++i) {
      double d = a[i] - b[i];  // 지금 관절 구성 기준으로 같은 만큼
      tilted[i] = base[i] + d;
      if (std::abs(d) > std::abs(a[ji] - b[ji])) {ji = i;}
    }
    std::string name = joints(arm)[ji];
    double e0 = mean_effort(name);
    move_many({{arm, tilted, g.pose + " 만큼 기울이기", g.vel > 0 ? g.vel : 0.3}}, gh, [&](double p) {fb(p * 0.4);});
    sleep(g.hold, gh);
    move_many({{arm, base, "원위치", 0.0}}, gh, [&](double p) {fb(0.5 + p * 0.4);});
    sleep(0.5, gh);
    double e1 = mean_effort(name);
    char buf[200];
    std::snprintf(buf, sizeof(buf), "%s 토크 전 %+.3f / 후 %+.3f Nm (차이 %+.3f)", name.c_str(), e0, e1, e1 - e0);
    return buf;
  }

  // ---------------------------------------------------------------- action
  static std::vector<std::string> arms_of(const ArmMove::Goal & g)
  {
    if (g.skill == "both") {return {"left", "right"};}
    if (g.skill == "has_pose") {return {};}
    if (g.skill == "cartesian" || g.skill == "tilt") {return {g.arm.empty() ? "right" : g.arm};}
    if (g.arm == "left" || g.arm == "right") {return {g.arm};}
    return {};
  }

  rclcpp_action::GoalResponse on_goal(const ArmMove::Goal & g)
  {
    if (g.skill == "joint" && g.arm.empty()) {return rclcpp_action::GoalResponse::REJECT;}
    std::lock_guard<std::mutex> lk(busy_mtx_);
    for (auto & a : arms_of(g)) {if (busy_.count(a)) {return rclcpp_action::GoalResponse::REJECT;}}
    for (auto & a : arms_of(g)) {busy_.insert(a);}  // 수락과 동시에 예약 (같은 팔 goal 이 끼어들지 않게)
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void execute(std::shared_ptr<GH> gh)
  {
    const auto & g = *gh->get_goal();
    auto res = std::make_shared<ArmMove::Result>();
    auto fbm = std::make_shared<ArmMove::Feedback>();
    auto fb = [&](double p) {fbm->state = "running"; fbm->progress = static_cast<float>(p); gh->publish_feedback(fbm);};
    try {
      res->message = run(g, gh, fb, *res);
      if (res->message.empty()) {res->message = "ok";}
      res->ok = true;
      if (g.arm == "left" || g.arm == "right") {res->q = q(g.arm);}
      gh->succeed(res);
    } catch (const Canceled &) {
      res->ok = false;
      res->message = "canceled";
      gh->canceled(res);
    } catch (const std::exception & e) {
      res->ok = false;
      res->message = e.what();
      if (g.skill != "has_pose") {RCLCPP_ERROR(get_logger(), "%s 실패: %s", g.skill.c_str(), e.what());}
      gh->abort(res);
    }
    std::lock_guard<std::mutex> lk(busy_mtx_);
    for (auto & a : arms_of(g)) {busy_.erase(a);}
  }

  std::string run(const ArmMove::Goal & g, const std::shared_ptr<GH> & gh,
    const std::function<void(double)> & fb, ArmMove::Result & res)
  {
    const std::string & s = g.skill;
    if (s == "joint") {
      Vec qv;
      if (!g.pose.empty()) {
        qv = pose(g.pose, g.arm).second;
      } else if (g.values.size() == 7) {
        qv = g.values;
      } else {
        throw Fail("joint: pose 또는 values(7) 필요");
      }
      res.err_deg = static_cast<float>(move_many({{g.arm, qv, g.pose.empty() ? "values" : g.pose, g.vel}}, gh, fb));
    } else if (s == "both") {
      Vec ql = pose(g.pose, "left").second, qr = pose(g.pose2, "right").second;
      res.err_deg = static_cast<float>(
        move_many({{"left", ql, g.pose, g.vel}, {"right", qr, g.pose2, g.vel}}, gh, fb));
    } else if (s == "offset") {
      if (g.joint < 1 || g.joint > 7) {throw Fail("offset: joint 는 1~7");}
      Vec qv = q(g.arm);
      qv[g.joint - 1] += rad(g.value);
      res.err_deg = static_cast<float>(
        move_many({{g.arm, qv, "J" + std::to_string(g.joint) + " offset", g.vel}}, gh, fb));
    } else if (s == "cartesian") {
      return cartesian(g, gh, fb);
    } else if (s == "tilt") {
      return tilt(g, gh, fb);
    } else if (s == "grip") {
      gripper(g.arm, g.value, g.fast, gh);
    } else if (s == "mode") {
      use(g.arm, g.controller == "jtc" ? "jtc" : "fwd");
    } else if (s == "has_pose") {
      if (!has_pose(g.pose)) {throw Fail("없음: " + g.pose);}
    } else {
      throw Fail("모르는 skill: " + s);
    }
    return "";
  }

  // ---------------------------------------------------------------- 멤버
  std::string poses_file_, base_frame_;
  double vel_, settle_, max_err_, grip_step_, grip_dt_, min_frac_, max_step_;
  int64_t yaw_steps_;
  std::map<std::string, std::string> group_, tcp_;

  rclcpp::CallbackGroup::SharedPtr cb_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  std::mutex js_mtx_, cm_mtx_, busy_mtx_;
  std::map<std::string, double> pos_, eff_;
  std::set<std::string> busy_;

  rclcpp::Client<cm::ListControllers>::SharedPtr c_list_;
  rclcpp::Client<cm::LoadController>::SharedPtr c_load_;
  rclcpp::Client<cm::ConfigureController>::SharedPtr c_conf_;
  rclcpp::Client<cm::SwitchController>::SharedPtr c_sw_;
  rclcpp::Client<moveit_msgs::srv::GetPositionFK>::SharedPtr fk_;
  rclcpp::Client<moveit_msgs::srv::GetCartesianPath>::SharedPtr cart_;
  std::map<std::string, rclcpp_action::Client<FJT>::SharedPtr> traj_;
  std::map<std::string, rclcpp_action::Client<Grip>::SharedPtr> grip_;
  rclcpp_action::Server<ArmMove>::SharedPtr server_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ArmNode>();
  rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 4);
  ex.add_node(node);
  ex.spin();
  rclcpp::shutdown();
  return 0;
}
