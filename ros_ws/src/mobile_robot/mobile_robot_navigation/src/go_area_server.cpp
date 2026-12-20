// go_area_server: 자리로 가기 액션 서버 (12-17 C++ 전환, 예전 파이썬 go_area 스크립트를 대신함).
//   액션 /go_area (mobile_robot_interfaces/action/GoArea): [빠지기] → Nav2 → [도킹]. 판단은 go_area_core (ROS 없음, gtest).
//   Nav2 opennav_docking 의 DockRobot (대기 자리까지 이동 → 도킹) 과 같은 구조. 도킹 노드는 자리마다 다른 실행 파일 → 자식으로 돌림.
//   켜기: navigation.launch.xml 이 같이 켬 (go_area:=true 기본). 시험:
//     ros2 action send_goal /go_area mobile_robot_interfaces/action/GoArea "{area: openarm}" --feedback
// 안전:
//   - 취소 = Nav2 목표 취소 + 도킹 자식에 SIGINT (도킹 노드가 바퀴 0 을 보내고 끝남) → 둘 다 선 뒤에만 CANCELED.
//   - 이 서버가 죽어도 도킹 자식은 SIGINT 를 받음 (PR_SET_PDEATHSIG). Nav2 목표는 Ctrl+C 때 취소하고 끝냄.
//   - 도킹·언도킹 중에는 상태 파일을 unknown 으로 (중간에 끝나면 다음 go_area 가 움직이지 않음).
#include <sys/prctl.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include "std_srvs/srv/empty.hpp"
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "mobile_robot_interfaces/action/go_area.hpp"
#include "mobile_robot_navigation/go_area.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/navigate_through_poses.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace ga = mobile_robot_navigation::goarea;
using GoArea = mobile_robot_interfaces::action::GoArea;
using GoalHandle = rclcpp_action::ServerGoalHandle<GoArea>;
using ComputePath = nav2_msgs::action::ComputePathToPose;
using NavTo = nav2_msgs::action::NavigateToPose;
using NavThru = nav2_msgs::action::NavigateThroughPoses;
using Spin = nav2_msgs::action::Spin;
using Drive = nav2_msgs::action::DriveOnHeading;
using namespace std::chrono_literals;

namespace
{
std::atomic<bool> g_sigint{false};
void on_sigint(int) {g_sigint = true;}

void say(const std::string & icon, const std::string & text)
{
  char b[16];
  std::time_t t = std::time(nullptr);
  std::strftime(b, sizeof(b), "%H:%M:%S", std::localtime(&t));
  std::printf("%s %s %s\n", b, icon.c_str(), text.c_str());
  std::fflush(stdout);
}

std::string home(const std::string & p)
{
  if (!p.empty() && p[0] == '~') {
    const char * h = std::getenv("HOME");
    return std::string(h ? h : "") + p.substr(1);
  }
  return p;
}

std::string slurp(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {throw std::runtime_error("파일을 못 읽음: " + path);}
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}

geometry_msgs::msg::PoseStamped pose(double x, double y, double yaw, const rclcpp::Time & now)
{
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = "map";
  p.header.stamp = now;
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.z = std::sin(yaw / 2.0);
  p.pose.orientation.w = std::cos(yaw / 2.0);
  return p;
}
}  // namespace

class GoAreaServer : public rclcpp::Node
{
public:
  GoAreaServer()
  : Node("go_area_server")
  {
    const std::string share = ament_index_cpp::get_package_share_directory("mobile_robot_navigation");
    areas_file_ = declare_parameter<std::string>("areas_file", share + "/config/areas.yaml");
    docks_file_ = declare_parameter<std::string>("docks_file", share + "/config/docks.yaml");
    via_radius_ = declare_parameter("via_radius", 1.5);   // 경로가 이 안으로 지나가면 경유점을 넣음
    pass_radius_ = declare_parameter("pass_radius", 0.7); // 경유점에 이만큼 다가가야 '지남' (Nav2 기본 0.7)
    via_skip_ = declare_parameter("via_skip", 0.6);
    from_radius_ = declare_parameter("from_radius", 100.0);  // 지금 자리가 저장 자리에서 이 안이면 그 자리에서 출발한 것으로 (정해 둔 길 고르기)
    state_file_ = home(declare_parameter<std::string>("state_file", "~/.ros/mobile_dock_state"));
    stop_wait_ = declare_parameter("stop_wait", 10.0);    // 도킹 자식이 SIGINT 뒤 이만큼 안에 안 끝나면 SIGKILL

    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    tf_buf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_l_ = std::make_shared<tf2_ros::TransformListener>(*tf_buf_);
    plan_ac_ = rclcpp_action::create_client<ComputePath>(this, "compute_path_to_pose");
    to_ac_ = rclcpp_action::create_client<NavTo>(this, "navigate_to_pose");
    thru_ac_ = rclcpp_action::create_client<NavThru>(this, "navigate_through_poses");
    spin_ac_ = rclcpp_action::create_client<Spin>(this, "spin");
    drive_ac_ = rclcpp_action::create_client<Drive>(this, "drive_on_heading");
    final_speed_ = declare_parameter("final_speed", 0.20);   // pre → 목적지 마지막 접근 m/s
    approach_w_ = declare_parameter("approach_max_w", 0.6); // 마지막 접근 최대 회전 rad/s
    front_stop_ = declare_parameter("front_stop", 0.25);   // 직선 접근 중 라이다로 앞 막힘 보기 m (0 = 끔)
    door_transit_ = declare_parameter("door_transit", false);   // 12-17 밤 D151 차선책: areas.yaml doors 쌍은 '서서 보고 곧게'
    map_file_ = declare_parameter<std::string>("map_file", share + "/maps/map_1217_clean.yaml");   // 문 통과 미리 보기 (같은 이름 .pgm)
    transit_margin_ = declare_parameter("transit_margin", 0.02);   // 문 통과 미리 보기: 몸 여유가 이보다 작으면 들어가지 않음 m
    body_front_ = declare_parameter("body_front", 0.12);     // 몸: 바퀴 축 앞·뒤·반 폭 (D150 실측 +2 cm)
    body_back_ = declare_parameter("body_back", 0.54);
    body_hw_ = declare_parameter("body_half_width", 0.29);
    door_stop_r_ = declare_parameter("door_stop_radius", 0.15);   // 12-18 D157: 문 앞 이 안이면 방향 상관없이 도착 (m)
    door_scan_ = declare_parameter("door_scan", true);
    door_width_ = declare_parameter("door_width", 0.88);   // 실측 문 폭 (작업장 88, 조립대 방 89 cm)
    door_speed_ = declare_parameter("door_speed", 0.20);   // 문 지날 때 m/s (12-18 0.08 → 0.15)   // 12-18 D156: 문 앞에서 라이다로 실제 문틈 가운데에 맞춤 (false = 지도 줄만)
    face_turn_deg_ = declare_parameter("face_turn_deg", 45.0);   // 12-18 D153: Nav2 구간 전 다음 점과 이만큼 넘게 틀어지면 먼저 제자리 돌기 (0 = 끔)
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      declare_parameter<std::string>("scan_topic", "/scan_filtered"), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(scan_mx_);
        scan_ = m;
        scan_got_ = std::chrono::steady_clock::now();   // 받은 시각 (빅핑키·노트북 시계가 달라도 됨)
      });
    // 문틈 찾기는 거르기 전 라이다 (12-18 D161: /scan_filtered 는 몸 기둥 각도를 지워 문틀이 같이 빠짐 → 폭을 17~26 cm 넓게 봄)
    raw_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      declare_parameter<std::string>("door_scan_topic", "/scan"), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(scan_mx_);
        raw_ = m;
        raw_got_ = std::chrono::steady_clock::now();
      });
    nomotion_ = create_client<std_srvs::srv::Empty>(declare_parameter<std::string>("nomotion_service", "/request_nomotion_update"));
    approach_pub_ = create_publisher<geometry_msgs::msg::Twist>(
      declare_parameter<std::string>("approach_cmd_topic", "/cmd_vel_nav_raw"), 10);   // Nav2 와 같은 길 (velocity_smoother → twist_mux nav)
    motion_recovery_ = declare_parameter("motion_recovery", false);   // Nav2 복구에 제자리 돌기·뒤로 가기 남길지 (D151: 끔)
    make_bt();
    // 켤 때 위치: 도킹해 있고 그 도킹의 시작 자리(오픈암 = home)가 저장돼 있으면 amcl 이 켜진 뒤 그 자리로 (2D Pose Estimate 대신)
    init_pose_ = declare_parameter("init_pose_from_dock", true);
    origin_x_ = declare_parameter("origin_x", 0.185);   // 원점에 두고 켰을 때 몸(축) 자리 x (지도 원점 = 지도 만들 때 라이다 자리)
    init_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 1);
    init_timer_ = create_wall_timer(1s, [this]() {init_pose_tick();});

    server_ = rclcpp_action::create_server<GoArea>(
      this, "go_area",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const GoArea::Goal> g) {
        if (busy_.exchange(true)) {
          say("⛔", "go_area(" + g->area + ") 거절: 이미 하는 중");
          return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<GoalHandle>) {
        say("🛑", "취소 요청");
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<GoalHandle> gh) {
        if (worker_.joinable()) {worker_.join();}
        worker_ = std::thread([this, gh]() {execute(gh);});
      });
    say("🗺️", "go_area 서버 준비 (" + areas_file_ + ")");
  }

  ~GoAreaServer() override {stop_all();}

  // Ctrl+C: 하던 일 멈춤 (Nav2 목표 취소, 도킹 자식 SIGINT) 뒤 끝
  void stop_all()
  {
    stopping_ = true;
    if (worker_.joinable()) {worker_.join();}
  }

private:
  std::string areas_file_, docks_file_, state_file_, bt_file_, bt_to_file_;
  bool motion_recovery_ = false;
  double via_radius_, pass_radius_, via_skip_, stop_wait_, from_radius_;
  rclcpp_action::Client<ComputePath>::SharedPtr plan_ac_;
  std::string base_frame_;
  std::shared_ptr<tf2_ros::Buffer> tf_buf_;
  std::shared_ptr<tf2_ros::TransformListener> tf_l_;

  std::optional<ga::XY> robot_xy()
  {
    try {
      auto t = tf_buf_->lookupTransform("map", base_frame_, tf2::TimePointZero, 1s);
      return ga::XY{t.transform.translation.x, t.transform.translation.y};
    } catch (const tf2::TransformException &) {return std::nullopt;}
  }
  rclcpp_action::Client<NavTo>::SharedPtr to_ac_;
  rclcpp_action::Client<NavThru>::SharedPtr thru_ac_;
  rclcpp_action::Client<Spin>::SharedPtr spin_ac_;
  rclcpp_action::Client<Drive>::SharedPtr drive_ac_;
  double final_speed_ = 0.08, approach_w_ = 0.35;
  bool door_transit_ = false;
  double front_stop_ = 0.25;
  std::string map_file_;
  double transit_margin_ = 0.02, body_front_ = 0.12, body_back_ = 0.52, body_hw_ = 0.29;
  std::optional<ga::Grid> grid_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_, raw_sub_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr raw_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr nomotion_;
  // 멈춘 채 amcl 을 라이다로 몇 번 더 맞춤 (12-18 실기 D163: 통로를 따라 올라오면 amcl 이 진행 방향으로 10 cm 넘게 늦어
  //   door1 에서 왼쪽 문틀에 닿음. amcl 은 움직여야만 갱신 → 문 앞에 서서 /request_nomotion_update 로 강제 갱신)
  void relocalize(int n)
  {
    if (!nomotion_->service_is_ready()) {return;}
    const auto p0 = robot_xy();
    for (int k = 0; k < n; ++k) {
      auto f = nomotion_->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
      f.wait_for(1s);
      std::this_thread::sleep_for(200ms);
    }
    std::this_thread::sleep_for(300ms);
    const auto p1 = robot_xy();
    if (p0 && p1) {
      char m[96];
      std::snprintf(m, sizeof(m), "멈춰서 위치 다시 맞춤 (%d번): %.0f cm 바뀜", n, 100 * std::hypot(p1->x - p0->x, p1->y - p0->y));
      say("🔎", m);
    }
  }
  std::chrono::steady_clock::time_point raw_got_{};
  bool init_pose_ = true;
  double origin_x_ = 0.185;
  int init_sent_ = 0, init_wait_ = 0;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pub_;
  rclcpp::TimerBase::SharedPtr init_timer_;

  // amcl 이 켜져 map→몸 TF 가 나오면 (= active) 도킹 시작 자리를 /initialpose 로 2번 (1초 간격) 보내고 끝
  void init_pose_tick()
  {
    if (!init_pose_ || init_sent_ >= 2) {init_timer_->cancel(); return;}
    if (++init_wait_ > 120) {                               // 2분 넘게 amcl 이 안 켜지면 그만
      say("📍", "켤 때 위치: 2분 동안 amcl(map TF) 이 안 나와 home 으로 못 잡음 → 2D Pose Estimate");
      init_timer_->cancel();
      return;
    }
    std::optional<ga::Pose2> p;
    try {
      p = ga::start_pose(ga::parse_areas(slurp(areas_file_), slurp(docks_file_)), read_state());
    } catch (const std::exception &) {}
    if (!p) {                                               // 도킹 아님 = 원점에 둔 것 (12-18 D164: 지도 원점은 라이다 자리 = 축 앞 0.185 였음)
      if (origin_x_ == 0.0) {
        if (init_sent_ == 0) {say("📍", "켤 때 위치: 도킹 상태가 없어 그대로 (원점 또는 2D Pose Estimate)");}
        init_timer_->cancel();
        return;
      }
      p = ga::Pose2{origin_x_, 0.0, 0.0};
    }
    if (init_pub_->get_subscription_count() == 0 || !tf_buf_->canTransform("map", base_frame_, tf2::TimePointZero)) {return;}   // amcl 아직 (기다리지 않고 봄)
    geometry_msgs::msg::PoseWithCovarianceStamped m;
    m.header.frame_id = "map";
    m.header.stamp = now();
    m.pose.pose.position.x = p->x;
    m.pose.pose.position.y = p->y;
    m.pose.pose.orientation.z = std::sin(p->yaw / 2);
    m.pose.pose.orientation.w = std::cos(p->yaw / 2);
    m.pose.covariance[0] = m.pose.covariance[7] = 0.05 * 0.05;   // x·y ±5 cm
    m.pose.covariance[35] = 0.05 * 0.05;                         // 방향 ±3°
    init_pub_->publish(m);
    if (++init_sent_ == 1) {
      char b[128];
      std::snprintf(b, sizeof(b), "켤 때 위치: (%.3f, %.3f, %.1f°) 로 잡음 (도킹이면 home, 아니면 원점) — 틀리면 2D Pose Estimate", p->x, p->y, p->yaw * 57.2958);
      say("📍", b);
    }
  }
  std::mutex scan_mx_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  std::chrono::steady_clock::time_point scan_got_{};

  // 직선 접근 중 앞 막힘: 라이다 점이 몸 앞 look m 안·몸 폭(+2 cm) 안에 있으면 true (사람·물건). 라이다를 못 받으면 true (안전 쪽)
  // 라이다가 sec 초 넘게 안 옴 (12-19 실기: 빅핑키 바퀴·라이다가 같이 끊겼는데 "앞이 막힘" 으로만 보임)
  bool scan_lost(double sec)
  {
    std::lock_guard<std::mutex> l(scan_mx_);
    return !scan_ || std::chrono::steady_clock::now() - scan_got_ > std::chrono::duration<double>(sec);
  }

  bool front_blocked(double look)
  {
    sensor_msgs::msg::LaserScan::ConstSharedPtr m;
    std::chrono::steady_clock::time_point got;
    {
      std::lock_guard<std::mutex> l(scan_mx_);
      m = scan_;
      got = scan_got_;
    }
    if (!m || std::chrono::steady_clock::now() - got > 1s) {return true;}
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_buf_->lookupTransform(base_frame_, m->header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {return true;}
    const auto & q = t.transform.rotation;
    const double ly = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const double lx0 = t.transform.translation.x, ly0 = t.transform.translation.y;
    for (size_t i = 0; i < m->ranges.size(); ++i) {
      const double r = m->ranges[i];
      if (!std::isfinite(r) || r < m->range_min || r > m->range_max) {continue;}
      const double a = m->angle_min + i * m->angle_increment + ly;
      const double x = lx0 + r * std::cos(a), y = ly0 + r * std::sin(a);
      if (x > body_front_ + 0.03 && x < body_front_ + look && std::fabs(y) < body_hw_ + 0.02) {return true;}   // 몸 바로 앞 3 cm 는 뺌 (자기 몸 점)
    }
    return false;
  }

  const ga::Grid & grid()
  {
    if (!grid_) {
      std::string pgm = map_file_;
      const auto dot = pgm.rfind('.');
      pgm = (dot == std::string::npos ? pgm : pgm.substr(0, dot)) + ".pgm";
      grid_ = ga::load_grid(slurp(map_file_), slurp(pgm));
    }
    return *grid_;
  }

  // Nav2 한 구간: 경유점들을 지나 T 까지 (경유점이 없으면 navigate_to_pose)
  //   stop_r > 0: T 에서 이 안에 들어오면 방향과 상관없이 도착 (문 앞: 방향은 문 통과가 제자리에서 맞춤.
  //   12-18 실기 D157: 방향 오차 허용(9°)을 못 맞추면 Smac(앞으로만)이 문 앞을 지나쳐 크게 돌아옴)
  bool nav_leg(const std::shared_ptr<GoalHandle> & gh, const ga::Areas & A, const std::vector<std::string> & vias,
    const ga::Area & T, const std::function<void(float)> & fb, double stop_r = 0)
  {
    std::function<bool()> near;
    if (stop_r > 0) {
      const double tx = T.x, ty = T.y;
      near = [this, tx, ty, stop_r]() {
          const auto p = robot_xy();
          return p && std::hypot(p->x - tx, p->y - ty) < stop_r;
        };
    }
    if (!vias.empty()) {
      NavThru::Goal ng;
      for (const auto & p : ga::through_poses(vias, A, T)) {ng.poses.push_back(pose(p.x, p.y, p.yaw, now()));}
      ng.behavior_tree = bt_file_;
      rclcpp_action::Client<NavThru>::SendGoalOptions o;
      o.feedback_callback = [fb](auto, auto f) {fb(f->distance_remaining);};
      auto h = send<NavThru>(thru_ac_, ng, o, "navigate_through_poses");
      return wait<NavThru>(gh, thru_ac_, h, 0, "이동", near).code == rclcpp_action::ResultCode::SUCCEEDED;
    }
    NavTo::Goal ng;
    ng.pose = pose(T.x, T.y, T.yaw, now());
    ng.behavior_tree = bt_to_file_;                         // "" = Nav2 기본
    rclcpp_action::Client<NavTo>::SendGoalOptions o;
    o.feedback_callback = [fb](auto, auto f) {fb(f->distance_remaining);};
    auto h = send<NavTo>(to_ac_, ng, o, "navigate_to_pose");
    return wait<NavTo>(gh, to_ac_, h, 0, "이동", near).code == rclcpp_action::ResultCode::SUCCEEDED;
  }

  // 문 통과 (D151 차선책): 지금 자리에서 b 를 보고 돌고 곧게 가는 동안 몸이 맵 벽에 닿지 않는지 먼저 보고, 직선 따라 b 까지
  void pass_door(const std::shared_ptr<GoalHandle> & gh, const ga::Area & A0, const ga::Area & b, double line_yaw)
  {
    const std::string & a = A0.name;
    std::this_thread::sleep_for(1200ms);                   // Nav2 velocity_smoother 가 멈춤을 다 보낸 뒤
    // (12-18 D167: 문 앞 점에 다시 올라서기·amcl 다시 맞추기 뺌 — 옆 어긋남은 라이다가 잡음, 제자리 돌기 2번·5초 아낌)
    // 1) 문 쪽으로 제자리에서 돎 2) 라이다로 실제 문 가운데를 보고, 5 cm 넘게 벗어났으면 그 줄 위로 옮겨 섬
    // 3) 라이다로 좌우 문틀을 보며 가운데로 곧게 지나감 (12-18 D166 사용자: 모든 문은 라이다로. 이 근처 지도·amcl 이 25 cm 어긋남)
    // 문 앞 점에서 5 cm 넘게 떨어져 있으면 먼저 그 점에 올라섬 (몸 뒤 0.54: 통로에서 10 cm 어긋나면 돌 때 여유 1 cm, 12-18 D170)
    if (const auto p0 = robot_xy()) {
      const double d = std::hypot(A0.x - p0->x, A0.y - p0->y);
      if (d > 0.05) {approach(gh, A0.x, A0.y, std::atan2(A0.y - p0->y, A0.x - p0->x));}
    }
    if (!turn_to(gh, line_yaw, 0.05)) {throw Abort{GoArea::Result::FAILED, "문 쪽으로 돌기 30초 넘김"};}
    std::this_thread::sleep_for(600ms);                    // 멈추고 라이다 새로 받음
    const double nx = -std::sin(line_yaw), ny = std::cos(line_yaw), ux = std::cos(line_yaw), uy = std::sin(line_yaw);
    // 문 폭: 실측(door_width) 과 지도 폭+3 cm 중 작은 것 (가운데 방 → 통로 입구는 0.70 m, 12-18 D171)
    const double W = std::min(door_width_, std::max(0.6, ga::map_gap_width(grid(), {A0.x, A0.y}, {b.x, b.y}) + 0.03));
    door_w_now_ = W;
    for (int k = 0; k < 1; ++k) {
      std::vector<ga::XY> all;
      const auto pts = scan_points(&all);
      const auto c = ga::door_center(pts, W, 0.2, 1.3, 1.0, 0.55);
      dump_scan(a, all, ga::DoorGap{c.has_value(), c ? *c : 0, door_width_, 0, 0});
      const auto p1 = robot_xy();
      char m0[160];
      if (!c || !p1) {say("🚪", a + " 문틀을 라이다로 못 찾음 → 지금 줄로 (지나가며 다시 봄)"); break;}
      std::snprintf(m0, sizeof(m0), "%s 문 가운데 (라이다): 로봇에서 %+.0f cm", a.c_str(), 100 * *c);
      say("🚪", m0);
      if (std::fabs(*c) <= 0.15 || std::fabs(*c) > 0.45) {break;}   // 15 cm 까지는 지나가며 라이다로 틀어 잡음 (옆으로 옮겨 서기 = 제자리 돌기 2번)
      // 옆으로 옮겨 섬: 그 점을 보고 곧게 → 다시 문 쪽으로
      const double qx = p1->x + *c * nx, qy = p1->y + *c * ny;
      approach(gh, qx, qy, std::atan2(qy - p1->y, qx - p1->x));
      if (!turn_to(gh, line_yaw, 0.05)) {throw Abort{GoArea::Result::FAILED, "문 쪽으로 돌기 30초 넘김"};}
      std::this_thread::sleep_for(600ms);
    }
    const auto p = robot_xy();
    if (!p) {throw Abort{GoArea::Result::FAILED, "문 통과: 지금 자리를 모름 (TF)"};}
    const double L = (b.x - p->x) * ux + (b.y - p->y) * uy;   // 문 줄 따라 b 까지
    say("🚪", a + " → " + b.name + " 라이다로 가운데 보며 통과 " + std::to_string(static_cast<int>(100 * L)) + " cm");
    // 문틈(지도에서 가장 좁은 곳)이 줄 따라 어디인지 → 그 앞뒤 0.9 m 에서만 라이다로 틈 (가운데 방 입구는 1.5 m 앞, 12-18 D171)
    double s_gap = 0.7, w_min = 1e9;
    for (double t = 0.0; t <= L; t += 0.05) {
      const double cx = p->x + t * ux, cy = p->y + t * uy;
      const double wv = ga::map_gap_width(grid(), {cx, cy}, {cx + 0.01 * ux, cy + 0.01 * uy});
      if (wv < w_min) {w_min = wv; s_gap = t;}
    }
    lidar_cross(gh, *p, line_yaw, L, ga::XY{b.x, b.y}, s_gap);
  }

  // 문 지나가기 (12-18 D166): 20 Hz 로 라이다 좌우 문틀 → 가운데 쪽으로 방향을 틀며 (문 줄 방향 ± 0.4 rad) 곧게. 줄 따라 L m 가면 끝.
  void lidar_cross(const std::shared_ptr<GoalHandle> & gh, ga::XY start, double line_yaw, double L, ga::XY end, double s_gap)
  {
    const double ux = std::cos(line_yaw), uy = std::sin(line_yaw);
    const auto t0 = std::chrono::steady_clock::now();
    const double limit_s = 20.0 + 3.0 * std::max(L, 0.0) / std::max(door_speed_, 0.02);
    auto blocked_since = std::chrono::steady_clock::now();
    bool was_blocked = false;
    while (true) {
      if (cancelled(gh)) {cmd(0, 0); throw Abort{GoArea::Result::CANCELED, "취소됨"};}
      if (std::chrono::steady_clock::now() - t0 > std::chrono::duration<double>(limit_s)) {cmd(0, 0); throw Abort{GoArea::Result::FAILED, "문 통과 시간 넘김"};}
      const auto p = robot_xy();
      const auto yaw = robot_yaw();
      if (!p || !yaw) {cmd(0, 0); throw Abort{GoArea::Result::FAILED, "지금 자리를 모름 (TF)"};}
      const double sp = (p->x - start.x) * ux + (p->y - start.y) * uy;
      if (sp >= L) {break;}
      // 라이다로 틀기는 문틀 근처(출발에서 1.1 m)까지만. 문을 지나면 방 안 벽·책상을 문틀로 잘못 보고 벽 쪽으로 감 (12-18 실기 D168)
      const bool near_gap = sp > s_gap - 0.9 && sp < s_gap + 0.4;
      const auto c = near_gap ? ga::door_center(scan_points(), door_w_now_, -0.2, 0.9, 0.75, 0.55) : std::nullopt;
      // 문을 지나면 지도 줄(b 를 지나는 문 줄)로 다시 붙음 (12-18 실기 D169: 라이다 가운데로 지나 줄에서 19 cm 북쪽에 남아
      //   door4 에서 오른쪽으로 돌다 엉덩이가 북쪽 벽에 닿음)
      const double lat = (p->x - end.x) * -uy + (p->y - end.y) * ux;   // 줄 왼쪽 +
      const double steer = near_gap ? (c ? 1.5 * *c : 0.0) : -1.5 * lat;
      const double target = line_yaw + std::clamp(steer, -0.4, 0.4);
      const double e = wrap(target - *yaw);
      const double w = std::clamp(2.0 * e, -approach_w_, approach_w_);
      double v = std::fabs(e) < 0.35 ? door_speed_ : 0.4 * door_speed_;
      if (front_stop_ > 0 && front_blocked(front_stop_)) {
        v = 0;
        if (scan_lost(5.0)) {cmd(0, 0); throw Abort{GoArea::Result::FAILED, "문 통과: 라이다 신호 끊김 (빅핑키 확인)"};}
        if (std::chrono::steady_clock::now() - blocked_since > 15s) {cmd(0, 0); throw Abort{GoArea::Result::FAILED, "문 통과: 앞이 15초 넘게 막힘"};}
        if (!was_blocked) {say("✋", "문 통과: 앞이 막혀 기다림 (문틀이면 옆으로 비킴)");}
        was_blocked = true;
      } else {
        blocked_since = std::chrono::steady_clock::now();
        was_blocked = false;
      }
      cmd(v, w);
      std::this_thread::sleep_for(50ms);
    }
    cmd(0, 0);
    std::this_thread::sleep_for(300ms);
  }
  double door_width_ = 0.88, door_speed_ = 0.15, door_w_now_ = 0.88;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr approach_pub_;

  void cmd(double v, double w)
  {
    geometry_msgs::msg::Twist t;
    t.linear.x = v;
    t.angular.z = w;
    approach_pub_->publish(t);
  }

  // 마지막 접근 (12-17 밤, 실무 도킹 접근과 같은 방식): 목적지를 지나는 '목적지 방향 직선' 을 따라 붙으며 들어감.
  //   map 자리(TF)를 20 Hz 로 보며 바로잡음 → Nav2 spin(odom 만 봄)처럼 26° 더 도는 일 없음, 크게 '팍' 꺾지 않고 부드럽게 휨.
  //   방향이 많이 틀어졌을 때만 제자리에서 천천히 돎. 끝에서 목적지 방향으로 2° 안까지 맞춤.
  void approach(const std::shared_ptr<GoalHandle> & gh, double gx, double gy, double gyaw)
  {
    const auto t0 = std::chrono::steady_clock::now();
    double limit_s = 40.0;                                  // 시간 한도: 거리에 맞춰 (문 통과 2.6 m ÷ 0.08 m/s ≈ 33 초)
    if (const auto p0 = robot_xy()) {limit_s = 20.0 + 2.0 * std::hypot(gx - p0->x, gy - p0->y) / std::max(final_speed_, 0.02);}
    bool aligning = false;
    auto blocked_since = std::make_shared<std::chrono::steady_clock::time_point>(std::chrono::steady_clock::now());
    auto was_blocked = std::make_shared<bool>(false);
    while (true) {
      if (cancelled(gh)) {cmd(0, 0); throw Abort{GoArea::Result::CANCELED, "취소됨"};}
      if (std::chrono::steady_clock::now() - t0 > std::chrono::duration<double>(limit_s)) {cmd(0, 0); throw Abort{GoArea::Result::FAILED, "직선 접근 시간 넘김"};}
      const auto p = robot_xy();
      const auto yaw = robot_yaw();
      if (!p || !yaw) {cmd(0, 0); throw Abort{GoArea::Result::FAILED, "지금 자리를 모름 (TF)"};}
      const ga::ApproachCmd c = ga::approach_step({p->x, p->y, *yaw}, gx, gy, gyaw, final_speed_, approach_w_, aligning);
      if (c.done) {cmd(0, 0); break;}
      aligning = c.aligning;
      double v = c.v;
      const double w = c.w;
      if (v > 0 && front_stop_ > 0 && front_blocked(front_stop_)) {   // 앞 front_stop m 안에 무엇이 있으면 앞으로는 안 감 (제자리 돌기는 함)
        v = 0;
        if (scan_lost(5.0)) {cmd(0, 0); throw Abort{GoArea::Result::FAILED, "직선 접근: 라이다 신호 끊김 (빅핑키 확인)"};}
        if (std::chrono::steady_clock::now() - *blocked_since > 15s) {cmd(0, 0); throw Abort{GoArea::Result::FAILED, "직선 접근: 앞이 15초 넘게 막힘"};}
        if (!*was_blocked) {say("✋", "직선 접근: 앞이 막혀 기다림 (사람·물건?)");}
        *was_blocked = true;
      } else {
        *blocked_since = std::chrono::steady_clock::now();
        *was_blocked = false;
      }
      cmd(v, w);
      std::this_thread::sleep_for(50ms);
    }
    std::this_thread::sleep_for(300ms);
    cmd(0, 0);
  }

  // 먼저 돌기 (12-18 실기, D153): Nav2 구간 전에 다음 점 (tx, ty) 쪽으로 45° 넘게 틀어져 있으면 제자리에서 돎.
  //   map 방향(TF 최신)을 20 Hz 로 보며 0.15~0.35 rad/s (바퀴가 실제로 도는 크기), 6° 안이면 끝. 돌 자리가 모자라면 안 돌고 Nav2 에 맡김
  void face(const std::shared_ptr<GoalHandle> & gh, double tx, double ty, const std::string & to)
  {
    if (face_turn_deg_ <= 0) {return;}
    auto p = robot_xy();
    auto y = robot_yaw();
    if (!p || !y) {return;}
    auto goal = ga::face_yaw({p->x, p->y, *y}, {tx, ty}, face_turn_deg_ * M_PI / 180);
    if (!goal) {return;}
    double c = ga::rotate_clearance(grid(), {p->x, p->y, *y}, *goal, body_front_, body_back_, body_hw_);
    // 12-18 실기 D168: 작업장 문을 지나 여유 2 cm 에서 돌다 엉덩이가 벽에 닿음 → 돌 여유가 turn_margin 보다 작으면
    //   지금 방향으로 곧게 조금씩(최대 0.6 m) 더 가서 여유가 나는 곳에서 돎 (가는 길도 지도로 확인)
    if (c < turn_margin_) {
      double best_d = -1;
      for (double d = 0.05; d <= 0.6 + 1e-9; d += 0.05) {
        const double qx = p->x + d * std::cos(*y), qy = p->y + d * std::sin(*y);
        if (ga::axle_body_clearance(grid(), qx, qy, *y, body_front_, body_back_, body_hw_) < transit_margin_) {break;}
        if (ga::rotate_clearance(grid(), {qx, qy, *y}, *goal, body_front_, body_back_, body_hw_) >= turn_margin_) {best_d = d; break;}
      }
      if (best_d > 0) {
        char m1[96];
        std::snprintf(m1, sizeof(m1), "돌 여유 %.0f cm 모자람 → 곧게 %.0f cm 더 가서 돎", 100 * c, 100 * best_d);
        say("↪️", m1);
        approach(gh, p->x + best_d * std::cos(*y), p->y + best_d * std::sin(*y), *y);
        p = robot_xy();
        y = robot_yaw();
        if (!p || !y) {return;}
        goal = ga::face_yaw({p->x, p->y, *y}, {tx, ty}, 0.0, 0.0);
        if (!goal) {return;}
        c = ga::rotate_clearance(grid(), {p->x, p->y, *y}, *goal, body_front_, body_back_, body_hw_);
      }
    }
    char m[128];
    std::snprintf(m, sizeof(m), "%s 쪽으로 먼저 돌기 %.0f° (여유 %.0f cm)", to.c_str(), wrap(*goal - *y) * 57.2958, 100 * c);
    if (c < turn_margin_) {say("↪️", std::string(m) + " — 모자라 안 돌고 Nav2 에 맡김"); return;}
    say("↪️", m);
    if (!turn_to(gh, *goal, 0.10)) {say("↪️", "먼저 돌기 30초 넘김 → Nav2 에 맡김");}
    std::this_thread::sleep_for(800ms);                    // velocity_smoother 가 멈춤을 다 보낸 뒤 Nav2 로
  }
  // 제자리에서 map 방향 yaw 로 (tol rad 안). 0.15~0.35 rad/s. 30초 넘으면 false
  bool turn_to(const std::shared_ptr<GoalHandle> & gh, double yaw, double tol)
  {
    const auto t0 = std::chrono::steady_clock::now();
    while (true) {
      if (cancelled(gh)) {cmd(0, 0); throw Abort{GoArea::Result::CANCELED, "취소됨"};}
      if (std::chrono::steady_clock::now() - t0 > 30s) {cmd(0, 0); return false;}
      const auto cur = robot_yaw();
      if (!cur) {cmd(0, 0); throw Abort{GoArea::Result::FAILED, "지금 방향을 모름 (TF)"};}
      const double e = wrap(yaw - *cur);
      if (std::fabs(e) < tol) {break;}
      cmd(0, std::copysign(std::clamp(1.2 * std::fabs(e), 0.15, approach_w_), e));
      std::this_thread::sleep_for(50ms);
    }
    cmd(0, 0);
    return true;
  }
  // 문 앞 라이다 기록 (12-18 D165: 문틈 찾기가 왜 틀리는지 지도에 겹쳐 보려고). nav_dbg/door_<문>_<시각>.csv  (몸 좌표 x y + 지도 자세)
  void dump_scan(const std::string & door, const std::vector<ga::XY> & pts, const ga::DoorGap & gp)
  {
    const char * h = std::getenv("HOME");
    if (!h) {return;}
    const auto p = robot_xy();
    const auto y = robot_yaw();
    std::time_t t = std::time(nullptr);
    std::tm tm{};
    localtime_r(&t, &tm);
    char ts[16];
    std::strftime(ts, sizeof(ts), "%H%M%S", &tm);
    const std::string f = std::string(h) + "/vicpinky_ws/src/vicpinky_voice/nav_dbg/door_" + door + "_" + ts + ".csv";
    std::ofstream o(f);
    if (!o) {return;}
    o << "# pose " << (p ? p->x : 0) << " " << (p ? p->y : 0) << " " << (y ? *y : 0) << " gap_ok " << gp.ok << " width " << gp.width
      << " center " << gp.center << " left " << gp.left << " right " << gp.right << "\n";
    for (const auto & q : pts) {o << q.x << " " << q.y << "\n";}
    say("💾", "문 앞 라이다 기록 " + f);
  }

  // 지금 거르기 전 라이다 점들 (몸 좌표, 몸 상자 +3 cm 안 점은 뺌 = 자기 기둥). 못 받으면 빈 것
  std::vector<ga::XY> scan_points(std::vector<ga::XY> * all = nullptr)
  {
    sensor_msgs::msg::LaserScan::ConstSharedPtr m;
    std::chrono::steady_clock::time_point got;
    {
      std::lock_guard<std::mutex> l(scan_mx_);
      m = raw_;
      got = raw_got_;
    }
    std::vector<ga::XY> out;
    if (!m || std::chrono::steady_clock::now() - got > 1s) {return out;}
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_buf_->lookupTransform(base_frame_, m->header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {return out;}
    const auto & q = t.transform.rotation;
    const double ly = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    for (size_t i = 0; i < m->ranges.size(); ++i) {
      const double r = m->ranges[i];
      if (!std::isfinite(r) || r < m->range_min || r > m->range_max) {continue;}
      const double a = m->angle_min + i * m->angle_increment + ly;
      const double x = t.transform.translation.x + r * std::cos(a), y = t.transform.translation.y + r * std::sin(a);
      if (all) {all->push_back({x, y});}
      if (x > -body_back_ - 0.03 && x < body_front_ + 0.03 && std::fabs(y) < body_hw_ + 0.03) {continue;}
      out.push_back({x, y});
    }
    return out;
  }
  double face_turn_deg_ = 45.0;
  double turn_margin_ = 0.08;   // 12-18 D168: 제자리 돌 때 몸 여유 최소 (지도)
  bool door_scan_ = true;
  double door_stop_r_ = 0.15;

  // 지금 방향 (map 기준 rad). 못 얻으면 nullopt
  std::optional<double> robot_yaw()
  {
    try {
      auto t = tf_buf_->lookupTransform("map", base_frame_, tf2::TimePointZero, 1s);
      const auto & q = t.transform.rotation;
      return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    } catch (const tf2::TransformException &) {return std::nullopt;}
  }

  static double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

  // 제자리에서 map 방향 yaw 로 돌기 (Nav2 behavior spin)
  void spin_to(const std::shared_ptr<GoalHandle> & gh, double yaw, const std::string & what)
  {
    // Nav2 spin 은 바퀴 odom 으로만 돌아 미끄러지면 더 돎 (21:46 실기: -66° 시켰는데 약 -110°).
    //   → 돈 뒤 잠깐 서서 map 기준(amcl)으로 다시 재고 남은 만큼 또 돎, 3° 안이 될 때까지 (최대 4번)
    for (int k = 0; k < 4; ++k) {
      std::this_thread::sleep_for(600ms);                  // amcl 이 새 자리를 반영할 틈
      const auto cur = robot_yaw();
      if (!cur) {throw Abort{GoArea::Result::FAILED, "지금 방향을 모름 (TF map→" + base_frame_ + ")"};}
      const double d = wrap(yaw - *cur);
      if (std::fabs(d) < 0.05) {return;}
      Spin::Goal sg;
      sg.target_yaw = static_cast<float>(d);
      sg.time_allowance = rclcpp::Duration::from_seconds(20.0);
      auto h = send<Spin>(spin_ac_, sg, {}, "spin");
      if (wait<Spin>(gh, spin_ac_, h, 25.0, what).code != rclcpp_action::ResultCode::SUCCEEDED) {
        throw Abort{GoArea::Result::FAILED, what + " 실패 (돌 자리에 걸림?)"};
      }
    }
    const auto cur = robot_yaw();
    if (cur && std::fabs(wrap(yaw - *cur)) > 0.10) {
      throw Abort{GoArea::Result::FAILED, what + ": 4번 돌아도 방향이 6° 넘게 어긋남"};
    }
  }

  // 지금 자리에서 점 (x, y) 를 보고 곧게 감 (odom 직진이라 끝나고 map 으로 다시 재서 5 cm 넘게 남으면 한 번 더)
  void straight_to(const std::shared_ptr<GoalHandle> & gh, double x, double y)
  {
    for (int k = 0; k < 2; ++k) {
      const auto here = robot_xy();
      if (!here) {throw Abort{GoArea::Result::FAILED, "지금 자리를 모름 (TF)"};}
      const double dist = std::hypot(x - here->x, y - here->y);
      if (dist < 0.05) {return;}
      if (k > 0) {
        if (dist > 0.30) {throw Abort{GoArea::Result::FAILED, "곧장 간 뒤에도 30 cm 넘게 어긋남"};}
        const auto cy = robot_yaw();                      // 남은 점이 뒤나 옆이면 (지나침) 좁은 곳에서 돌지 않고 그대로 둠
        if (!cy || std::fabs(wrap(std::atan2(y - here->y, x - here->x) - *cy)) > 0.5) {return;}
      }
      spin_to(gh, std::atan2(y - here->y, x - here->x), "목적지 쪽으로 돌기");
      Drive::Goal dg;
      dg.target.x = dist;
      dg.speed = static_cast<float>(final_speed_);
      dg.time_allowance = rclcpp::Duration::from_seconds(dist / final_speed_ + 10.0);
      auto h = send<Drive>(drive_ac_, dg, {}, "drive_on_heading");
      if (wait<Drive>(gh, drive_ac_, h, dist / final_speed_ + 15.0, "곧장 가기").code != rclcpp_action::ResultCode::SUCCEEDED) {
        throw Abort{GoArea::Result::FAILED, "곧장 가기 실패 (앞이 막힘?)"};
      }
      std::this_thread::sleep_for(600ms);
    }
  }

  rclcpp_action::Server<GoArea>::SharedPtr server_;
  std::thread worker_;
  std::atomic<bool> busy_{false}, stopping_{false};

  struct Abort
  {
    uint8_t code;
    std::string why;
  };

  bool cancelled(const std::shared_ptr<GoalHandle> & gh) const {return stopping_ || gh->is_canceling();}

  void feedback(const std::shared_ptr<GoalHandle> & gh, const std::string & stage, const std::string & msg,
    float dist = -1.0f)
  {
    auto f = std::make_shared<GoArea::Feedback>();
    f->stage = stage;
    f->message = msg;
    f->distance_remaining = dist;
    gh->publish_feedback(f);
  }

  void make_bt()
  {
    // 경유점 BT (지남 반경) + 두 BT 모두 몸을 움직이는 복구(Spin·BackUp) 뺌 (motion_recovery:=true 면 남김, D151)
    const std::string dir = ament_index_cpp::get_package_share_directory("nav2_bt_navigator") + "/behavior_trees/";
    std::filesystem::create_directories(home("~/.ros"));
    try {
      std::string x = ga::bt_with_pass_radius(slurp(dir + "navigate_through_poses_w_replanning_and_recovery.xml"), pass_radius_);
      if (!motion_recovery_) {x = ga::bt_without_motion_recovery(x);}
      const std::string dst = home("~/.ros/go_area_through_poses.xml");
      std::ofstream(dst) << x;
      bt_file_ = dst;
    } catch (const std::exception & e) {
      say("⚠️", std::string("경유점 BT 를 못 만듦 → Nav2 기본 BT (지남 0.7 m, 제자리 돌기·뒤로 가기 복구 있음!): ") + e.what());
    }
    try {
      if (!motion_recovery_) {
        const std::string dst = home("~/.ros/go_area_to_pose.xml");
        std::ofstream(dst) << ga::bt_without_motion_recovery(slurp(dir + "navigate_to_pose_w_replanning_and_recovery.xml"));
        bt_to_file_ = dst;
      }
    } catch (const std::exception & e) {
      say("⚠️", std::string("목적지 BT 를 못 만듦 → Nav2 기본 BT (제자리 돌기·뒤로 가기 복구 있음!): ") + e.what());
    }
    say("🌳", motion_recovery_ ? std::string("Nav2 복구: 기본 (제자리 돌기·뒤로 가기 포함)") :
      std::string("Nav2 복구: 지도 지우기·기다리기만 (제자리 돌기·뒤로 가기 뺌)"));
  }

  ga::DockState read_state() const
  {
    std::ifstream f(state_file_);
    std::stringstream s;
    if (f) {s << f.rdbuf();}
    return ga::parse_state(s.str());
  }

  void write_state(const ga::DockState & st) const
  {
    std::filesystem::create_directories(std::filesystem::path(state_file_).parent_path());
    const std::string tmp = state_file_ + ".tmp";
    {
      std::ofstream f(tmp, std::ios::trunc);
      f << ga::state_text(st);
    }
    std::filesystem::rename(tmp, state_file_);              // 바꿔 쓰기는 한 번에 (중간에 꺼져도 반쪽 파일 없음)
  }

  void finish(const std::shared_ptr<GoalHandle> & gh, uint8_t code, bool docked, const std::string & msg)
  {
    auto r = std::make_shared<GoArea::Result>();
    r->code = code;
    r->docked = docked;
    r->message = msg;
    static const char * N[] = {"SUCCEEDED", "FAILED", "CANCELED", "REJECTED"};
    say(code == GoArea::Result::SUCCEEDED ? "✅" : code == GoArea::Result::CANCELED ? "🛑" : "⛔",
      std::string("go_area ") + N[code] + (msg.empty() ? "" : ": " + msg));
    if (code == GoArea::Result::SUCCEEDED) {
      gh->succeed(r);
    } else if (code == GoArea::Result::CANCELED && gh->is_canceling()) {
      gh->canceled(r);
    } else {
      gh->abort(r);
    }
    busy_ = false;
  }

  void execute(const std::shared_ptr<GoalHandle> gh)
  {
    const auto goal = gh->get_goal();
    const auto t0 = std::chrono::steady_clock::now();
    bool docked = false;
    std::string undocked_from;                             // 이번에 빠진 도킹 자리 (정해 둔 길의 출발: 오픈암 = home)
    try {
      const ga::Areas A = ga::parse_areas(slurp(areas_file_), slurp(docks_file_));
      if (const ga::Area * ga_ = A.find(goal->area); ga_ && ga_->approach_only) {
        throw Abort{GoArea::Result::REJECTED, goal->area + " 은 목적지로 못 감 (경유·시작 자리 전용)"};
      }
      const ga::Plan P = ga::plan(A, read_state(), goal->area, !goal->skip_dock);
      if (!P.ok) {throw Abort{GoArea::Result::REJECTED, P.why};}
      if (P.already) {
        finish(gh, GoArea::Result::SUCCEEDED, true, "이미 " + goal->area + " 에 도킹해 있음");
        return;
      }
      for (const auto & s : P.steps) {
        if (cancelled(gh)) {throw Abort{GoArea::Result::CANCELED, "취소됨"};}
        if (s.kind == ga::Step::UNDOCK) {
          feedback(gh, "빠지기", s.area + " 도킹 자리에서 빠짐");
          say("↩️", s.area + " 도킹 자리에서 먼저 빠짐");
          write_state({ga::DockState::UNKNOWN, s.area});
          run_dock(gh, *A.dock(s.dock), true);
          write_state({ga::DockState::UNDOCKED, ""});
          undocked_from = s.area;
        } else if (s.kind == ga::Step::NAV) {
          navigate(gh, A, *A.find(s.area), undocked_from);
        } else {
          feedback(gh, "도킹", s.area + " 도킹");
          write_state({ga::DockState::UNKNOWN, s.area});
          run_dock(gh, *A.dock(s.dock), false);
          write_state({ga::DockState::DOCKED, s.area});
          docked = true;
        }
      }
      const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      finish(gh, GoArea::Result::SUCCEEDED, docked,
        goal->area + (docked ? " 도착·도킹 완료 (" : " 도착 (") + std::to_string(static_cast<int>(sec)) + "초)");
    } catch (const Abort & a) {
      finish(gh, cancelled(gh) && a.code != GoArea::Result::REJECTED ? GoArea::Result::CANCELED : a.code, false, a.why);
    } catch (const std::exception & e) {
      finish(gh, GoArea::Result::FAILED, false, e.what());
    }
  }

  // 자식 도킹 노드 (종료 코드 0 = 성공). 실패·취소면 Abort
  void run_dock(const std::shared_ptr<GoalHandle> & gh, const ga::Dock & d, bool undock)
  {
    std::string prefix, share;
    try {
      prefix = ament_index_cpp::get_package_prefix(d.package);
      share = ament_index_cpp::get_package_share_directory(d.package);
    } catch (const std::exception &) {
      throw Abort{GoArea::Result::FAILED, "도킹 패키지 없음: " + d.package};
    }
    const auto argv_s = ga::dock_argv(d, undock, prefix, share);
    std::string line;
    for (const auto & a : argv_s) {line += (line.empty() ? "" : " ") + a;}
    say("🔌", std::string(undock ? "언도킹" : "도킹") + " 시작: " + line);
    std::vector<char *> argv;
    for (const auto & a : argv_s) {argv.push_back(const_cast<char *>(a.c_str()));}
    argv.push_back(nullptr);
    const pid_t parent = getpid();
    const pid_t pid = fork();
    if (pid < 0) {throw Abort{GoArea::Result::FAILED, "도킹 노드를 못 켬 (fork)"};}
    if (pid == 0) {
      prctl(PR_SET_PDEATHSIG, SIGINT);                     // 서버가 죽으면 도킹 노드도 Ctrl+C 처럼 (바퀴 0 뒤 끝)
      if (getppid() != parent) {_exit(130);}
      signal(SIGINT, SIG_DFL);
      execv(argv[0], argv.data());
      std::perror("execv");
      _exit(127);
    }
    bool sent = false;
    auto t_sent = std::chrono::steady_clock::now();
    int status = 0;
    while (true) {
      const pid_t r = waitpid(pid, &status, WNOHANG);
      if (r == pid) {break;}
      if (r < 0) {throw Abort{GoArea::Result::FAILED, "도킹 노드 기다리기 실패"};}
      if (cancelled(gh) && !sent) {
        say("🛑", "도킹 노드에 Ctrl+C");
        kill(pid, SIGINT);
        sent = true;
        t_sent = std::chrono::steady_clock::now();
      }
      if (sent && std::chrono::steady_clock::now() - t_sent > std::chrono::duration<double>(stop_wait_)) {
        say("⚠️", "도킹 노드가 안 끝나서 강제로 끔 (바퀴는 twist_mux 0.5 초 뒤 멈춤)");
        kill(pid, SIGKILL);
        waitpid(pid, &status, 0);
        break;
      }
      std::this_thread::sleep_for(50ms);
    }
    const int code = WIFEXITED(status) ? WEXITSTATUS(status) : 128 + (WIFSIGNALED(status) ? WTERMSIG(status) : 0);
    if (sent) {throw Abort{GoArea::Result::CANCELED, "취소됨 (도킹 노드 멈춤, 종료 코드 " + std::to_string(code) + ")"};}
    if (code != 0) {
      throw Abort{GoArea::Result::FAILED,
              std::string(undock ? "언도킹" : "도킹") + " 실패 (종료 코드 " + std::to_string(code) + ")"};
    }
  }

  template<class ActionT>
  typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr send(
    typename rclcpp_action::Client<ActionT>::SharedPtr ac, const typename ActionT::Goal & g,
    typename rclcpp_action::Client<ActionT>::SendGoalOptions opt, const std::string & what)
  {
    auto fut = ac->async_send_goal(g, opt);
    if (fut.wait_for(10s) != std::future_status::ready) {throw Abort{GoArea::Result::FAILED, what + " 요청 응답 없음"};}
    auto h = fut.get();
    if (!h) {throw Abort{GoArea::Result::FAILED, what + " 요청이 거절됨"};}
    return h;
  }

  // 결과를 기다림. 취소면 Nav2 목표를 취소하고 끝날 때까지 기다린 뒤 Abort
  template<class ActionT>
  typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult wait(
    const std::shared_ptr<GoalHandle> & gh, typename rclcpp_action::Client<ActionT>::SharedPtr ac,
    typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr h, double timeout_s, const std::string & what,
    const std::function<bool()> & arrived = nullptr)
  {
    auto fut = ac->async_get_result(h);
    const auto t0 = std::chrono::steady_clock::now();
    while (fut.wait_for(50ms) != std::future_status::ready) {
      if (arrived && arrived()) {                           // 우리가 '도착' 으로 봄 → Nav2 목표를 멈추고 성공으로
        auto c = ac->async_cancel_goal(h);
        c.wait_for(3s);
        fut.wait_for(5s);
        typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult r{};
        r.code = rclcpp_action::ResultCode::SUCCEEDED;
        return r;
      }
      const bool late = timeout_s > 0 &&
        std::chrono::steady_clock::now() - t0 > std::chrono::duration<double>(timeout_s);
      if (cancelled(gh) || late) {
        say("🛑", "Nav2 목표 취소 (" + what + ")");
        auto c = ac->async_cancel_goal(h);
        c.wait_for(3s);
        fut.wait_for(5s);                                   // Nav2 가 바퀴를 세우고 결과를 낼 때까지
        if (late && !cancelled(gh)) {throw Abort{GoArea::Result::FAILED, what + " 시간 넘김"};}
        throw Abort{GoArea::Result::CANCELED, "취소됨 (Nav2 멈춤)"};
      }
    }
    return fut.get();
  }

  void navigate(const std::shared_ptr<GoalHandle> & gh, const ga::Areas & A, const ga::Area & g,
    const std::string & undocked_from)
  {
    for (auto * ready : {static_cast<rclcpp_action::ClientBase *>(plan_ac_.get()),
        static_cast<rclcpp_action::ClientBase *>(to_ac_.get()), static_cast<rclcpp_action::ClientBase *>(thru_ac_.get())})
    {
      if (!ready->wait_for_action_server(10s)) {
        throw Abort{GoArea::Result::FAILED, "Nav2 서버 없음: navigation.launch 를 켰는지"};
      }
    }
    // 1) 출발 = 지금 자리에서 가장 가까운 저장 자리 → 정해 둔 길이 있으면 경로 계획 없이 그 순서
    feedback(gh, "경로", g.name + " 경로 계획");
    const auto here = robot_xy();
    // 12-18 실기: 이미 그 자리(openarm 앞 등)에 서 있는데 다시 부르면 Nav2 가 openarm_pre 로 되돌아가며 좁은 곳에서 돌다 엉덩이를 박음
    //   → 15 cm·20° 안이면 움직이지 않고 도착으로 침 (도킹은 이어서 그대로)
    if (const auto yh = robot_yaw(); here && yh) {
      const double d = std::hypot(g.x - here->x, g.y - here->y);
      const double dyaw = std::fabs(std::atan2(std::sin(g.yaw - *yh), std::cos(g.yaw - *yh)));
      if (d < 0.15 && dyaw < 20.0 * M_PI / 180.0) {
        char b[96];
        std::snprintf(b, sizeof(b), "이미 %s 자리 (%.0f cm·%.0f°) → 움직이지 않음", g.name.c_str(), d * 100, dyaw * 180 / M_PI);
        say("✅", b);
        return;
      }
    }
    std::string origin = here ? ga::origin_of(A, undocked_from, *here, from_radius_) :
      (undocked_from.empty() ? std::string() : ga::origin_of(A, undocked_from, {0.0, 0.0}, 0.0));
    bool fixed = false;
    std::vector<std::string> names = ga::choose_vias(A, origin, g.name, {}, via_radius_, via_skip_, fixed);
    std::size_t path_n = 0;
    if (!fixed) {
      ComputePath::Goal req;
      req.goal = pose(g.x, g.y, g.yaw, now());
      req.use_start = false;
      auto ph = send<ComputePath>(plan_ac_, req, {}, "경로 계획");
      auto pr = wait<ComputePath>(gh, plan_ac_, ph, 15.0, "경로 계획");
      if (pr.code != rclcpp_action::ResultCode::SUCCEEDED || pr.result->path.poses.empty()) {
        throw Abort{GoArea::Result::FAILED, "경로를 못 찾음 (" + g.name + ", 출발 " +
                (origin.empty() ? std::string("모름") : origin) + ")"};
      }
      std::vector<ga::XY> path;
      for (const auto & p : pr.result->path.poses) {path.push_back({p.pose.position.x, p.pose.position.y});}
      path_n = path.size();
      if (origin.empty()) {origin = ga::origin_of(A, undocked_from, path.front(), from_radius_);}
      names = ga::choose_vias(A, origin, g.name, path, via_radius_, via_skip_, fixed);
    }
    say("🗺️", "출발 " + (origin.empty() ? std::string("(모름)") : origin) + " → " + g.name +
      (fixed ? " : 정해 둔 길" : " : 정해 둔 길 없음 → Nav2 경로 근처 경유점"));
    std::string route = "지금";
    for (const auto & n : names) {route += " → " + n;}
    say("🧭", route + " → " + g.name + (fixed ? std::string() : "  (경로 " + std::to_string(path_n) + "점)"));

    // 2) 가기 (경유점이 있으면 서지 않고 지나감)
    feedback(gh, "이동", route + " → " + g.name);
    auto last = std::make_shared<std::chrono::steady_clock::time_point>();
    const auto t0 = std::chrono::steady_clock::now();
    auto fb = [this, gh, last](float dist) {
        feedback(gh, "이동", "", dist);
        if (std::chrono::steady_clock::now() - *last > 3s) {
          *last = std::chrono::steady_clock::now();
          char b[48];
          std::snprintf(b, sizeof(b), "남은 %.1f m", dist);
          say("🚗", b);
        }
      };
    bool ok = false;
    // 문 통과 (door_transit 켰을 때): 정해 둔 경유점에서 문 쌍마다 [Nav2 로 a 까지, b 를 보고 섬] → 곧게 b 까지
    std::optional<ga::XY> last_b;
    if (door_transit_) {
      std::vector<std::string> rest;
      for (const auto & L : ga::door_legs(A, names, rest)) {
        const ga::Area * a = A.find(L.a);
        const ga::Area * b = A.find(L.b);
        ga::Area Ta = *a;
        const double line = std::atan2(b->y - a->y, b->x - a->x);
        // 문 앞(a)에는 '오던 방향 그대로' 섬 (12-18 실기 D155: 문 쪽 방향을 요구하면 Smac(앞으로만)이 지나쳐 가서 크게 돌아옴).
        //   문 쪽으로 돌기는 pass_door 의 직선 접근이 제자리에서 함 (미리 보기가 그 회전까지 봄)
        Ta.yaw = line;
        {
          std::optional<ga::XY> fr;
          if (!L.vias.empty()) {
            if (const ga::Area * v = A.find(L.vias.back())) {fr = ga::XY{v->x, v->y};}
          } else if (const auto h = robot_xy()) {
            fr = ga::XY{h->x, h->y};
          }
          if (fr && std::hypot(a->x - fr->x, a->y - fr->y) > 0.3) {Ta.yaw = std::atan2(a->y - fr->y, a->x - fr->x);}
        }
        Ta.has_yaw = true;
        {
          const ga::Area * f = L.vias.empty() ? a : A.find(L.vias.front());
          if (f) {face(gh, f->x, f->y, f->name);}
        }
        if (!nav_leg(gh, A, L.vias, Ta, fb, door_stop_r_)) {throw Abort{GoArea::Result::FAILED, "Nav2 실패 (" + L.a + " 까지) — 터미널의 Nav2 경고 확인"};}
        pass_door(gh, *a, *b, line);
        last_b = ga::XY{b->x, b->y};
      }
      names = rest;
    }
    const ga::Area * pre = g.pre.empty() ? nullptr : A.find(g.pre);
    // 먼저 갈 곳: pre 가 있으면 pre. pre 에선 방향을 맞추지 않고 '오던 방향 그대로' 섬 → 그 자리 앞뒤로 비비는 동작 없음
    //   (21:39 실기: pre 를 -88° 로 세우려다 DWB 가 앞뒤로 흔들며 Failed to make progress 1번). 방향은 아래 spin 이 맞춤
    ga::Area Tp = pre ? *pre : g;
    // 목적지(또는 pre)에도 '오던 방향 그대로' 섬 → 방향은 도착한 뒤 제자리에서 (12-18 실기 D159: door1b → 조립대 1 m 에서
    //   남쪽을 보라고 하니 Smac(앞으로만)이 방 안을 한 바퀴 크게 돌아 의자에 닿음)
    {
      ga::XY from{0.0, 0.0};
      if (!names.empty()) {
        const ga::Area * v = A.find(names.back());
        if (v) {from = {v->x, v->y};}
      } else if (last_b) {
        from = *last_b;
      } else if (here) {
        from = *here;
      }
      if (std::hypot(Tp.x - from.x, Tp.y - from.y) > 0.3) {Tp.yaw = std::atan2(Tp.y - from.y, Tp.x - from.x);}
    }
    const ga::Area & T = Tp;
    {
      const ga::Area * f = names.empty() ? &T : A.find(names.front());
      if (f) {face(gh, f->x, f->y, f->name);}
    }
    // pre 는 15 cm 안이면 도착 (12-18 16:17 실기: 원점에서 오면 pre 를 16 cm 옆으로 스쳐 10 cm 안에 못 듦 → Smac(앞으로만)이
    //   좁은 오픈암 앞을 크게 돌아오다 엉덩이 긁힘). 15 cm 원 어디서든 직선 접근 여유 7.7 cm·돌기 9 cm (gtest RepoOpenarmPreRadius)
    ok = nav_leg(gh, A, names, T, fb, pre ? 0.15 : 0.10);
    if (ok && !pre && g.has_yaw) {
      std::this_thread::sleep_for(1200ms);                 // velocity_smoother 가 멈춤을 다 보낸 뒤
      const auto p2 = robot_xy();
      const auto y2 = robot_yaw();
      if (p2 && y2 && std::fabs(wrap(g.yaw - *y2)) > 0.10) {
        const double rc = ga::rotate_clearance(grid(), {p2->x, p2->y, *y2}, g.yaw, body_front_, body_back_, body_hw_);
        char m[128];
        std::snprintf(m, sizeof(m), "%s 방향으로 제자리 돌기 %.0f° (여유 %.0f cm)", g.name.c_str(), wrap(g.yaw - *y2) * 57.2958, 100 * rc);
        if (rc >= transit_margin_) {
          say("↪️", m);
          turn_to(gh, g.yaw, 0.05);
        } else {
          say("↪️", std::string(m) + " — 모자라 안 돎 (도킹이 맞춤)");
        }
      }
    }
    if (ok && pre) {
      // pre(넓은 곳)에서: 목적지 점을 정확히 보고 → 곧게 직진 → 목적지 방향으로 조금만 돔 (좁은 곳에서 크게 돌지 않음, 12-17 밤)
      const auto here2 = robot_xy();
      if (!here2) {throw Abort{GoArea::Result::FAILED, "지금 자리를 모름 (TF)"};}
      char b[96];
      std::snprintf(b, sizeof(b), " 에서 %s 로 직선 따라 접근 %.2f m", g.name.c_str(), std::hypot(g.x - here2->x, g.y - here2->y));
      say("↘️", T.name + b);
      std::this_thread::sleep_for(1200ms);                 // Nav2 velocity_smoother 가 멈춤을 다 보낸 뒤
      // 12-18 16:22 실기: 원점에서 2 m 넘게 빨리 오면 amcl 이 늦어 (D163 과 같음) pre 에서 본 자리가 틀림 → 접근 줄을 틀린 자리에서 따라가
      //   끝에서 옆 15 cm·지나침 10 cm (도킹 시작 자리 옆 -21 cm → 길에 붙는 곡선이 벽에 닿아 멈춤). 오프라인으로는 pre 15 cm 원
      //   어디서든 끝 오차 3 cm 안 → 제어가 아니라 자리 문제. 멈춘 채 amcl 을 먼저 맞추고 줄을 따라감
      relocalize(4);
      approach(gh, g.x, g.y, g.yaw);
      relocalize(2);
      const auto pe = robot_xy();
      const auto ye = robot_yaw();
      if (pe && ye) {
        const double ux = std::cos(g.yaw), uy = std::sin(g.yaw), dx = g.x - pe->x, dy = g.y - pe->y;
        char e[128];
        std::snprintf(e, sizeof(e), "도착 오차 %.0f cm (옆 %+.0f·앞뒤 %+.0f cm), 방향 %.1f°", 100 * std::hypot(dx, dy),
          100 * (-dx * uy + dy * ux), 100 * (dx * ux + dy * uy), wrap(g.yaw - *ye) * 57.3);
        say("🎯", e);
      }
    }
    if (!ok) {throw Abort{GoArea::Result::FAILED, "Nav2 실패 — 터미널의 Nav2 경고 확인"};}
    const int sec = static_cast<int>(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    say("✅", g.name + " 도착 (" + std::to_string(sec) + "초)");
    feedback(gh, "도착", g.name + " 도착", 0.0f);
  }
};

int main(int argc, char ** argv)
{
  // Ctrl+C 는 우리가 받아 Nav2 목표 취소·도킹 자식 정리 뒤 끝냄
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_sigint);
  std::signal(SIGTERM, on_sigint);
  auto node = std::make_shared<GoAreaServer>();
  rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 2);
  ex.add_node(node);
  std::thread spin([&ex]() {ex.spin();});
  while (!g_sigint) {std::this_thread::sleep_for(100ms);}
  say("🛑", "끄는 중 (하던 일 멈춤)");
  node->stop_all();                                        // executor 가 돌 때 (Nav2 취소 응답을 받아야 함)
  ex.cancel();
  spin.join();
  rclcpp::shutdown();
  return 0;
}
