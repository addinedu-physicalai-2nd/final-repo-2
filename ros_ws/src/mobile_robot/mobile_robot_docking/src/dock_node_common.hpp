// 도킹 노드 공통 (ROS, 얇게) — 12-15 D107. 판단은 전부 dock_machine (ROS 없음).
// 받기: /dock/marker/{table,ceiling} (콜백에서 전부 쌓음), /odom (best effort, D106), /arm/state,
//       /camera/camera_info (아래 카메라가 살아 있나: 장/초만 셈, 영상 자체는 안 받음 — D111)
// 보내기: /cmd_vel_dock (twist_mux 55), /detected_dock_pose (천장 정렬 중에만 천장 마커를 도킹 서버로)
// Ctrl+C: rclcpp 가 먼저 통신을 끊지 않게 직접 받아 0 을 보낸 뒤 끔 (approach_node 와 같은 방식)
#pragma once

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <cmath>
#include <optional>
#include <chrono>
#include <deque>
#include <csignal>
#include <cstdio>
#include <ctime>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "mobile_robot_docking/dock_io.hpp"
#include "mobile_robot_docking/dock_machine.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace mobile_robot_docking
{

inline std::atomic<bool> g_stop{false};

// 터미널 한 줄: 시각 + 아이콘 + 글 (파이썬과 같은 모양)
inline void print_line(const std::string & icon, const std::string & text)
{
  const std::time_t t = std::time(nullptr);
  std::tm tm{};
  localtime_r(&t, &tm);
  char hhmmss[16];
  std::strftime(hhmmss, sizeof(hhmmss), "%H:%M:%S", &tm);
  std::printf("%s  %s %s\n", hhmmss, icon.c_str(), text.c_str());
  std::fflush(stdout);
}

inline double steady_now()
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

inline Rec rec_of(const geometry_msgs::msg::PoseStamped & m)
{
  const auto & p = m.pose.position;
  const auto & q = m.pose.orientation;
  const auto r = quat_to_rpy({q.x, q.y, q.z, q.w});
  Rec out;
  out.x = p.x;
  out.y = p.y;
  out.z = p.z;
  out.roll = r[0];
  out.pitch = r[1];
  out.yaw = r[2];
  return out;
}

class DockNodeBase : public rclcpp::Node
{
public:
  explicit DockNodeBase(const std::string & name)
  : rclcpp::Node(name), tf_buf_(get_clock()), tf_listener_(tf_buf_)
  {
    CamInfo cam;
    try {
      share_ = ament_index_cpp::get_package_share_directory("mobile_robot_docking");
      if (auto c = read_cam_yaml(share_ + "/config/docking_assembly.yaml")) {cam = *c;}
    } catch (const std::exception &) {
    }
    common_.cam = {declare_parameter<double>("cam_x", cam.x), 0.0, declare_parameter<double>("cam_z", cam.z)};
    common_.cam_pitch = declare_parameter<double>("cam_pitch_deg", cam.pitch_deg);
    common_.speed = declare_parameter<double>("speed", 0.03);
    // 속도 3단·부드럽게 (D111): 멀리 가는 줄·들어가는 줄·가속·회전 (핑키 ros-repo-2 식)
    common_.speed_far = declare_parameter<double>("speed_far", common_.speed_far);
    common_.speed_enter = declare_parameter<double>("speed_enter", common_.speed_enter);
    common_.accel = declare_parameter<double>("accel", common_.accel);
    common_.turn_max = declare_parameter<double>("turn_max", common_.turn_max);
    common_.jerk = declare_parameter<double>("jerk", common_.jerk);
    common_.turn_accel = declare_parameter<double>("turn_accel", common_.turn_accel);
    common_.min_radius = declare_parameter<double>("min_radius", common_.min_radius);   // D119: 0 = 끔
    common_.cam_min_hz = declare_parameter<double>("cam_min_hz", common_.cam_min_hz);   // 0 이면 카메라 검사 끔
    // 회전 보정 (D113): 주면 그 값, 안 주면(0) ~/dock_snaps/odom_calib.json (dock_assembly calib_turn_deg 로 잰 값), 없으면 1.0
    const double ys = declare_parameter<double>("yaw_scale", 0.0);
    calib_path_ = home_dir("dock_snaps") + "/odom_calib.json";
    if (ys > 0) {
      common_.yaw_scale = ys;
      print_line("🔧", "회전 보정 ×" + std::to_string(ys).substr(0, 5) + " (yaw_scale 파라미터)");
    } else if (auto k = read_yaw_scale(calib_path_)) {
      common_.yaw_scale = *k;
      print_line("🔧", "회전 보정 ×" + std::to_string(*k).substr(0, 5) + " (" + calib_path_ + ")");
    } else {
      print_line("🔧", "회전 보정 없음 (×1.0) — 재려면 dock_assembly --ros-args -p calib_turn_deg:=10.0");
    }
    // 팔 없이 도킹만 시험 (D105): false 면 팔 상태가 안 와도 시작, 오는데 idle 이 아니면 거부
    common_.need_arm = declare_parameter<bool>("need_arm", true);
    // 0.5 → 0.8초 (D121, 12-15 20:11 실기: 와이파이로 0.52초 끊겨 멈춤). 들어갈 땐 0.075 m/s 라 0.8초면 6 cm
    common_.odom_stale = declare_parameter<double>("odom_stale", 0.8);
    station_ = declare_parameter<std::string>("station", "assembly");
    // 라이다 바깥 측정 (D108): approach_node 와 같은 토픽·프레임. 로봇 몸·전선은 lidar_r_min 안이라 뺌
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    lidar_r_min_ = declare_parameter<double>("lidar_r_min", 0.30);
    // 1.0 m (D110): 12-15 실기 정답 스캔으로 계산 — 1 m 안 256점, 예상 흔들림 0.5·0.6 mm·0.05°, 1 m 밖 사람은 안 봄 (2.0 m 는 56% 겹침)
    scan_.r = declare_parameter<double>("scan_r", 1.0);
    const auto scan_topic = declare_parameter<std::string>("scan_topic", "/scan_filtered");
    sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(scan_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {on_scan(*m);});

    sub_table_ = create_subscription<geometry_msgs::msg::PoseStamped>("/dock/marker/table", 10,
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {in_.table.push_back(frame_of(*m));});
    sub_ceil_ = create_subscription<geometry_msgs::msg::PoseStamped>("/dock/marker/ceiling", 10,
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {
          in_.ceiling.push_back(frame_of(*m));
          if (machine() && machine()->stage() == "ceiling") {pub_det_->publish(*m);}   // 천장 정렬 중에만
        });
    // best effort (D106): reliable 은 와이파이에서 빠진 패킷을 다시 받을 때까지 뒤 메시지가 줄 서서 공백이 생김
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>("/odom", rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          const auto & p = m->pose.pose.position;
          const auto & q = m->pose.pose.orientation;
          in_.odom = se2(p.x, p.y, q_yaw({q.x, q.y, q.z, q.w}));
          in_.odom_rx = steady_now();
        });
    // 카메라 살아 있나 (D111, 12-15 17:08: 15 → 1.5장/초로 떨어지다 죽음 → '마커 안 보임'으로만 보였음)
    const auto cam_info_topic = declare_parameter<std::string>("cam_info_topic", "/camera/camera_info");
    t_cam_sub_ = steady_now();
    sub_cam_ = create_subscription<sensor_msgs::msg::CameraInfo>(cam_info_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr) {
          cam_rx_.push_back(steady_now());
          if (t_cam_first_ < 0) {t_cam_first_ = cam_rx_.back();}
        });
    cam_wait_ = declare_parameter<double>("cam_wait_sec", 8.0);   // 켠 뒤 첫 영상을 기다리는 한도 (D126)
    sub_arm_ = create_subscription<std_msgs::msg::String>("/arm/state", 10,
        [this](std_msgs::msg::String::ConstSharedPtr m) {in_.arm = m->data;});
    pub_cmd_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_dock", 10);
    pub_det_ = create_publisher<geometry_msgs::msg::PoseStamped>("/detected_dock_pose", 10);
  }

  virtual MachineBase * machine() = 0;
  virtual bool finished() {return machine() && machine()->finished();}

  void publish(double v, double w)
  {
    geometry_msgs::msg::Twist t;
    t.linear.x = v;
    t.angular.z = w;
    pub_cmd_->publish(t);
  }

  // Ctrl+C: 상태 머신 멈춤(기록 남김) + 0 을 여러 번
  virtual void stop_now()
  {
    if (machine() && !machine()->finished()) {
      print_line("🛑", "멈춤 (Ctrl+C)");
      machine()->abort("멈춤 (Ctrl+C)");
    }
    after_step();
    for (int i = 0; i < 5; ++i) {publish(0.0, 0.0);}
  }

protected:
  // 마커 결과 → Frame. 찍은 시각(사진 헤더, 시스템 시계) 을 steady 시계로: 받은 지금 − (시스템 지금 − 헤더) (D114)
  Frame frame_of(const geometry_msgs::msg::PoseStamped & m)
  {
    Frame f;
    f.rec = rec_of(m);
    f.t = steady_now();
    const double stamp = static_cast<double>(m.header.stamp.sec) + 1e-9 * static_cast<double>(m.header.stamp.nanosec);
    const double age = now().seconds() - stamp;
    if (stamp > 0 && age > -0.05 && age < 10.0) {f.t_cap = f.t - std::max(0.0, age);}
    return f;
  }

  // 라이다 → 로봇 좌표 점 (TF 는 한 번만: 빅핑키 robot_state_publisher 의 고정 위치)
  void on_scan(const sensor_msgs::msg::LaserScan & m)
  {
    if (!scan_tf_) {
      try {
        const auto t = tf_buf_.lookupTransform(base_frame_, m.header.frame_id, tf2::TimePointZero,
            tf2::durationFromSec(0.1));
        const auto & q = t.transform.rotation;
        scan_tf_ = SE2{t.transform.translation.x, t.transform.translation.y, q_yaw({q.x, q.y, q.z, q.w})};
        print_line("🛰️", "라이다 위치 (" + base_frame_ + " 기준) x " + std::to_string(scan_tf_->x).substr(0, 6) + " m, y " +
          std::to_string(scan_tf_->y).substr(0, 6) + " m");
      } catch (const std::exception & e) {
        if (!tf_warned_ && ++tf_fail_ > 50) {          // 켠 직후엔 TF 가 아직 없는 게 정상 → 5초쯤 넘으면 한 번만
          tf_warned_ = true;
          print_line("⚠️", std::string("라이다 TF 없음 (빅핑키 bringup 의 robot_state_publisher 확인): ") + e.what());
        }
        return;
      }
    }
    const double c = std::cos(scan_tf_->th), s = std::sin(scan_tf_->th);
    Pts pts;
    pts.reserve(m.ranges.size());
    for (size_t i = 0; i < m.ranges.size(); ++i) {
      const double r = m.ranges[i];
      if (!std::isfinite(r) || r <= std::max(static_cast<double>(m.range_min), 0.03) || r >= m.range_max) {continue;}
      const double a = m.angle_min + static_cast<double>(i) * m.angle_increment;
      const double lx = r * std::cos(a), ly = r * std::sin(a);
      const double x = scan_tf_->x + c * lx - s * ly, y = scan_tf_->y + s * lx + c * ly;
      if (std::hypot(x, y) < lidar_r_min_) {continue;}          // 로봇 몸·라이다 둘레 전선
      pts.push_back({x, y});
    }
    in_.scans.push_back(std::move(pts));
  }

  // 50 Hz: 쌓인 입력으로 한 걸음 → 바퀴 명령
  Output step_machine()
  {
    in_.now = steady_now();
    while (!cam_rx_.empty() && cam_rx_.front() < in_.now - 2.0) {cam_rx_.pop_front();}
    // 첫 영상이 온 뒤 2초는 셀 수가 모자라 모름(-1). 첫 영상은 cam_wait_ 초까지 기다리고, 그래도 없으면 0 (= 멈춤).
    // D126: 켠 순간부터 2초만 기다리면, 노드끼리 서로 찾는 시간(12-16 실기 2초 넘음)에 걸려 카메라가 멀쩡한데 멈춤
    if (t_cam_first_ < 0) {
      in_.cam_hz = in_.now - t_cam_sub_ < cam_wait_ ? -1.0 : 0.0;
    } else {
      in_.cam_hz = in_.now - t_cam_first_ < 2.0 ? -1.0 : static_cast<double>(cam_rx_.size()) / 2.0;
    }
    const Output o = machine()->step(in_);
    in_.table.clear();
    in_.ceiling.clear();
    in_.scans.clear();
    in_.align_result.reset();
    if (o.send) {publish(o.v, o.w);}
    return o;
  }
  virtual void after_step() {}

  Common common_;
  std::string station_, share_, base_frame_, calib_path_;
  Input in_;
  ScanParams scan_;
  double lidar_r_min_{0.30};
  std::optional<SE2> scan_tf_;
  int tf_fail_{0};
  bool tf_warned_{false};
  tf2_ros::Buffer tf_buf_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_table_, sub_ceil_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_arm_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_cam_;
  std::deque<double> cam_rx_;
  double t_cam_sub_{0};
  double t_cam_first_{-1};   // 첫 camera_info 를 받은 시각 (-1 = 아직)
  double cam_wait_{8.0};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_det_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// main: Ctrl+C 를 직접 받고, 끝나거나 Ctrl+C 면 0 을 보낸 뒤 끔. 반환 = 성공 여부
template<typename NodeT>
int run_dock_node(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, [](int) {g_stop = true;});
  std::signal(SIGTERM, [](int) {g_stop = true;});
  bool ok = false;
  {
    auto node = std::make_shared<NodeT>();
    rclcpp::executors::SingleThreadedExecutor ex;    // 하나짜리 (D107: 파이썬 MultiThreaded 는 콜백이 몰려 처리됨)
    ex.add_node(node);
    while (rclcpp::ok() && !g_stop && !node->finished()) {
      ex.spin_some(std::chrono::milliseconds(20));
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    if (g_stop) {node->stop_now();}
    for (int i = 0; i < 6; ++i) {                    // 남은 0·취소가 나가게 잠깐 더 돌림
      ex.spin_some(std::chrono::milliseconds(20));
      node->publish(0.0, 0.0);
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
    }
    ok = node->machine() && node->machine()->ok();
  }
  rclcpp::shutdown();
  return ok ? 0 : 1;
}

}  // namespace mobile_robot_docking
