// openarm_dock: 통로 입구 → ⊐ 길 → 오픈암 칸 최종 자리 (12-16 밤 C++). 판단은 openarm_core (ROS 없음), 여기는 받고 보내기만.
//   사람: 로봇을 통로 입구에 안쪽(A 방향)을 보게 두기만 (최대 ±40 cm·±20° 까지 찾음). 칸 안이 비어 있어야 함.
//   ros2 run mobile_robot_navigation openarm_dock                                   # 저장소 config/openarm_route.txt (12-17, share 로 설치)
//   ros2 run mobile_robot_navigation openarm_dock --ros-args -p route:=/path/x.txt -p stop_lead:=0.005
//   공통 동작 값: --params-file <share>/mobile_robot_navigation/config/motion.yaml (D135)
// 다시 시도 없음 (사용자 12-16): 끝에서 오차만 재서 보고. 칸 안 회전 없음. 3번 관문에서 못 믿으면 칸에 안 들어감.
// 스레드: 받기(executor) · 제어 15 Hz · 달리며 겹치기 (파이썬 판은 계산이 /odom 받기를 밀어 0.6 초 늦음으로 멈췄음, 12-16 20:49).
// 안전: 움직이는 동안 /odom 0.5 초·라이다 0.3 초 넘게 안 오면 멈춤 (서서 계산할 땐 3 초). Ctrl+C = 바퀴 0 보낸 뒤 끝.
// 기록 path 줄: t 상태 구간 지도x y th odomx y th v w 실제시각 (12-17)
// 바퀴는 /cmd_vel_dock (twist_mux 55, docking.launch mux:=true 필요). 저장: ~/dock_snaps/openarm_dock_<MMDD_HHMMSS>.log
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <tuple>
#include <ctime>
#include <deque>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <cmath>
#include <optional>
#include <sstream>
#include <thread>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "mobile_robot_navigation/openarm.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace openarm;
using Clock = std::chrono::steady_clock;

namespace {
std::atomic<bool> g_stop{false};
void on_sigint(int) { g_stop = true; }

template <class Q>
double yaw_of(const Q& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double secs(Clock::time_point a, Clock::time_point b) { return std::chrono::duration<double>(b - a).count(); }

std::string home(const std::string& p) {
  if (!p.empty() && p[0] == '~') {
    const char* h = std::getenv("HOME");
    return std::string(h ? h : "") + p.substr(1);
  }
  return p;
}

std::string stamp_name(const char* fmt_) {
  char b[64];
  std::time_t t = std::time(nullptr);
  std::strftime(b, sizeof(b), fmt_, std::localtime(&t));
  return b;
}
}  // namespace

class DockNode : public rclcpp::Node {
 public:
  DockNode() : Node("openarm_dock") {
    // 가르친 길 = 저장소 (12-17). 실기마다 배우는 값(마커 기준값·칸 자리 학습)·기록만 ~/dock_snaps
    route_ = home(declare_parameter("route", ament_index_cpp::get_package_share_directory("mobile_robot_navigation") +
                                                 "/config/openarm_route.txt"));
    laser_x_ = declare_parameter("laser_x", 0.0);  // 라이다 = 바퀴 축 위 (12-16 확인)
    p_.speed = declare_parameter("speed", p_.speed);
    p_.speed_d = declare_parameter("speed_d", p_.speed_d);
    p_.turn_speed = declare_parameter("turn_speed", p_.turn_speed);
    p_.turn_min = declare_parameter("turn_min", p_.turn_min);
    p_.accel = declare_parameter("accel", p_.accel);
    p_.decel = declare_parameter("decel", p_.decel);
    p_.curve_w = declare_parameter("curve_w", p_.curve_w);
    p_.turn_scale = declare_parameter("turn_scale", p_.turn_scale);
    p_.settle = declare_parameter("settle", p_.settle);
    p_.fix_scans = static_cast<int>(declare_parameter("fix_scans", static_cast<int64_t>(p_.fix_scans)));
    p_.straight_end = declare_parameter("straight_end", p_.straight_end);
    p_.transit = declare_parameter("transit", false);
    p_.exit_len = declare_parameter("exit_len", p_.exit_len);
    p_.undock = declare_parameter("undock", false);  // 칸(충전·home) 에서 출구로 (12-17)
    p_.speed_back = declare_parameter("speed_back", p_.speed_back);
    p_.wall_gain = declare_parameter("wall_gain", p_.wall_gain);
    p_.side_stop = declare_parameter("side_stop", p_.side_stop);
    p_.front_stop = declare_parameter("front_stop", p_.front_stop);
    p_.gate_lat = declare_parameter("gate_lat", p_.gate_lat);
    p_.final_near = declare_parameter("final_near", p_.final_near);
    p_.final_inlier = declare_parameter("final_inlier", p_.final_inlier);
    p_.final_trust = declare_parameter("final_trust", p_.final_trust);
    p_.fix_inlier = declare_parameter("fix_inlier", p_.fix_inlier);
    p_.live_inlier = declare_parameter("live_inlier", p_.live_inlier);
    p_.stop_lead = declare_parameter("stop_lead", p_.stop_lead);
    p_.k_head = declare_parameter("k_head", p_.k_head);  // 길 따라가기 되먹임 (12-17)
    p_.k_lat = declare_parameter("k_lat", p_.k_lat);
    p_.ff_lag = declare_parameter("ff_lag", p_.ff_lag);
    p_.w_max = declare_parameter("w_max", p_.w_max);
    p_.use_vcap = declare_parameter("use_vcap", p_.use_vcap);
    p_.decel_stop = declare_parameter("decel_stop", p_.decel_stop);
    p_.wall_ramp = declare_parameter("wall_ramp", p_.wall_ramp);
    p_.join_len = declare_parameter("join_len", p_.join_len);  // 대기 자리 → 길 합류
    p_.join_margin = declare_parameter("join_margin", p_.join_margin);
    p_.entry_lat = declare_parameter("entry_lat", p_.entry_lat);
    p_.drive_yaw_scale = declare_parameter("drive_yaw_scale", p_.drive_yaw_scale);  // 1.0 = 예전 (회전 때만 turn_scale)
    p_.marker_min = static_cast<int>(declare_parameter("marker_min", static_cast<int64_t>(p_.marker_min)));
    log_live_ = declare_parameter("log_live_scans", true);
    p_.entry_head = declare_parameter("entry_head_deg", p_.entry_head * 180 / M_PI) * M_PI / 180;
    markers_file_ = home(declare_parameter("markers_file", std::string("~/dock_snaps/openarm_markers.txt")));
    learn_file_ = home(declare_parameter("learn_file", std::string("~/dock_snaps/openarm_learn.txt")));  // 칸 자리 학습값 (지우면 처음)
    learn_ = declare_parameter("learn", true);
    resume_ = declare_parameter("resume", true);  // 12-22: 통로 안에서 멈춘 자리부터 이어 감 (false = 늘 입구에서)
    resume_file_ = home(declare_parameter("resume_file", std::string("~/dock_snaps/openarm_resume.txt")));
    resume_age_ = declare_parameter("resume_age", 600.0);  // 이보다 오래된 멈춘 자리는 안 씀 (초)
    cam_.tilt = declare_parameter("cam_tilt_deg", 36.0) * M_PI / 180;
    cam_.h = declare_parameter("cam_height", cam_.h);
    cam_.fwd = declare_parameter("cam_fwd", cam_.fwd);
    cam_.ceil = declare_parameter("ceil_height", cam_.ceil);
    tf_buf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_lis_ = std::make_shared<tf2_ros::TransformListener>(*tf_buf_);
    pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_dock", 10);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan_filtered", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) { on_scan(m); });
    // 아래 카메라 마커 (marker_watch 가 보냄): [사진 시각, 수, (id, 모서리 8개) × 수]
    mk_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        "/dock/markers", 20, [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m) { on_markers(m); });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { on_odom(m); });
  }

  int run();  // 0 = 도착 (오차 안), 1 = 멈춤·실패·범위 밖, 130 = Ctrl+C

 private:
  struct Odo {
    Clock::time_point rx;
    double st;
    Pose p;
  };

  void say(const std::string& icon, const std::string& text) {
    char b[16];
    std::time_t t = std::time(nullptr);
    std::strftime(b, sizeof(b), "%H:%M:%S", std::localtime(&t));
    std::printf("%s %s %s\n", b, icon.c_str(), text.c_str());
    std::fflush(stdout);
    std::lock_guard<std::mutex> lk(log_mtx_);
    log_ << "say " << b << " " << icon << " " << text << "\n";
  }

  void on_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr& m) {
    if (!laser_yaw_) {
      try {
        auto t = tf_buf_->lookupTransform("base_footprint", m->header.frame_id, tf2::TimePointZero);
        laser_yaw_ = yaw_of(t.transform.rotation);
        say("📡", "라이다 방향 " + std::to_string(*laser_yaw_ * 180 / M_PI) + "° (TF), 앞 " + std::to_string(laser_x_) +
                     " m (파라미터)");
      } catch (const std::exception&) {
        return;
      }
    }
    std::lock_guard<std::mutex> lk(mtx_);
    scan_ = m;
    ++scan_n_;
  }

  void on_odom(const nav_msgs::msg::Odometry::ConstSharedPtr& m) {
    Odo o{Clock::now(), rclcpp::Time(m->header.stamp).seconds(),
          {m->pose.pose.position.x, m->pose.pose.position.y, yaw_of(m->pose.pose.orientation)}};
    std::lock_guard<std::mutex> lk(mtx_);
    odom_ = o;
    hist_.push_back(o);
    if (hist_.size() > 200) hist_.pop_front();
  }

  void on_markers(const std_msgs::msg::Float64MultiArray::ConstSharedPtr& m) {
    const auto& d = m->data;
    if (d.size() < 2) return;
    const double stamp = d[0];
    const int n = static_cast<int>(d[1]);
    if (static_cast<int>(d.size()) < 2 + 9 * n) return;
    // 사진 시각 → 제어 시계 t (사진은 0.4~0.6 초 늦게 옴)
    const double age = rclcpp::Clock(RCL_SYSTEM_TIME).now().seconds() - stamp;
    std::lock_guard<std::mutex> lk(mk_mtx_);
    for (int k = 0; k < n; ++k) {
      std::array<P2, 4> c;
      for (int j = 0; j < 4; ++j) c[j] = {d[2 + 9 * k + 1 + 2 * j], d[2 + 9 * k + 2 + 2 * j]};
      mk_q_.push_back({age, static_cast<int>(d[2 + 9 * k]), marker_yaw(c, cam_)});
    }
  }

  void load_markers(Docker& D) {
    std::ifstream f(markers_file_);
    std::string key;
    double deg;
    int n = 0;
    while (f >> key >> deg) {
      D.marker_ref[key] = deg * M_PI / 180;
      ++n;
    }
    say("🏷️", n ? "마커 기준값 " + std::to_string(n) + "개 (" + markers_file_ + ")" : "마커 기준값 없음 → 라이다만 (" + markers_file_ + ")");
  }

  void load_learn(Docker& D) {
    std::ifstream f(learn_file_);
    double dx = 0, dy = 0;
    if (f >> dx >> dy) D.apply_final_offset(dx, dy);
  }

  void save_learn(const Docker& D) {
    if (!learn_ || !D.final_err()) return;
    const auto o = D.learned_offset(), a = D.final_offset();
    std::ofstream f(learn_file_);
    f << o[0] << " " << o[1] << "\n";
    say("📚", "칸 자리 학습: 앞 " + std::to_string(a[0] * 100).substr(0, 5) + " → " + std::to_string(o[0] * 100).substr(0, 5) + " cm, 왼 " +
                  std::to_string(a[1] * 100).substr(0, 5) + " → " + std::to_string(o[1] * 100).substr(0, 5) + " cm (" + learn_file_ + ")");
  }

  void save_markers(const Docker& D) {
    if (D.marker_ref.empty()) return;
    std::ofstream f(markers_file_);
    for (const auto& kv : D.marker_ref) f << kv.first << " " << kv.second * 180 / M_PI << "\n";
  }

  std::optional<Pose> odom_at(double st) {
    std::lock_guard<std::mutex> lk(mtx_);
    const Odo* best = nullptr;
    for (const auto& o : hist_)
      if (!best || std::abs(o.st - st) < std::abs(best->st - st)) best = &o;
    if (!best || std::abs(best->st - st) > 0.2) return std::nullopt;
    return best->p;
  }

  void send(double v, double w) {
    geometry_msgs::msg::Twist t;
    t.linear.x = v;
    t.angular.z = w;
    pub_->publish(t);
  }

  void halt(double s) {
    const auto end = Clock::now() + std::chrono::milliseconds(static_cast<int>(s * 1000));
    while (Clock::now() < end) {
      send(0, 0);
      std::this_thread::sleep_for(std::chrono::milliseconds(66));
    }
  }

  std::string route_;
  double laser_x_;
  Params p_;
  std::optional<double> laser_yaw_;
  std::shared_ptr<tf2_ros::Buffer> tf_buf_;
  std::shared_ptr<tf2_ros::TransformListener> tf_lis_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  std::mutex mtx_, log_mtx_;
  bool log_live_{true};
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  long scan_n_{0};
  std::optional<Odo> odom_;
  std::deque<Odo> hist_;
  std::ostringstream log_;
  std::string markers_file_, learn_file_;
  bool learn_{true};
  std::string resume_file_;
  bool resume_{true};
  double resume_age_{600.0};

  void load_resume(Docker& D) {
    if (!resume_ || p_.undock || p_.transit) return;
    std::ifstream f(resume_file_);
    double ts = 0, x = 0, y = 0, th = 0;
    int leg = 0;
    if (!(f >> ts >> x >> y >> th >> leg)) return;
    f.close();
    std::remove(resume_file_.c_str());  // 한 번만 씀 (또 멈추면 다시 저장)
    const double age = static_cast<double>(std::time(nullptr)) - ts;
    if (age < 0 || age > resume_age_) {
      say("↪️", "멈춘 자리 기록이 " + std::to_string(static_cast<int>(age)) + " 초 전이라 안 씀 → 입구에서");
      return;
    }
    D.set_resume({{x, y, th}, leg});
    say("↪️", "멈춘 자리 기록 있음 (" + std::to_string(static_cast<int>(age)) + " 초 전, 구간 " + std::to_string(leg) + ") → 거기서 찾아 이어 감");
  }

  void save_resume(const Docker& D) {
    if (!resume_) return;
    if (D.ok()) {
      std::remove(resume_file_.c_str());
      return;
    }
    const auto r = D.resume_point();
    if (!r) return;
    std::ofstream f(resume_file_);
    f << static_cast<long long>(std::time(nullptr)) << " " << r->pose.x << " " << r->pose.y << " " << r->pose.th << " " << r->leg << "\n";
    say("💾", "멈춘 자리 저장 (구간 " + std::to_string(r->leg) + ") → 다시 켜면 여기서 이어 감 (" + resume_file_ + ")");
  }
  CamModel cam_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr mk_sub_;
  struct MkIn {
    double age;
    int id;
    double yaw;
  };
  std::mutex mk_mtx_;
  std::vector<MkIn> mk_q_;
};

int DockNode::run() {
  const std::string logf = home("~/dock_snaps/") + stamp_name("openarm_dock_%m%d_%H%M%S.log");
  int code = 1;
  auto save = [&]() {
    std::string body;
    {
      std::lock_guard<std::mutex> lk(log_mtx_);
      body = log_.str();
    }
    std::ofstream f(logf);
    f << body;
    say("💾", logf);
  };
  Route R;
  try {
    R = load_route(route_);
  } catch (const std::exception& e) {
    say("⛔", e.what());
    return 1;
  }
  {
    std::string s;
    for (const auto& L : R.legs)
      s += (s.empty() ? "" : " → ") + L.name + " " + std::to_string(L.length()).substr(0, 4) + " m";
    say("📂", route_ + ": " + s);
  }
  // 받기 기다림
  const auto t_wait = Clock::now();
  while (!g_stop && secs(t_wait, Clock::now()) < 10.0) {
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (odom_ && scan_) break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!odom_ || !scan_) {
      say("⛔", "odom·라이다 중 안 들어오는 것 있음 (터미널 1 bringup, 라이다 TF)");
      return 1;
    }
  }
  const auto t_map = Clock::now();
  std::unique_ptr<Docker> D;
  try {
    D = std::make_unique<Docker>(R, p_, [this](const std::string& i, const std::string& t) { say(i, t); });
  } catch (const std::exception& e) {
    say("⛔", e.what());
    return 1;
  }
  say("🧠", "지도 준비 " + std::to_string(secs(t_map, Clock::now())).substr(0, 4) + " 초");
  load_markers(*D);
  load_learn(*D);
  load_resume(*D);
  D->set_dump([this](const std::string& tag, const Pts& P, const Pose& g, const IcpRes& r) {
    std::lock_guard<std::mutex> lk(log_mtx_);
    log_ << "scan " << tag << " guess " << g.x << " " << g.y << " " << g.th << " res " << r.valid << " " << r.pose.x << " " << r.pose.y
         << " " << r.pose.th << " " << r.inlier << " " << r.rms << " n " << P.size();
    for (const auto& q : P) log_ << " " << std::round(q[0] * 1e4) / 1e4 << " " << std::round(q[1] * 1e4) / 1e4;
    log_ << "\n";
  });

  // 달리며 겹치기 스레드
  std::mutex dmtx;
  std::condition_variable cv;
  struct Job {
    LiveReq rq;
    Pts pts;
    Pose o_scan;
  };
  std::optional<Job> job;
  std::optional<std::tuple<IcpRes, bool, Pose>> done_job;
  std::atomic<bool> quit{false};
  std::thread worker([&]() {
    while (!quit) {
      Job j;
      {
        std::unique_lock<std::mutex> lk(dmtx);
        cv.wait_for(lk, std::chrono::milliseconds(50), [&] { return job.has_value() || quit.load(); });
        if (!job) continue;
        j = std::move(*job);
        job.reset();
      }
      IcpRes r = locate(j.pts, j.rq.final ? D->fref() : D->map(), j.rq.guess, 3.0, 2);  // 지도는 읽기만. 두 번 (한 번이면 방향이 덜 모임, 12-16 시험)
      if (log_live_) {  // 달리는 중 스캔도 기록 (12-17: 실기마다 몸 여유·위치 애매한 곳·지도 고치기에 씀). 태그 live:벽시계
        std::lock_guard<std::mutex> lk(log_mtx_);
        char tg[48];
        std::snprintf(tg, sizeof tg, "%s:%.3f", j.rq.final ? "live_final" : "live",
                      std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count());
        log_ << "scan " << tg << " guess " << j.rq.guess.x << " " << j.rq.guess.y << " " << j.rq.guess.th << " res " << r.valid << " "
             << r.pose.x << " " << r.pose.y << " " << r.pose.th << " " << r.inlier << " " << r.rms << " n " << j.pts.size();
        for (const auto& q : j.pts) log_ << " " << std::round(q[0] * 1e3) / 1e3 << " " << std::round(q[1] * 1e3) / 1e3;
        log_ << "\n";
      }
      std::lock_guard<std::mutex> lk(dmtx);
      done_job = std::make_tuple(r, j.rq.final, j.o_scan);
    }
  });

  long last_n = -1;
  auto last_scan = Clock::now();
  const auto t0 = Clock::now();
  auto last_log = t0;
  std::string stop_why;
  while (!D->done()) {
    const auto tick = Clock::now();
    if (g_stop || !rclcpp::ok()) {
      stop_why = "Ctrl+C";
      code = 130;
      break;
    }
    const bool moving = D->state() == St::Drive || D->state() == St::Turn;
    sensor_msgs::msg::LaserScan::ConstSharedPtr m;
    long n;
    Odo o;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      m = scan_;
      n = scan_n_;
      o = *odom_;
    }
    if (secs(o.rx, tick) > (moving ? 0.5 : 3.0)) {
      stop_why = "/odom 이 " + std::to_string(secs(o.rx, tick)).substr(0, 4) + " 초째 안 옴";
      break;
    }
    Pts pts;
    const Pts* pp = nullptr;
    std::optional<Pose> o_scan;
    if (n != last_n) {
      last_n = n;
      last_scan = tick;
      pts = scan_pts(m->angle_min, m->angle_increment, m->ranges, *laser_yaw_, laser_x_, std::max<double>(m->range_min, 0.05),
                     std::min<double>(m->range_max, 8.0));
      pp = &pts;
      o_scan = odom_at(rclcpp::Time(m->header.stamp).seconds());
    } else if (secs(last_scan, tick) > (moving ? 0.5 : 3.0)) {   // 12-20 실기: 0.33 초 한 번 늦어 멈춤 (WiFi 흔들림). 0.5 초 = 느린 도킹 속도로 몇 cm
      stop_why = "라이다가 " + std::to_string(secs(last_scan, tick)).substr(0, 4) + " 초째 안 옴 (안전 검사를 못 함)";
      break;
    }
    const double t = secs(t0, tick);
    {
      std::lock_guard<std::mutex> lk(dmtx);
      if (done_job) {
        D->live_result(std::get<0>(*done_job), std::get<1>(*done_job), std::get<2>(*done_job));
        done_job.reset();
      }
      if (pp && o_scan && !job) {
        if (auto rq = D->live_request(t, *o_scan)) {
          job = Job{*rq, pts, *o_scan};
          cv.notify_one();
        }
      }
    }
    std::vector<MkIn> mks;
    {
      std::lock_guard<std::mutex> lk(mk_mtx_);
      mks.swap(mk_q_);
    }
    std::array<double, 2> c;
    {
      std::lock_guard<std::mutex> lk(dmtx);  // live_result 와 같은 잠금 (T 를 같이 씀)
      for (const auto& k : mks) D->add_marker(t - k.age, k.id, k.yaw);
      c = D->step(t, o.p, pp);
    }
    send(c[0], c[1]);
    if (D->has_T() && secs(last_log, tick) > 0.2) {
      last_log = tick;
      const Pose pm = D->pose_m(o.p);
      std::lock_guard<std::mutex> lk(log_mtx_);
      log_ << "path " << t << " " << static_cast<int>(D->state()) << " " << D->leg() << " " << pm.x << " " << pm.y << " " << pm.th
           << " " << o.p.x << " " << o.p.y << " " << o.p.th << " " << c[0] << " " << c[1] << " " << std::fixed
           << std::setprecision(3)
           << std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count() << std::defaultfloat
           << std::setprecision(6) << "\n";  // 마지막 = 실제 시각 (marker_watch index.jsonl t 와 맞춤)
    }
    std::this_thread::sleep_until(tick + std::chrono::microseconds(66667));
  }
  quit = true;
  cv.notify_all();
  halt(0.5);
  worker.join();
  if (!stop_why.empty()) {
    say(code == 130 ? "🛑" : "⛔", "멈춤: " + stop_why);
  } else {
    if (auto e = D->final_err()) {
      std::lock_guard<std::mutex> lk(log_mtx_);
      log_ << "final_err " << e->x << " " << e->y << " " << e->th << "\n";
    }
    code = D->ok() ? 0 : 1;
    say(D->ok() ? "🏁" : "⛔", D->ok() ? "도킹 끝" : "멈춤: " + D->text());
  }
  save_markers(*D);
  save_learn(*D);
  save_resume(*D);
  save();
  return code;
}

int main(int argc, char** argv) {
  // Ctrl+C 는 우리가 받아 바퀴 0 을 보낸 뒤 끝냄
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_sigint);
  auto node = std::make_shared<DockNode>();
  rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 2);
  ex.add_node(node);
  std::thread spin([&ex]() { ex.spin(); });
  const int code = node->run();
  ex.cancel();
  spin.join();
  rclcpp::shutdown();
  return code;
}
