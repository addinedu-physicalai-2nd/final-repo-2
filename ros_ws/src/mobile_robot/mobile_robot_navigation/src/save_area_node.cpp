// save_area: 지금 로봇 자리(지도 기준)를 go_area 자리로 저장 (D125 파이썬 → 12-17 C++).
//   1) 로봇을 그 자리에 둠 (assembly = 천장 마커가 보이는 테이블 앞·테이블을 봄 / openarm = 통로 밖 빨간 화살표·입구를 봄)
//   2) RViz 에서 위치(2D Pose Estimate)가 맞는지 확인 (라이다 점이 벽과 겹침), 필요하면 localize
//   3) ros2 run mobile_robot_navigation save_area --ros-args -p name:=assembly [-p back:=0.15]
//      (back: 몸 방향 반대로 그만큼 뒤를 저장 — 도킹 시작점보다 조금 뒤에 Nav2 를 세워 도착 오차가 뒤쪽에 나게)
//      → 2초 동안 map→base_footprint 평균 → 저장소 config/areas.yaml 의 그 줄만 바꿈 (dock 등 다른 값·주석은 그대로)
//   4) 빌드해야 go_area 가 새 값을 씀 (share 의 areas.yaml 을 읽음)
//   경유점 (문 앞 등, 12-17): -p name:=door1 -p via:=true → {x, y} 만 저장 (방향 없음). 경로가 1.5 m 안으로 지날 때만 찍고 감
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <sstream>
#include <thread>

#include "mobile_robot_navigation/go_area.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace ga = mobile_robot_navigation::goarea;

namespace
{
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
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto n = std::make_shared<rclcpp::Node>("save_area");
  const std::string name = n->declare_parameter<std::string>("name", "");
  const std::string path = home(n->declare_parameter<std::string>("file",
    "~/vicpinky_ws/src/vicpinky_voice/mobile_robot_navigation/config/areas.yaml"));
  const double secs = n->declare_parameter("seconds", 2.0);
  const std::string base = n->declare_parameter<std::string>("base_frame", "base_footprint");
  const double back = n->declare_parameter("back", 0.0);
  const bool via = n->declare_parameter("via", false);
  int code = 1;
  [&]() {
    if (name.empty()) {
      say("⛔", "이름이 없음: -p name:=assembly");
      return;
    }
    std::ifstream in(path);
    if (!in) {
      say("⛔", "파일 없음: " + path + " (-p file:=… 로 지정)");
      return;
    }
    std::stringstream text;
    text << in.rdbuf();
    in.close();
    tf2_ros::Buffer buf(n->get_clock());
    tf2_ros::TransformListener tl(buf, n, true);           // 자기 스레드로 받음
    std::vector<ga::Pose2> poses;
    rclcpp::Time last(0, 0, RCL_ROS_TIME);
    const auto t0 = std::chrono::steady_clock::now();
    const size_t want = std::max<size_t>(1, static_cast<size_t>(secs * 20));
    while (rclcpp::ok() && poses.size() < want &&
      std::chrono::steady_clock::now() - t0 < std::chrono::duration<double>(secs + 3.0))
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      geometry_msgs::msg::TransformStamped t;
      try {
        t = buf.lookupTransform("map", base, tf2::TimePointZero);
      } catch (const tf2::TransformException &) {
        continue;
      }
      const rclcpp::Time st(t.header.stamp, RCL_ROS_TIME);
      if (st == last) {continue;}
      last = st;
      const auto & q = t.transform.rotation;
      poses.push_back({t.transform.translation.x, t.transform.translation.y,
          std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))});
    }
    if (poses.size() < 5) {
      say("⛔", "map→" + base + " 를 못 받음 (" + std::to_string(poses.size()) + "개) — Nav2(amcl) 가 켜져 있고 위치를 찍었는지");
      return;
    }
    const ga::Pose2 m = ga::mean_pose(poses);
    const double spread = ga::max_spread(poses, m);
    char b[200];
    if (spread > 0.05) {
      std::snprintf(b, sizeof(b), "저장 안 함: 재는 동안 %.1f cm 움직임 — 로봇을 세우고 다시", spread * 100);
      say("⛔", b);
      return;
    }
    const ga::Pose2 p = ga::back_off(m, back);
    char when[32];
    std::time_t now = std::time(nullptr);
    std::strftime(when, sizeof(when), "%m-%d %H:%M", std::localtime(&now));
    std::snprintf(b, sizeof(b), "%.0f cm 뒤", back * 100);
    const std::string note = std::string(when) + " save_area (로봇 자리" + (back != 0 ? std::string("에서 ") + b : "") + ")";
    const std::string out = ga::set_area(text.str(), name, p, via ? "경유점 " + note : note, via);
    {
      std::ofstream f(path + ".tmp", std::ios::trunc);
      f << out;
    }
    std::rename((path + ".tmp").c_str(), path.c_str());
    if (via) {
      std::snprintf(b, sizeof(b), " (경유점): x %.3f, y %.3f, %zu개 평균 → ", p.x, p.y, poses.size());
    } else {
      std::snprintf(b, sizeof(b), ": x %.3f, y %.3f, yaw %.3f (%.1f°), %zu개 평균 → ", p.x, p.y, p.yaw, p.yaw * 180 / M_PI,
        poses.size());
    }
    say("💾", name + b + path);
    say("🔧", "빌드해야 go_area 가 새 값을 씀: python -m colcon build --packages-select mobile_robot_navigation");
    code = 0;
  }();
  rclcpp::shutdown();
  return code;
}
