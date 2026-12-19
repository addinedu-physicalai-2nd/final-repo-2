// marker_watch: 아래 카메라(/camera/image_raw)의 ArUco(4X4_50) 를 찾아 /dock/markers 로 보냄 (파이썬 → 12-17 C++ 컴포넌트).
//   openarm_dock 이 서서 맞출 때 마커 방향을 씀 (D136). docking.launch 가 카메라와 같은 프로세스(dock_cam)에 같이 켬
//   → 1280x720 영상을 복사 없이 받음 (D116: 프로세스 사이로 넘기면 늦고 끊김). 혼자 켜기:
//   ros2 run mobile_robot_docking marker_watch --ros-args -p save_every:=0.5
// save_every 초마다 (안 보일 때도) 표시 그린 사진을 ~/dock_logs/marker_watch_<MMDD_HHMMSS>/ 에 (0 = 저장 안 함),
// index.jsonl 한 줄 = 저장 시각 t·사진 시각 stamp·마커마다 id·한 변 px·가운데 u,v·네 모서리 (도킹 기록 path 줄과 맞춰 봄).
// 숫자·글 만들기는 marker_core (ROS·OpenCV 없음, gtest).
#include <opencv2/core/version.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
#include <opencv2/objdetect/aruco_detector.hpp>
#define MW_NEW_ARUCO 1
#else
#include <opencv2/aruco.hpp>
#endif

#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <mutex>

#include "mobile_robot_docking/marker_watch.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace mobile_robot_docking
{
namespace mk = marker;
using Clock = std::chrono::steady_clock;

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

// sensor_msgs/Image → BGR (rgb8·bgr8·mono8·yuyv). 못 읽으면 빈 Mat
cv::Mat to_bgr(const sensor_msgs::msg::Image & m)
{
  const int w = static_cast<int>(m.width), h = static_cast<int>(m.height);
  auto * d = const_cast<uint8_t *>(m.data.data());
  cv::Mat out;
  if (m.encoding == "rgb8") {
    cv::cvtColor(cv::Mat(h, w, CV_8UC3, d, m.step), out, cv::COLOR_RGB2BGR);
  } else if (m.encoding == "bgr8") {
    out = cv::Mat(h, w, CV_8UC3, d, m.step).clone();
  } else if (m.encoding == "mono8") {
    cv::cvtColor(cv::Mat(h, w, CV_8UC1, d, m.step), out, cv::COLOR_GRAY2BGR);
  } else if (m.encoding == "yuv422_yuy2" || m.encoding == "yuyv") {
    cv::cvtColor(cv::Mat(h, w, CV_8UC2, d, m.step), out, cv::COLOR_YUV2BGR_YUYV);
  }
  return out;
}
}  // namespace

class MarkerWatch : public rclcpp::Node
{
public:
  explicit MarkerWatch(const rclcpp::NodeOptions & o)
  : Node("marker_watch", o)
  {
    save_every_ = declare_parameter("save_every", 0.5);   // 도킹 실기와 같이 (12-17), 0 = 사진 저장 안 함
    const double rate = declare_parameter("rate", 10.0);   // 사진 처리 최대 Hz
    period_ = 1.0 / std::max(rate, 0.1);
#ifdef MW_NEW_ARUCO
    cv::aruco::DetectorParameters p;
    p.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
    det_ = std::make_unique<cv::aruco::ArucoDetector>(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50), p);
#else
    dict_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    params_ = cv::aruco::DetectorParameters::create();
    params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
#endif
    if (save_every_ > 0) {
      char b[64];
      std::time_t t = std::time(nullptr);
      std::strftime(b, sizeof(b), "/dock_logs/marker_watch_%m%d_%H%M%S", std::localtime(&t));
      const char * h = std::getenv("HOME");
      out_dir_ = std::string(h ? h : ".") + b;
      std::filesystem::create_directories(out_dir_);
    }
    pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/dock/markers", 10);
    sub_ = create_subscription<sensor_msgs::msg::Image>("/camera/image_raw", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr m) {on_image(*m);});
    timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
          std::lock_guard<std::mutex> l(mu_);
          if (secs(t_img_) > 1.0) {say("📷", "카메라 사진 없음 (터미널 3 docking.launch 켜졌는지)");}
        });
    say("👀", "아래 카메라 마커 보기 시작" + (out_dir_.empty() ? std::string() : " → " + out_dir_));
  }

  ~MarkerWatch() override {say("🛑", "끝 (사진 " + std::to_string(n_) + "장)");}

private:
  double save_every_, period_;
  std::string out_dir_;
#ifdef MW_NEW_ARUCO
  std::unique_ptr<cv::aruco::ArucoDetector> det_;
#else
  cv::Ptr<cv::aruco::Dictionary> dict_;
  cv::Ptr<cv::aruco::DetectorParameters> params_;
#endif
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mutex mu_;
  Clock::time_point t_img_ = Clock::now(), t_proc_{}, t_save_{}, t_say_{};
  int n_ = 0;

  static double secs(Clock::time_point t) {return std::chrono::duration<double>(Clock::now() - t).count();}

  void on_image(const sensor_msgs::msg::Image & m)
  {
    std::lock_guard<std::mutex> l(mu_);
    t_img_ = Clock::now();
    if (secs(t_proc_) < period_ - 0.005) {return;}
    t_proc_ = Clock::now();
    cv::Mat bgr = to_bgr(m);
    if (bgr.empty()) {
      if (secs(t_say_) >= 1.0) {
        t_say_ = Clock::now();
        say("⚠️", "모르는 영상 형식: " + m.encoding);
      }
      return;
    }
    cv::Mat gray;
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
    std::vector<std::vector<cv::Point2f>> corners, rejected;
    std::vector<int> ids;
#ifdef MW_NEW_ARUCO
    det_->detectMarkers(gray, corners, ids, rejected);
#else
    cv::aruco::detectMarkers(gray, dict_, corners, ids, params_, rejected);
#endif
    const double stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9;
    std::vector<mk::Found> found;
    for (size_t i = 0; i < ids.size(); ++i) {
      mk::Found f;
      f.id = ids[i];
      for (int k = 0; k < 4; ++k) {
        f.c[2 * k] = corners[i][k].x;
        f.c[2 * k + 1] = corners[i][k].y;
      }
      found.push_back(f);
    }
    std_msgs::msg::Float64MultiArray out;
    out.data = mk::to_msg(stamp, found);
    pub_->publish(out);
    if (secs(t_say_) >= 1.0) {                              // 화면 글은 1초에 한 줄
      t_say_ = Clock::now();
      if (found.empty()) {say("·", "마커 없음");} else {say("🎯", mk::line(found));}
    }
    if (save_every_ > 0 && secs(t_save_) >= save_every_ - 0.01) {
      t_save_ = Clock::now();
#ifdef MW_NEW_ARUCO
      if (!ids.empty()) {cv::aruco::drawDetectedMarkers(bgr, corners, ids);}
#else
      if (!ids.empty()) {cv::aruco::drawDetectedMarkers(bgr, corners, ids);}
#endif
      char name[16];
      std::snprintf(name, sizeof(name), "%04d", n_);
      cv::imwrite(out_dir_ + "/" + name + ".jpg", bgr, {cv::IMWRITE_JPEG_QUALITY, 85});
      const double wall = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
      std::ofstream(out_dir_ + "/index.jsonl", std::ios::app) << mk::json_line(n_, wall, stamp, found) << "\n";
      ++n_;
    }
  }
};

}  // namespace mobile_robot_docking

RCLCPP_COMPONENTS_REGISTER_NODE(mobile_robot_docking::MarkerWatch)
