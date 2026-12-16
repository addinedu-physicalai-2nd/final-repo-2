// ③ 기술층: 외부 top 캠 (ABKO, 학습 입력 아님). 지금은 JPEG 영상만 내보냄.
//
//  /camera/openarm_top/image_raw/compressed (sensor_msgs/CompressedImage, publish_hz)
// TODO: 모바일 칸에 공구가 실렸는지 확인 (붓기 성공 판정), 왼쪽 모바일 집기 전 공구 위치 확인
// 노출: 자동 노출 유지 (수동 771 은 어두웠음). 바꿀 때는 v4l2-ctl 로
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"

class PerceptionNode : public rclcpp::Node
{
public:
  PerceptionNode()
  : Node("perception_node")
  {
    auto dev = declare_parameter("device", std::string("/dev/video8"));
    int w = static_cast<int>(declare_parameter("width", 1280));
    int h = static_cast<int>(declare_parameter("height", 720));
    double hz = declare_parameter("publish_hz", 5.0);
    quality_ = static_cast<int>(declare_parameter("jpeg_quality", 80));

    cap_.open(dev, cv::CAP_V4L2);
    cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    cap_.set(cv::CAP_PROP_FRAME_WIDTH, w);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, h);
    if (!cap_.isOpened()) {RCLCPP_ERROR(get_logger(), "카메라 못 엶: %s", dev.c_str());}

    pub_ = create_publisher<sensor_msgs::msg::CompressedImage>(
      "/camera/openarm_top/image_raw/compressed", rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / hz), [this] {tick();});
  }

private:
  void tick()
  {
    cv::Mat img;
    if (!cap_.read(img) || img.empty()) {return;}
    std::vector<uchar> buf;
    cv::imencode(".jpg", img, buf, {cv::IMWRITE_JPEG_QUALITY, quality_});
    sensor_msgs::msg::CompressedImage m;
    m.header.stamp = now();
    m.header.frame_id = "openarm_top_cam";
    m.format = "jpeg";
    m.data.assign(buf.begin(), buf.end());
    pub_->publish(m);
  }

  cv::VideoCapture cap_;
  int quality_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PerceptionNode>());
  rclcpp::shutdown();
  return 0;
}
