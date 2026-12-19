// 빅핑키 /odom → 노트북 시계로 찍은 TF (odom_local → base_local), 50 Hz (12-14 D102, C++ 12-15 D107).
// 왜: 도킹 서버(Nav2 Jazzy)가 매 제어마다 '지금 시각' 의 TF 를 찾는데, 빅핑키 TF 는 와이파이로 늦게·몰려 옴.
// /odom 은 best effort (D106). /odom 이 stale_sec 넘게 안 오면 TF 를 안 보냄 → 도킹 서버가 멈춤 (안전 쪽).
// (예전 파이썬 되돌리기 odom_tf_relay_py 는 12-17 지움)
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"

class OdomTfRelay : public rclcpp::Node
{
public:
  OdomTfRelay()
  : rclcpp::Node("odom_tf_relay")
  {
    parent_ = declare_parameter<std::string>("parent_frame", "odom_local");
    child_ = declare_parameter<std::string>("child_frame", "base_local");
    stale_ = declare_parameter<double>("stale_sec", 0.5);
    const double rate = declare_parameter<double>("rate", 50.0);
    br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    sub_ = create_subscription<nav_msgs::msg::Odometry>("/odom", rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          last_ = m->pose.pose;
          last_t_ = now_s();
        });
    timer_ = create_wall_timer(std::chrono::milliseconds(static_cast<int>(1000.0 / rate)), [this]() {tick();});
  }

private:
  static double now_s()
  {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
  }

  void tick()
  {
    if (!last_ || now_s() - last_t_ > stale_) {return;}
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = now();
    t.header.frame_id = parent_;
    t.child_frame_id = child_;
    t.transform.translation.x = last_->position.x;
    t.transform.translation.y = last_->position.y;
    t.transform.translation.z = 0.0;
    t.transform.rotation = last_->orientation;
    br_->sendTransform(t);
  }

  std::string parent_, child_;
  double stale_{0.5}, last_t_{0};
  std::optional<geometry_msgs::msg::Pose> last_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> br_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomTfRelay>());
  rclcpp::shutdown();
  return 0;
}
