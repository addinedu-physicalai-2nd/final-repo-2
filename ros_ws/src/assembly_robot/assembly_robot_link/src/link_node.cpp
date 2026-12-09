// ① 입구층 (스텁): 서버 명령·Local HMI 를 받아 mission 에 전달. 지금은 토픽 중계만
//   /link/command (std_msgs/String) → /mission/command  (start / stop / resume / once)
//   /mission/state → /link/state (그대로, HMI·관제가 구독)
// TODO: factory_msgs 서버 명령 구독, HTTP/WS(Local HMI) 서버, DB 이벤트 기록 (assembly_cycle, robot_events)
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <memory>
#include <set>
#include <string>

class LinkNode : public rclcpp::Node
{
public:
  LinkNode()
  : Node("link_node")
  {
    to_mission_ = create_publisher<std_msgs::msg::String>("/mission/command", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>("/link/state", rclcpp::QoS(10).transient_local());
    cmd_sub_ = create_subscription<std_msgs::msg::String>("/link/command", 10,
        [this](const std_msgs::msg::String & m) {
          static const std::set<std::string> ok = {"start", "stop", "resume", "once"};
          if (!ok.count(m.data)) {
            RCLCPP_WARN(get_logger(), "모르는 명령: %s", m.data.c_str());
            return;
          }
          RCLCPP_INFO(get_logger(), "명령 → mission: %s", m.data.c_str());
          to_mission_->publish(m);
        });
    state_sub_ = create_subscription<std_msgs::msg::String>("/mission/state", rclcpp::QoS(10).transient_local(),
        [this](const std_msgs::msg::String & m) {state_pub_->publish(m);});
    RCLCPP_INFO(get_logger(), "link_node (스텁) 준비: /link/command → /mission/command");
  }

private:
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr to_mission_, state_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_, state_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LinkNode>());
  rclcpp::shutdown();
  return 0;
}
