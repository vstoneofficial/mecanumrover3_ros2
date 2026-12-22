#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

// mouse_teleop publishes TwistStamped on Jazzy, but the firmware subscribes to Twist.
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("twist_unstamper");
  auto pub = node->create_publisher<geometry_msgs::msg::Twist>("rover_twist", 10);
  auto sub = node->create_subscription<geometry_msgs::msg::TwistStamped>(
    "mouse_vel", 10,
    [pub](const geometry_msgs::msg::TwistStamped & msg) {pub->publish(msg.twist);});
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
