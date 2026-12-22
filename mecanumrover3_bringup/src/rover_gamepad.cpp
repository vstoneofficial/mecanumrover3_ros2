#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"

using std::placeholders::_1;

class RoverGamepad : public rclcpp::Node
{
public:
  RoverGamepad()
  : Node("rover_gamepad"), last_time_(this->now())
  {
    rclcpp::QoS qos(rclcpp::KeepLast(10));
    qos.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
    qos.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);

    joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
      "joy", qos, std::bind(&RoverGamepad::joy_callback, this, _1));
    twist_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("rover_twist", qos);
    // 100 Hz
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(10), std::bind(&RoverGamepad::timer_callback, this));

    RCLCPP_INFO(this->get_logger(), "Rover Gamepad node started (Mecanum)");
  }

private:
  // Axis and button numbers reported by joy_node
  static constexpr size_t AXIS_LEFT_X = 0;
  static constexpr size_t AXIS_LEFT_Y = 1;
  static constexpr size_t AXIS_RIGHT_X = 3;
  static constexpr size_t AXIS_RIGHT_Y = 4;
  static constexpr size_t AXIS_DPAD_X = 6;
  static constexpr size_t AXIS_DPAD_Y = 7;
  static constexpr size_t AXIS_COUNT = 8;

  static constexpr size_t BTN_CROSS = 0;
  static constexpr size_t BTN_CIRCLE = 1;
  static constexpr size_t BTN_TRIANGLE = 2;
  static constexpr size_t BTN_SQUARE = 3;
  static constexpr size_t BTN_L1 = 4;
  static constexpr size_t BTN_R1 = 5;
  static constexpr size_t BTN_L2 = 6;
  static constexpr size_t BTN_R2 = 7;
  static constexpr size_t BUTTON_COUNT = 8;

  void joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg)
  {
    if (msg->axes.size() < AXIS_COUNT || msg->buttons.size() < BUTTON_COUNT) {
      // The timeout in timer_callback() stops the rover.
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Unsupported gamepad: %zu axes, %zu buttons", msg->axes.size(), msg->buttons.size());
      return;
    }

    const auto & axes = msg->axes;
    const auto & buttons = msg->buttons;
    geometry_msgs::msg::Twist cmd;

    // Symbol buttons: forward/backward [m/s] and rotation [rad/s]
    if (buttons[BTN_TRIANGLE]) {cmd.linear.x += 0.1;}
    if (buttons[BTN_CROSS]) {cmd.linear.x -= 0.1;}
    if (buttons[BTN_SQUARE]) {cmd.angular.z += 0.5;}
    if (buttons[BTN_CIRCLE]) {cmd.angular.z -= 0.5;}

    // D-pad: forward/backward and sideways [m/s]
    if (axes[AXIS_DPAD_Y] > 0.5) {cmd.linear.x += 0.3;}
    if (axes[AXIS_DPAD_Y] < -0.5) {cmd.linear.x -= 0.3;}
    if (axes[AXIS_DPAD_X] > 0.5) {cmd.linear.y += 0.3;}
    if (axes[AXIS_DPAD_X] < -0.5) {cmd.linear.y -= 0.3;}

    // Sticks work only while L1, R1, L2 or R2 is pressed; the button selects the speed.
    // Left stick: forward/backward and sideways. Right stick: forward/backward and rotation.
    double linear_scale = 0.0;  // [m/s] forward/backward and sideways
    double angular_scale = 0.0;  // [rad/s]
    if (buttons[BTN_R1]) {linear_scale = 0.5; angular_scale = 1.04;}
    if (buttons[BTN_L1]) {linear_scale = 0.8; angular_scale = 1.57;}
    if (buttons[BTN_R2]) {linear_scale = 1.0; angular_scale = 2.10;}
    if (buttons[BTN_L2]) {linear_scale = 1.5; angular_scale = 2.50;}

    const double forward = std::clamp<double>(axes[AXIS_LEFT_Y] + axes[AXIS_RIGHT_Y], -1.0, 1.0);
    cmd.linear.x += forward * linear_scale;
    cmd.linear.y += axes[AXIS_LEFT_X] * linear_scale;
    cmd.angular.z += axes[AXIS_RIGHT_X] * angular_scale;

    std::lock_guard<std::mutex> lock(mutex_);
    last_time_ = this->now();
    current_cmd_ = cmd;
  }

  void timer_callback()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // Stop every axis, including sideways motion, when input has been lost for 1 second.
    if ((this->now() - last_time_).seconds() > 1.0) {
      current_cmd_ = geometry_msgs::msg::Twist();
    }
    twist_pub_->publish(current_cmd_);
  }

  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twist_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  geometry_msgs::msg::Twist current_cmd_;
  rclcpp::Time last_time_;
  std::mutex mutex_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RoverGamepad>());
  rclcpp::shutdown();
  return 0;
}
