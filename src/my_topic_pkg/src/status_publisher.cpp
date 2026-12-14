#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include "my_interfaces/msg/robot_status.hpp"
#include "qos_utils.hpp"
#include "rclcpp/rclcpp.hpp"

class StatusPublisher : public rclcpp::Node
{
public:
  StatusPublisher()
  : Node("status_publisher")
  {
    declare_parameter<std::string>("robot_name", "robot_1");
    declare_parameter<double>("rate_hz", 1.0);
    declare_parameter<std::string>("reliability", "reliable");
    declare_parameter<std::string>("durability", "volatile");
    declare_parameter<std::string>("history", "keep_last");
    declare_parameter<int>("depth", 10);

    robot_name_ = get_parameter("robot_name").as_string();
    rate_hz_ = get_parameter("rate_hz").as_double();

    const std::string reliability = get_parameter("reliability").as_string();
    const std::string durability = get_parameter("durability").as_string();
    const std::string history = get_parameter("history").as_string();
    const int depth = static_cast<int>(get_parameter("depth").as_int());

    if (rate_hz_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "rate_hz harus > 0. Memakai 1.0 Hz.");
      rate_hz_ = 1.0;
    }

    const auto qos = make_qos(reliability, durability, history, depth);
    publisher_ = create_publisher<my_interfaces::msg::RobotStatus>(
      "robot_status", qos);

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_hz_),
      [this]() {publish_status();});

    RCLCPP_INFO(
      get_logger(),
      "Publisher /robot_status siap (%s, rate=%.2f Hz)",
      qos_summary(reliability, durability, history, depth).c_str(),
      rate_hz_);
  }

private:
  rclcpp::Publisher<my_interfaces::msg::RobotStatus>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string robot_name_;
  double rate_hz_ = 1.0;
  uint32_t sequence_ = 0;
  double battery_ = 100.0;
  double x_ = 0.0;

  void publish_status()
  {
    my_interfaces::msg::RobotStatus msg;
    msg.robot_name = robot_name_;
    msg.sequence = sequence_++;
    msg.battery_percent = battery_;
    msg.is_charging = battery_ < 20.0;
    msg.mode = msg.is_charging ? 2 : 1;
    msg.position[0] = x_;
    msg.position[1] = 0.0;
    msg.position[2] = 0.0;

    publisher_->publish(msg);

    RCLCPP_INFO(
      get_logger(),
      "publish seq=%u battery=%.1f%% charging=%s pos=[%.1f, %.1f, %.1f]",
      msg.sequence,
      msg.battery_percent,
      msg.is_charging ? "true" : "false",
      msg.position[0], msg.position[1], msg.position[2]);

    battery_ -= 1.0;
    if (battery_ < 0.0) {
      battery_ = 100.0;
    }

    x_ += 0.1;
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    rclcpp::spin(std::make_shared<StatusPublisher>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("status_publisher"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
