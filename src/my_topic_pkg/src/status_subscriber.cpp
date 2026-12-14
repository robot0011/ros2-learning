#include <memory>
#include <stdexcept>
#include <string>

#include "my_interfaces/msg/robot_status.hpp"
#include "qos_utils.hpp"
#include "rclcpp/rclcpp.hpp"

class StatusSubscriber : public rclcpp::Node
{
public:
  StatusSubscriber()
  : Node("status_subscriber")
  {
    declare_parameter<std::string>("reliability", "reliable");
    declare_parameter<std::string>("durability", "volatile");
    declare_parameter<std::string>("history", "keep_last");
    declare_parameter<int>("depth", 10);

    const std::string reliability = get_parameter("reliability").as_string();
    const std::string durability = get_parameter("durability").as_string();
    const std::string history = get_parameter("history").as_string();
    const int depth = static_cast<int>(get_parameter("depth").as_int());

    const auto qos = make_qos(reliability, durability, history, depth);

    subscription_ = create_subscription<my_interfaces::msg::RobotStatus>(
      "robot_status",
      qos,
      [this](const my_interfaces::msg::RobotStatus & msg) {on_status(msg);});

    RCLCPP_INFO(
      get_logger(),
      "Subscriber /robot_status siap (%s)",
      qos_summary(reliability, durability, history, depth).c_str());
    RCLCPP_INFO(
      get_logger(),
      "Kalau tidak ada pesan, cek kompatibilitas QoS: "
      "ros2 topic info /robot_status -v");
  }

private:
  rclcpp::Subscription<my_interfaces::msg::RobotStatus>::SharedPtr subscription_;

  void on_status(const my_interfaces::msg::RobotStatus & msg)
  {
    RCLCPP_INFO(
      get_logger(),
      "terima seq=%u dari '%s' battery=%.1f%% charging=%s mode=%d "
      "pos=[%.1f, %.1f, %.1f]",
      msg.sequence,
      msg.robot_name.c_str(),
      msg.battery_percent,
      msg.is_charging ? "true" : "false",
      msg.mode,
      msg.position[0], msg.position[1], msg.position[2]);
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    rclcpp::spin(std::make_shared<StatusSubscriber>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("status_subscriber"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
