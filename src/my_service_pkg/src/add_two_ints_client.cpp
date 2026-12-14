#include <cinttypes>
#include <chrono>
#include <memory>
#include <stdexcept>

#include "my_interfaces/srv/add_two_ints.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  // Strip ROS arguments (e.g. --ros-args ... added by ros2 launch) so only the
  // user-provided positional arguments remain.
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);

  if (args.size() != 3) {
    RCLCPP_ERROR(
      rclcpp::get_logger("add_two_ints_client"),
      "Usage: ros2 run my_service_pkg add_two_ints_client <a> <b>");
    rclcpp::shutdown();
    return 1;
  }

  auto node = std::make_shared<rclcpp::Node>("add_two_ints_client");
  auto client = node->create_client<my_interfaces::srv::AddTwoInts>("add_two_ints");

  int64_t a = 0;
  int64_t b = 0;
  try {
    a = std::stoll(args[1]);
    b = std::stoll(args[2]);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "Invalid argument: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  while (!client->wait_for_service(std::chrono::seconds(1))) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(node->get_logger(), "Interrupted while waiting for the service.");
      rclcpp::shutdown();
      return 1;
    }
    RCLCPP_INFO(node->get_logger(), "Waiting for service 'add_two_ints'...");
  }

  auto request = std::make_shared<my_interfaces::srv::AddTwoInts::Request>();
  request->a = a;
  request->b = b;

  auto future = client->async_send_request(request);

  if (rclcpp::spin_until_future_complete(node, future) ==
    rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_INFO(
      node->get_logger(), "%" PRId64 " + %" PRId64 " = %" PRId64,
      a, b, future.get()->sum);
  } else {
    RCLCPP_ERROR(node->get_logger(), "Failed to call service 'add_two_ints'.");
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
