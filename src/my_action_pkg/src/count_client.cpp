#include <atomic>
#include <cinttypes>
#include <chrono>
#include <memory>
#include <stdexcept>

#include "my_interfaces/action/count_to.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

int main(int argc, char ** argv)
{
  // Buang argumen ROS (--ros-args ...) sebelum membaca argumen user.
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);

  if (args.size() < 2 || args.size() > 3) {
    RCLCPP_ERROR(
      rclcpp::get_logger("count_client"),
      "Usage: ros2 run my_action_pkg count_client <target> [cancel_after]");
    rclcpp::shutdown();
    return 1;
  }

  using CountTo = my_interfaces::action::CountTo;
  using GoalHandleCountTo = rclcpp_action::ClientGoalHandle<CountTo>;

  int32_t target = 0;
  int32_t cancel_after = 0;
  try {
    target = std::stoi(args[1]);
    if (args.size() == 3) {
      cancel_after = std::stoi(args[2]);
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("count_client"), "Invalid argument: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  auto node = std::make_shared<rclcpp::Node>("count_client");
  node->declare_parameter<double>("server_timeout_s", 10.0);
  const double server_timeout_s = node->get_parameter("server_timeout_s").as_double();

  auto client = rclcpp_action::create_client<CountTo>(node, "count_to");

  if (!client->wait_for_action_server(std::chrono::duration<double>(server_timeout_s))) {
    RCLCPP_ERROR(
      node->get_logger(),
      "Action server 'count_to' not available after %.1f seconds.", server_timeout_s);
    rclcpp::shutdown();
    return 1;
  }

  CountTo::Goal goal;
  goal.target = target;

  // Atomic karena callback feedback dan main thread bisa mengaksesnya.
  auto cancel_requested = std::make_shared<std::atomic_bool>(false);

  rclcpp_action::Client<CountTo>::SendGoalOptions options;

  options.goal_response_callback =
    [node](const GoalHandleCountTo::SharedPtr & goal_handle)
    {
      if (!goal_handle) {
        RCLCPP_ERROR(node->get_logger(), "Goal was rejected by the server.");
      } else {
        RCLCPP_INFO(node->get_logger(), "Goal accepted by the server.");
      }
    };

  options.feedback_callback =
    [node, client, target, cancel_after, cancel_requested](
      GoalHandleCountTo::SharedPtr goal_handle,
      const std::shared_ptr<const CountTo::Feedback> feedback)
    {
      RCLCPP_INFO(
        node->get_logger(), "Feedback: %d/%d", feedback->current, target);

      if (cancel_after > 0 && feedback->current >= cancel_after &&
        !cancel_requested->exchange(true))
      {
        RCLCPP_INFO(
          node->get_logger(), "Requesting cancel at %d...", feedback->current);
        client->async_cancel_goal(goal_handle);
      }
    };

  RCLCPP_INFO(node->get_logger(), "Sending goal: target=%d", target);
  auto goal_handle_future = client->async_send_goal(goal, options);

  if (rclcpp::spin_until_future_complete(node, goal_handle_future) !=
    rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(node->get_logger(), "Failed to send goal.");
    rclcpp::shutdown();
    return 1;
  }

  auto goal_handle = goal_handle_future.get();
  if (!goal_handle) {
    RCLCPP_ERROR(node->get_logger(), "Goal rejected, exiting.");
    rclcpp::shutdown();
    return 1;
  }

  // Tunggu sampai goal selesai / cancel / abort.
  auto result_future = client->async_get_result(goal_handle);
  if (rclcpp::spin_until_future_complete(node, result_future) !=
    rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(node->get_logger(), "Failed to get result.");
    rclcpp::shutdown();
    return 1;
  }

  const auto wrapped = result_future.get();
  switch (wrapped.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(
        node->get_logger(), "Result: SUCCEEDED, total=%d", wrapped.result->total);
      break;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_INFO(
        node->get_logger(), "Result: CANCELED, counted=%d", wrapped.result->total);
      break;
    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_WARN(node->get_logger(), "Result: ABORTED");
      break;
    default:
      RCLCPP_WARN(node->get_logger(), "Result: UNKNOWN");
      break;
  }

  rclcpp::shutdown();
  return 0;
}
