#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cstdint>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "my_interfaces/action/count_down.hpp"
#include "my_interfaces/action/count_to.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

class DualActionClient : public rclcpp::Node
{
public:
  using CountUp = my_interfaces::action::CountTo;
  using CountDown = my_interfaces::action::CountDown;

  using GHUp = rclcpp_action::ClientGoalHandle<CountUp>;
  using GHDown = rclcpp_action::ClientGoalHandle<CountDown>;

  DualActionClient()
  : Node("dual_action_client")
  {
    declare_parameter<double>("server_timeout_s", 10.0);

    up_client_ = rclcpp_action::create_client<CountUp>(this, "count_up");
    down_client_ = rclcpp_action::create_client<CountDown>(this, "count_down");

    // Future yang selesai ketika KEDUA goal sudah mencapai status akhir.
    all_done_future_ = all_done_promise_.get_future().share();
  }

  double server_timeout_s() const
  {
    return get_parameter("server_timeout_s").as_double();
  }

  bool wait_for_servers(double timeout_s)
  {
    const auto timeout = std::chrono::duration<double>(timeout_s);

    RCLCPP_INFO(get_logger(), "Menunggu action server /count_up ...");
    if (!up_client_->wait_for_action_server(timeout)) {
      RCLCPP_ERROR(get_logger(), "Server /count_up tidak tersedia.");
      return false;
    }

    RCLCPP_INFO(get_logger(), "Menunggu action server /count_down ...");
    if (!down_client_->wait_for_action_server(timeout)) {
      RCLCPP_ERROR(get_logger(), "Server /count_down tidak tersedia.");
      return false;
    }

    RCLCPP_INFO(get_logger(), "Kedua action server siap.");
    return true;
  }

  // Kirim DUA goal tanpa menunggu satu sama lain.
  // Keduanya langsung dikirim, lalu dieksekusi bersamaan oleh server.
  void send_both_goals(int32_t up_target, int32_t down_start)
  {
    pending_goals_ = 2;

    send_up_goal(up_target);
    send_down_goal(down_start);
  }

  std::shared_future<void> all_done_future() const
  {
    return all_done_future_;
  }

private:
  rclcpp_action::Client<CountUp>::SharedPtr up_client_;
  rclcpp_action::Client<CountDown>::SharedPtr down_client_;

  std::atomic<int> pending_goals_{0};
  std::promise<void> all_done_promise_;
  std::shared_future<void> all_done_future_;

  void goal_finished(const char * name)
  {
    const int remaining = --pending_goals_;
    RCLCPP_INFO(get_logger(), "[%s] selesai. Goal yang masih aktif: %d", name, remaining);

    if (remaining == 0) {
      all_done_promise_.set_value();
    }
  }

  void send_up_goal(int32_t target)
  {
    CountUp::Goal goal;
    goal.target = target;

    rclcpp_action::Client<CountUp>::SendGoalOptions options;

    options.goal_response_callback =
      [this](const GHUp::SharedPtr & goal_handle)
      {
        if (!goal_handle) {
          RCLCPP_ERROR(get_logger(), "[UP] goal ditolak server.");
          goal_finished("UP");
        } else {
          RCLCPP_INFO(get_logger(), "[UP] goal diterima server.");
        }
      };

    options.feedback_callback =
      [this, target](GHUp::SharedPtr, const std::shared_ptr<const CountUp::Feedback> feedback)
      {
        RCLCPP_INFO(get_logger(), "[UP]   feedback %d/%d", feedback->current, target);
      };

    options.result_callback =
      [this](const GHUp::WrappedResult & wrapped)
      {
        switch (wrapped.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            RCLCPP_INFO(get_logger(), "[UP]   RESULT: SUCCEEDED, total=%d", wrapped.result->total);
            break;
          case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_INFO(get_logger(), "[UP]   RESULT: CANCELED, total=%d", wrapped.result->total);
            break;
          case rclcpp_action::ResultCode::ABORTED:
            RCLCPP_WARN(get_logger(), "[UP]   RESULT: ABORTED");
            break;
          default:
            RCLCPP_WARN(get_logger(), "[UP]   RESULT: UNKNOWN");
            break;
        }
        goal_finished("UP");
      };

    RCLCPP_INFO(get_logger(), "[UP] mengirim goal target=%d", target);
    up_client_->async_send_goal(goal, options);
  }

  void send_down_goal(int32_t start)
  {
    CountDown::Goal goal;
    goal.start = start;

    rclcpp_action::Client<CountDown>::SendGoalOptions options;

    options.goal_response_callback =
      [this](const GHDown::SharedPtr & goal_handle)
      {
        if (!goal_handle) {
          RCLCPP_ERROR(get_logger(), "[DOWN] goal ditolak server.");
          goal_finished("DOWN");
        } else {
          RCLCPP_INFO(get_logger(), "[DOWN] goal diterima server.");
        }
      };

    options.feedback_callback =
      [this](GHDown::SharedPtr, const std::shared_ptr<const CountDown::Feedback> feedback)
      {
        RCLCPP_INFO(get_logger(), "[DOWN] feedback %d", feedback->current);
      };

    options.result_callback =
      [this](const GHDown::WrappedResult & wrapped)
      {
        switch (wrapped.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            RCLCPP_INFO(get_logger(), "[DOWN] RESULT: SUCCEEDED, total=%d", wrapped.result->total);
            break;
          case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_INFO(get_logger(), "[DOWN] RESULT: CANCELED, total=%d", wrapped.result->total);
            break;
          case rclcpp_action::ResultCode::ABORTED:
            RCLCPP_WARN(get_logger(), "[DOWN] RESULT: ABORTED");
            break;
          default:
            RCLCPP_WARN(get_logger(), "[DOWN] RESULT: UNKNOWN");
            break;
        }
        goal_finished("DOWN");
      };

    RCLCPP_INFO(get_logger(), "[DOWN] mengirim goal start=%d", start);
    down_client_->async_send_goal(goal, options);
  }
};

int main(int argc, char ** argv)
{
  // Buang argumen ROS (--ros-args ...) sebelum membaca argumen user.
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);

  if (args.size() < 3 || args.size() > 3) {
    RCLCPP_ERROR(
      rclcpp::get_logger("dual_action_client"),
      "Usage: ros2 run my_dual_action_pkg dual_action_client <up_target> <down_start>");
    rclcpp::shutdown();
    return 1;
  }

  int32_t up_target = 0;
  int32_t down_start = 0;
  try {
    up_target = std::stoi(args[1]);
    down_start = std::stoi(args[2]);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      rclcpp::get_logger("dual_action_client"), "Argumen tidak valid: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  auto node = std::make_shared<DualActionClient>();

  if (!node->wait_for_servers(node->server_timeout_s())) {
    rclcpp::shutdown();
    return 1;
  }

  RCLCPP_INFO(
    node->get_logger(),
    "Menjalankan dua goal bersamaan: UP target=%d (cepat), DOWN start=%d (lambat)",
    up_target, down_start);

  node->send_both_goals(up_target, down_start);

  // Satu thread client sudah cukup: yang paralel adalah eksekusi di server.
  // Callback feedback/result dari kedua goal diproses bergantian di sini.
  const auto ret = rclcpp::spin_until_future_complete(node, node->all_done_future());
  if (ret != rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_ERROR(node->get_logger(), "Gagal menunggu hasil kedua goal.");
    rclcpp::shutdown();
    return 1;
  }

  RCLCPP_INFO(node->get_logger(), "Kedua goal sudah selesai.");
  rclcpp::shutdown();
  return 0;
}
