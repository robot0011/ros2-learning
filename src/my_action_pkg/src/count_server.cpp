#include <chrono>
#include <cinttypes>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "my_interfaces/action/count_to.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

class CountServer : public rclcpp::Node
{
public:
  using CountTo = my_interfaces::action::CountTo;
  using GoalHandleCountTo = rclcpp_action::ServerGoalHandle<CountTo>;

  CountServer()
  : Node("count_server")
  {
    // Deklarasikan parameter + nilai default.
    declare_parameter<int>("count_delay_ms", 500);
    declare_parameter<int>("startup_delay_ms", 200);
    declare_parameter<int>("max_target", 100);

    // Validasi saat parameter diubah lewat `ros2 param set`.
    param_callback_handle_ = add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        for (const auto & param : params) {
          if (param.get_name() == "count_delay_ms" && param.as_int() < 0) {
            result.successful = false;
            result.reason = "count_delay_ms must be >= 0";
          } else if (param.get_name() == "startup_delay_ms" && param.as_int() < 0) {
            result.successful = false;
            result.reason = "startup_delay_ms must be >= 0";
          } else if (param.get_name() == "max_target" && param.as_int() < 1) {
            result.successful = false;
            result.reason = "max_target must be >= 1";
          }
        }

        return result;
      });

    // Reentrant agar handle_cancel bisa diproses saat execute() masih berjalan.
    // Ini butuh MultiThreadedExecutor di main().
    callback_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    using namespace std::placeholders;

    action_server_ = rclcpp_action::create_server<CountTo>(
      this,
      "count_to",
      std::bind(&CountServer::handle_goal, this, _1, _2),
      std::bind(&CountServer::handle_cancel, this, _1),
      std::bind(&CountServer::handle_accepted, this, _1),
      rcl_action_server_get_default_options(),
      callback_group_);

    RCLCPP_INFO(
      get_logger(),
      "Action 'count_to' is ready (count_delay_ms=%" PRId64 ", max_target=%" PRId64 ").",
      get_parameter("count_delay_ms").as_int(),
      get_parameter("max_target").as_int());
  }

private:
  rclcpp_action::Server<CountTo>::SharedPtr action_server_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

  // Dipanggil saat goal baru datang. Di sini kita bisa terima atau tolak.
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const CountTo::Goal> goal)
  {
    (void)uuid;
    const int64_t max_target = get_parameter("max_target").as_int();
    RCLCPP_INFO(get_logger(), "Received goal: target=%d", goal->target);

    if (goal->target <= 0) {
      RCLCPP_WARN(get_logger(), "Rejecting goal: target must be > 0");
      return rclcpp_action::GoalResponse::REJECT;
    }

    if (goal->target > max_target) {
      RCLCPP_WARN(
        get_logger(), "Rejecting goal: target=%d exceeds max_target=%" PRId64,
        goal->target, max_target);
      return rclcpp_action::GoalResponse::REJECT;
    }

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  // Dipanggil saat client minta cancel.
  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<GoalHandleCountTo> goal_handle)
  {
    (void)goal_handle;
    RCLCPP_INFO(get_logger(), "Cancel request accepted");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  // Goal diterima -> jalankan execute() langsung di executor.
  // Karena callback group-nya Reentrant dan main() memakai
  // MultiThreadedExecutor, handle_cancel() tetap dilayani di thread lain
  // selama execute() berjalan.
  void handle_accepted(const std::shared_ptr<GoalHandleCountTo> goal_handle)
  {
    execute(goal_handle);
  }

  void execute(const std::shared_ptr<GoalHandleCountTo> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<CountTo::Feedback>();
    auto result = std::make_shared<CountTo::Result>();

    RCLCPP_INFO(get_logger(), "Executing goal: target=%d", goal->target);

    const int64_t startup_delay_ms = get_parameter("startup_delay_ms").as_int();
    const int64_t count_delay_ms = get_parameter("count_delay_ms").as_int();

    RCLCPP_INFO(
      get_logger(), "Using count_delay_ms=%" PRId64 ", startup_delay_ms=%" PRId64,
      count_delay_ms, startup_delay_ms);

    // Beri waktu singkat agar client selesai berlangganan feedback,
    // supaya feedback pertama tidak terlewat saat discovery.
    std::this_thread::sleep_for(std::chrono::milliseconds(startup_delay_ms));

    for (int32_t i = 1; i <= goal->target; ++i) {
      // Cek apakah client minta berhenti di tengah jalan.
      if (goal_handle->is_canceling()) {
        result->total = i - 1;
        goal_handle->canceled(result);
        RCLCPP_INFO(get_logger(), "Goal canceled after counting to %d", result->total);
        return;
      }

      // Kirim progress ke client.
      feedback->current = i;
      goal_handle->publish_feedback(feedback);
      RCLCPP_INFO(get_logger(), "Feedback: %d/%d", feedback->current, goal->target);

      // Simulasi kerjaan yang butuh waktu (default 0.5 detik per angka).
      std::this_thread::sleep_for(std::chrono::milliseconds(count_delay_ms));
    }

    // Selesai semua -> kirim result.
    result->total = goal->target;
    goal_handle->succeed(result);
    RCLCPP_INFO(get_logger(), "Goal succeeded: total=%d", result->total);
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // Beberapa thread: satu untuk execute(), satu untuk handle_cancel(), dst.
  rclcpp::executors::MultiThreadedExecutor executor;
  auto node = std::make_shared<CountServer>();
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
