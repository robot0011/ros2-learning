#include <chrono>
#include <cinttypes>
#include <functional>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "my_interfaces/action/count_down.hpp"
#include "my_interfaces/action/count_to.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

class DualActionServer : public rclcpp::Node
{
public:
  using CountUp = my_interfaces::action::CountTo;      // hitung naik 1..target
  using CountDown = my_interfaces::action::CountDown;  // hitung turun start..1

  using GHUp = rclcpp_action::ServerGoalHandle<CountUp>;
  using GHDown = rclcpp_action::ServerGoalHandle<CountDown>;

  DualActionServer()
  : Node("dual_action_server")
  {
    declare_parameter<int>("up_delay_ms", 200);
    declare_parameter<int>("down_delay_ms", 700);
    declare_parameter<int>("startup_delay_ms", 100);
    declare_parameter<int>("max_target", 50);

    param_callback_handle_ = add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        for (const auto & param : params) {
          if ((param.get_name() == "up_delay_ms" || param.get_name() == "down_delay_ms" ||
            param.get_name() == "startup_delay_ms") && param.as_int() < 0)
          {
            result.successful = false;
            result.reason = param.get_name() + " must be >= 0";
          } else if (param.get_name() == "max_target" && param.as_int() < 1) {
            result.successful = false;
            result.reason = "max_target must be >= 1";
          }
        }

        return result;
      });

    // Dua group Reentrant: callback satu action tidak memblokir action lain,
    // dan cancel tetap bisa diproses saat execute() berjalan.
    up_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    down_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    using namespace std::placeholders;

    up_server_ = rclcpp_action::create_server<CountUp>(
      this,
      "count_up",
      std::bind(&DualActionServer::handle_up_goal, this, _1, _2),
      std::bind(&DualActionServer::handle_up_cancel, this, _1),
      std::bind(&DualActionServer::handle_up_accepted, this, _1),
      rcl_action_server_get_default_options(),
      up_group_);

    down_server_ = rclcpp_action::create_server<CountDown>(
      this,
      "count_down",
      std::bind(&DualActionServer::handle_down_goal, this, _1, _2),
      std::bind(&DualActionServer::handle_down_cancel, this, _1),
      std::bind(&DualActionServer::handle_down_accepted, this, _1),
      rcl_action_server_get_default_options(),
      down_group_);

    RCLCPP_INFO(
      get_logger(),
      "Dua action siap: /count_up (cepat, up_delay_ms=%" PRId64
      ") dan /count_down (lambat, down_delay_ms=%" PRId64 ")",
      get_parameter("up_delay_ms").as_int(),
      get_parameter("down_delay_ms").as_int());
  }

private:
  rclcpp_action::Server<CountUp>::SharedPtr up_server_;
  rclcpp_action::Server<CountDown>::SharedPtr down_server_;
  rclcpp::CallbackGroup::SharedPtr up_group_;
  rclcpp::CallbackGroup::SharedPtr down_group_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

  static std::string thread_id()
  {
    std::ostringstream oss;
    oss << std::this_thread::get_id();
    return oss.str();
  }

  // =====================================================================
  // count_up : cepat, hitung 1, 2, 3, ... target
  // =====================================================================

  rclcpp_action::GoalResponse handle_up_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const CountUp::Goal> goal)
  {
    (void)uuid;
    const int64_t max_target = get_parameter("max_target").as_int();
    RCLCPP_INFO(get_logger(), "[UP]   goal target=%d", goal->target);

    if (goal->target <= 0 || goal->target > max_target) {
      RCLCPP_WARN(
        get_logger(), "[UP]   reject: target harus 1..%" PRId64, max_target);
      return rclcpp_action::GoalResponse::REJECT;
    }

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_up_cancel(const std::shared_ptr<GHUp> goal_handle)
  {
    (void)goal_handle;
    RCLCPP_INFO(get_logger(), "[UP]   cancel diterima");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_up_accepted(const std::shared_ptr<GHUp> goal_handle)
  {
    execute_up(goal_handle);
  }

  void execute_up(const std::shared_ptr<GHUp> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<CountUp::Feedback>();
    auto result = std::make_shared<CountUp::Result>();

    const int64_t delay = get_parameter("up_delay_ms").as_int();
    const int64_t startup = get_parameter("startup_delay_ms").as_int();

    RCLCPP_INFO(
      get_logger(), "[UP]   execute target=%d delay=%" PRId64 "ms (thread %s)",
      goal->target, delay, thread_id().c_str());

    std::this_thread::sleep_for(std::chrono::milliseconds(startup));

    for (int32_t i = 1; i <= goal->target; ++i) {
      if (goal_handle->is_canceling()) {
        result->total = i - 1;
        goal_handle->canceled(result);
        RCLCPP_INFO(get_logger(), "[UP]   CANCELED di %d", result->total);
        return;
      }

      feedback->current = i;
      goal_handle->publish_feedback(feedback);
      RCLCPP_INFO(get_logger(), "[UP]   feedback %d/%d", i, goal->target);

      std::this_thread::sleep_for(std::chrono::milliseconds(delay));
    }

    result->total = goal->target;
    goal_handle->succeed(result);
    RCLCPP_INFO(get_logger(), "[UP]   SELESAI total=%d", result->total);
  }

  // =====================================================================
  // count_down : lambat, hitung start, start-1, ..., 1
  // =====================================================================

  rclcpp_action::GoalResponse handle_down_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const CountDown::Goal> goal)
  {
    (void)uuid;
    const int64_t max_target = get_parameter("max_target").as_int();
    RCLCPP_INFO(get_logger(), "[DOWN] goal start=%d", goal->start);

    if (goal->start <= 0 || goal->start > max_target) {
      RCLCPP_WARN(
        get_logger(), "[DOWN] reject: start harus 1..%" PRId64, max_target);
      return rclcpp_action::GoalResponse::REJECT;
    }

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_down_cancel(const std::shared_ptr<GHDown> goal_handle)
  {
    (void)goal_handle;
    RCLCPP_INFO(get_logger(), "[DOWN] cancel diterima");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_down_accepted(const std::shared_ptr<GHDown> goal_handle)
  {
    execute_down(goal_handle);
  }

  void execute_down(const std::shared_ptr<GHDown> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<CountDown::Feedback>();
    auto result = std::make_shared<CountDown::Result>();

    const int64_t delay = get_parameter("down_delay_ms").as_int();
    const int64_t startup = get_parameter("startup_delay_ms").as_int();

    RCLCPP_INFO(
      get_logger(), "[DOWN] execute start=%d delay=%" PRId64 "ms (thread %s)",
      goal->start, delay, thread_id().c_str());

    std::this_thread::sleep_for(std::chrono::milliseconds(startup));

    for (int32_t i = goal->start; i >= 1; --i) {
      if (goal_handle->is_canceling()) {
        result->total = goal->start - i;
        goal_handle->canceled(result);
        RCLCPP_INFO(get_logger(), "[DOWN] CANCELED, sudah %d angka", result->total);
        return;
      }

      feedback->current = i;
      goal_handle->publish_feedback(feedback);
      RCLCPP_INFO(get_logger(), "[DOWN] feedback %d", i);

      std::this_thread::sleep_for(std::chrono::milliseconds(delay));
    }

    result->total = goal->start;
    goal_handle->succeed(result);
    RCLCPP_INFO(get_logger(), "[DOWN] SELESAI total=%d", result->total);
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // Minimal 4 thread: cukup untuk dua execute() paralel + callback lain.
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  auto node = std::make_shared<DualActionServer>();
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
