#include <chrono>
#include <cinttypes>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"

class TimerDemo : public rclcpp::Node
{
public:
  TimerDemo()
  : Node("timer_demo")
  {
    declare_parameter<int>("fast_period_ms", 500);
    declare_parameter<int>("slow_period_ms", 1000);
    declare_parameter<int>("busy_ms", 700);
    declare_parameter<bool>("separate_groups", true);

    const bool separate = get_parameter("separate_groups").as_bool();

    fast_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    if (separate) {
      slow_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      RCLCPP_INFO(get_logger(), "Mode: group TERPISAH (boleh jalan paralel)");
    } else {
      slow_group_ = fast_group_;
      RCLCPP_INFO(get_logger(), "Mode: group SAMA (callback saling menunggu)");
    }

    const auto fast_period = std::chrono::milliseconds(
      get_parameter("fast_period_ms").as_int());
    const auto slow_period = std::chrono::milliseconds(
      get_parameter("slow_period_ms").as_int());

    fast_timer_ = create_wall_timer(
      fast_period,
      [this]() {work("fast");},
      fast_group_);

    slow_timer_ = create_wall_timer(
      slow_period,
      [this]() {work("slow");},
      slow_group_);

    RCLCPP_INFO(
      get_logger(),
      "Timer aktif: fast=%" PRId64 "ms, slow=%" PRId64 "ms, busy=%" PRId64 "ms",
      get_parameter("fast_period_ms").as_int(),
      get_parameter("slow_period_ms").as_int(),
      get_parameter("busy_ms").as_int());
  }

private:
  rclcpp::CallbackGroup::SharedPtr fast_group_;
  rclcpp::CallbackGroup::SharedPtr slow_group_;
  rclcpp::TimerBase::SharedPtr fast_timer_;
  rclcpp::TimerBase::SharedPtr slow_timer_;

  static std::string current_thread_id()
  {
    std::ostringstream oss;
    oss << std::this_thread::get_id();
    return oss.str();
  }

  void work(const std::string & name)
  {
    const auto busy = std::chrono::milliseconds(
      get_parameter("busy_ms").as_int());

    RCLCPP_INFO(
      get_logger(), "[%s] START  (thread %s)", name.c_str(),
      current_thread_id().c_str());

    std::this_thread::sleep_for(busy);

    RCLCPP_INFO(
      get_logger(), "[%s] SELESAI (thread %s)", name.c_str(),
      current_thread_id().c_str());
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // MultiThreadedExecutor: beberapa thread supaya callback beda group
  // benar-benar bisa jalan bersamaan.
  rclcpp::executors::MultiThreadedExecutor executor;
  auto node = std::make_shared<TimerDemo>();
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
