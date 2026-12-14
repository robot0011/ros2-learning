#include <chrono>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace my_composition_pkg
{

// Component ini sengaja memblokir thread dengan sleep.
// Tujuannya: membandingkan container single-threaded vs multi-threaded.
class Blocker : public rclcpp::Node
{
public:
  explicit Blocker(const rclcpp::NodeOptions & options)
  : Node("blocker", options)
  {
    work_ms_ = static_cast<int>(declare_parameter<int>("work_ms", 2500));
    const int period_ms =
      static_cast<int>(declare_parameter<int>("period_ms", 2000));

    timer_ = create_wall_timer(
      std::chrono::milliseconds(period_ms),
      [this]() {
        RCLCPP_WARN(
          get_logger(), "proses berat MULAI (tidur %d ms di dalam callback)",
          work_ms_);
        std::this_thread::sleep_for(std::chrono::milliseconds(work_ms_));
        RCLCPP_WARN(get_logger(), "proses berat SELESAI");
      });

    RCLCPP_INFO(
      get_logger(), "Blocker siap (kerja %d ms, tiap %d ms)",
      work_ms_, period_ms);
  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
  int work_ms_ = 2500;
};

}  // namespace my_composition_pkg

RCLCPP_COMPONENTS_REGISTER_NODE(my_composition_pkg::Blocker)
