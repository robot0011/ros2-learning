#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace my_composition_pkg
{

// Heartbeat hanya mencatat "tick". Kalau executor sibuk/terblokir,
// tick-nya akan berhenti. Ini indikator visual untuk demo executor.
class Heartbeat : public rclcpp::Node
{
public:
  explicit Heartbeat(const rclcpp::NodeOptions & options)
  : Node("heartbeat", options)
  {
    declare_parameter<double>("rate_hz", 2.0);
    double rate_hz = get_parameter("rate_hz").as_double();
    if (rate_hz <= 0.0) {
      rate_hz = 2.0;
    }

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_hz),
      [this]() {
        RCLCPP_INFO(get_logger(), "tick %ld", ++tick_);
      });

    RCLCPP_INFO(get_logger(), "Heartbeat siap (%.2f Hz)", rate_hz);
  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
  int64_t tick_ = 0;
};

}  // namespace my_composition_pkg

RCLCPP_COMPONENTS_REGISTER_NODE(my_composition_pkg::Heartbeat)
