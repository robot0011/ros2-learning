#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "std_msgs/msg/int32.hpp"

namespace my_composition_pkg
{

// Component = node biasa, tapi dibungkus sebagai library (bukan executable).
// Constructor WAJIB menerima rclcpp::NodeOptions supaya bisa di-load container.
class Talker : public rclcpp::Node
{
public:
  explicit Talker(const rclcpp::NodeOptions & options)
  : Node("talker", options)
  {
    declare_parameter<double>("rate_hz", 1.0);
    double rate_hz = get_parameter("rate_hz").as_double();
    if (rate_hz <= 0.0) {
      RCLCPP_WARN(get_logger(), "rate_hz harus > 0. Memakai 1.0 Hz.");
      rate_hz = 1.0;
    }

    publisher_ = create_publisher<std_msgs::msg::Int32>("counter", 10);

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_hz),
      [this]() {
        std_msgs::msg::Int32 msg;
        msg.data = counter_++;
        publisher_->publish(msg);
        RCLCPP_INFO(get_logger(), "kirim %d", msg.data);
      });

    RCLCPP_INFO(get_logger(), "Talker siap (%.2f Hz)", rate_hz);
  }

private:
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  int32_t counter_ = 0;
};

}  // namespace my_composition_pkg

RCLCPP_COMPONENTS_REGISTER_NODE(my_composition_pkg::Talker)
