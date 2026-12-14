#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "std_msgs/msg/int32.hpp"

namespace my_composition_pkg
{

class Listener : public rclcpp::Node
{
public:
  explicit Listener(const rclcpp::NodeOptions & options)
  : Node("listener", options)
  {
    subscription_ = create_subscription<std_msgs::msg::Int32>(
      "counter", 10,
      [this](const std_msgs::msg::Int32 & msg) {
        RCLCPP_INFO(get_logger(), "terima %d", msg.data);
      });

    RCLCPP_INFO(get_logger(), "Listener siap, menunggu /counter");
  }

private:
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr subscription_;
};

}  // namespace my_composition_pkg

RCLCPP_COMPONENTS_REGISTER_NODE(my_composition_pkg::Listener)
