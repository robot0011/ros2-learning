#include <memory>
#include <string>

#include "lifecycle_msgs/msg/transition_event.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"

// Node biasa (bukan lifecycle) untuk mengamati:
//   - /count              -> data dari lifecycle node (hanya saat active)
//   - <node>/transition_event -> setiap perubahan state
class StateMonitor : public rclcpp::Node
{
public:
  StateMonitor()
  : rclcpp::Node("state_monitor")
  {
    std::string target =
      declare_parameter<std::string>("lifecycle_node", "lifecycle_counter");
    if (target.empty() || target.front() != '/') {
      target = "/" + target;
    }

    count_sub_ = create_subscription<std_msgs::msg::Int32>(
      "count", 10,
      [this](const std_msgs::msg::Int32 & msg) {
        RCLCPP_INFO(get_logger(), "count = %d", msg.data);
      });

    event_sub_ = create_subscription<lifecycle_msgs::msg::TransitionEvent>(
      target + "/transition_event", 10,
      [this](const lifecycle_msgs::msg::TransitionEvent & event) {
        RCLCPP_INFO(
          get_logger(), "TRANSISI: %s -> %s  (%s)",
          event.start_state.label.c_str(),
          event.goal_state.label.c_str(),
          event.transition.label.c_str());
      });

    RCLCPP_INFO(get_logger(), "monitor mengamati %s", target.c_str());
  }

private:
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr count_sub_;
  rclcpp::Subscription<lifecycle_msgs::msg::TransitionEvent>::SharedPtr event_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StateMonitor>());
  rclcpp::shutdown();
  return 0;
}
