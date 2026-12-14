#include <chrono>
#include <memory>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class MinimalPublisher : public rclcpp::Node {
public:
  MinimalPublisher() : 
  
  Node("minimal_publisher"),
  battery_health_(100),
  battery_condition_("Amann")
  {
    this->declare_parameter<int>("drain_per_tick", 5);
    this->declare_parameter<int>("interval_ms", 1000);

    drain_per_tick_ = this->get_parameter("drain_per_tick").as_int();
    int interval = this->get_parameter("interval_ms").as_int();

    publisher_ = this->create_publisher<std_msgs::msg::String>("chatter", 10);

    // Tetap pakai Lambda singkat untuk memanggil fungsi private
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(interval),
      [this]() { this->timer_callback(); });
  }

private:
  void timer_callback() {
    auto message = std_msgs::msg::String();
    if(battery_health_ <= 30){
      battery_condition_ = "Ga Aman";
    }
    else{
      battery_condition_ = "Aman";
    }
    if(battery_health_ == 0) battery_health_ = 100;

    message.data = "Sisa baterai :" + std::to_string(battery_health_) + ")" + " \nKondisi Baterai" + battery_condition_;
    battery_health_-=drain_per_tick_;
    RCLCPP_INFO(this->get_logger(), "Mengirim: '%s'", message.data.c_str());
    publisher_->publish(message);
  }

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  size_t battery_health_;
  size_t drain_per_tick_;
  std::string battery_condition_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MinimalPublisher>());
  rclcpp::shutdown();
  return 0;
}