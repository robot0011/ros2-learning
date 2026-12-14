#include <cinttypes>
#include <memory>

#include "my_interfaces/srv/add_two_ints.hpp"
#include "rclcpp/rclcpp.hpp"

class AddTwoIntsServer : public rclcpp::Node
{
public:
  AddTwoIntsServer()
  : Node("add_two_ints_server")
  {
    service_ = create_service<my_interfaces::srv::AddTwoInts>(
      "add_two_ints",
      [this](
        const std::shared_ptr<my_interfaces::srv::AddTwoInts::Request> request,
        std::shared_ptr<my_interfaces::srv::AddTwoInts::Response> response)
      {
        response->sum = request->a + request->b;
        RCLCPP_INFO(
          get_logger(),
          "Request: a=%" PRId64 ", b=%" PRId64 " -> sum=%" PRId64,
          request->a, request->b, response->sum);
      });

    RCLCPP_INFO(get_logger(), "Service 'add_two_ints' is ready.");
  }

private:
  rclcpp::Service<my_interfaces::srv::AddTwoInts>::SharedPtr service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AddTwoIntsServer>());
  rclcpp::shutdown();
  return 0;
}
