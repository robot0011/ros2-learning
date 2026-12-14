#include <chrono>
#include <memory>
#include <string>
#include <cstdlib>

#include "rclcpp/rclcpp.hpp"
#include "example_interfaces/srv/add_two_ints.hpp"

using namespace std::chrono_literals;
using AddTwoInts = example_interfaces::srv::AddTwoInts;

class AddTwoIntsClient : public rclcpp::Node {
public:
  AddTwoIntsClient() : Node("add_two_ints_client") {
    client_ = this->create_client<AddTwoInts>("add_two_ints");
  }

  void send_request(int64_t a, int64_t b) {
    while (!client_->wait_for_service(1s)) {
      if (!rclcpp::ok()) {
        RCLCPP_ERROR(this->get_logger(), "Terhenti saat menunggu service.");
        return;
      }
      RCLCPP_INFO(this->get_logger(), "Menunggu service '/add_two_ints'...");
    }

    auto request = std::make_shared<AddTwoInts::Request>();
    request->a = a;
    request->b = b;

    RCLCPP_INFO(
      this->get_logger(), "Mengirim request: %ld + %ld",
      static_cast<long>(a), static_cast<long>(b));

    auto future = client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), future) ==
        rclcpp::FutureReturnCode::SUCCESS)
    {
      auto response = future.get();
      RCLCPP_INFO(
        this->get_logger(), "Response diterima: %ld",
        static_cast<long>(response->sum));
    } else {
      RCLCPP_ERROR(this->get_logger(), "Gagal memanggil service.");
    }
  }

private:
  rclcpp::Client<AddTwoInts>::SharedPtr client_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  int64_t a = 2;
  int64_t b = 3;
  if (argc >= 3) {
    a = std::atoll(argv[1]);
    b = std::atoll(argv[2]);
  } else {
    RCLCPP_INFO(rclcpp::get_logger("main"), "Argumen tidak diberikan, pakai default 2 + 3");
  }

  auto node = std::make_shared<AddTwoIntsClient>();
  node->send_request(a, b);

  rclcpp::shutdown();
  return 0;
}
