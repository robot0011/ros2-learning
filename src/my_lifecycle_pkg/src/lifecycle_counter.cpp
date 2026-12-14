#include <chrono>
#include <memory>
#include <string>

#include "lifecycle_msgs/msg/transition_event.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/int32.hpp"

using CallbackReturn =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

// Lifecycle node: perilakunya dikontrol lewat state, bukan langsung hidup.
//
//   unconfigured --configure--> inactive --activate--> active
//        ^                         ^                       │
//        └──────── cleanup ────────┴────── deactivate ─────┘
//
// Tiap transisi punya callback sendiri. Di sini kita pakai urutan:
//   configure  : siapkan publisher
//   activate   : mulai timer yang publish
//   deactivate : hentikan timer (publisher tetap ada)
//   cleanup    : hapus timer + publisher, balik ke kondisi awal
class LifecycleCounter : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit LifecycleCounter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp_lifecycle::LifecycleNode("lifecycle_counter", options)
  {
    declare_parameter<double>("publish_rate", 2.0);
    rate_ = get_parameter("publish_rate").as_double();
    if (rate_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "publish_rate harus > 0. Memakai 2.0 Hz.");
      rate_ = 2.0;
    }

    RCLCPP_INFO(
      get_logger(), "node dibuat, state = %s", get_current_state().label().c_str());
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    // Publisher khusus lifecycle: hanya benar-benar mengirim saat state = active.
    publisher_ = create_publisher<std_msgs::msg::Int32>("count", 10);
    counter_ = 0;

    RCLCPP_INFO(
      get_logger(), "on_configure(): publisher /count dibuat, state = %s",
      get_current_state().label().c_str());
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    // Publisher lifecycle TIDAK aktif otomatis di Lyrical; harus dinyalakan
    // manual. Tanpa ini, publish() akan diabaikan dengan warning.
    publisher_->on_activate();

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_),
      [this]() {
        std_msgs::msg::Int32 msg;
        msg.data = counter_++;
        publisher_->publish(msg);
        RCLCPP_INFO(get_logger(), "publish count=%d", msg.data);
      });

    RCLCPP_INFO(
      get_logger(), "on_activate(): timer mulai (%.2f Hz), state = %s",
      rate_, get_current_state().label().c_str());
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    timer_.reset();
    publisher_->on_deactivate();
    RCLCPP_INFO(
      get_logger(), "on_deactivate(): timer berhenti, state = %s",
      get_current_state().label().c_str());
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    timer_.reset();
    publisher_.reset();
    RCLCPP_INFO(
      get_logger(), "on_cleanup(): timer + publisher dihapus, state = %s",
      get_current_state().label().c_str());
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override
  {
    timer_.reset();
    RCLCPP_INFO(
      get_logger(), "on_shutdown(): node dimatikan dari state = %s",
      state.label().c_str());
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_error(const rclcpp_lifecycle::State & state) override
  {
    RCLCPP_ERROR(get_logger(), "on_error(): gagal saat state = %s", state.label().c_str());
    return CallbackReturn::SUCCESS;
  }

private:
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Int32>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  double rate_ = 2.0;
  int32_t counter_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LifecycleCounter>();

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
