#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

// Node ini membaca TF dari tree dan menampilkan posisi source_frame
// terhadap target_frame. Ini kebalikan dari broadcaster: dia yang bertanya.
class TfListener : public rclcpp::Node
{
public:
  TfListener()
  : Node("tf_listener")
  {
    declare_parameter<std::string>("target_frame", "world");
    declare_parameter<std::string>("source_frame", "laser_frame");
    declare_parameter<double>("lookup_rate", 1.0);

    target_frame_ = get_parameter("target_frame").as_string();
    source_frame_ = get_parameter("source_frame").as_string();

    double lookup_rate = get_parameter("lookup_rate").as_double();
    if (lookup_rate <= 0.0) {
      RCLCPP_WARN(get_logger(), "lookup_rate harus > 0. Memakai 1 Hz.");
      lookup_rate = 1.0;
    }

    // Buffer menyimpan history transform; listener mengisi buffer dari /tf.
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, *this);

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / lookup_rate),
      [this]() {lookup();});

    RCLCPP_INFO(
      get_logger(),
      "Membaca TF %s -> %s setiap %.2f detik",
      target_frame_.c_str(), source_frame_.c_str(), lookup_rate);
  }

private:
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string target_frame_;
  std::string source_frame_;

  void lookup()
  {
    try {
      // Waktu 0 = minta transform terbaru yang tersedia.
      const auto tf = tf_buffer_->lookupTransform(
        target_frame_, source_frame_, tf2::TimePointZero);

      const auto & t = tf.transform.translation;
      const auto & r = tf.transform.rotation;

      tf2::Quaternion q(r.x, r.y, r.z, r.w);
      double roll = 0.0;
      double pitch = 0.0;
      double yaw = 0.0;
      tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

      RCLCPP_INFO(
        get_logger(),
        "%s di frame %s: x=%.3f y=%.3f z=%.3f | yaw=%.3f rad (%.1f deg)",
        source_frame_.c_str(), target_frame_.c_str(),
        t.x, t.y, t.z, yaw, yaw * 180.0 / M_PI);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "TF %s -> %s belum tersedia: %s",
        target_frame_.c_str(), source_frame_.c_str(), e.what());
    }
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TfListener>());
  rclcpp::shutdown();
  return 0;
}
