#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

// Node ini mempublish transform DINAMIS odom -> base_link.
// Robot bergerak melingkar supaya perubahan posisi & yaw terlihat di RViz.
class OdomBroadcaster : public rclcpp::Node
{
public:
  OdomBroadcaster()
  : Node("odom_broadcaster")
  {
    declare_parameter<std::string>("odom_frame", "odom");
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<double>("radius", 1.0);
    declare_parameter<double>("angular_speed", 0.5);
    declare_parameter<double>("publish_rate", 30.0);

    odom_frame_ = get_parameter("odom_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    radius_ = get_parameter("radius").as_double();
    angular_speed_ = get_parameter("angular_speed").as_double();

    double publish_rate = get_parameter("publish_rate").as_double();
    if (publish_rate <= 0.0) {
      RCLCPP_WARN(get_logger(), "publish_rate harus > 0. Memakai 30 Hz.");
      publish_rate = 30.0;
    }

    // TransformBroadcaster otomatis membuat publisher ke topic /tf.
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    start_time_ = now();
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate),
      [this]() {publish_transform();});

    RCLCPP_INFO(
      get_logger(),
      "Mem-publish TF dinamis %s -> %s (radius=%.2f m, kecepatan sudut=%.2f rad/s)",
      odom_frame_.c_str(), base_frame_.c_str(), radius_, angular_speed_);
  }

private:
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time start_time_;

  std::string odom_frame_;
  std::string base_frame_;
  double radius_ = 1.0;
  double angular_speed_ = 0.5;

  void publish_transform()
  {
    // theta bertambah terhadap waktu: robot mengelilingi lingkaran.
    const double theta = angular_speed_ * (now() - start_time_).seconds();

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now();
    tf.header.frame_id = odom_frame_;
    tf.child_frame_id = base_frame_;

    // Posisi robot di lingkaran. Arah hadap (yaw) mengikuti garis singgung.
    tf.transform.translation.x = radius_ * std::cos(theta);
    tf.transform.translation.y = radius_ * std::sin(theta);
    tf.transform.translation.z = 0.0;

    const double yaw = theta + M_PI / 2.0;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);  // roll, pitch, yaw (radian)
    tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y();
    tf.transform.rotation.z = q.z();
    tf.transform.rotation.w = q.w();

    tf_broadcaster_->sendTransform(tf);
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomBroadcaster>());
  rclcpp::shutdown();
  return 0;
}
