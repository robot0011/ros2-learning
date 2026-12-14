#include <chrono>
#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/node_interfaces/node_interfaces.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/time.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace
{

struct Vec3
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

Vec3 rotate(const geometry_msgs::msg::Quaternion & q, const Vec3 & v)
{
  // q * v * q^-1
  const double qx = q.x, qy = q.y, qz = q.z, qw = q.w;
  const double tx = 2.0 * (qy * v.z - qz * v.y);
  const double ty = 2.0 * (qz * v.x - qx * v.z);
  const double tz = 2.0 * (qx * v.y - qy * v.x);
  return {
    v.x + qw * tx + (qy * tz - qz * ty),
    v.y + qw * ty + (qz * tx - qx * tz),
    v.z + qw * tz + (qx * ty - qy * tx)
  };
}

struct Cylinder
{
  double cx;
  double cy;
  double radius;
  double min_z;
  double max_z;
};

}  // namespace

// Publisher LIDAR sintetis dengan prinsip kerja LIDAR asli (raycasting).
//
// Untuk tiap sudut (azimuth/elevation) LIDAR "menembakkan" sinar dari sensor,
// lalu menyimpan titik TUMBukan pertama (closest hit). Akibatnya:
//   - hanya permukaan yang terlihat sensor yang tercatat
//   - sisi belakang benda TIDAK terlihat (occlusion)
//   - benda yang tertutup benda lain TIDAK terlihat
//
// Scene (lantai, dinding, 3 tabung) didefinisikan di frame world, tapi
// raycasting dilakukan dari pose sensor di world, dan hasilnya dipublish
// sebagai titik di frame sensor (laser_frame) — persis seperti LIDAR nyata.
class PointCloudPublisher : public rclcpp::Node
{
public:
  PointCloudPublisher()
  : Node("pointcloud_publisher")
  {
    declare_parameter<double>("rate_hz", 10.0);
    declare_parameter<std::string>("frame_id", "laser_frame");
    declare_parameter<std::string>("world_frame", "world");
    declare_parameter<bool>("moving_obstacle", false);
    declare_parameter<bool>("include_walls", false);
    declare_parameter<bool>("show_scene", true);
    declare_parameter<int>("h_samples", 360);      // jumlah sinar horizontal
    declare_parameter<int>("v_samples", 16);       // jumlah layer vertikal
    declare_parameter<double>("min_range", 0.15);
    declare_parameter<double>("max_range", 8.0);
    declare_parameter<double>("min_pitch_deg", -15.0);
    declare_parameter<double>("max_pitch_deg", 15.0);

    frame_id_ = get_parameter("frame_id").as_string();
    world_frame_ = get_parameter("world_frame").as_string();
    moving_ = get_parameter("moving_obstacle").as_bool();
    include_walls_ = get_parameter("include_walls").as_bool();
    show_scene_ = get_parameter("show_scene").as_bool();
    h_samples_ = std::max(36, static_cast<int>(get_parameter("h_samples").as_int()));
    v_samples_ = std::max(1, static_cast<int>(get_parameter("v_samples").as_int()));
    min_range_ = get_parameter("min_range").as_double();
    max_range_ = get_parameter("max_range").as_double();
    min_pitch_ = get_parameter("min_pitch_deg").as_double() * M_PI / 180.0;
    max_pitch_ = get_parameter("max_pitch_deg").as_double() * M_PI / 180.0;

    double rate_hz = get_parameter("rate_hz").as_double();
    if (rate_hz <= 0.0) {
      rate_hz = 10.0;
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(
      *tf_buffer_,
      tf2_ros::TransformListener::RequiredInterfaces(
        get_node_base_interface(),
        get_node_logging_interface(),
        get_node_parameters_interface(),
        get_node_topics_interface()));

    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "points", rclcpp::SensorDataQoS());
    scene_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "scene", rclcpp::QoS(1));

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_hz),
      [this]() {publish_cloud();});

    start_ = now();
    RCLCPP_INFO(
      get_logger(),
      "LIDAR raycast siap (%d x %d sinar, frame=%s, world=%s)",
      h_samples_, v_samples_, frame_id_.c_str(), world_frame_.c_str());
  }

private:
  std::vector<Cylinder> build_obstacles(double t_sec) const
  {
    std::vector<Cylinder> obs;
    obs.push_back({-1.6, 1.3, 0.30, 0.0, 0.8});
    obs.push_back({1.6, -1.2, 0.25, 0.0, 0.6});

    // Orbit 0.5 m supaya tidak pernah masuk dead-zone sensor (< min_range)
    // saat robot (radius 1.0 m) bergerak mendekat.
    double mx = 0.5;
    double my = 0.0;
    if (moving_) {
      mx = 0.5 * std::cos(0.35 * t_sec);
      my = 0.5 * std::sin(0.35 * t_sec);
    }
    obs.push_back({mx, my, 0.28, 0.0, 1.0});
    return obs;
  }

  // Interseksi sinar dengan silinder vertikal tertutup (sisi + tutup atas).
  // Mengembalikan jarak t terdekat (> min_range) atau -1 jika tidak kena.
  double hit_cylinder(
    const Vec3 & origin, const Vec3 & dir, const Cylinder & c) const
  {
    double best = -1.0;

    // Sisi silinder: (ox+dx*t - cx)^2 + (oy+dy*t - cy)^2 = r^2
    const double ox = origin.x - c.cx;
    const double oy = origin.y - c.cy;
    const double a = dir.x * dir.x + dir.y * dir.y;
    const double b = 2.0 * (ox * dir.x + oy * dir.y);
    const double cc = ox * ox + oy * oy - c.radius * c.radius;

    if (std::abs(a) > 1e-9) {
      const double disc = b * b - 4.0 * a * cc;
      if (disc >= 0.0) {
        const double sqrt_disc = std::sqrt(disc);
        const double t1 = (-b - sqrt_disc) / (2.0 * a);
        const double t2 = (-b + sqrt_disc) / (2.0 * a);
        for (double t : {t1, t2}) {
          if (t < min_range_) {
            continue;
          }
          const double z = origin.z + dir.z * t;
          if (z >= c.min_z && z <= c.max_z) {
            if (best < 0.0 || t < best) {
              best = t;
            }
          }
        }
      }
    }

    // Tutup atas (cakram) — LIDAR bisa melihat permukaan atas dari atas.
    if (std::abs(dir.z) > 1e-9) {
      const double t = (c.max_z - origin.z) / dir.z;
      if (t >= min_range_ && (best < 0.0 || t < best)) {
        const double x = origin.x + dir.x * t - c.cx;
        const double y = origin.y + dir.y * t - c.cy;
        if (x * x + y * y <= c.radius * c.radius) {
          best = t;
        }
      }
    }

    return best;
  }

  // Hitung jarak terdekat sepanjang sinar (di world). -1 = tidak ada hit.
  double cast_ray(
    const Vec3 & origin, const Vec3 & dir,
    const std::vector<Cylinder> & obstacles) const
  {
    double best = -1.0;

    // Lantai z = 0
    if (std::abs(dir.z) > 1e-9) {
      const double t = (0.0 - origin.z) / dir.z;
      if (t >= min_range_ && t <= max_range_) {
        const double x = origin.x + dir.x * t;
        const double y = origin.y + dir.y * t;
        if (x >= -3.2 && x <= 3.2 && y >= -3.2 && y <= 3.2) {
          best = t;
        }
      }
    }

    // Dinding (4 bidang) sampai tinggi 1.6 m — opsional, karena dinding juga
    // akan terdeteksi sebagai "obstacle" dan membuat demo ramai.
    auto consider_plane = [&](double t, double x, double y, double z) {
      if (t < min_range_ || t > max_range_) return;
      if (z < 0.0 || z > 1.6) return;
      if (x < -3.2 || x > 3.2 || y < -3.2 || y > 3.2) return;
      if (best < 0.0 || t < best) best = t;
    };
    if (include_walls_ && std::abs(dir.x) > 1e-9) {
      for (double wall_x : {-3.0, 3.0}) {
        const double t = (wall_x - origin.x) / dir.x;
        consider_plane(t, wall_x, origin.y + dir.y * t, origin.z + dir.z * t);
      }
    }
    if (include_walls_ && std::abs(dir.y) > 1e-9) {
      for (double wall_y : {-3.0, 3.0}) {
        const double t = (wall_y - origin.y) / dir.y;
        consider_plane(t, origin.x + dir.x * t, wall_y, origin.z + dir.z * t);
      }
    }

    // Obstacle silinder
    for (const auto & c : obstacles) {
      const double t = hit_cylinder(origin, dir, c);
      if (t > 0.0 && t <= max_range_ && (best < 0.0 || t < best)) {
        best = t;
      }
    }

    return best;
  }

  void publish_cloud()
  {
    // Ambil pose sensor (laser_frame) di world.
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(
        world_frame_, frame_id_, tf2::TimePointZero, tf2::durationFromSec(0.1));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "TF %s -> %s belum siap: %s", world_frame_.c_str(), frame_id_.c_str(), e.what());
      return;
    }

    const Vec3 origin{tf.transform.translation.x, tf.transform.translation.y,
      tf.transform.translation.z};
    const auto & q = tf.transform.rotation;
    // Pakai waktu TF yang benar-benar dipakai untuk raycast. Kalau cloud
    // di-stamp "now()", stamp-nya bisa beberapa milidetik di DEPAN TF,
    // sehingga lookup di node lain (dan RViz) gagal/berkedip.
    const rclcpp::Time scan_stamp(tf.header.stamp);
    const double t_sec = (scan_stamp - start_).seconds();
    const auto obstacles = build_obstacles(t_sec);

    // Tampilkan benda SOLID-nya (ground truth) sebagai silinder transparan.
    // Ini bukan data LIDAR — ini hanya referensi visual supaya jelas bahwa
    // tabungnya diam, dan titik-titik laser menempel di permukaannya.
    if (show_scene_) {
      visualization_msgs::msg::MarkerArray scene;
      for (size_t i = 0; i < obstacles.size(); ++i) {
        const auto & c = obstacles[i];
        visualization_msgs::msg::Marker m;
        m.header.stamp = scan_stamp;
        m.header.frame_id = world_frame_;
        m.ns = "scene";
        m.id = static_cast<int>(i);
        m.type = visualization_msgs::msg::Marker::CYLINDER;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.position.x = c.cx;
        m.pose.position.y = c.cy;
        m.pose.position.z = (c.min_z + c.max_z) / 2.0;
        m.pose.orientation.w = 1.0;
        m.scale.x = 2.0 * c.radius;
        m.scale.y = 2.0 * c.radius;
        m.scale.z = c.max_z - c.min_z;
        m.color.r = 0.75f;
        m.color.g = 0.78f;
        m.color.b = 0.85f;
        m.color.a = 0.35f;
        m.lifetime = rclcpp::Duration::from_seconds(0.3);
        scene.markers.push_back(m);
      }
      scene_publisher_->publish(scene);
    }

    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.points.reserve(static_cast<size_t>(h_samples_ * v_samples_));

    for (int v = 0; v < v_samples_; ++v) {
      const double pitch = min_pitch_ +
        (max_pitch_ - min_pitch_) * (v_samples_ == 1 ? 0.5 : static_cast<double>(v) / (v_samples_ - 1));
      const double cos_pitch = std::cos(pitch);
      const double sin_pitch = std::sin(pitch);

      for (int h = 0; h < h_samples_; ++h) {
        const double yaw = -M_PI + 2.0 * M_PI * static_cast<double>(h) / static_cast<double>(h_samples_);

        // Arah sinar di frame sensor.
        const Vec3 dir_l{
          cos_pitch * std::cos(yaw),
          cos_pitch * std::sin(yaw),
          sin_pitch
        };

        // Putar arah ke frame world, lalu raycast di world.
        const Vec3 dir_w = rotate(q, dir_l);
        double t = cast_ray(origin, dir_w, obstacles);
        if (t < 0.0) {
          continue;
        }

        // Noise jarak kecil (seperti sensor asli).
        t += range_noise_(rng_);
        if (t < min_range_ || t > max_range_) {
          continue;
        }

        pcl::PointXYZ p;
        p.x = static_cast<float>(dir_l.x * t);
        p.y = static_cast<float>(dir_l.y * t);
        p.z = static_cast<float>(dir_l.z * t);
        cloud.points.push_back(p);
      }
    }

    cloud.width = static_cast<uint32_t>(cloud.points.size());
    cloud.height = 1;
    cloud.is_dense = true;

    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(cloud, msg);
    msg.header.stamp = scan_stamp;
    msg.header.frame_id = frame_id_;   // data di frame sensor, seperti LIDAR asli
    publisher_->publish(msg);
  }

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr scene_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Time start_;

  std::string frame_id_ = "laser_frame";
  std::string world_frame_ = "world";
  bool moving_ = false;
  bool include_walls_ = false;
  bool show_scene_ = true;
  int h_samples_ = 360;
  int v_samples_ = 16;
  double min_range_ = 0.15;
  double max_range_ = 8.0;
  double min_pitch_ = -15.0 * M_PI / 180.0;
  double max_pitch_ = 15.0 * M_PI / 180.0;

  std::mt19937 rng_{42};
  std::normal_distribution<double> range_noise_{0.0, 0.01};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointCloudPublisher>());
  rclcpp::shutdown();
  return 0;
}
