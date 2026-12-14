#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <utility>
#include <vector>

#include "pcl/filters/extract_indices.h"
#include "pcl/filters/passthrough.h"
#include "pcl/filters/voxel_grid.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl/sample_consensus/method_types.h"
#include "pcl/sample_consensus/model_types.h"
#include "pcl/search/kdtree.h"
#include "pcl/segmentation/extract_clusters.h"
#include "pcl/segmentation/sac_segmentation.h"
#include "pcl_conversions/pcl_conversions.h"

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/node_interfaces/node_interfaces.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/header.hpp"
#include "tf2/time.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

// Pipeline point cloud ala LIDAR:
//
//   /points (PointCloud2, frame sensor)
//        │  tf2_sensor_msgs  -> transform ke frame kerja (base_link)
//        │  VoxelGrid        -> perkecil jumlah titik
//        │  PassThrough z    -> buang titik di luar jangkauan
//        │  RANSAC plane     -> buang lantai
//        │  Euclidean cluster-> kelompokkan obstacle
//        ▼
//   /points_filtered (PointXYZRGB, warna per cluster)
//   /obstacles       (MarkerArray kotak pembatas)
class PointCloudFilter : public rclcpp::Node
{
private:
  // Satu "track" = satu objek yang diikuti antar frame.
  // Id & warna menempel pada objek, bukan pada urutan cluster.
  struct Track
  {
    int id;
    double wx;   // posisi mentah/fit di frame tracking (world) — untuk matching
    double wy;
    double cx;   // posisi halus (world) — untuk marker
    double cy;
    float sx;
    float sy;
    float sz;
    int missed = 0;
  };

  // Kotak pembatas (AABB) hasil satu frame, dipakai untuk menggambar marker.
  struct Box
  {
    int id;
    double cx;
    double cy;
    double cz;
    float sx;
    float sy;
    float sz;
  };

public:
  PointCloudFilter()
  : Node("pointcloud_filter")
  {
    declare_parameter<std::string>("target_frame", "base_link");
    declare_parameter<double>("voxel_size", 0.05);
    declare_parameter<double>("z_min", -0.20);
    declare_parameter<double>("z_max", 2.0);
    declare_parameter<double>("ground_threshold", 0.02);
    declare_parameter<double>("cluster_tolerance", 0.15);
    declare_parameter<int>("cluster_min_size", 8);
    declare_parameter<int>("cluster_max_size", 2500);
    declare_parameter<bool>("show_boxes", true);
    declare_parameter<double>("track_max_dist", 0.6);
    declare_parameter<int>("max_missed_frames", 50);
    declare_parameter<std::string>("track_frame", "world");

    target_frame_ = get_parameter("target_frame").as_string();
    voxel_size_ = get_parameter("voxel_size").as_double();
    z_min_ = get_parameter("z_min").as_double();
    z_max_ = get_parameter("z_max").as_double();
    ground_threshold_ = get_parameter("ground_threshold").as_double();
    cluster_tolerance_ = get_parameter("cluster_tolerance").as_double();
    cluster_min_size_ = get_parameter("cluster_min_size").as_int();
    cluster_max_size_ = get_parameter("cluster_max_size").as_int();
    show_boxes_ = get_parameter("show_boxes").as_bool();
    track_max_dist_ = get_parameter("track_max_dist").as_double();
    max_missed_frames_ = get_parameter("max_missed_frames").as_int();
    track_frame_ = get_parameter("track_frame").as_string();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(
      *tf_buffer_,
      tf2_ros::TransformListener::RequiredInterfaces(
        get_node_base_interface(),
        get_node_logging_interface(),
        get_node_parameters_interface(),
        get_node_topics_interface()));

    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "points_filtered", rclcpp::SensorDataQoS());
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "obstacles", rclcpp::SensorDataQoS());

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "points", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        process(msg);
      });

    RCLCPP_INFO(
      get_logger(), "filter siap: menunggu /points, target frame = %s",
      target_frame_.c_str());
  }

private:
  void process(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    sensor_msgs::msg::PointCloud2::SharedPtr input = msg;

    // Transform cloud ke frame kerja sebelum diolah.
    if (msg->header.frame_id != target_frame_) {
      try {
        // Pakai stamp cloud, bukan "terbaru". Kalau robot bergerak dan node
        // sempat mengantre (mis. CPU penuh karena RViz), transform "terbaru"
        // membuat cloud tampak berputar sehingga tracking id kacau.
        geometry_msgs::msg::TransformStamped tf;
        try {
          tf = tf_buffer_->lookupTransform(
            target_frame_, msg->header.frame_id,
            msg->header.stamp, tf2::durationFromSec(0.1));
        } catch (const tf2::TransformException &) {
          // TF untuk stamp itu belum ada: pakai yang terbaru sebagai fallback.
          tf = tf_buffer_->lookupTransform(
            target_frame_, msg->header.frame_id,
            tf2::TimePointZero, tf2::durationFromSec(0.1));
        }

        auto transformed = std::make_shared<sensor_msgs::msg::PointCloud2>();
        tf2::doTransform(*msg, *transformed, tf);
        // doTransform menimpa header dengan header transform. Pakai stamp TF
        // yang benar-benar dipakai: kalau cloud lebih baru dari TF, memaksa
        // stamp cloud membuat lookup berikutnya "extrapolation into future".
        transformed->header.stamp = tf.header.stamp;
        transformed->header.frame_id = target_frame_;
        input = transformed;
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "TF %s -> %s belum tersedia: %s",
          msg->header.frame_id.c_str(), target_frame_.c_str(), e.what());
        return;
      }
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr raw(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*input, *raw);
    if (raw->size() < 10) {
      return;
    }

    // 1) VoxelGrid: turunkan kepadatan
    pcl::PointCloud<pcl::PointXYZ>::Ptr down(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(raw);
    voxel.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
    voxel.filter(*down);

    // 2) PassThrough: batasi ketinggian
    pcl::PointCloud<pcl::PointXYZ>::Ptr cropped(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(down);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(z_min_, z_max_);
    pass.filter(*cropped);
    if (cropped->size() < 10) {
      publish_empty(input->header);
      return;
    }

    // 3) RANSAC: cari bidang lantai, lalu buang
    pcl::SACSegmentation<pcl::PointXYZ> sac;
    sac.setOptimizeCoefficients(true);
    sac.setModelType(pcl::SACMODEL_PLANE);
    sac.setMethodType(pcl::SAC_RANSAC);
    sac.setDistanceThreshold(ground_threshold_);
    sac.setInputCloud(cropped);

    pcl::ModelCoefficients::Ptr coeff(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    sac.segment(*inliers, *coeff);

    pcl::PointCloud<pcl::PointXYZ>::Ptr obstacles(new pcl::PointCloud<pcl::PointXYZ>);
    bool floor_removed = false;

    if (inliers->indices.size() > 10 && std::abs(coeff->values[2]) > 0.8) {
      // Bidang horizontal belum tentu lantai: cincin atas tabung juga horizontal!
      // Jadi wajib dicek tingginya dulu.
      double mean_z = 0.0;
      for (int idx : inliers->indices) {
        mean_z += cropped->points[static_cast<size_t>(idx)].z;
      }
      mean_z /= static_cast<double>(inliers->indices.size());

      // base_link ada di lantai (z=0). Ambangnya kecil supaya scan 2D
      // (satu bidang di ketinggian sensor ~0.11 m) TIDAK dianggap lantai.
      if (std::abs(mean_z) < 0.08) {
        pcl::ExtractIndices<pcl::PointXYZ> extract;
        extract.setInputCloud(cropped);
        extract.setIndices(inliers);
        extract.setNegative(true);
        extract.filter(*obstacles);
        floor_removed = true;
      } else {
        RCLCPP_DEBUG(
          get_logger(),
          "bidang horizontal di z=%.2f bukan lantai, tidak dibuang", mean_z);
      }
    }

    if (!floor_removed) {
      // Bukan lantai (atau RANSAC menemukan dinding) -> buang hanya z rendah.
      pcl::PassThrough<pcl::PointXYZ> fallback;
      fallback.setInputCloud(cropped);
      fallback.setFilterFieldName("z");
      fallback.setFilterLimits(0.05, z_max_);
      fallback.filter(*obstacles);
    }

    // 4) Euclidean clustering
    std::vector<pcl::PointIndices> clusters;
    if (obstacles->size() >= static_cast<size_t>(cluster_min_size_)) {
      pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(
        new pcl::search::KdTree<pcl::PointXYZ>);
      tree->setInputCloud(obstacles);

      pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
      ec.setClusterTolerance(cluster_tolerance_);
      ec.setMinClusterSize(cluster_min_size_);
      ec.setMaxClusterSize(cluster_max_size_);
      ec.setSearchMethod(tree);
      ec.setInputCloud(obstacles);
      ec.extract(clusters);
    }

    std::vector<Box> boxes;
    const std::vector<int> ids = assign_tracks(*obstacles, clusters, boxes, input->header.stamp);

    publish_colored(input->header, *obstacles, clusters, ids);
    publish_markers(input->header, boxes);

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "titik mentah: %zu | setelah filter: %zu | cluster: %zu",
      raw->size(), obstacles->size(), clusters.size());
  }

  void publish_empty(const std_msgs::msg::Header & header)
  {
    sensor_msgs::msg::PointCloud2 empty;
    empty.header = header;
    cloud_pub_->publish(empty);

    visualization_msgs::msg::MarkerArray markers;
    for (const auto & t : tracks_) {
      visualization_msgs::msg::Marker del;
      del.header = header;
      del.ns = "obstacles";
      del.id = t.id;
      del.action = visualization_msgs::msg::Marker::DELETE;
      markers.markers.push_back(del);

      visualization_msgs::msg::Marker del_text = del;
      del_text.ns = "labels";
      markers.markers.push_back(del_text);
    }
    tracks_.clear();
    if (!markers.markers.empty()) {
      marker_pub_->publish(markers);
    }
  }

  static float smooth(float old_value, float new_value)
  {
    // EMA: kurangi "denyut" ukuran kotak akibat kuantisasi VoxelGrid.
    return 0.65f * old_value + 0.35f * new_value;
  }

  // Fit lingkaran (metode Kasa) ke titik-titik 2D sebuah cluster.
  //
  // Kenapa perlu? LIDAR hanya melihat sisi objek yang menghadap sensor.
  // Centroid dari "setengah tabung" yang terlihat selalu tertarik ke arah
  // sensor (~25 cm untuk tabung r=30 cm), sehingga kotak tampak mengorbit
  // padahal objeknya diam. Fit lingkaran memulihkan pusat objek sebenarnya.
  static bool fit_circle(
    const std::vector<std::pair<double, double>> & pts,
    double & cx, double & cy, double & radius, double & rms)
  {
    const size_t n = pts.size();
    // LIDAR 2D hanya memberi satu baris titik per objek (bisa < 20 titik),
    // jadi ambangnya kecil. Untuk 3D jumlah titiknya jauh lebih banyak.
    if (n < 8) {
      return false;
    }

    double mx = 0.0, my = 0.0;
    for (const auto & p : pts) {
      mx += p.first;
      my += p.second;
    }
    mx /= static_cast<double>(n);
    my /= static_cast<double>(n);

    // x^2 + y^2 = A*x + B*y + C  (least squares, koordinat digeser ke centroid)
    double sxx = 0, syy = 0, sxy = 0, sx = 0, sy = 0;
    double sxz = 0, syz = 0, sz = 0;
    for (const auto & p : pts) {
      const double x = p.first - mx;
      const double y = p.second - my;
      const double z = x * x + y * y;
      sxx += x * x;
      syy += y * y;
      sxy += x * y;
      sx += x;
      sy += y;
      sxz += x * z;
      syz += y * z;
      sz += z;
    }

    const double det =
      sxx * (syy * n - sy * sy) - sxy * (sxy * n - sy * sx) + sx * (sxy * sy - syy * sx);
    if (std::abs(det) < 1e-12) {
      return false;
    }

    const double A =
      (sxz * (syy * n - sy * sy) - sxy * (syz * n - sy * sz) + sx * (syz * sy - syy * sz)) / det;
    const double B =
      (sxx * (syz * n - sy * sz) - sxz * (sxy * n - sy * sx) + sx * (sxy * sz - syz * sx)) / det;
    const double C =
      (sxx * (syy * sz - syz * sy) - sxy * (sxy * sz - syz * sx) + sxz * (sxy * sy - syy * sx)) / det;

    const double r2 = C + A * A / 4.0 + B * B / 4.0;
    if (!std::isfinite(r2) || r2 <= 0.0) {
      return false;
    }

    cx = mx + A / 2.0;
    cy = my + B / 2.0;
    radius = std::sqrt(r2);

    double se = 0.0;
    for (const auto & p : pts) {
      const double d = std::hypot(p.first - cx, p.second - cy) - radius;
      se += d * d;
    }
    rms = std::sqrt(se / static_cast<double>(n));
    return std::isfinite(cx) && std::isfinite(cy) && std::isfinite(rms);
  }

  // Cocokkan cluster ke track lama berdasarkan jarak centroid.
  // Tujuannya: id & warna menempel pada OBJEK, bukan pada urutan cluster.
  std::vector<int> assign_tracks(
    const pcl::PointCloud<pcl::PointXYZ> & points,
    const std::vector<pcl::PointIndices> & clusters,
    std::vector<Box> & boxes,
    const builtin_interfaces::msg::Time & stamp)
  {
    boxes.clear();

    // Tracking dilakukan di frame tetap (world), bukan di base_link.
    // Kalau robot berputar, objek diam di world tidak ikut "bergerak".
    // Transform diambil pada stamp cloud yang sama dengan yang dipakai untuk
    // mengubah cloud ke base_link, jadi koordinat world-nya konsisten.
    bool have_track_tf = false;
    geometry_msgs::msg::TransformStamped track_tf;
    if (track_frame_ != target_frame_) {
      try {
        track_tf = tf_buffer_->lookupTransform(
          track_frame_, target_frame_, stamp, tf2::durationFromSec(0.05));
        have_track_tf = true;
      } catch (const tf2::TransformException &) {
        // Fallback: kalau stamp cloud sedikit di depan TF, pakai yang terbaru.
        try {
          track_tf = tf_buffer_->lookupTransform(
            track_frame_, target_frame_, tf2::TimePointZero, tf2::durationFromSec(0.05));
          have_track_tf = true;
        } catch (const tf2::TransformException & e) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "TF %s -> %s untuk tracking gagal: %s",
            target_frame_.c_str(), track_frame_.c_str(), e.what());
        }
      }
    }

    auto transform_xyz = [&](double x, double y, double z,
                             double & wx, double & wy, double & wz) {
        if (!have_track_tf) {
          wx = x;
          wy = y;
          wz = z;
          return;
        }
        const auto & q = track_tf.transform.rotation;
        const double qx = q.x, qy = q.y, qz = q.z, qw = q.w;
        const double tx = 2.0 * (qy * z - qz * y);
        const double ty = 2.0 * (qz * x - qx * z);
        const double tz = 2.0 * (qx * y - qy * x);
        wx = x + qw * tx + (qy * tz - qz * ty) + track_tf.transform.translation.x;
        wy = y + qw * ty + (qz * tx - qx * tz) + track_tf.transform.translation.y;
        wz = z + qw * tz + (qx * ty - qy * tx) + track_tf.transform.translation.z;
      };

    // Marker dipublish di world supaya kotak tidak ikut berputar saat robot
    // berbelok. Kalau TF belum ada, fallback ke frame kerja (base_link).
    boxes_in_world_ = have_track_tf;

    std::vector<bool> used(tracks_.size(), false);
    std::vector<int> ids(clusters.size(), -1);
    std::vector<Track> fresh;

    for (size_t c = 0; c < clusters.size(); ++c) {
      float min_x = 1e9f, min_y = 1e9f, min_z = 1e9f;
      float max_x = -1e9f, max_y = -1e9f, max_z = -1e9f;
      double sum_x = 0.0, sum_y = 0.0;
      for (int idx : clusters[c].indices) {
        const auto & p = points[idx];
        min_x = std::min(min_x, p.x);
        min_y = std::min(min_y, p.y);
        min_z = std::min(min_z, p.z);
        max_x = std::max(max_x, p.x);
        max_y = std::max(max_y, p.y);
        max_z = std::max(max_z, p.z);
        sum_x += p.x;
        sum_y += p.y;
      }
      const double n = static_cast<double>(clusters[c].indices.size());
      const double cx = sum_x / n;
      const double cy = sum_y / n;
      const double cz = (min_z + max_z) / 2.0;

      float sx = (max_x - min_x) + 0.05f;
      float sy = (max_y - min_y) + 0.05f;
      const float sz = (max_z - min_z) + 0.05f;

      // Pusat default: bbox cluster di world.
      double wx = 0.0, wy = 0.0, wz = 0.0;
      transform_xyz(cx, cy, cz, wx, wy, wz);

      // Untuk cluster kecil/kompak (tabung, tiang) pakai fit lingkaran.
      // Dinding/objek panjang otomatis ditolak oleh gate di bawah.
      const bool compact = std::max(sx, sy) < 1.5f;
      if (compact && have_track_tf) {
        std::vector<std::pair<double, double>> pts_world;
        pts_world.reserve(clusters[c].indices.size());
        for (int idx : clusters[c].indices) {
          const auto & p = points[idx];
          // Buang titik tutup atas: titik itu ada DI DALAM lingkaran dan
          // bisa menarik hasil fit ke arah yang salah. Khusus 2D (semua titik
          // satu bidang) jangan dibuang, karena semua titik ada di "atas".
          if (max_z - min_z > 0.1f && p.z > max_z - 0.03f) {
            continue;
          }
          double px = 0.0, py = 0.0, pz = 0.0;
          transform_xyz(p.x, p.y, p.z, px, py, pz);
          pts_world.emplace_back(px, py);
        }

        double fx = 0.0, fy = 0.0, fr = 0.0, frms = 0.0;
        if (fit_circle(pts_world, fx, fy, fr, frms) &&
          fr > 0.04 && fr < 1.0 && frms < 0.05 &&
          std::hypot(fx - wx, fy - wy) < 0.8)
        {
          wx = fx;
          wy = fy;
          // Tabung: lebar = dalam = diameter hasil fit.
          sx = sy = static_cast<float>(2.0 * fr) + 0.02f;
        }
      }

      int best = -1;
      double best_dist = track_max_dist_;
      for (size_t t = 0; t < tracks_.size(); ++t) {
        if (used[t]) {
          continue;
        }
        const double d = std::hypot(tracks_[t].wx - wx, tracks_[t].wy - wy);
        if (d < best_dist) {
          best_dist = d;
          best = static_cast<int>(t);
        }
      }

      // EMA posisi: getaran kecil antar frame tidak ikut tampil.
      constexpr double alpha = 0.5;
      Box box;
      box.cz = wz;

      if (best >= 0) {
        used[best] = true;
        box.id = tracks_[best].id;
        box.cx = (1.0 - alpha) * tracks_[best].cx + alpha * wx;
        box.cy = (1.0 - alpha) * tracks_[best].cy + alpha * wy;
        box.sx = smooth(tracks_[best].sx, sx);
        box.sy = smooth(tracks_[best].sy, sy);
        box.sz = smooth(tracks_[best].sz, sz);

        tracks_[best].wx = wx;
        tracks_[best].wy = wy;
        tracks_[best].cx = box.cx;
        tracks_[best].cy = box.cy;
        tracks_[best].sx = box.sx;
        tracks_[best].sy = box.sy;
        tracks_[best].sz = box.sz;
      } else {
        // Pakai id terkecil yang belum terpakai supaya penomoran rapi (0,1,2,...).
        int candidate = 0;
        auto id_taken = [&](int candidate_id) {
            for (const auto & tr : tracks_) {
              if (tr.id == candidate_id) {return true;}
            }
            for (const auto & tr : fresh) {
              if (tr.id == candidate_id) {return true;}
            }
            return false;
          };
        while (id_taken(candidate)) {
          ++candidate;
        }
        box.id = candidate;
        box.cx = wx;
        box.cy = wy;
        box.sx = sx;
        box.sy = sy;
        box.sz = sz;
        fresh.push_back(Track{box.id, wx, wy, box.cx, box.cy, box.sx, box.sy, box.sz, 0});
      }

      ids[c] = box.id;
      boxes.push_back(box);
    }

    // Track yang tidak cocok: beri toleransi beberapa frame dulu.
    // Ini meniru occlusion sesaat — objek yang tertutup 1-2 frame tidak
    // langsung kehilangan id (dan warnanya tidak berubah).
    for (size_t t = tracks_.size(); t-- > 0;) {
      if (used[t]) {
        tracks_[t].missed = 0;
        continue;
      }
      tracks_[t].missed++;
      if (tracks_[t].missed > max_missed_frames_) {
        stale_ids_.push_back(tracks_[t].id);
        tracks_.erase(tracks_.begin() + static_cast<long>(t));
      }
    }

    for (const auto & t : fresh) {
      tracks_.push_back(t);
    }

    return ids;
  }

  void publish_colored(
    const std_msgs::msg::Header & header,
    const pcl::PointCloud<pcl::PointXYZ> & points,
    const std::vector<pcl::PointIndices> & clusters,
    const std::vector<int> & ids)
  {
    pcl::PointCloud<pcl::PointXYZRGB> colored;
    colored.header.frame_id = header.frame_id;

    for (size_t c = 0; c < clusters.size(); ++c) {
      const auto color = cluster_color(static_cast<size_t>(ids[c]));
      for (int idx : clusters[c].indices) {
        pcl::PointXYZRGB p;
        p.x = points[idx].x;
        p.y = points[idx].y;
        p.z = points[idx].z;
        p.r = color[0];
        p.g = color[1];
        p.b = color[2];
        colored.push_back(p);
      }
    }

    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(colored, msg);
    msg.header = header;
    cloud_pub_->publish(msg);
  }

  static void set_box_edges(visualization_msgs::msg::Marker & m,
                            const geometry_msgs::msg::Point & c,
                            float sx, float sy, float sz)
  {
    const double hx = sx / 2.0;
    const double hy = sy / 2.0;
    const double hz = sz / 2.0;
    const double xs[2] = {c.x - hx, c.x + hx};
    const double ys[2] = {c.y - hy, c.y + hy};
    const double zs[2] = {c.z - hz, c.z + hz};

    auto add = [&m](double x1, double y1, double z1, double x2, double y2, double z2) {
      geometry_msgs::msg::Point a;
      a.x = x1; a.y = y1; a.z = z1;
      geometry_msgs::msg::Point b;
      b.x = x2; b.y = y2; b.z = z2;
      m.points.push_back(a);
      m.points.push_back(b);
    };

    for (int i = 0; i < 2; ++i) {
      for (int j = 0; j < 2; ++j) {
        add(xs[i], ys[j], zs[0], xs[i], ys[j], zs[1]);
      }
    }
    for (int i = 0; i < 2; ++i) {
      for (int j = 0; j < 2; ++j) {
        add(xs[i], ys[0], zs[j], xs[i], ys[1], zs[j]);
      }
    }
    for (int i = 0; i < 2; ++i) {
      for (int j = 0; j < 2; ++j) {
        add(xs[0], ys[i], zs[j], xs[1], ys[i], zs[j]);
      }
    }
  }

  void publish_markers(
    const std_msgs::msg::Header & header,
    const std::vector<Box> & boxes)
  {
    if (!show_boxes_) {
      return;
    }

    visualization_msgs::msg::MarkerArray markers;

    // Box dihitung di frame world (kalau TF tersedia), jadi tetap tegak dan
    // tidak ikut berputar ketika robot berbelok.
    std_msgs::msg::Header marker_header = header;
    if (boxes_in_world_) {
      marker_header.frame_id = track_frame_;
    }

    // Hapus hanya track yang benar-benar hilang (bukan DELETEALL tiap frame).
    for (int id : stale_ids_) {
      visualization_msgs::msg::Marker del;
      del.header = marker_header;
      del.ns = "obstacles";
      del.id = id;
      del.action = visualization_msgs::msg::Marker::DELETE;
      markers.markers.push_back(del);

      visualization_msgs::msg::Marker del_text = del;
      del_text.ns = "labels";
      markers.markers.push_back(del_text);
    }
    stale_ids_.clear();

    for (const auto & b : boxes) {
      const auto color = cluster_color(static_cast<size_t>(b.id));

      // Kotak digambar sebagai rangka kawat: jelas ini ANOTASI, bukan benda.
      visualization_msgs::msg::Marker box;
      box.header = marker_header;
      box.ns = "obstacles";
      box.id = b.id;
      box.type = visualization_msgs::msg::Marker::LINE_LIST;
      box.action = visualization_msgs::msg::Marker::ADD;
      box.pose.orientation.w = 1.0;
      box.scale.x = 0.012f;
      box.color.r = color[0] / 255.0f;
      box.color.g = color[1] / 255.0f;
      box.color.b = color[2] / 255.0f;
      box.color.a = 1.0f;
      // lifetime 0 = tidak kedaluwarsa; kita hapus manual via DELETE.
      box.lifetime.sec = 0;
      box.lifetime.nanosec = 0;

      geometry_msgs::msg::Point center;
      center.x = b.cx;
      center.y = b.cy;
      center.z = b.cz;
      set_box_edges(box, center, b.sx, b.sy, b.sz);
      markers.markers.push_back(box);

      // Label id di atas kotak (bukti id tidak berpindah-pindah).
      visualization_msgs::msg::Marker label;
      label.header = marker_header;
      label.ns = "labels";
      label.id = b.id;
      label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      label.action = visualization_msgs::msg::Marker::ADD;
      label.pose.position.x = center.x;
      label.pose.position.y = center.y;
      label.pose.position.z = center.z + b.sz / 2.0f + 0.12f;
      label.pose.orientation.w = 1.0;
      label.scale.z = 0.14f;
      label.color.r = color[0] / 255.0f;
      label.color.g = color[1] / 255.0f;
      label.color.b = color[2] / 255.0f;
      label.color.a = 1.0f;
      label.text = "#" + std::to_string(b.id);
      label.lifetime.sec = 0;
      label.lifetime.nanosec = 0;
      markers.markers.push_back(label);
    }

    if (!markers.markers.empty()) {
      marker_pub_->publish(markers);
    }
  }

  static std::array<uint8_t, 3> cluster_color(size_t index)
  {
    static const std::array<std::array<uint8_t, 3>, 6> palette{{
      {{255, 80, 80}},
      {{80, 200, 120}},
      {{80, 140, 255}},
      {{255, 200, 60}},
      {{200, 90, 255}},
      {{60, 220, 220}},
    }};
    return palette[index % palette.size()];
  }

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::vector<Track> tracks_;
  std::vector<int> stale_ids_;

  std::string target_frame_ = "base_link";
  double voxel_size_ = 0.05;
  double z_min_ = -0.20;
  double z_max_ = 2.0;
  double ground_threshold_ = 0.02;
  double cluster_tolerance_ = 0.15;
  int cluster_min_size_ = 8;
  int cluster_max_size_ = 2500;
  bool show_boxes_ = true;
  bool boxes_in_world_ = false;
  double track_max_dist_ = 0.6;
  int max_missed_frames_ = 50;
  std::string track_frame_ = "world";
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointCloudFilter>());
  rclcpp::shutdown();
  return 0;
}
