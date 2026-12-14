#ifndef QOS_UTILS_HPP_
#define QOS_UTILS_HPP_

#include <algorithm>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"

// Membuat QoS profile dari parameter string supaya bisa dicoba lewat CLI/launch.
inline rclcpp::QoS make_qos(
  const std::string & reliability,
  const std::string & durability,
  const std::string & history,
  int depth)
{
  rclcpp::QoS qos = (history == "keep_all") ?
    rclcpp::QoS(rclcpp::KeepAll()) :
    rclcpp::QoS(rclcpp::KeepLast(std::max(1, depth)));

  if (reliability == "reliable") {
    qos.reliable();
  } else if (reliability == "best_effort") {
    qos.best_effort();
  } else {
    throw std::invalid_argument(
            "reliability harus 'reliable' atau 'best_effort'");
  }

  if (durability == "transient_local") {
    qos.transient_local();
  } else if (durability == "volatile") {
    qos.durability_volatile();
  } else {
    throw std::invalid_argument(
            "durability harus 'volatile' atau 'transient_local'");
  }

  if (history != "keep_last" && history != "keep_all") {
    throw std::invalid_argument(
            "history harus 'keep_last' atau 'keep_all'");
  }

  return qos;
}

inline std::string qos_summary(
  const std::string & reliability,
  const std::string & durability,
  const std::string & history,
  int depth)
{
  return "reliability=" + reliability +
         ", durability=" + durability +
         ", history=" + history +
         ", depth=" + std::to_string(depth);
}

#endif  // QOS_UTILS_HPP_
