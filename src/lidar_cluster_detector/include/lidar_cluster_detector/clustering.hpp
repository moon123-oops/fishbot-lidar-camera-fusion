#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace fishbot {
struct Clustering
{
  struct Point2D
  {
    double x;
    double y;
    double range;
    std::size_t scan_index;
  };

  using Cluster = std::vector<Point2D>;

  double min_range_{0.12};
  double max_range_{6.0};
  double base_distance_threshold_{0.06};
  double distance_scale_{0.02};
  int64_t min_cluster_points_{3};
  int64_t max_cluster_points_{100};
  double min_cluster_width_{0.02};
  double max_cluster_width_{1.50};

  std::vector<Point2D> laserScanToPoints(
    const sensor_msgs::msg::LaserScan & scan) const
  {
    std::vector<Point2D> points;
    points.reserve(scan.ranges.size()); //为point2d提前申请内存空间

    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const double range = static_cast<double>(scan.ranges[i]);

      // NaN、正无穷、负无穷都不能参与计算。
      if (!std::isfinite(range)) {
        continue;
      }

      // 同时使用驱动给出的范围和我们自己的范围。
      const double effective_min_range =
        std::max(min_range_, static_cast<double>(scan.range_min));

      double effective_max_range = max_range_;

      if (std::isfinite(scan.range_max) && scan.range_max > 0.0F) {
        effective_max_range =
          std::min(max_range_, static_cast<double>(scan.range_max));
      }

      if (range < effective_min_range || range > effective_max_range) {
        continue;
      }

      const double angle =
        static_cast<double>(scan.angle_min) +
        static_cast<double>(i) *
        static_cast<double>(scan.angle_increment);

      Point2D point;
      point.x = range * std::cos(angle);
      point.y = range * std::sin(angle);
      point.range = range;
      point.scan_index = i;

      points.push_back(point);
    }

    return points;
  }

  std::vector<Cluster> clusterAdjacentPoints(
    const std::vector<Point2D> & points,
    const sensor_msgs::msg::LaserScan & /*scan*/) const
  {
    std::vector<Cluster> clusters;

    if (points.empty()) {
      return clusters;
    }

    Cluster current_cluster;
    current_cluster.push_back(points.front());

    for (std::size_t i = 1; i < points.size(); ++i) {
      const Point2D & previous = points[i - 1];
      const Point2D & current = points[i];

      // 注意：过滤无效点之后，vector 中相邻的点不一定是原始扫描相邻点。
      const std::size_t index_gap =
        current.scan_index - previous.scan_index;

      const double dx = current.x - previous.x;
      const double dy = current.y - previous.y;
      const double distance = std::hypot(dx, dy);

      // 距离越远，相邻激光束之间的自然间隔越大。
      const double adaptive_threshold =
        base_distance_threshold_ +
        distance_scale_ *
        std::min(previous.range, current.range);

      // 原始扫描索引不连续，说明中间存在无效点或超量程点。
      // 此时必须切断聚类，不能跨越空白区域连接。
      const bool scan_is_continuous = (index_gap <= 2);

      if (scan_is_continuous && distance <= adaptive_threshold) {
        current_cluster.push_back(current);
      } else {
        clusters.push_back(current_cluster);
        current_cluster.clear();
        current_cluster.push_back(current);
      }
    }

    if (!current_cluster.empty()) {
      clusters.push_back(current_cluster);
    }


    return clusters;
  }

  void mergeBoundaryClusters(
     std::vector<Cluster> & clusters,
    const sensor_msgs::msg::LaserScan& scan)
    {
      if(clusters.size()<2 || scan.ranges.size()< 2){
        return;
      }

      constexpr double kPi = 3.14159265358979323846;
      constexpr double KTwoPi = 2.0 * kPi;

      const double angle_step = std::abs(scan.angle_increment);

      if(!std::isfinite(angle_step) || angle_step <= 0.0 ){
        return;
      }

      auto& first_cluster = clusters.front();
      auto& last_cluster = clusters.back();

      if(first_cluster.empty() || last_cluster.empty())
      {
        return;
      }
      
      const auto& first_point = first_cluster.front();
      const auto& last_point  = last_cluster.back();

      const double first_angle = 
        scan.angle_min + first_point.scan_index * scan.angle_increment;
      
      const double last_angle =
        scan.angle_min + last_point.scan_index * scan.angle_increment;
      
      const double boundary_angle_gap = std::abs(std::remainder(first_angle - last_angle,KTwoPi));
      if (boundary_angle_gap > 1.5 * angle_step){
        return;
      }
      const double distance = std::hypot(
        first_point.x - last_point.x,
        first_point.y - last_point.y
      );

      const double threshold = base_distance_threshold_ + distance_scale_ * std::min(first_point.range,last_point.range);

      if(distance > threshold)
      {
        return;
      }
      
      Cluster merged;
      merged.reserve(
        last_cluster.size() + first_cluster.size());
      
      merged.insert(
        merged.end(),last_cluster.begin(),last_cluster.end()
      );

      merged.insert(
        merged.end(),first_cluster.begin(),first_cluster.end()
      );

      clusters.front() = std::move(merged);
      clusters.pop_back();
    }
  

  std::vector<Cluster> filterClusters(
    const std::vector<Cluster> & clusters) const
  {
    std::vector<Cluster> filtered_clusters;

    for (const Cluster & cluster : clusters) {
      const int point_count = static_cast<int>(cluster.size());

      if (point_count < min_cluster_points_) {
        continue;
      }

      if (point_count > max_cluster_points_) {
        continue;
      }

      const double width = calculateClusterWidth(cluster);

      if (width < min_cluster_width_) {
        continue;
      }

      if (width > max_cluster_width_) {
        continue;
      }

      filtered_clusters.push_back(cluster);
    }

    return filtered_clusters;
  }

  double calculateClusterWidth(const Cluster & cluster) const
  {
    if (cluster.size() < 2) {
      return 0.0;
    }

    // 对有序扫描聚类，使用第一个点和最后一个点之间的距离
    // 表示该聚类的弦长。
    const Point2D & first = cluster.front();
    const Point2D & last = cluster.back();

    return std::hypot(last.x - first.x, last.y - first.y);
  }

  Point2D calculateCentroid(const Cluster & cluster) const
  {
    Point2D center{}; //就等于下面的东西 重复了
    center.x = 0.0;
    center.y = 0.0;
    center.range = 0.0;
    center.scan_index = 0;

    if (cluster.empty()) {
      return center;
    }

    for (const Point2D & point : cluster) {
      center.x += point.x;
      center.y += point.y;
    }

    center.x /= static_cast<double>(cluster.size());
    center.y /= static_cast<double>(cluster.size());
    center.range = std::hypot(center.x, center.y);

    return center;
  }

};
}  // namespace fishbot
