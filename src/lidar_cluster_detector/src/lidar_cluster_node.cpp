#include <lidar_cluster_detector/clustering.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <chrono>
#include <deque>


#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class LidarClusterNode : public rclcpp::Node, public fishbot::Clustering
{
public:
  LidarClusterNode()
  : Node("lidar_cluster_node")
  {
    // 声明可通过命令行或 YAML 修改的参数。
    this->declare_parameter<double>("min_range", 0.12);
    this->declare_parameter<double>("max_range", 6.0);
    this->declare_parameter<double>("base_distance_threshold", 0.06);
    this->declare_parameter<double>("distance_scale", 0.02);
    this->declare_parameter<double>("max_range_jump",0.20);
    this->declare_parameter<int>("min_cluster_points", 3);
    this->declare_parameter<int>("max_cluster_points", 100);
    this->declare_parameter<double>("min_cluster_width", 0.02);
    this->declare_parameter<double>("max_cluster_width", 1.50);
    this->declare_parameter<std::string>("scan_topic","/scan");

    marker_publisher_ =
      this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/lidar_cluster_markers",
      10);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    odom_center_publisher_ =
      this->create_publisher<visualization_msgs::msg::Marker>(
        "/lidar_centers_odom", 10);
    track_publisher_ =
      this->create_publisher<visualization_msgs::msg::MarkerArray>(
    "/lidar_track_markers", 10);

    tf_retry_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(20),
      [this]() {processPendingCenters();});

    // LaserScan 属于传感器数据，使用 SensorDataQoS 更容易和雷达驱动匹配。
    scan_subscription_ =
      this->create_subscription<sensor_msgs::msg::LaserScan>(
      get_parameter("scan_topic").as_string(),
      rclcpp::SensorDataQoS(),
      std::bind(
        &LidarClusterNode::scanCallback,
        this,
        std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "Lidar cluster detector started. Subscribing to %s", scan_subscription_->get_topic_name());
  }

private:
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
  {
    loadParameters();

    const std::vector<Point2D> valid_points = laserScanToPoints(*scan);
    std::vector<Cluster> raw_clusters =
      clusterAdjacentPoints(valid_points, *scan);
    mergeBoundaryClusters(raw_clusters, *scan);
    const std::vector<Cluster> filtered_clusters =
      filterClusters(raw_clusters);

    publishMarkers(*scan, valid_points, filtered_clusters);
    enqueueCenters(*scan, filtered_clusters);

    RCLCPP_INFO_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "Valid points: %zu, raw clusters: %zu, filtered clusters: %zu",
      valid_points.size(),
      raw_clusters.size(),
      filtered_clusters.size());
  }

  void loadParameters()
  {
    min_range_ = this->get_parameter("min_range").as_double();
    max_range_ = this->get_parameter("max_range").as_double();
    base_distance_threshold_ =
      this->get_parameter("base_distance_threshold").as_double();
    distance_scale_ =
      this->get_parameter("distance_scale").as_double();
    max_range_jump_ = 
      this->get_parameter("max_range_jump").as_double();
    min_cluster_points_ =
      this->get_parameter("min_cluster_points").as_int();
    max_cluster_points_ =
      this->get_parameter("max_cluster_points").as_int();
    min_cluster_width_ =
      this->get_parameter("min_cluster_width").as_double();
    max_cluster_width_ =
      this->get_parameter("max_cluster_width").as_double();
    scan_topic_ = 
      this->get_parameter("scan_topic").as_string();
  }

  std::pair<Point2D, Point2D> calculateBoundingBox(
    const Cluster & cluster) const
  {
    Point2D minimum;
    minimum.x = std::numeric_limits<double>::max();//可以看为无穷大(初始化)
    minimum.y = std::numeric_limits<double>::max();

    Point2D maximum;
    maximum.x = std::numeric_limits<double>::lowest();//可以看为无穷小(初始化)
    maximum.y = std::numeric_limits<double>::lowest();

    for (const Point2D & point : cluster) {
      minimum.x = std::min(minimum.x, point.x);
      minimum.y = std::min(minimum.y, point.y);
      maximum.x = std::max(maximum.x, point.x);
      maximum.y = std::max(maximum.y, point.y);
    }

    return {minimum, maximum};
  }

  std::array<float, 3> getClusterColor(std::size_t cluster_id) const
  {
    static const std::array<std::array<float, 3>, 8> colors = {{
      {{1.0F, 0.2F, 0.2F}},  // 红
      {{0.2F, 1.0F, 0.2F}},  // 绿
      {{0.2F, 0.4F, 1.0F}},  // 蓝
      {{1.0F, 1.0F, 0.2F}},  // 黄
      {{1.0F, 0.2F, 1.0F}},  // 紫
      {{0.2F, 1.0F, 1.0F}},  // 青
      {{1.0F, 0.5F, 0.1F}},  // 橙
      {{0.6F, 0.3F, 1.0F}}   // 紫蓝
    }};

    return colors[cluster_id % colors.size()];
  }

  void publishMarkers(
    const sensor_msgs::msg::LaserScan & scan,
    const std::vector<Point2D> & valid_points,
    const std::vector<Cluster> & clusters)
  {
    visualization_msgs::msg::MarkerArray marker_array;

    // DELETEALL 可以删除上一帧残留的文字、球体和矩形。
    visualization_msgs::msg::Marker delete_marker;
    delete_marker.header = scan.header;
    delete_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(delete_marker);

    addRawPointsMarker(scan, valid_points, marker_array);

    for (std::size_t i = 0; i < clusters.size(); ++i) {
      const auto color = getClusterColor(i);

      addClusterPointsMarker(
        scan, clusters[i], i, color, marker_array);
      addCenterMarker(
        scan, clusters[i], i, color, marker_array);
      addBoundingBoxMarker(
        scan, clusters[i], i, color, marker_array);
      addTextMarker(
        scan, clusters[i], i, color, marker_array);
    }

    marker_publisher_->publish(marker_array);
  }

  void addRawPointsMarker(
    const sensor_msgs::msg::LaserScan & scan,
    const std::vector<Point2D> & points,
    visualization_msgs::msg::MarkerArray & marker_array) const
  {
    visualization_msgs::msg::Marker marker;
    marker.header = scan.header;
    marker.ns = "raw_scan_points";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::POINTS;
    marker.action = visualization_msgs::msg::Marker::ADD;

    marker.pose.orientation.w = 1.0;

    // POINTS 使用 scale.x 和 scale.y 表示点的宽和高。
    marker.scale.x = 0.025;
    marker.scale.y = 0.025;

    marker.color.r = 0.55F;
    marker.color.g = 0.55F;
    marker.color.b = 0.55F;
    marker.color.a = 0.55F;

    for (const Point2D & point : points) {
      geometry_msgs::msg::Point ros_point;
      ros_point.x = point.x;
      ros_point.y = point.y;
      ros_point.z = 0.0;
      marker.points.push_back(ros_point);
    }

    marker_array.markers.push_back(marker);
  }

  void addClusterPointsMarker(
    const sensor_msgs::msg::LaserScan & scan,
    const Cluster & cluster,
    std::size_t cluster_id,
    const std::array<float, 3> & color,
    visualization_msgs::msg::MarkerArray & marker_array) const
  {
    visualization_msgs::msg::Marker marker;
    marker.header = scan.header;
    marker.ns = "cluster_points";
    marker.id = static_cast<int>(cluster_id);
    marker.type = visualization_msgs::msg::Marker::POINTS;
    marker.action = visualization_msgs::msg::Marker::ADD;

    marker.pose.orientation.w = 1.0;

    marker.scale.x = 0.055;
    marker.scale.y = 0.055;

    marker.color.r = color[0];
    marker.color.g = color[1];
    marker.color.b = color[2];
    marker.color.a = 1.0F;

    for (const Point2D & point : cluster) {
      geometry_msgs::msg::Point ros_point;
      ros_point.x = point.x;
      ros_point.y = point.y;
      ros_point.z = 0.01;
      marker.points.push_back(ros_point);
    }

    marker_array.markers.push_back(marker);
  }

  void addCenterMarker(
    const sensor_msgs::msg::LaserScan & scan,
    const Cluster & cluster,
    std::size_t cluster_id,
    const std::array<float, 3> & color,
    visualization_msgs::msg::MarkerArray & marker_array) const
  {
    const Point2D center = calculateCentroid(cluster);

    visualization_msgs::msg::Marker marker;
    marker.header = scan.header;
    marker.ns = "cluster_centers";
    marker.id = static_cast<int>(cluster_id);
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;

    marker.pose.position.x = center.x;
    marker.pose.position.y = center.y;
    marker.pose.position.z = 0.08;
    marker.pose.orientation.w = 1.0;

    marker.scale.x = 0.12;
    marker.scale.y = 0.12;
    marker.scale.z = 0.12;

    marker.color.r = color[0];
    marker.color.g = color[1];
    marker.color.b = color[2];
    marker.color.a = 1.0F;

    marker_array.markers.push_back(marker);
  }

  void addBoundingBoxMarker(
    const sensor_msgs::msg::LaserScan & scan,
    const Cluster & cluster,
    std::size_t cluster_id,
    const std::array<float, 3> & color,
    visualization_msgs::msg::MarkerArray & marker_array) const
  {
    const auto [minimum, maximum] = calculateBoundingBox(cluster);

    visualization_msgs::msg::Marker marker;
    marker.header = scan.header;
    marker.ns = "cluster_boxes";
    marker.id = static_cast<int>(cluster_id);
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;

    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.025;

    marker.color.r = color[0];
    marker.color.g = color[1];
    marker.color.b = color[2];
    marker.color.a = 1.0F;

    geometry_msgs::msg::Point p1;
    p1.x = minimum.x;
    p1.y = minimum.y;
    p1.z = 0.03;

    geometry_msgs::msg::Point p2;
    p2.x = maximum.x;
    p2.y = minimum.y;
    p2.z = 0.03;

    geometry_msgs::msg::Point p3;
    p3.x = maximum.x;
    p3.y = maximum.y;
    p3.z = 0.03;

    geometry_msgs::msg::Point p4;
    p4.x = minimum.x;
    p4.y = maximum.y;
    p4.z = 0.03;

    marker.points.push_back(p1);
    marker.points.push_back(p2);
    marker.points.push_back(p3);
    marker.points.push_back(p4);
    marker.points.push_back(p1);

    marker_array.markers.push_back(marker);
  }

  void addTextMarker(
    const sensor_msgs::msg::LaserScan & scan,
    const Cluster & cluster,
    std::size_t cluster_id,
    const std::array<float, 3> & color,
    visualization_msgs::msg::MarkerArray & marker_array) const
  {
    const Point2D center = calculateCentroid(cluster);
    const double width = calculateClusterWidth(cluster);

    visualization_msgs::msg::Marker marker;
    marker.header = scan.header;
    marker.ns = "cluster_labels";
    marker.id = static_cast<int>(cluster_id);
    marker.type =
      visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker.action = visualization_msgs::msg::Marker::ADD;

    marker.pose.position.x = center.x;
    marker.pose.position.y = center.y;
    marker.pose.position.z = 0.28;
    marker.pose.orientation.w = 1.0;

    marker.scale.z = 0.16;

    marker.color.r = color[0];
    marker.color.g = color[1];
    marker.color.b = color[2];
    marker.color.a = 1.0F;

    marker.text =
      "ID:" + std::to_string(cluster_id) +
      " P:" + std::to_string(cluster.size()) +
      " W:" + std::to_string(width).substr(0, 4) + "m";

    marker_array.markers.push_back(marker);
  }

  void enqueueCenters(
  const sensor_msgs::msg::LaserScan & scan,
  const std::vector<Cluster> & clusters)
{
  PendingCenters frame{
    scan.header.frame_id,
    rclcpp::Time(scan.header.stamp),
    std::chrono::steady_clock::now(),
    {}};
  frame.centers.reserve(clusters.size());

  for (const auto & cluster : clusters) {
    const auto center = calculateCentroid(cluster);

    geometry_msgs::msg::Point point;
    point.x = center.x;
    point.y = center.y;
    point.z = 0.0;
    frame.centers.push_back(point);
  }

  pending_centers_.push_back(std::move(frame));
}

void processPendingCenters()
{
  while (!pending_centers_.empty()) {
    const auto & frame = pending_centers_.front();
    geometry_msgs::msg::TransformStamped transform;

    try {
      // 参数顺序是目标坐标系、源坐标系、扫描时间。
      transform = tf_buffer_->lookupTransform(
        "odom", frame.frame_id, frame.stamp);
    } catch (const tf2::TransformException & ex) {
      if (std::chrono::steady_clock::now() - frame.queued_at <
        std::chrono::milliseconds(250))
      {
        return;  // 保留这帧，等下一次定时器再查。
      }

      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "TF unavailable for scan: %s", ex.what());
      pending_centers_.pop_front();
      continue;
    }

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "odom";
    marker.header.stamp = frame.stamp;
    marker.ns = "odom_centers";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    marker.action = frame.centers.empty() ?
      visualization_msgs::msg::Marker::DELETE :
      visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = marker.scale.y = marker.scale.z = 0.08;
    marker.color.g = 1.0F;
    marker.color.a = 1.0F;

    for (const auto & point : frame.centers) {
      geometry_msgs::msg::Point odom_point;
      tf2::doTransform(point, odom_point, transform);
      marker.points.push_back(odom_point);
    }

    odom_center_publisher_->publish(marker);
    updateTracks(marker.points, frame.stamp);  // 匹配旧轨迹，分配或沿用 ID。
    publishTrackMarkers(frame.stamp);          // 把 ID 画到 RViz。
    pending_centers_.pop_front();
  }
}
void updateTracks(
  const std::vector<geometry_msgs::msg::Point> & detections,
  const rclcpp::Time & stamp)
{
  constexpr double max_match_distance = 0.15;  // 米
  constexpr double track_timeout = 0.50;       // 秒

  // 回放时间倒退时，清掉上一轮的轨迹。
  if (stamp < last_track_stamp_) {
    tracks_.clear();
  }
  last_track_stamp_ = stamp;

  // 先移除超时轨迹，再用剩下的轨迹参与匹配。
  tracks_.erase(
    std::remove_if(tracks_.begin(), tracks_.end(), [&](const Track & track) {
      return (stamp - track.last_seen).seconds() > track_timeout;
    }),
    tracks_.end());

  struct Match
  {
    double distance;
    std::size_t track_index;
    std::size_t detection_index;
  };

  std::vector<Match> candidates;
  for (std::size_t i = 0; i < tracks_.size(); ++i) {
    for (std::size_t j = 0; j < detections.size(); ++j) {
      const auto & previous = tracks_[i].position;
      const auto & current = detections[j];
      const double distance =
        std::hypot(current.x - previous.x, current.y - previous.y);

      if (distance <= max_match_distance) {
        candidates.push_back({distance, i, j});
      }
    }
  }

  std::stable_sort(
    candidates.begin(), candidates.end(),
    [](const Match & a, const Match & b) {
      return a.distance < b.distance;
    });

  std::vector<bool> track_used(tracks_.size(), false);
  std::vector<bool> detection_used(detections.size(), false);

  // 从最近的一对开始，每条轨迹和每个检测最多用一次。
  for (const auto & match : candidates) {
    if (track_used[match.track_index] || detection_used[match.detection_index]) {
      continue;
    }

    auto & track = tracks_[match.track_index];
    track.position = detections[match.detection_index];
    track.last_seen = stamp;
    track_used[match.track_index] = true;
    detection_used[match.detection_index] = true;
  }

  // 没有配对的检测创建新轨迹。
  for (std::size_t i = 0; i < detections.size(); ++i) {
    if (!detection_used[i]) {
      tracks_.push_back({next_track_id_++, detections[i], stamp});
    }
  }
}

void publishTrackMarkers(const rclcpp::Time & stamp)
{
  visualization_msgs::msg::MarkerArray array;
  visualization_msgs::msg::Marker clear;
  clear.header.frame_id = "odom";
  clear.header.stamp = stamp;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  array.markers.push_back(clear);

  for (const auto & track : tracks_) {
    if (track.last_seen != stamp) {
      continue;
    }

    visualization_msgs::msg::Marker label;
    label.header = clear.header;
    label.ns = "lidar_track_ids";
    label.id = track.id;
    label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    label.action = visualization_msgs::msg::Marker::ADD;
    label.pose.position = track.position;
    label.pose.position.z += 0.25;
    label.pose.orientation.w = 1.0;
    label.scale.z = 0.12;
    label.color.r = 1.0F;
    label.color.g = 1.0F;
    label.color.a = 1.0F;
    label.text = "Track " + std::to_string(track.id);
    array.markers.push_back(std::move(label));
  }

  track_publisher_->publish(array);
}
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
    scan_subscription_;

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
    marker_publisher_;
  struct PendingCenters
{
  std::string frame_id;
  rclcpp::Time stamp;
  std::chrono::steady_clock::time_point queued_at;
  std::vector<geometry_msgs::msg::Point> centers;
};

std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr odom_center_publisher_;
std::deque<PendingCenters> pending_centers_;
rclcpp::TimerBase::SharedPtr tf_retry_timer_;
  struct Track
  {
    int id;
    geometry_msgs::msg::Point position;
    rclcpp::Time last_seen;
  };

  std::vector<Track> tracks_;
  int next_track_id_{1};
  rclcpp::Time last_track_stamp_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
  track_publisher_;
  double max_range_jump_{0.20};
  std::string scan_topic_{"/scan"};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<LidarClusterNode>();
  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}