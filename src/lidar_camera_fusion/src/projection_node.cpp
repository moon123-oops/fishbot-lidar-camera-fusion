#include <lidar_cluster_detector/clustering.hpp>
#include <lidar_camera_fusion/msg/cluster_frame.hpp>
#include <limits>
#include <cmath>
#include <functional>
#include <memory>
#include <vector>
#include <stdexcept>
#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

class ProjectionNode : public rclcpp::Node {
  using Frame = lidar_camera_fusion::msg::ClusterFrame;
  using Image = sensor_msgs::msg::Image;
  using Scan = sensor_msgs::msg::LaserScan;
  using Policy = message_filters::sync_policies::ApproximateTime<Image, Scan>;
  using Sync = message_filters::Synchronizer<Policy>;

public:
  ProjectionNode() : Node("projection_node") {
    auto path = ament_index_cpp::get_package_share_directory("lidar_camera_fusion")
              + "/config/FishBot_V7_candidate.yaml";
    auto config = YAML::LoadFile(declare_parameter<std::string>("calibration", path));
    auto cal = config["upright_after_180"];
    R_ = readMatrix(cal["rotation_matrix"]);
    K_ = readMatrix(cal["camera_matrix"]);
    auto t = cal["translation_m"].as<std::vector<double>>();
    D_ = cal["distortion_coefficients"].as<std::vector<double>>();
    if (t.size()!=3 || D_.size()!=5 || K_(0,0)<=0 || K_(1,1)<=0 ||
        std::abs(cv::determinant(R_)-1)>1e-5)
      throw std::runtime_error("Invalid V7 parameters");
    t_ = cv::Vec3d(t[0],t[1],t[2]);
    expected_start_ = -CV_PI + config["applied_yaw_degrees"].as<double>()*CV_PI/180;
    output_ = create_publisher<Image>("/fusion/projection_image", 3);

    colored_ = create_publisher<Image>("/fusion/cluster_image", 3);
    frames_ = create_publisher<Frame>("/fusion/clusters", 3);

    image_sub_.subscribe(this, "/fishbot_camera_raw", rmw_qos_profile_sensor_data);
    scan_sub_.subscribe(this, "/scan_corrected", rmw_qos_profile_sensor_data);
    Policy policy(15);
    policy.setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.05));
    sync_ = std::make_shared<Sync>(static_cast<const Policy&>(policy), image_sub_, scan_sub_);
    sync_->registerCallback(std::bind(&ProjectionNode::callback, this,
                            std::placeholders::_1, std::placeholders::_2));
    RCLCPP_INFO(get_logger(), "V7 ready -> /fusion/projection_image");
  }

private:
  static cv::Matx33d readMatrix(const YAML::Node &m) {
    cv::Matx33d result;
    for (int i=0;i<3;++i)
      for (int j=0;j<3;++j) result(i,j)=m[i][j].as<double>();
    return result;
  }

  using Points = std::vector<fishbot::Clustering::Point2D>;

  std::vector<cv::Point2d> project(const Points &points, size_t beams) const {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::vector<cv::Point2d> pixels(beams, cv::Point2d(nan, nan));
    std::vector<cv::Point3d> camera;
    std::vector<size_t> indices;
    for (const auto &point : points) {
      auto p = R_ * cv::Vec3d(point.x, point.y, 0.) + t_;
      if (p[2]<=0.05 || std::abs(p[0])>0.55*p[2] || std::abs(p[1])>0.40*p[2]) continue;
      camera.emplace_back(p[0], p[1], p[2]);
      indices.push_back(point.scan_index);
    }
    if (camera.empty()) return pixels;
    std::vector<cv::Point2d> uv;
    cv::projectPoints(camera, cv::Vec3d::all(0), cv::Vec3d::all(0), K_, D_, uv);
    for (size_t i=0; i<uv.size(); ++i) {
      const auto &q = uv[i];
      if (std::isfinite(q.x) && std::isfinite(q.y) &&
          cv::Rect(0,0,480,320).contains(cv::Point(cvRound(q.x),cvRound(q.y))))
        pixels[indices[i]] = q;
    }
    return pixels;
  }

  Frame clusterFrame(const Scan &scan, const Points &points,
                     const std::vector<cv::Point2d> &pixels, cv::Mat &image) {
    auto clusters = algorithm_.clusterAdjacentPoints(points, scan);
    algorithm_.mergeBoundaryClusters(clusters, scan);
    Frame frame;
    frame.header = scan.header;
    frame.frame_index = sequence_++;
    size_t visible_count = 0;
    for (const auto &group : algorithm_.filterClusters(clusters)) {
      auto &cluster = frame.clusters.emplace_back();
      cluster.id = frame.clusters.size() - 1;
      const auto center = algorithm_.calculateCentroid(group);
      cluster.center_x = center.x;
      cluster.center_y = center.y;
      cluster.width = algorithm_.calculateClusterWidth(group);
      cluster.points.reserve(group.size());
      std::vector<cv::Point> dots;
      for (const auto &point : group) {
        const auto &uv = pixels.at(point.scan_index);
        auto &out = cluster.points.emplace_back();
        out.scan_index = point.scan_index;
        out.x = point.x;
        out.y = point.y;
        out.range = point.range;
        out.u = uv.x;
        out.v = uv.y;
        out.visible = std::isfinite(uv.x) && std::isfinite(uv.y);
        if (out.visible) dots.emplace_back(cvRound(uv.x),cvRound(uv.y));
      }
      if (dots.empty()) continue;
      static const cv::Scalar colors[] = {
        {80,235,255}, {230,100,255}, {100,255,100}, {255,210,40},
        {65,100,255}, {255,140,110}, {30,180,255}, {210,255,70}};
      const auto &color = colors[visible_count % 8];
      for (const auto &dot : dots) {
        cv::circle(image,dot,4,{15,15,15},-1,cv::LINE_AA);
        cv::circle(image,dot,3,color,-1,cv::LINE_AA);
      }
      auto pos = dots[dots.size()/2];
      pos.x = std::clamp(pos.x-14, 2, image.cols-48);
      pos.y = std::clamp(pos.y + (visible_count++ % 2 ? 34 : -24), 16, image.rows-4);
      const auto label = "C" + std::to_string(cluster.id);
      cv::putText(image,label,pos,0,0.5,{10,10,10},4,cv::LINE_AA);
      cv::putText(image,label,pos,0,0.5,color,1,cv::LINE_AA);
    }
    return frame;
  }

  void callback(const Image::ConstSharedPtr &msg, const Scan::ConstSharedPtr &scan) {
    if (msg->width!=480 || msg->height!=320 || scan->header.frame_id!="laser_link" ||
        !std::isfinite(scan->angle_min) || std::abs(scan->angle_min-expected_start_)>0.0001 ||
        !std::isfinite(scan->angle_increment) || scan->angle_increment<=0) {
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,
        "Expected 480x320 and yaw-corrected laser_link scan");
      return;
    }
    try {
      auto cv_ptr=cv_bridge::toCvCopy(msg,"bgr8");
      cv::Mat &image=cv_ptr->image;
      if (image.empty()) return;
      cv::rotate(image,image,cv::ROTATE_180);
      cv_ptr->header.frame_id="camera_optical_upright";
      const auto points = algorithm_.laserScanToPoints(*scan);
      const auto uv = project(points, scan->ranges.size());
      cv_bridge::CvImage colored(cv_ptr->header, "bgr8", image.clone());
      auto frame = clusterFrame(*scan, points, uv, colored.image);
      frame.image_header = cv_ptr->header;
      frames_->publish(frame);
      colored_->publish(*colored.toImageMsg());
      int count=0;
      for (auto q:uv) {
        if (!std::isfinite(q.x) || !std::isfinite(q.y)) continue;
        cv::Point pixel(cvRound(q.x),cvRound(q.y));
        if (!cv::Rect(0,0,image.cols,image.rows).contains(pixel)) continue;
        cv::circle(image,pixel,3,cv::Scalar(30,30,30),-1,cv::LINE_AA);
        cv::circle(image,pixel,2,cv::Scalar(0,160,255),-1,cv::LINE_AA);
        ++count;
      }
      output_->publish(*cv_ptr->toImageMsg());
      double dt=(rclcpp::Time(msg->header.stamp)-rclcpp::Time(scan->header.stamp)).seconds();
      RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),1000,"points=%d dt=%.1f ms",count,dt*1000.);
    } catch (const std::exception &e) {
      RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"%s",e.what());
    }
  }
  fishbot::Clustering algorithm_;
  uint64_t sequence_{0};
  rclcpp::Publisher<Frame>::SharedPtr frames_;
  rclcpp::Publisher<Image>::SharedPtr colored_;
  cv::Matx33d R_,K_;
  cv::Vec3d t_;
  std::vector<double> D_;
  double expected_start_;
  message_filters::Subscriber<Image> image_sub_;
  message_filters::Subscriber<Scan> scan_sub_;
  std::shared_ptr<Sync> sync_;
  rclcpp::Publisher<Image>::SharedPtr output_;
};

#ifndef PROJECTION_TEST
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<ProjectionNode>());
  rclcpp::shutdown();
  return 0;
}
#endif
