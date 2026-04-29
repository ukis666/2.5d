#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace
{
struct PointXYZ
{
  float x;
  float y;
  float z;
};

bool validRange(float r, float rmin, float rmax)
{
  return std::isfinite(r) && r >= rmin && r <= rmax;
}
}  // namespace

class Scan25DMapperNode : public rclcpp::Node
{
public:
  Scan25DMapperNode()
  : Node("scan_25d_mapper_node"),
    tf_buffer_(std::make_unique<tf2_ros::Buffer>(get_clock())),
    tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_))
  {
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    pointcloud_topic_ =
      declare_parameter<std::string>("pointcloud_topic", "/map_25d_baseline_points");
    marker_topic_ =
      declare_parameter<std::string>("marker_topic", "/map_25d_baseline_markers");

    map_frame_ = declare_parameter<std::string>("map_frame", "map");

    room_height_m_ = declare_parameter<double>("room_height_m", 2.4);
    z_step_m_ = declare_parameter<double>("z_step_m", 0.20);
    min_range_override_m_ = declare_parameter<double>("min_range_override_m", 0.0);
    max_range_override_m_ = declare_parameter<double>("max_range_override_m", 0.0);

    beam_stride_ = declare_parameter<int>("beam_stride", 3);
    marker_beam_stride_ = declare_parameter<int>("marker_beam_stride", 8);
    max_points_ = declare_parameter<int>("max_points", 250000);
    tf_timeout_s_ = declare_parameter<double>("tf_timeout_s", 0.05);

    publish_markers_ = declare_parameter<bool>("publish_markers", true);
    publish_pointcloud_ = declare_parameter<bool>("publish_pointcloud", true);

    beam_stride_ = std::max(1, beam_stride_);
    marker_beam_stride_ = std::max(1, marker_beam_stride_);
    z_step_m_ = std::max(0.02, z_step_m_);
    room_height_m_ = std::max(0.1, room_height_m_);
    max_points_ = std::max(1000, max_points_);

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&Scan25DMapperNode::onScan, this, std::placeholders::_1));

    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(pointcloud_topic_, 2);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(marker_topic_, 2);

    RCLCPP_INFO(
      get_logger(),
      "Fixed-height baseline 2.5D scan mapper started. scan=%s cloud=%s markers=%s map_frame=%s room_height=%.2f z_step=%.2f",
      scan_topic_.c_str(),
      pointcloud_topic_.c_str(),
      marker_topic_.c_str(),
      map_frame_.c_str(),
      room_height_m_,
      z_step_m_);
  }

private:
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr scan)
  {
    if (scan->ranges.empty()) {
      return;
    }

    geometry_msgs::msg::TransformStamped tf_scan_to_map;

    try {
      tf_scan_to_map = tf_buffer_->lookupTransform(
        map_frame_,
        scan->header.frame_id,
        tf2::TimePointZero,
        tf2::durationFromSec(tf_timeout_s_));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        3000,
        "Cannot transform %s -> %s: %s",
        scan->header.frame_id.c_str(),
        map_frame_.c_str(),
        ex.what());
      return;
    }

    const float rmin = static_cast<float>(
      min_range_override_m_ > 0.0 ? min_range_override_m_ : scan->range_min);
    const float rmax = static_cast<float>(
      max_range_override_m_ > 0.0 ? max_range_override_m_ : scan->range_max);

    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker columns;
    columns.header.stamp = scan->header.stamp;
    columns.header.frame_id = map_frame_;
    columns.ns = "map_25d_baseline_columns";
    columns.id = 0;
    columns.type = visualization_msgs::msg::Marker::LINE_LIST;
    columns.action = visualization_msgs::msg::Marker::ADD;
    columns.pose.orientation.w = 1.0;
    columns.scale.x = 0.025;
    columns.color.r = 0.1f;
    columns.color.g = 0.8f;
    columns.color.b = 1.0f;
    columns.color.a = 0.65f;
    columns.lifetime = rclcpp::Duration::from_seconds(0.0);

    std::size_t added_columns = 0;

    for (std::size_t i = 0; i < scan->ranges.size(); i += static_cast<std::size_t>(beam_stride_)) {
      const float range = scan->ranges[i];

      if (!validRange(range, rmin, rmax)) {
        continue;
      }

      const double alpha = scan->angle_min + static_cast<double>(i) * scan->angle_increment;

      geometry_msgs::msg::PointStamped p_scan;
      p_scan.header = scan->header;
      p_scan.point.x = static_cast<double>(range) * std::cos(alpha);
      p_scan.point.y = static_cast<double>(range) * std::sin(alpha);
      p_scan.point.z = 0.0;

      geometry_msgs::msg::PointStamped p_map;
      tf2::doTransform(p_scan, p_map, tf_scan_to_map);

      appendVerticalColumn(p_map.point.x, p_map.point.y);

      if (publish_markers_ && (i % static_cast<std::size_t>(marker_beam_stride_) == 0U)) {
        geometry_msgs::msg::Point p0;
        geometry_msgs::msg::Point p1;
        p0.x = p_map.point.x;
        p0.y = p_map.point.y;
        p0.z = 0.0;
        p1.x = p_map.point.x;
        p1.y = p_map.point.y;
        p1.z = room_height_m_;
        columns.points.push_back(p0);
        columns.points.push_back(p1);
        ++added_columns;
      }
    }

    prunePoints();

    if (publish_pointcloud_) {
      publishPointCloud(scan->header.stamp);
    }

    if (publish_markers_) {
      markers.markers.push_back(columns);
      marker_pub_->publish(markers);
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      3000,
      "Fixed-height baseline mapper accumulated %zu points, latest marker columns=%zu",
      points_.size(),
      added_columns);
  }

  void appendVerticalColumn(double x, double y)
  {
    for (double z = 0.0; z <= room_height_m_ + 1.0e-6; z += z_step_m_) {
      points_.push_back(
        PointXYZ{
          static_cast<float>(x),
          static_cast<float>(y),
          static_cast<float>(z)});
    }
  }

  void prunePoints()
  {
    while (points_.size() > static_cast<std::size_t>(max_points_)) {
      points_.pop_front();
    }
  }

  void publishPointCloud(const builtin_interfaces::msg::Time & stamp)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = map_frame_;

    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points_.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

    for (const auto & p : points_) {
      *iter_x = p.x;
      *iter_y = p.y;
      *iter_z = p.z;
      ++iter_x;
      ++iter_y;
      ++iter_z;
    }

    cloud_pub_->publish(cloud);
  }

  std::string scan_topic_;
  std::string pointcloud_topic_;
  std::string marker_topic_;
  std::string map_frame_;

  double room_height_m_{2.4};
  double z_step_m_{0.20};
  double min_range_override_m_{0.0};
  double max_range_override_m_{0.0};
  double tf_timeout_s_{0.05};

  int beam_stride_{3};
  int marker_beam_stride_{8};
  int max_points_{250000};

  bool publish_markers_{true};
  bool publish_pointcloud_{true};

  std::deque<PointXYZ> points_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Scan25DMapperNode>());
  rclcpp::shutdown();
  return 0;
}
