#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "monolidar_25d_fusion/sector_fusion_utils.hpp"
#include "monolidar_25d_msgs/msg/detection2_d.hpp"
#include "monolidar_25d_msgs/msg/detection2_d_array.hpp"
#include "monolidar_25d_msgs/msg/semantic_observation.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace fusion = monolidar_25d_fusion;

namespace
{
std::string lowerCopy(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

bool stampIsZero(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec == 0 && stamp.nanosec == 0;
}
}  // namespace

class SemanticFusionNode : public rclcpp::Node
{
public:
  SemanticFusionNode()
  : Node("semantic_fusion_node"),
    tf_buffer_(std::make_unique<tf2_ros::Buffer>(get_clock())),
    tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_))
  {
    loadParameters();
    rebuildLuts();

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::SensorDataQoS(),
      std::bind(&SemanticFusionNode::onScan, this, std::placeholders::_1));

    detections_sub_ = create_subscription<monolidar_25d_msgs::msg::Detection2DArray>(
      detections_topic_, 10,
      std::bind(&SemanticFusionNode::onDetections, this, std::placeholders::_1));

    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic_, rclcpp::SensorDataQoS(),
      std::bind(&SemanticFusionNode::onCameraInfo, this, std::placeholders::_1));

    observations_pub_ =
      create_publisher<monolidar_25d_msgs::msg::SemanticObservation>(observations_topic_, 10);

    RCLCPP_INFO(
      get_logger(),
      "Semantic fusion using bbox/mask sectors: detections=%s scan=%s camera_info=%s output=%s "
      "map=%s base=%s",
      detections_topic_.c_str(), scan_topic_.c_str(), camera_info_topic_.c_str(),
      observations_topic_.c_str(), map_frame_id_.c_str(), base_frame_id_.c_str());
    RCLCPP_INFO(
      get_logger(),
      "Fusion calibration: theta_C=%.4f rad theta_L=%.4f rad camera_xyz=[%.3f %.3f %.3f] "
      "lidar_xyz=[%.3f %.3f %.3f]",
      camera_yaw_in_base_rad_, lidar_yaw_in_base_rad_, camera_xyz_in_base_[0],
      camera_xyz_in_base_[1], camera_xyz_in_base_[2], lidar_xyz_in_base_[0],
      lidar_xyz_in_base_[1], lidar_xyz_in_base_[2]);
  }

private:
  struct DetectionWindow
  {
    int u_left{0};
    int u_right{0};
    int v_top{0};
    int v_bottom{0};
    bool from_mask{false};
  };

  struct Sector
  {
    std::vector<std::size_t> indices;
    double alpha_left_l{0.0};
    double alpha_right_l{0.0};
    double angular_width{0.0};
  };

  struct RangeStats
  {
    std::vector<double> ranges;
    std::vector<double> angles;
    double selected_range{0.0};
    double median_range{0.0};
    double mad_range{0.0};
    double valid_ratio{0.0};
    double circular_angle_l{0.0};
  };

  void loadParameters()
  {
    detections_topic_ = declare_parameter<std::string>("detections_topic", "/detections");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    camera_info_topic_ = declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");
    observations_topic_ =
      declare_parameter<std::string>("semantic_observations_topic", "/semantic_observations");
    map_frame_id_ = declare_parameter<std::string>("map_frame_id", "map");
    base_frame_id_ = declare_parameter<std::string>("base_frame_id", "base_link");
    semantic_output_frame_id_ =
      declare_parameter<std::string>("semantic_output_frame_id", map_frame_id_);

    image_width_ = declare_parameter<int>("camera_width_px", 640);
    image_height_ = declare_parameter<int>("camera_height_px", 480);
    camera_horizontal_fov_rad_ =
      declare_parameter<double>("camera_horizontal_fov_rad", 1.0471975512);
    camera_fx_px_ = declare_parameter<double>("camera_fx_px", -1.0);
    camera_fy_px_ = declare_parameter<double>("camera_fy_px", -1.0);
    camera_cx_px_ = declare_parameter<double>("camera_cx_px", -1.0);
    camera_cy_px_ = declare_parameter<double>("camera_cy_px", -1.0);
    camera_horizontal_sign_ = declare_parameter<double>("camera_horizontal_sign", -1.0);

    camera_yaw_in_base_rad_ = declare_parameter<double>("camera_yaw_in_base_rad", 0.0);
    lidar_yaw_in_base_rad_ = declare_parameter<double>("lidar_yaw_in_base_rad", 0.0);
    camera_pitch_in_base_rad_ = declare_parameter<double>("camera_pitch_in_base_rad", 0.0);
    base_pitch_rad_ = declare_parameter<double>("base_pitch_rad", 0.0);
    camera_xyz_in_base_ =
      vector3Parameter("camera_xyz_in_base", {0.17, 0.0, 0.07});
    lidar_xyz_in_base_ =
      vector3Parameter("lidar_xyz_in_base", {0.08, 0.0, 0.085});
    camera_height_m_ = declare_parameter<double>("camera_height_m", 0.17);
    room_height_m_ = declare_parameter<double>("room_height_m", 2.4);

    detection_confidence_min_ = declare_parameter<double>("detection_confidence_min", 0.20);
    bbox_area_min_px_ = declare_parameter<int>("bbox_area_min_px", 64);
    max_bbox_angular_width_rad_ = declare_parameter<double>("max_bbox_angular_width_rad", 1.20);
    min_valid_beam_ratio_ = declare_parameter<double>("min_valid_beam_ratio", 0.10);
    object_range_quantile_ = declare_parameter<double>("object_range_quantile", 0.20);
    other_range_quantile_ = declare_parameter<double>("other_range_quantile", 0.20);
    range_stability_sigma_m_ = declare_parameter<double>("range_stability_sigma_m", 0.50);
    range_sensor_stddev_m_ = declare_parameter<double>("range_sensor_stddev_m", 0.02);
    range_quantile_stddev_m_ = declare_parameter<double>("range_quantile_stddev_m", 0.03);
    beam_angle_stddev_rad_ = declare_parameter<double>("beam_angle_stddev_rad", 0.00436);
    yaw_extrinsic_stddev_rad_ = declare_parameter<double>("yaw_extrinsic_stddev_rad", 0.01);
    angular_width_sigma_rad_ = declare_parameter<double>("angular_width_sigma_rad", 0.35);
    time_offset_sigma_s_ = declare_parameter<double>("time_offset_sigma_s", 0.20);
    map_sigma_m_ = declare_parameter<double>("map_sigma_m", 2.0);
    min_final_confidence_ = declare_parameter<double>("min_final_confidence", 0.05);
    tf_timeout_s_ = declare_parameter<double>("tf_timeout_s", 0.05);
    allow_tf_fallback_ = declare_parameter<bool>("allow_tf_fallback", true);

    object_classes_ = toClassSet(
      declare_parameter<std::vector<std::string>>(
        "object_classes", {"synthetic_box", "person", "chair", "table", "box"}));
    surface_classes_ = toClassSet(
      declare_parameter<std::vector<std::string>>(
        "surface_classes", {"wall", "floor", "ceiling", "surface"}));
    ground_contact_classes_ = toClassSet(
      declare_parameter<std::vector<std::string>>(
        "ground_contact_classes", {"synthetic_box", "person", "chair", "table", "box"}));
  }

  std::array<double, 3> vector3Parameter(
    const std::string & name, const std::array<double, 3> & default_value)
  {
    const auto values = declare_parameter<std::vector<double>>(
      name, {default_value[0], default_value[1], default_value[2]});
    if (values.size() != 3U) {
      RCLCPP_WARN(
        get_logger(), "Parameter %s must have exactly 3 values; using defaults", name.c_str());
      return default_value;
    }
    return {values[0], values[1], values[2]};
  }

  std::unordered_set<std::string> toClassSet(const std::vector<std::string> & values) const
  {
    std::unordered_set<std::string> result;
    for (const auto & value : values) {
      result.insert(lowerCopy(value));
    }
    return result;
  }

  void rebuildLuts()
  {
    image_width_ = std::max(1, image_width_);
    image_height_ = std::max(1, image_height_);
    if (camera_fx_px_ <= 0.0) {
      camera_fx_px_ = (0.5 * static_cast<double>(image_width_)) /
        std::tan(0.5 * camera_horizontal_fov_rad_);
    }
    if (camera_fy_px_ <= 0.0) {
      camera_fy_px_ = camera_fx_px_;
    }
    if (camera_cx_px_ < 0.0) {
      camera_cx_px_ = 0.5 * static_cast<double>(image_width_ - 1);
    }
    if (camera_cy_px_ < 0.0) {
      camera_cy_px_ = 0.5 * static_cast<double>(image_height_ - 1);
    }

    horizontal_lut_ =
      fusion::buildHorizontalAngleLut(image_width_, camera_fx_px_, camera_cx_px_);
    vertical_lut_ =
      fusion::buildVerticalAngleLut(image_height_, camera_fy_px_, camera_cy_px_);
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    latest_scan_ = msg;
    RCLCPP_INFO_ONCE(
      get_logger(), "Received LaserScan with %zu beams in frame '%s'", msg->ranges.size(),
      msg->header.frame_id.c_str());
  }

  void onCameraInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    bool changed = false;
    if (msg->width > 0U && static_cast<int>(msg->width) != image_width_) {
      image_width_ = static_cast<int>(msg->width);
      changed = true;
    }
    if (msg->height > 0U && static_cast<int>(msg->height) != image_height_) {
      image_height_ = static_cast<int>(msg->height);
      changed = true;
    }
    if (msg->k[0] > 0.0 && msg->k[0] != camera_fx_px_) {
      camera_fx_px_ = msg->k[0];
      changed = true;
    }
    if (msg->k[4] > 0.0 && msg->k[4] != camera_fy_px_) {
      camera_fy_px_ = msg->k[4];
      changed = true;
    }
    if (msg->k[2] > 0.0 && msg->k[2] != camera_cx_px_) {
      camera_cx_px_ = msg->k[2];
      changed = true;
    }
    if (msg->k[5] > 0.0 && msg->k[5] != camera_cy_px_) {
      camera_cy_px_ = msg->k[5];
      changed = true;
    }

    if (changed) {
      rebuildLuts();
    }

    RCLCPP_INFO_ONCE(
      get_logger(), "Received CameraInfo %ux%u frame='%s' fx=%.2f fy=%.2f cx=%.2f cy=%.2f",
      msg->width, msg->height, msg->header.frame_id.c_str(), camera_fx_px_, camera_fy_px_,
      camera_cx_px_, camera_cy_px_);
  }

  void onDetections(const monolidar_25d_msgs::msg::Detection2DArray::SharedPtr msg)
  {
    if (!latest_scan_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "No LaserScan has been received; semantic fusion is waiting for /scan");
      return;
    }

    for (const auto & detection : msg->detections) {
      processDetection(detection, msg->header);
    }
  }

  void processDetection(
    const monolidar_25d_msgs::msg::Detection2D & detection,
    const std_msgs::msg::Header & array_header)
  {
    const auto detection_stamp = chooseDetectionStamp(detection, array_header);
    const auto class_key = classKey(detection);
    const bool is_surface = classIn(class_key, surface_classes_);
    const bool is_ground_contact = classIn(class_key, ground_contact_classes_);
    const bool is_object = classIn(class_key, object_classes_);

    DetectionWindow window;
    std::string reject_reason;
    if (!preprocessDetection(detection, window, reject_reason)) {
      logReject(detection, reject_reason);
      return;
    }

    const auto sector = detectionToSector(window);
    if (sector.indices.empty()) {
      logReject(detection, "empty LiDAR sector");
      return;
    }
    if (sector.angular_width > max_bbox_angular_width_rad_ && !is_surface) {
      logReject(detection, "bbox angular width exceeds non-surface limit");
      return;
    }

    RangeStats range_stats;
    if (!extractRangeStats(sector, is_object, is_surface, range_stats)) {
      logReject(detection, "insufficient valid ranges in LiDAR sector");
      return;
    }

    const auto base_point = lidarToBase(range_stats.selected_range, range_stats.circular_angle_l);
    const double d_c = std::hypot(
      base_point.point.x - camera_xyz_in_base_[0],
      base_point.point.y - camera_xyz_in_base_[1]);

    double z_min = 0.0;
    double z_max = 0.0;
    computeHeightBand(window, d_c, is_surface, is_ground_contact, z_min, z_max);

    auto map_point = geometry_msgs::msg::PointStamped();
    if (!transformBaseToMap(base_point, detection_stamp, map_point)) {
      logReject(detection, "map/base_link TF unavailable");
      return;
    }

    const double time_offset_s = computeTimeOffsetSeconds(detection_stamp, latest_scan_->header.stamp);
    const auto covariance = computePlanarCovariance(range_stats);
    const double height_covariance = std::max(0.01, (z_max - z_min) * (z_max - z_min) / 12.0);
    const double trace_sigma = covariance[0] + covariance[1];
    const double confidence = computeFinalConfidence(
      detection.confidence, range_stats.valid_ratio, range_stats.mad_range, sector.angular_width,
      time_offset_s, trace_sigma);

    if (confidence < min_final_confidence_) {
      std::ostringstream reason;
      reason << "g_final below threshold (" << confidence << ")";
      logReject(detection, reason.str());
      return;
    }

    auto observation = monolidar_25d_msgs::msg::SemanticObservation();
    observation.header.stamp = detection_stamp;
    observation.header.frame_id = map_point.header.frame_id;
    observation.class_id = detection.class_id;
    observation.class_label = detection.class_label;
    observation.confidence = static_cast<float>(confidence);
    observation.position = map_point.point;
    observation.position.z = 0.0;
    observation.range = static_cast<float>(range_stats.selected_range);
    observation.bearing = static_cast<float>(std::atan2(base_point.point.y, base_point.point.x));
    observation.vertical_angle_min =
      static_cast<float>(std::min(effectiveVerticalAngle(window.v_top), effectiveVerticalAngle(window.v_bottom)));
    observation.vertical_angle_max =
      static_cast<float>(std::max(effectiveVerticalAngle(window.v_top), effectiveVerticalAngle(window.v_bottom)));
    observation.height_min = static_cast<float>(z_min);
    observation.height_max = static_cast<float>(z_max);
    observation.covariance_x = static_cast<float>(covariance[0]);
    observation.covariance_y = static_cast<float>(covariance[1]);
    observation.covariance_height = static_cast<float>(height_covariance);

    observations_pub_->publish(observation);
    ++accepted_count_;

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "Accepted semantic observation class=%s range=%.2f beams=%zu rv=%.2f MAD=%.3f "
      "width=%.3f dt=%.3f g_final=%.3f frame=%s",
      class_key.c_str(), range_stats.selected_range, range_stats.ranges.size(),
      range_stats.valid_ratio, range_stats.mad_range, sector.angular_width, time_offset_s,
      confidence, observation.header.frame_id.c_str());
  }

  builtin_interfaces::msg::Time chooseDetectionStamp(
    const monolidar_25d_msgs::msg::Detection2D & detection,
    const std_msgs::msg::Header & array_header) const
  {
    if (!stampIsZero(detection.header.stamp)) {
      return detection.header.stamp;
    }
    if (!stampIsZero(array_header.stamp)) {
      return array_header.stamp;
    }
    return now();
  }

  bool preprocessDetection(
    const monolidar_25d_msgs::msg::Detection2D & detection,
    DetectionWindow & window,
    std::string & reject_reason) const
  {
    if (detection.confidence < detection_confidence_min_) {
      reject_reason = "detector confidence below threshold";
      return false;
    }
    if (detection.bbox_width == 0U || detection.bbox_height == 0U) {
      reject_reason = "empty bbox";
      return false;
    }

    const auto raw_u1 = static_cast<int>(detection.bbox_x);
    const auto raw_v1 = static_cast<int>(detection.bbox_y);
    const auto raw_u2 = static_cast<int>(detection.bbox_x + detection.bbox_width - 1U);
    const auto raw_v2 = static_cast<int>(detection.bbox_y + detection.bbox_height - 1U);

    const int u1 = fusion::clampInt(raw_u1, 0, image_width_ - 1);
    const int u2 = fusion::clampInt(raw_u2, 0, image_width_ - 1);
    const int v1 = fusion::clampInt(raw_v1, 0, image_height_ - 1);
    const int v2 = fusion::clampInt(raw_v2, 0, image_height_ - 1);

    if (u1 >= u2 || v1 >= v2) {
      reject_reason = "invalid bbox after image-boundary clamp";
      return false;
    }
    if ((u2 - u1 + 1) * (v2 - v1 + 1) < bbox_area_min_px_) {
      reject_reason = "bbox area below threshold";
      return false;
    }

    window.u_left = u1;
    window.u_right = u2;
    window.v_top = v1;
    window.v_bottom = v2;

    if (detection.has_mask && detection.mask_u.size() == detection.mask_v.size() &&
      !detection.mask_u.empty())
    {
      int mask_u_min = image_width_ - 1;
      int mask_u_max = 0;
      int mask_v_min = image_height_ - 1;
      int mask_v_max = 0;
      std::size_t valid_mask_pixels = 0;

      for (std::size_t i = 0; i < detection.mask_u.size(); ++i) {
        const int u = static_cast<int>(detection.mask_u[i]);
        const int v = static_cast<int>(detection.mask_v[i]);
        if (u < 0 || u >= image_width_ || v < 0 || v >= image_height_) {
          continue;
        }
        mask_u_min = std::min(mask_u_min, u);
        mask_u_max = std::max(mask_u_max, u);
        mask_v_min = std::min(mask_v_min, v);
        mask_v_max = std::max(mask_v_max, v);
        ++valid_mask_pixels;
      }

      if (valid_mask_pixels > 0U && mask_u_min < mask_u_max && mask_v_min < mask_v_max) {
        window.u_left = mask_u_min;
        window.u_right = mask_u_max;
        window.v_top = mask_v_min;
        window.v_bottom = mask_v_max;
        window.from_mask = true;
      }
    }

    return true;
  }

  Sector detectionToSector(const DetectionWindow & window) const
  {
    const double alpha_base_left = camera_yaw_in_base_rad_ +
      camera_horizontal_sign_ * horizontal_lut_[static_cast<std::size_t>(window.u_left)];
    const double alpha_base_right = camera_yaw_in_base_rad_ +
      camera_horizontal_sign_ * horizontal_lut_[static_cast<std::size_t>(window.u_right)];
    const double alpha_l_left = fusion::wrapAngle(alpha_base_left - lidar_yaw_in_base_rad_);
    const double alpha_l_right = fusion::wrapAngle(alpha_base_right - lidar_yaw_in_base_rad_);

    auto sector = Sector();
    sector.alpha_left_l = alpha_l_left;
    sector.alpha_right_l = alpha_l_right;
    sector.angular_width = fusion::angularDistance(alpha_l_left, alpha_l_right);
    sector.indices = fusion::sectorIndicesForInterval(
      alpha_l_left, alpha_l_right, latest_scan_->angle_min, latest_scan_->angle_increment,
      latest_scan_->ranges.size());
    return sector;
  }

  bool extractRangeStats(
    const Sector & sector, bool is_object, bool is_surface, RangeStats & stats) const
  {
    stats.valid_ratio = 0.0;
    stats.ranges.clear();
    stats.angles.clear();
    if (sector.indices.empty()) {
      return false;
    }

    for (const auto index : sector.indices) {
      if (index >= latest_scan_->ranges.size()) {
        continue;
      }
      const double range = latest_scan_->ranges[index];
      if (
        fusion::finiteRange(range) && range >= latest_scan_->range_min &&
        range <= latest_scan_->range_max)
      {
        stats.ranges.push_back(range);
        stats.angles.push_back(fusion::wrapAngle(
          latest_scan_->angle_min + static_cast<double>(index) * latest_scan_->angle_increment));
      }
    }

    stats.valid_ratio =
      static_cast<double>(stats.ranges.size()) / static_cast<double>(sector.indices.size());
    if (stats.ranges.empty() || stats.valid_ratio < min_valid_beam_ratio_) {
      return false;
    }

    const double q = is_surface ? 0.50 : (is_object ? object_range_quantile_ : other_range_quantile_);
    stats.selected_range = fusion::quantile(stats.ranges, q);
    stats.median_range = fusion::median(stats.ranges);
    stats.mad_range = fusion::mad(stats.ranges);
    stats.circular_angle_l = fusion::circularMean(stats.angles);
    return std::isfinite(stats.selected_range);
  }

  geometry_msgs::msg::PointStamped lidarToBase(double range, double alpha_l) const
  {
    const double x_l = range * std::cos(alpha_l);
    const double y_l = range * std::sin(alpha_l);
    const double c = std::cos(lidar_yaw_in_base_rad_);
    const double s = std::sin(lidar_yaw_in_base_rad_);

    auto point = geometry_msgs::msg::PointStamped();
    point.header.frame_id = base_frame_id_;
    point.header.stamp = latest_scan_->header.stamp;
    point.point.x = c * x_l - s * y_l + lidar_xyz_in_base_[0];
    point.point.y = s * x_l + c * y_l + lidar_xyz_in_base_[1];
    point.point.z = 0.0;
    return point;
  }

  bool transformBaseToMap(
    const geometry_msgs::msg::PointStamped & base_point,
    const builtin_interfaces::msg::Time & stamp,
    geometry_msgs::msg::PointStamped & map_point)
  {
    try {
      (void)stamp;
      const auto transform = tf_buffer_->lookupTransform(
        semantic_output_frame_id_, base_frame_id_, tf2::TimePointZero,
        tf2::durationFromSec(tf_timeout_s_));
      tf2::doTransform(base_point, map_point, transform);
      map_point.header.frame_id = semantic_output_frame_id_;
      return true;
    } catch (const tf2::TransformException & ex) {
      if (!allow_tf_fallback_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 3000, "TF lookup %s <- %s failed: %s",
          semantic_output_frame_id_.c_str(), base_frame_id_.c_str(), ex.what());
        return false;
      }

      map_point = base_point;
      map_point.header.frame_id = base_frame_id_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "TF lookup %s <- %s failed; using base_link fallback until SLAM publishes TF: %s",
        semantic_output_frame_id_.c_str(), base_frame_id_.c_str(), ex.what());
      return true;
    }
  }

  void computeHeightBand(
    const DetectionWindow & window, double camera_object_distance, bool is_surface,
    bool is_ground_contact, double & z_min, double & z_max) const
  {
    const double phi_top = effectiveVerticalAngle(window.v_top);
    const double phi_bottom = effectiveVerticalAngle(window.v_bottom);
    const double z_top = camera_height_m_ + camera_object_distance * std::tan(phi_top);
    const double z_bottom = camera_height_m_ + camera_object_distance * std::tan(phi_bottom);

    if (is_ground_contact) {
      z_min = 0.0;
      z_max = fusion::clampDouble(z_top - z_bottom, 0.0, room_height_m_);
    } else if (is_surface) {
      z_min = fusion::clampDouble(std::min(z_bottom, z_top), 0.0, room_height_m_);
      z_max = fusion::clampDouble(std::max(z_bottom, z_top), 0.0, room_height_m_);
    } else {
      z_min = fusion::clampDouble(std::min(z_bottom, z_top), 0.0, room_height_m_);
      z_max = fusion::clampDouble(std::max(z_bottom, z_top), 0.0, room_height_m_);
    }

    if (z_min > z_max) {
      std::swap(z_min, z_max);
    }
  }

  double effectiveVerticalAngle(int v) const
  {
    const auto index = static_cast<std::size_t>(fusion::clampInt(v, 0, image_height_ - 1));
    return vertical_lut_[index] + camera_pitch_in_base_rad_ + base_pitch_rad_;
  }

  std::array<double, 2> computePlanarCovariance(const RangeStats & stats) const
  {
    const double sigma_range_sq =
      range_sensor_stddev_m_ * range_sensor_stddev_m_ +
      std::pow(1.4826 * stats.mad_range, 2.0) +
      range_quantile_stddev_m_ * range_quantile_stddev_m_;
    const double sigma_angle_sq =
      beam_angle_stddev_rad_ * beam_angle_stddev_rad_ +
      yaw_extrinsic_stddev_rad_ * yaw_extrinsic_stddev_rad_;
    const double alpha = stats.circular_angle_l;
    const double rho = stats.selected_range;

    const double var_x_l =
      std::cos(alpha) * std::cos(alpha) * sigma_range_sq +
      rho * rho * std::sin(alpha) * std::sin(alpha) * sigma_angle_sq;
    const double var_y_l =
      std::sin(alpha) * std::sin(alpha) * sigma_range_sq +
      rho * rho * std::cos(alpha) * std::cos(alpha) * sigma_angle_sq;

    return {std::max(1.0e-6, var_x_l), std::max(1.0e-6, var_y_l)};
  }

  double computeTimeOffsetSeconds(
    const builtin_interfaces::msg::Time & detection_stamp,
    const builtin_interfaces::msg::Time & scan_stamp) const
  {
    if (stampIsZero(detection_stamp) || stampIsZero(scan_stamp)) {
      return 0.0;
    }
    return (rclcpp::Time(detection_stamp) - rclcpp::Time(scan_stamp)).seconds();
  }

  double computeFinalConfidence(
    double detector_score, double valid_ratio, double mad_range, double angular_width,
    double time_offset_s, double trace_sigma) const
  {
    const double eps = 1.0e-9;
    const double q_rho = std::exp(-mad_range / (range_stability_sigma_m_ + eps));
    const double q_alpha = std::exp(
      -(angular_width * angular_width) /
      (2.0 * angular_width_sigma_rad_ * angular_width_sigma_rad_ + eps));
    const double q_t = std::exp(
      -(time_offset_s * time_offset_s) /
      (2.0 * time_offset_sigma_s_ * time_offset_sigma_s_ + eps));
    const double g_o = detector_score * valid_ratio * q_rho * q_alpha * q_t;
    return g_o * std::exp(-trace_sigma / (map_sigma_m_ * map_sigma_m_ + eps));
  }

  bool classIn(
    const std::string & class_key, const std::unordered_set<std::string> & class_set) const
  {
    return class_set.find(class_key) != class_set.end();
  }

  std::string classKey(const monolidar_25d_msgs::msg::Detection2D & detection) const
  {
    if (!detection.class_id.empty()) {
      return lowerCopy(detection.class_id);
    }
    return lowerCopy(detection.class_label);
  }

  void logReject(
    const monolidar_25d_msgs::msg::Detection2D & detection, const std::string & reason)
  {
    ++rejected_count_;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "Rejected detection class=%s reason='%s' accepted=%zu rejected=%zu",
      classKey(detection).c_str(), reason.c_str(), accepted_count_, rejected_count_);
  }

  std::string detections_topic_;
  std::string scan_topic_;
  std::string camera_info_topic_;
  std::string observations_topic_;
  std::string map_frame_id_;
  std::string base_frame_id_;
  std::string semantic_output_frame_id_;

  int image_width_{640};
  int image_height_{480};
  double camera_horizontal_fov_rad_{1.0471975512};
  double camera_fx_px_{554.256};
  double camera_fy_px_{554.256};
  double camera_cx_px_{319.5};
  double camera_cy_px_{239.5};
  double camera_horizontal_sign_{-1.0};

  double camera_yaw_in_base_rad_{0.0};
  double lidar_yaw_in_base_rad_{0.0};
  double camera_pitch_in_base_rad_{0.0};
  double base_pitch_rad_{0.0};
  std::array<double, 3> camera_xyz_in_base_{0.17, 0.0, 0.07};
  std::array<double, 3> lidar_xyz_in_base_{0.08, 0.0, 0.085};
  double camera_height_m_{0.17};
  double room_height_m_{2.4};

  double detection_confidence_min_{0.20};
  int bbox_area_min_px_{64};
  double max_bbox_angular_width_rad_{1.20};
  double min_valid_beam_ratio_{0.10};
  double object_range_quantile_{0.20};
  double other_range_quantile_{0.20};
  double range_stability_sigma_m_{0.50};
  double range_sensor_stddev_m_{0.02};
  double range_quantile_stddev_m_{0.03};
  double beam_angle_stddev_rad_{0.00436};
  double yaw_extrinsic_stddev_rad_{0.01};
  double angular_width_sigma_rad_{0.35};
  double time_offset_sigma_s_{0.20};
  double map_sigma_m_{2.0};
  double min_final_confidence_{0.05};
  double tf_timeout_s_{0.05};
  bool allow_tf_fallback_{true};

  std::unordered_set<std::string> object_classes_;
  std::unordered_set<std::string> surface_classes_;
  std::unordered_set<std::string> ground_contact_classes_;
  std::vector<double> horizontal_lut_;
  std::vector<double> vertical_lut_;

  std::size_t accepted_count_{0};
  std::size_t rejected_count_{0};

  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<monolidar_25d_msgs::msg::Detection2DArray>::SharedPtr detections_sub_;
  rclcpp::Publisher<monolidar_25d_msgs::msg::SemanticObservation>::SharedPtr observations_pub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SemanticFusionNode>());
  rclcpp::shutdown();
  return 0;
}
