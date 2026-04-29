#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/duration.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "monolidar_25d_fusion/sector_fusion_utils.hpp"
#include "monolidar_25d_msgs/msg/detection2_d.hpp"
#include "monolidar_25d_msgs/msg/detection2_d_array.hpp"
#include "monolidar_25d_msgs/msg/semantic_observation.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/header.hpp"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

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

std::string trimCopy(const std::string & value)
{
  const auto begin = std::find_if_not(value.begin(), value.end(), [](unsigned char c) {
    return std::isspace(c) != 0;
  });
  const auto end = std::find_if_not(value.rbegin(), value.rend(), [](unsigned char c) {
    return std::isspace(c) != 0;
  }).base();
  if (begin >= end) {
    return "";
  }
  return std::string(begin, end);
}

bool stampIsZero(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec == 0 && stamp.nanosec == 0;
}

builtin_interfaces::msg::Time timeFromNanoseconds(std::int64_t nanoseconds)
{
  auto stamp = builtin_interfaces::msg::Time();
  stamp.sec = static_cast<std::int32_t>(nanoseconds / 1000000000LL);
  stamp.nanosec = static_cast<std::uint32_t>(nanoseconds % 1000000000LL);
  return stamp;
}

builtin_interfaces::msg::Duration durationFromSeconds(double seconds)
{
  seconds = std::max(0.0, seconds);
  auto duration = builtin_interfaces::msg::Duration();
  duration.sec = static_cast<std::int32_t>(std::floor(seconds));
  duration.nanosec =
    static_cast<std::uint32_t>((seconds - static_cast<double>(duration.sec)) * 1.0e9);
  return duration;
}

geometry_msgs::msg::Point point(double x, double y, double z)
{
  auto p = geometry_msgs::msg::Point();
  p.x = x;
  p.y = y;
  p.z = z;
  return p;
}

diagnostic_msgs::msg::KeyValue keyValue(const std::string & key, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue kv;
  kv.key = key;
  kv.value = value;
  return kv;
}

diagnostic_msgs::msg::KeyValue keyValue(const std::string & key, double value)
{
  std::ostringstream out;
  out << value;
  return keyValue(key, out.str());
}

diagnostic_msgs::msg::KeyValue keyValue(const std::string & key, std::size_t value)
{
  return keyValue(key, std::to_string(value));
}

diagnostic_msgs::msg::KeyValue keyValue(const std::string & key, bool value)
{
  return keyValue(key, std::string(value ? "true" : "false"));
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
    selected_sector_pub_ =
      create_publisher<visualization_msgs::msg::MarkerArray>(selected_sector_topic_, 10);
    debug_markers_pub_ =
      create_publisher<visualization_msgs::msg::MarkerArray>(semantic_debug_topic_, 10);
    sync_debug_pub_ =
      create_publisher<diagnostic_msgs::msg::DiagnosticArray>(sync_debug_topic_, 10);
    rejection_debug_pub_ =
      create_publisher<diagnostic_msgs::msg::DiagnosticArray>(rejection_debug_topic_, 10);

    RCLCPP_INFO(
      get_logger(),
      "Semantic fusion started: detections=%s scan=%s camera_info=%s output=%s map=%s base=%s",
      detections_topic_.c_str(), scan_topic_.c_str(), camera_info_topic_.c_str(),
      observations_topic_.c_str(), semantic_output_frame_id_.c_str(), base_frame_id_.c_str());
    RCLCPP_INFO(
      get_logger(),
      "Fusion params: theta_C=%.4f theta_L=%.4f s_u=%.1f beta_C=%.4f beta_B=%.4f "
      "h_C=%.3f camera_center_base_xy=[%.3f %.3f] H_room=%.2f sector_mode=%s "
      "range_mode=%s height_range_source=%s",
      theta_c_rad_, theta_l_rad_, camera_horizontal_sign_, beta_c_rad_, beta_b_rad_,
      camera_height_m_, camera_center_base_xy_[0], camera_center_base_xy_[1], room_height_m_,
      sector_mode_.c_str(), range_selection_mode_.c_str(), height_range_source_.c_str());
    RCLCPP_INFO(
      get_logger(),
      "Fusion sync gate: tau_sync=%.3fs max_detection_age=%.3fs sigma_t=%.3fs "
      "artificial_detection_delay=%.3fs debug=%s rejections=%s",
      max_abs_time_offset_s_, max_detection_age_s_, sigma_time_s_,
      artificial_detection_delay_s_, sync_debug_topic_.c_str(), rejection_debug_topic_.c_str());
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

  struct RangeSample
  {
    std::size_t index{0};
    double range{0.0};
    double angle_l{0.0};
  };

  struct RangeStats
  {
    std::vector<RangeSample> valid_samples;
    std::vector<RangeSample> selected_samples;
    double selected_range{0.0};
    double median_range{0.0};
    double mad_range{0.0};
    double selected_mad_range{0.0};
    double valid_ratio{0.0};
    double circular_angle_l{0.0};
  };

  struct PlanarCovariance
  {
    double xx{0.0};
    double xy{0.0};
    double yy{0.0};

    double trace() const { return xx + yy; }
  };

  struct ConfidenceScores
  {
    double q_rho{0.0};
    double q_alpha{0.0};
    double q_t{0.0};
    double g_o{0.0};
    double g_final{0.0};
  };

  struct SmoothedWindow
  {
    double u_left{0.0};
    double u_right{0.0};
    double v_top{0.0};
    double v_bottom{0.0};
    bool initialized{false};
  };

  void loadParameters()
  {
    detections_topic_ = declare_parameter<std::string>("detections_topic", "/detections");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    camera_info_topic_ = declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");
    observations_topic_ =
      declare_parameter<std::string>("semantic_observations_topic", "/semantic_observations");
    selected_sector_topic_ =
      declare_parameter<std::string>("selected_lidar_sector_topic", "/debug/selected_lidar_sector");
    semantic_debug_topic_ = declare_parameter<std::string>(
      "semantic_fusion_markers_topic", "/debug/semantic_fusion_markers");
    sync_debug_topic_ =
      declare_parameter<std::string>("sync_debug_topic", "/debug/semantic_fusion_sync");
    rejection_debug_topic_ = declare_parameter<std::string>(
      "rejection_diagnostics_topic", "/debug/semantic_fusion_rejections");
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
    camera_horizontal_sign_ = declare_parameter<double>("s_u", camera_horizontal_sign_);

    theta_c_rad_ = declare_parameter<double>("camera_yaw_in_base_rad", 0.0);
    theta_c_rad_ = declare_parameter<double>("theta_C", theta_c_rad_);
    theta_l_rad_ = declare_parameter<double>("lidar_yaw_in_base_rad", 0.0);
    theta_l_rad_ = declare_parameter<double>("theta_L", theta_l_rad_);
    beta_c_rad_ = declare_parameter<double>("camera_pitch_in_base_rad", 0.0);
    beta_c_rad_ = declare_parameter<double>("beta_C", beta_c_rad_);
    beta_b_rad_ = declare_parameter<double>("base_pitch_rad", 0.0);
    beta_b_rad_ = declare_parameter<double>("beta_B", beta_b_rad_);

    camera_xyz_in_base_ = vector3Parameter("camera_xyz_in_base", {0.17, 0.0, 0.07});
    lidar_xyz_in_base_ = vector3Parameter("lidar_xyz_in_base", {0.08, 0.0, 0.085});
    camera_height_m_ = declare_parameter<double>("camera_height_m", camera_xyz_in_base_[2]);
    camera_height_m_ = declare_parameter<double>("h_C", camera_height_m_);
    room_height_m_ = declare_parameter<double>("room_height_m", 2.4);
    room_height_m_ = declare_parameter<double>("H_room", room_height_m_);
    const auto camera_center_base_xy = declare_parameter<std::vector<double>>(
      "camera_center_base_xy", {camera_xyz_in_base_[0], camera_xyz_in_base_[1]});
    if (camera_center_base_xy.size() == 2U) {
      camera_center_base_xy_[0] = camera_center_base_xy[0];
      camera_center_base_xy_[1] = camera_center_base_xy[1];
    } else {
      camera_center_base_xy_[0] = camera_xyz_in_base_[0];
      camera_center_base_xy_[1] = camera_xyz_in_base_[1];
      RCLCPP_WARN(
        get_logger(), "camera_center_base_xy must have 2 values; using camera_xyz_in_base x/y");
    }

    detection_confidence_min_ = declare_parameter<double>("detection_confidence_min", 0.20);
    detection_confidence_min_ = declare_parameter<double>("tau_det", detection_confidence_min_);
    const std::vector<std::string> default_tau_det_by_class = {
      "wall:0.20", "low_wall:0.20", "table:0.20", "box:0.20", "cabinet:0.20",
      "door:0.20", "chair:0.20", "sofa:0.20", "person:0.25",
      "dynamic_person:0.25", "moving_object:0.25", "unknown_object:0.30",
      "synthetic_box:0.20"};
    tau_det_by_class_ = parseClassDoubleMap(
      "tau_det_by_class",
      declare_parameter<std::vector<std::string>>(
        "tau_det_by_class", default_tau_det_by_class));

    bbox_area_min_px_ = declare_parameter<int>("bbox_area_min_px", 64);
    bbox_area_min_px_ = declare_parameter<int>("tau_area_min", bbox_area_min_px_);
    const std::vector<std::string> default_tau_area_min_by_class = {
      "wall:64", "low_wall:64", "table:64", "box:64", "cabinet:64",
      "door:64", "chair:64", "sofa:64", "person:96", "dynamic_person:96",
      "moving_object:96", "unknown_object:128", "synthetic_box:64"};
    tau_area_min_by_class_ = parseClassDoubleMap(
      "tau_area_min_by_class",
      declare_parameter<std::vector<std::string>>(
        "tau_area_min_by_class", default_tau_area_min_by_class));

    max_bbox_aspect_ratio_ = declare_parameter<double>("max_bbox_aspect_ratio", 0.0);
    const std::vector<std::string> default_max_aspect_by_class = {
      "wall:30.0", "low_wall:12.0", "table:12.0", "box:8.0", "cabinet:10.0",
      "door:12.0", "chair:8.0", "sofa:12.0", "person:8.0", "dynamic_person:8.0",
      "moving_object:8.0", "unknown_object:6.0", "synthetic_box:8.0"};
    max_bbox_aspect_ratio_by_class_ = parseClassDoubleMap(
      "max_bbox_aspect_ratio_by_class",
      declare_parameter<std::vector<std::string>>(
        "max_bbox_aspect_ratio_by_class", default_max_aspect_by_class));

    max_sector_width_rad_ = declare_parameter<double>("max_sector_width_rad", 1.20);
    max_sector_width_rad_ = declare_parameter<double>(
      "max_bbox_angular_width_rad", max_sector_width_rad_);
    min_valid_beam_ratio_ = declare_parameter<double>("min_valid_beam_ratio", 0.10);
    min_valid_beam_ratio_ = declare_parameter<double>("tau_valid_ratio", min_valid_beam_ratio_);
    max_abs_time_offset_s_ = declare_parameter<double>("max_abs_time_offset_s", 0.50);
    max_abs_time_offset_s_ = declare_parameter<double>("tau_sync", max_abs_time_offset_s_);
    max_abs_time_offset_s_ = std::max(0.0, max_abs_time_offset_s_);
    max_detection_age_s_ = declare_parameter<double>("max_detection_age_s", max_abs_time_offset_s_);
    artificial_detection_delay_s_ =
      declare_parameter<double>("artificial_detection_delay_s", 0.0);
    artificial_detection_delay_s_ = std::max(0.0, artificial_detection_delay_s_);
    enable_temporal_bbox_smoothing_ =
      declare_parameter<bool>("enable_temporal_bbox_smoothing", false);
    bbox_smoothing_alpha_ = fusion::clampDouble(
      declare_parameter<double>("bbox_smoothing_alpha", 0.60), 0.0, 1.0);
    enable_class_confidence_prior_ =
      declare_parameter<bool>("enable_class_confidence_prior", false);
    class_confidence_prior_by_class_ = parseClassDoubleMap(
      "class_confidence_prior_by_class",
      declare_parameter<std::vector<std::string>>(
        "class_confidence_prior_by_class",
        {"wall:1.0", "low_wall:1.0", "table:1.0", "box:1.0", "cabinet:1.0",
          "door:1.0", "chair:1.0", "sofa:1.0", "person:1.0", "dynamic_person:1.0",
          "moving_object:1.0", "unknown_object:1.0", "synthetic_box:1.0"}));
    publish_rejection_diagnostics_ =
      declare_parameter<bool>("publish_rejection_diagnostics", true);

    object_range_quantile_ = declare_parameter<double>("object_range_quantile", 0.20);
    other_range_quantile_ = declare_parameter<double>("other_range_quantile", 0.20);
    surface_range_quantile_ = declare_parameter<double>("surface_range_quantile", 0.50);
    sector_mode_ = lowerCopy(declare_parameter<std::string>("sector_mode", "bbox"));
    if (sector_mode_ != "bbox" && sector_mode_ != "center_beam") {
      RCLCPP_WARN(
        get_logger(), "Unsupported sector_mode='%s'; using bbox", sector_mode_.c_str());
      sector_mode_ = "bbox";
    }
    range_selection_mode_ =
      lowerCopy(declare_parameter<std::string>("range_selection_mode", "quantile"));
    if (
      range_selection_mode_ != "quantile" && range_selection_mode_ != "cluster" &&
      range_selection_mode_ != "min" && range_selection_mode_ != "center_beam")
    {
      RCLCPP_WARN(
        get_logger(), "Unsupported range_selection_mode='%s'; using quantile",
        range_selection_mode_.c_str());
      range_selection_mode_ = "quantile";
    }
    height_range_source_ =
      lowerCopy(declare_parameter<std::string>("height_range_source", "camera_distance"));
    if (height_range_source_ == "d_c") {
      height_range_source_ = "camera_distance";
    } else if (height_range_source_ == "rho_hat") {
      height_range_source_ = "selected_range";
    }
    if (height_range_source_ != "camera_distance" && height_range_source_ != "selected_range") {
      RCLCPP_WARN(
        get_logger(), "Unsupported height_range_source='%s'; using camera_distance",
        height_range_source_.c_str());
      height_range_source_ = "camera_distance";
    }
    cluster_range_jump_threshold_m_ =
      declare_parameter<double>("cluster_range_jump_threshold_m", 0.35);
    cluster_range_jump_threshold_m_ =
      declare_parameter<double>("tau_rho_cluster", cluster_range_jump_threshold_m_);

    sigma_rho_score_m_ = declare_parameter<double>("range_stability_sigma_m", 0.50);
    sigma_rho_score_m_ = declare_parameter<double>("sigma_rho_score", sigma_rho_score_m_);
    range_sensor_stddev_m_ = declare_parameter<double>("range_sensor_stddev_m", 0.02);
    range_quantile_stddev_m_ = declare_parameter<double>("range_quantile_stddev_m", 0.03);
    beam_angle_stddev_rad_ = declare_parameter<double>("beam_angle_stddev_rad", 0.00436);
    yaw_extrinsic_stddev_rad_ = declare_parameter<double>("yaw_extrinsic_stddev_rad", 0.01);
    sigma_alpha_score_rad_ = declare_parameter<double>("angular_width_sigma_rad", 0.35);
    sigma_alpha_score_rad_ = declare_parameter<double>("sigma_alpha_score", sigma_alpha_score_rad_);
    sigma_time_s_ = declare_parameter<double>("time_offset_sigma_s", 0.20);
    sigma_time_s_ = declare_parameter<double>("sigma_t", sigma_time_s_);
    sigma_time_s_ = std::max(1.0e-6, sigma_time_s_);
    map_sigma_m_ = declare_parameter<double>("map_sigma_m", 2.0);
    min_final_confidence_ = declare_parameter<double>("min_final_confidence", 0.05);
    min_final_confidence_ = declare_parameter<double>("tau_g", min_final_confidence_);
    tf_timeout_s_ = declare_parameter<double>("tf_timeout_s", 0.05);
    allow_tf_fallback_ = declare_parameter<bool>("allow_tf_fallback", true);
    debug_publish_ = declare_parameter<bool>("debug_publish", true);
    debug_marker_lifetime_s_ = declare_parameter<double>("debug_marker_lifetime_s", 0.25);

    object_classes_ = toClassSet(
      declare_parameter<std::vector<std::string>>(
        "object_classes",
        {"synthetic_box", "person", "dynamic_person", "moving_object", "chair", "table", "box"}));
    surface_classes_ = toClassSet(
      declare_parameter<std::vector<std::string>>(
        "surface_classes", {"wall", "floor", "ceiling", "surface"}));
    ground_contact_classes_ = toClassSet(
      declare_parameter<std::vector<std::string>>(
        "ground_contact_classes",
        {"synthetic_box", "person", "dynamic_person", "moving_object", "chair", "table", "box"}));
    dynamic_classes_ = toClassSet(
      declare_parameter<std::vector<std::string>>(
        "dynamic_classes", {"person", "dynamic_person", "moving_object"}));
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

  std::unordered_map<std::string, double> parseClassDoubleMap(
    const std::string & parameter_name, const std::vector<std::string> & entries)
  {
    std::unordered_map<std::string, double> result;
    for (const auto & entry : entries) {
      const auto separator = entry.find_first_of(":=");
      if (separator == std::string::npos) {
        RCLCPP_WARN(
          get_logger(), "Ignoring malformed %s entry '%s'; expected class:value",
          parameter_name.c_str(), entry.c_str());
        continue;
      }

      const auto key = lowerCopy(trimCopy(entry.substr(0, separator)));
      const auto value_text = trimCopy(entry.substr(separator + 1U));
      if (key.empty() || value_text.empty()) {
        RCLCPP_WARN(
          get_logger(), "Ignoring malformed %s entry '%s'; empty class or value",
          parameter_name.c_str(), entry.c_str());
        continue;
      }

      try {
        result[key] = std::stod(value_text);
      } catch (const std::exception & ex) {
        RCLCPP_WARN(
          get_logger(), "Ignoring malformed %s entry '%s': %s",
          parameter_name.c_str(), entry.c_str(), ex.what());
      }
    }
    return result;
  }

  double classDoubleValue(
    const std::unordered_map<std::string, double> & values,
    const std::string & class_key,
    double fallback) const
  {
    const auto it = values.find(class_key);
    if (it != values.end()) {
      return it->second;
    }
    return fallback;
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
    latest_camera_info_ = msg;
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
    if (!latest_camera_info_) {
      RCLCPP_WARN_ONCE(
        get_logger(),
        "No CameraInfo has been received; using configured fallback intrinsics until it arrives");
    }

    for (const auto & detection : msg->detections) {
      processDetection(detection, msg->header);
    }
  }

  void processDetection(
    const monolidar_25d_msgs::msg::Detection2D & detection,
    const std_msgs::msg::Header & array_header)
  {
    const auto process_start = std::chrono::steady_clock::now();
    const auto elapsed_ms = [process_start]() {
      return std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - process_start).count();
    };
    const auto class_key = classKey(detection);
    const double confidence_prior = classConfidencePrior(class_key);
    const double effective_detector_confidence = fusion::clampDouble(
      static_cast<double>(detection.confidence) * confidence_prior, 0.0, 1.0);
    const auto detection_stamp = chooseDetectionStamp(detection, array_header);
    const double raw_time_offset_s = computeTimeOffsetSeconds(detection_stamp, *latest_scan_);
    const double time_offset_s = raw_time_offset_s - artificial_detection_delay_s_;
    const double q_t = computeTemporalQuality(time_offset_s);

    auto reject = [&](const std::string & code, const std::string & detail,
                      double final_confidence = 0.0, std::size_t sector_size = 0U,
                      double valid_ratio = std::numeric_limits<double>::quiet_NaN()) {
      rejectDetection(
        detection, detection_stamp, raw_time_offset_s, time_offset_s, q_t, final_confidence,
        code, detail, sector_size, valid_ratio, elapsed_ms());
    };

    if (max_detection_age_s_ >= 0.0 && -raw_time_offset_s > max_detection_age_s_) {
      std::ostringstream reason;
      reason << "detection age " << -raw_time_offset_s << "s exceeds max_detection_age_s="
             << max_detection_age_s_;
      reject("stale_detection", reason.str());
      return;
    }
    if (std::abs(time_offset_s) > max_abs_time_offset_s_) {
      std::ostringstream reason;
      reason << "sync offset " << time_offset_s << "s exceeds tau_sync="
             << max_abs_time_offset_s_ << " q_t=" << q_t
             << " artificial_delay=" << artificial_detection_delay_s_;
      reject("stale_detection", reason.str());
      return;
    }

    DetectionWindow window;
    std::string reject_code;
    std::string reject_reason;
    if (!preprocessDetection(
        detection, class_key, effective_detector_confidence, confidence_prior, window,
        reject_code, reject_reason))
    {
      reject(reject_code, reject_reason);
      return;
    }

    const bool is_surface = classIn(class_key, surface_classes_);
    const bool is_ground_contact = classIn(class_key, ground_contact_classes_);
    const bool is_object = classIn(class_key, object_classes_) || is_ground_contact;
    const bool is_dynamic = classIn(class_key, dynamic_classes_);

    const auto sector = detectionToSector(window);
    if (sector.indices.empty()) {
      reject("empty_sector", "empty LiDAR sector");
      return;
    }
    if (max_sector_width_rad_ > 0.0 && sector.angular_width > max_sector_width_rad_ && !is_surface) {
      std::ostringstream reason;
      reason << "bbox angular width " << sector.angular_width
             << " exceeds non-surface max_sector_width_rad=" << max_sector_width_rad_;
      reject("invalid_bbox", reason.str(), 0.0, sector.indices.size());
      return;
    }

    RangeStats range_stats;
    if (!extractRangeStats(sector, is_object, is_surface, range_stats, reject_code, reject_reason)) {
      std::ostringstream reason;
      reason << reject_reason << " sector_size=" << sector.indices.size()
             << " valid_ratio=" << range_stats.valid_ratio;
      reject(reject_code, reason.str(), 0.0, sector.indices.size(), range_stats.valid_ratio);
      return;
    }

    const auto base_point =
      lidarToBase(range_stats.selected_range, range_stats.circular_angle_l, detection_stamp);
    const double d_c = std::hypot(
      base_point.point.x - camera_center_base_xy_[0],
      base_point.point.y - camera_center_base_xy_[1]);
    const double height_distance =
      heightRangeDistance(range_stats.selected_range, d_c);

    double z_min = 0.0;
    double z_max = 0.0;
    computeHeightBand(window, height_distance, is_surface, is_ground_contact, z_min, z_max);
    if (!std::isfinite(z_min) || !std::isfinite(z_max) || z_min > z_max) {
      std::ostringstream reason;
      reason << "invalid height band z_min=" << z_min << " z_max=" << z_max
             << " height_distance=" << height_distance;
      reject(
        "invalid_height", reason.str(), 0.0, sector.indices.size(), range_stats.valid_ratio);
      return;
    }

    auto map_point = geometry_msgs::msg::PointStamped();
    if (!transformBaseToMap(base_point, detection_stamp, map_point)) {
      reject("tf_failure", "map/base_link TF unavailable", 0.0, sector.indices.size(),
        range_stats.valid_ratio);
      return;
    }

    const auto covariance = computePlanarCovariance(range_stats, sector.angular_width);
    const double height_covariance = std::max(0.01, (z_max - z_min) * (z_max - z_min) / 12.0);
    const auto confidence_scores = computeFinalConfidence(
      effective_detector_confidence, range_stats.valid_ratio, range_stats.mad_range,
      sector.angular_width, time_offset_s, covariance.trace());

    if (confidence_scores.g_final < min_final_confidence_) {
      std::ostringstream reason;
      reason << "g_final=" << confidence_scores.g_final << " below tau_g="
             << min_final_confidence_ << " q_rho=" << confidence_scores.q_rho
             << " q_alpha=" << confidence_scores.q_alpha << " q_t=" << confidence_scores.q_t
             << " detector_confidence=" << detection.confidence
             << " effective_detector_confidence=" << effective_detector_confidence
             << " class_prior=" << confidence_prior;
      reject(
        "low_confidence", reason.str(), confidence_scores.g_final, sector.indices.size(),
        range_stats.valid_ratio);
      return;
    }

    auto observation = monolidar_25d_msgs::msg::SemanticObservation();
    observation.header.stamp = detection_stamp;
    observation.header.frame_id = map_point.header.frame_id;
    observation.class_id = detection.class_id;
    observation.class_label = detection.class_label;
    observation.class_name = displayClassName(detection);
    observation.confidence = static_cast<float>(confidence_scores.g_final);
    observation.position = map_point.point;
    observation.position.z = 0.0;
    observation.position_map = observation.position;
    observation.range = static_cast<float>(range_stats.selected_range);
    observation.bearing = static_cast<float>(std::atan2(base_point.point.y, base_point.point.x));
    observation.vertical_angle_min =
      static_cast<float>(std::min(effectiveVerticalAngle(window.v_top), effectiveVerticalAngle(window.v_bottom)));
    observation.vertical_angle_max =
      static_cast<float>(std::max(effectiveVerticalAngle(window.v_top), effectiveVerticalAngle(window.v_bottom)));
    observation.height_min = static_cast<float>(z_min);
    observation.height_max = static_cast<float>(z_max);
    observation.is_dynamic = is_dynamic;
    observation.covariance_x = static_cast<float>(covariance.xx);
    observation.covariance_y = static_cast<float>(covariance.yy);
    observation.covariance_height = static_cast<float>(height_covariance);
    observation.covariance_xy = {
      static_cast<float>(covariance.xx), static_cast<float>(covariance.xy),
      static_cast<float>(covariance.xy), static_cast<float>(covariance.yy)};

    observations_pub_->publish(observation);
    ++accepted_count_;

    publishSyncDebug(
      detection, detection_stamp, raw_time_offset_s, time_offset_s, confidence_scores.q_t,
      confidence_scores.g_final, "accepted", "", "", sector.indices.size(),
      range_stats.valid_ratio, elapsed_ms());
    logAccepted(
      class_key, sector, range_stats, d_c, z_min, z_max, time_offset_s, confidence_scores,
      observation.header.frame_id);
    if (debug_publish_) {
      publishSelectedSectorMarkers(sector, range_stats, class_key);
      publishSemanticDebugMarkers(observation);
    }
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

  double classConfidencePrior(const std::string & class_key) const
  {
    if (!enable_class_confidence_prior_) {
      return 1.0;
    }
    return fusion::clampDouble(
      classDoubleValue(class_confidence_prior_by_class_, class_key, 1.0), 0.0, 1.0);
  }

  bool preprocessDetection(
    const monolidar_25d_msgs::msg::Detection2D & detection,
    const std::string & class_key,
    double effective_detector_confidence,
    double confidence_prior,
    DetectionWindow & window,
    std::string & reject_code,
    std::string & reject_reason)
  {
    const double tau_det =
      classDoubleValue(tau_det_by_class_, class_key, detection_confidence_min_);
    if (effective_detector_confidence < tau_det) {
      reject_code = "low_score";
      std::ostringstream reason;
      reason << "detector confidence below tau_det for class=" << class_key
             << " raw_confidence=" << detection.confidence
             << " effective_confidence=" << effective_detector_confidence
             << " class_prior=" << confidence_prior << " tau_det=" << tau_det;
      reject_reason = reason.str();
      return false;
    }
    if (detection.bbox_width == 0U || detection.bbox_height == 0U) {
      reject_code = "invalid_bbox";
      reject_reason = "empty bbox";
      return false;
    }

    const auto raw_u1 = static_cast<std::uint64_t>(detection.bbox_x);
    const auto raw_v1 = static_cast<std::uint64_t>(detection.bbox_y);
    const auto raw_u2 = raw_u1 + static_cast<std::uint64_t>(detection.bbox_width) - 1U;
    const auto raw_v2 = raw_v1 + static_cast<std::uint64_t>(detection.bbox_height) - 1U;

    const auto int_max = static_cast<std::uint64_t>(std::numeric_limits<int>::max());
    const int u1 = fusion::clampInt(
      static_cast<int>(std::min<std::uint64_t>(raw_u1, int_max)), 0, image_width_ - 1);
    const int u2 = fusion::clampInt(
      static_cast<int>(std::min<std::uint64_t>(raw_u2, int_max)), 0, image_width_ - 1);
    const int v1 = fusion::clampInt(
      static_cast<int>(std::min<std::uint64_t>(raw_v1, int_max)), 0, image_height_ - 1);
    const int v2 = fusion::clampInt(
      static_cast<int>(std::min<std::uint64_t>(raw_v2, int_max)), 0, image_height_ - 1);

    if (u1 >= u2 || v1 >= v2) {
      reject_code = "invalid_bbox";
      reject_reason = "invalid bbox after image-boundary clamp";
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

    if (enable_temporal_bbox_smoothing_) {
      applyTemporalBboxSmoothing(class_key, window);
    }

    const auto width = window.u_right - window.u_left + 1;
    const auto height = window.v_bottom - window.v_top + 1;
    if (width <= 1 || height <= 1) {
      reject_code = "invalid_bbox";
      reject_reason = "invalid bbox after mask/smoothing";
      return false;
    }

    const auto area = static_cast<std::int64_t>(width) * static_cast<std::int64_t>(height);
    const double tau_area =
      classDoubleValue(tau_area_min_by_class_, class_key, static_cast<double>(bbox_area_min_px_));
    if (static_cast<double>(area) < tau_area) {
      reject_code = "small_area";
      std::ostringstream reason;
      reason << "bbox area " << area << " below tau_area_min for class=" << class_key
             << " threshold=" << tau_area;
      reject_reason = reason.str();
      return false;
    }

    const double aspect_ratio = std::max(
      static_cast<double>(width) / static_cast<double>(height),
      static_cast<double>(height) / static_cast<double>(width));
    const double max_aspect = classDoubleValue(
      max_bbox_aspect_ratio_by_class_, class_key, max_bbox_aspect_ratio_);
    if (max_aspect > 1.0 && aspect_ratio > max_aspect) {
      reject_code = "invalid_bbox";
      std::ostringstream reason;
      reason << "bbox aspect ratio " << aspect_ratio << " exceeds class max for "
             << class_key << ": " << max_aspect;
      reject_reason = reason.str();
      return false;
    }

    return true;
  }

  void applyTemporalBboxSmoothing(const std::string & class_key, DetectionWindow & window)
  {
    auto & state = smoothed_windows_[class_key];
    if (!state.initialized) {
      state.u_left = static_cast<double>(window.u_left);
      state.u_right = static_cast<double>(window.u_right);
      state.v_top = static_cast<double>(window.v_top);
      state.v_bottom = static_cast<double>(window.v_bottom);
      state.initialized = true;
      return;
    }

    const double alpha = bbox_smoothing_alpha_;
    state.u_left = alpha * static_cast<double>(window.u_left) + (1.0 - alpha) * state.u_left;
    state.u_right = alpha * static_cast<double>(window.u_right) + (1.0 - alpha) * state.u_right;
    state.v_top = alpha * static_cast<double>(window.v_top) + (1.0 - alpha) * state.v_top;
    state.v_bottom = alpha * static_cast<double>(window.v_bottom) + (1.0 - alpha) * state.v_bottom;

    window.u_left = fusion::clampInt(
      static_cast<int>(std::lround(state.u_left)), 0, image_width_ - 1);
    window.u_right = fusion::clampInt(
      static_cast<int>(std::lround(state.u_right)), 0, image_width_ - 1);
    window.v_top = fusion::clampInt(
      static_cast<int>(std::lround(state.v_top)), 0, image_height_ - 1);
    window.v_bottom = fusion::clampInt(
      static_cast<int>(std::lround(state.v_bottom)), 0, image_height_ - 1);

    if (window.u_left > window.u_right) {
      std::swap(window.u_left, window.u_right);
    }
    if (window.v_top > window.v_bottom) {
      std::swap(window.v_top, window.v_bottom);
    }
  }

  Sector detectionToSector(const DetectionWindow & window) const
  {
    if (sector_mode_ == "center_beam" || range_selection_mode_ == "center_beam") {
      return detectionToCenterBeam(window);
    }

    const double alpha_base_left =
      theta_c_rad_ + camera_horizontal_sign_ * horizontal_lut_[static_cast<std::size_t>(window.u_left)];
    const double alpha_base_right =
      theta_c_rad_ + camera_horizontal_sign_ * horizontal_lut_[static_cast<std::size_t>(window.u_right)];
    const double alpha_l_left = fusion::wrapAngle(alpha_base_left - theta_l_rad_);
    const double alpha_l_right = fusion::wrapAngle(alpha_base_right - theta_l_rad_);

    auto sector = Sector();
    sector.alpha_left_l = alpha_l_left;
    sector.alpha_right_l = alpha_l_right;
    sector.angular_width = fusion::angularDistance(alpha_l_left, alpha_l_right);
    sector.indices = fusion::sectorIndicesForInterval(
      alpha_l_left, alpha_l_right, latest_scan_->angle_min, latest_scan_->angle_increment,
      latest_scan_->ranges.size());
    return sector;
  }

  Sector detectionToCenterBeam(const DetectionWindow & window) const
  {
    const int u_center = fusion::clampInt(
      (window.u_left + window.u_right) / 2, 0, image_width_ - 1);
    const double alpha_base_center =
      theta_c_rad_ + camera_horizontal_sign_ *
      horizontal_lut_[static_cast<std::size_t>(u_center)];
    const double alpha_l_center = fusion::wrapAngle(alpha_base_center - theta_l_rad_);

    auto sector = Sector();
    sector.alpha_left_l = alpha_l_center;
    sector.alpha_right_l = alpha_l_center;
    sector.angular_width = 0.0;
    if (latest_scan_ && !latest_scan_->ranges.empty()) {
      sector.indices.push_back(
        fusion::angleToBeamIndex(
          alpha_l_center, latest_scan_->angle_min, latest_scan_->angle_increment,
          latest_scan_->ranges.size()));
    }
    return sector;
  }

  bool extractRangeStats(
    const Sector & sector, bool is_object, bool is_surface, RangeStats & stats,
    std::string & reject_code, std::string & reject_reason) const
  {
    stats = RangeStats();
    if (sector.indices.empty()) {
      reject_code = "empty_sector";
      reject_reason = "empty LiDAR sector";
      return false;
    }

    stats.valid_samples.reserve(sector.indices.size());
    for (const auto index : sector.indices) {
      if (index >= latest_scan_->ranges.size()) {
        continue;
      }
      const double range = latest_scan_->ranges[index];
      if (
        fusion::finiteRange(range) && range > latest_scan_->range_min &&
        range < latest_scan_->range_max)
      {
        const double angle = fusion::wrapAngle(
          latest_scan_->angle_min + static_cast<double>(index) * latest_scan_->angle_increment);
        stats.valid_samples.push_back(RangeSample{index, range, angle});
      }
    }

    stats.valid_ratio =
      static_cast<double>(stats.valid_samples.size()) / static_cast<double>(sector.indices.size());
    if (stats.valid_samples.empty()) {
      reject_code = "empty_sector";
      reject_reason = "no finite ranges in LiDAR sector";
      return false;
    }
    if (stats.valid_ratio < min_valid_beam_ratio_) {
      reject_code = "low_valid_ratio";
      reject_reason = "valid range ratio below tau_valid_ratio";
      return false;
    }

    if (range_selection_mode_ == "cluster") {
      stats.selected_samples = selectBestCluster(stats.valid_samples);
      if (stats.selected_samples.empty()) {
        reject_code = "empty_sector";
        reject_reason = "cluster range selection found no cluster";
        return false;
      }
    } else if (range_selection_mode_ == "min") {
      const auto min_it = std::min_element(
        stats.valid_samples.begin(), stats.valid_samples.end(),
        [](const auto & lhs, const auto & rhs) { return lhs.range < rhs.range; });
      if (min_it == stats.valid_samples.end()) {
        reject_code = "empty_sector";
        reject_reason = "minimum range selection found no finite beam";
        return false;
      }
      stats.selected_samples = {*min_it};
    } else {
      stats.selected_samples = stats.valid_samples;
    }

    const auto valid_ranges = sampleRanges(stats.valid_samples);
    const auto selected_ranges = sampleRanges(stats.selected_samples);
    const auto selected_angles = sampleAngles(stats.selected_samples);
    const double q =
      is_surface ? surface_range_quantile_ :
      (is_object ? object_range_quantile_ : other_range_quantile_);
    stats.selected_range =
      range_selection_mode_ == "min" ? selected_ranges.front() : fusion::quantile(selected_ranges, q);
    stats.median_range = fusion::median(valid_ranges);
    stats.mad_range = fusion::mad(valid_ranges);
    stats.selected_mad_range = fusion::mad(selected_ranges);
    stats.circular_angle_l = fusion::circularMean(selected_angles);

    if (!std::isfinite(stats.selected_range) || !std::isfinite(stats.circular_angle_l)) {
      reject_code = "empty_sector";
      reject_reason = "non-finite selected range or angle";
      return false;
    }
    return true;
  }

  std::vector<RangeSample> selectBestCluster(const std::vector<RangeSample> & samples) const
  {
    std::vector<std::vector<RangeSample>> clusters;
    std::vector<RangeSample> current;

    for (const auto & sample : samples) {
      const bool starts_new_cluster =
        current.empty() ||
        sample.index != current.back().index + 1U ||
        std::abs(sample.range - current.back().range) > cluster_range_jump_threshold_m_;

      if (starts_new_cluster && !current.empty()) {
        clusters.push_back(current);
        current.clear();
      }
      current.push_back(sample);
    }
    if (!current.empty()) {
      clusters.push_back(current);
    }

    if (clusters.empty()) {
      return {};
    }

    auto best_it = clusters.begin();
    for (auto it = clusters.begin() + 1; it != clusters.end(); ++it) {
      if (isBetterCluster(*it, *best_it)) {
        best_it = it;
      }
    }
    return *best_it;
  }

  bool isBetterCluster(
    const std::vector<RangeSample> & candidate,
    const std::vector<RangeSample> & incumbent) const
  {
    if (candidate.size() != incumbent.size()) {
      return candidate.size() > incumbent.size();
    }

    const double candidate_mad = fusion::mad(sampleRanges(candidate));
    const double incumbent_mad = fusion::mad(sampleRanges(incumbent));
    if (std::abs(candidate_mad - incumbent_mad) > 1.0e-6) {
      return candidate_mad < incumbent_mad;
    }

    return fusion::median(sampleRanges(candidate)) < fusion::median(sampleRanges(incumbent));
  }

  std::vector<double> sampleRanges(const std::vector<RangeSample> & samples) const
  {
    std::vector<double> ranges;
    ranges.reserve(samples.size());
    for (const auto & sample : samples) {
      ranges.push_back(sample.range);
    }
    return ranges;
  }

  std::vector<double> sampleAngles(const std::vector<RangeSample> & samples) const
  {
    std::vector<double> angles;
    angles.reserve(samples.size());
    for (const auto & sample : samples) {
      angles.push_back(sample.angle_l);
    }
    return angles;
  }

  geometry_msgs::msg::PointStamped lidarToBase(
    double range, double alpha_l, const builtin_interfaces::msg::Time & stamp) const
  {
    const double x_l = range * std::cos(alpha_l);
    const double y_l = range * std::sin(alpha_l);
    const double c = std::cos(theta_l_rad_);
    const double s = std::sin(theta_l_rad_);

    auto point_stamped = geometry_msgs::msg::PointStamped();
    point_stamped.header.frame_id = base_frame_id_;
    point_stamped.header.stamp = stamp;
    point_stamped.point.x = c * x_l - s * y_l + lidar_xyz_in_base_[0];
    point_stamped.point.y = s * x_l + c * y_l + lidar_xyz_in_base_[1];
    point_stamped.point.z = 0.0;
    return point_stamped;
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

  double heightRangeDistance(double selected_range, double camera_distance) const
  {
    if (height_range_source_ == "selected_range") {
      return selected_range;
    }
    return camera_distance;
  }

  double effectiveVerticalAngle(int v) const
  {
    const auto index = static_cast<std::size_t>(fusion::clampInt(v, 0, image_height_ - 1));
    return vertical_lut_[index] + beta_c_rad_ + beta_b_rad_;
  }

  PlanarCovariance computePlanarCovariance(
    const RangeStats & stats, double sector_angular_width) const
  {
    const double robust_sigma = 1.4826 * stats.mad_range;
    const double sigma_range_sq =
      range_sensor_stddev_m_ * range_sensor_stddev_m_ +
      robust_sigma * robust_sigma +
      range_quantile_stddev_m_ * range_quantile_stddev_m_;
    const double sigma_angle_sq =
      beam_angle_stddev_rad_ * beam_angle_stddev_rad_ +
      sector_angular_width * sector_angular_width / 12.0 +
      yaw_extrinsic_stddev_rad_ * yaw_extrinsic_stddev_rad_;

    const double alpha_base = fusion::wrapAngle(stats.circular_angle_l + theta_l_rad_);
    const double rho = stats.selected_range;
    const double c = std::cos(alpha_base);
    const double s = std::sin(alpha_base);
    const double rho_sq_sigma_angle = rho * rho * sigma_angle_sq;

    auto covariance = PlanarCovariance();
    covariance.xx = c * c * sigma_range_sq + s * s * rho_sq_sigma_angle;
    covariance.yy = s * s * sigma_range_sq + c * c * rho_sq_sigma_angle;
    covariance.xy = c * s * (sigma_range_sq - rho_sq_sigma_angle);
    covariance.xx = std::max(1.0e-6, covariance.xx);
    covariance.yy = std::max(1.0e-6, covariance.yy);
    return covariance;
  }

  double computeTimeOffsetSeconds(
    const builtin_interfaces::msg::Time & detection_stamp,
    const sensor_msgs::msg::LaserScan & scan) const
  {
    if (stampIsZero(detection_stamp) || stampIsZero(scan.header.stamp)) {
      return 0.0;
    }

    double scan_midpoint_offset_s = 0.0;
    if (scan.scan_time > 0.0F) {
      scan_midpoint_offset_s = 0.5 * static_cast<double>(scan.scan_time);
    } else if (scan.time_increment > 0.0F && scan.ranges.size() > 1U) {
      scan_midpoint_offset_s =
        0.5 * static_cast<double>(scan.time_increment) *
        static_cast<double>(scan.ranges.size() - 1U);
    }

    const double detection_time_s = rclcpp::Time(detection_stamp).seconds();
    const double scan_reference_time_s =
      rclcpp::Time(scan.header.stamp).seconds() + scan_midpoint_offset_s;
    return detection_time_s - scan_reference_time_s;
  }

  ConfidenceScores computeFinalConfidence(
    double detector_score, double valid_ratio, double mad_range, double angular_width,
    double time_offset_s, double trace_sigma) const
  {
    const double eps = 1.0e-9;
    auto scores = ConfidenceScores();
    scores.q_rho = std::exp(-mad_range / (sigma_rho_score_m_ + eps));
    scores.q_alpha = std::exp(
      -(angular_width * angular_width) /
      (2.0 * sigma_alpha_score_rad_ * sigma_alpha_score_rad_ + eps));
    scores.q_t = computeTemporalQuality(time_offset_s);
    scores.g_o = detector_score * valid_ratio * scores.q_rho * scores.q_alpha * scores.q_t;
    scores.g_final = scores.g_o * std::exp(-trace_sigma / (map_sigma_m_ * map_sigma_m_ + eps));
    return scores;
  }

  double computeTemporalQuality(double time_offset_s) const
  {
    const double eps = 1.0e-9;
    return std::exp(
      -(time_offset_s * time_offset_s) /
      (2.0 * sigma_time_s_ * sigma_time_s_ + eps));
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

  std::string displayClassName(const monolidar_25d_msgs::msg::Detection2D & detection) const
  {
    if (!detection.class_label.empty()) {
      return detection.class_label;
    }
    return detection.class_id;
  }

  void logAccepted(
    const std::string & class_key, const Sector & sector, const RangeStats & range_stats,
    double d_c, double z_min, double z_max, double time_offset_s,
    const ConfidenceScores & confidence_scores, const std::string & frame_id)
  {
    if (debug_publish_) {
      RCLCPP_INFO(
        get_logger(),
        "Accepted semantic observation class=%s selected_sector_size=%zu selected_beams=%zu "
        "valid_range_ratio=%.3f rho_hat=%.3f d_C=%.3f z_min=%.3f z_max=%.3f "
        "confidence=%.3f q_rho=%.3f q_alpha=%.3f q_t=%.3f dt=%.3f frame=%s",
        class_key.c_str(), sector.indices.size(), range_stats.selected_samples.size(),
        range_stats.valid_ratio, range_stats.selected_range, d_c, z_min, z_max,
        confidence_scores.g_final, confidence_scores.q_rho, confidence_scores.q_alpha,
        confidence_scores.q_t, time_offset_s, frame_id.c_str());
      return;
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "Accepted semantic observation class=%s selected_sector_size=%zu valid_range_ratio=%.3f "
      "rho_hat=%.3f d_C=%.3f z_min=%.3f z_max=%.3f confidence=%.3f frame=%s",
      class_key.c_str(), sector.indices.size(), range_stats.valid_ratio, range_stats.selected_range,
      d_c, z_min, z_max, confidence_scores.g_final, frame_id.c_str());
  }

  void publishSyncDebug(
    const monolidar_25d_msgs::msg::Detection2D & detection,
    const builtin_interfaces::msg::Time & detection_stamp,
    double raw_time_offset_s,
    double effective_time_offset_s,
    double q_t,
    double final_confidence,
    const std::string & decision,
    const std::string & rejection_reason = "",
    const std::string & rejection_detail = "",
    std::size_t sector_size = 0U,
    double valid_ratio = std::numeric_limits<double>::quiet_NaN(),
    double fusion_processing_latency_ms = std::numeric_limits<double>::quiet_NaN())
  {
    auto diagnostics = diagnostic_msgs::msg::DiagnosticArray();
    diagnostics.header.stamp = stampIsZero(detection_stamp) ?
      timeFromNanoseconds(now().nanoseconds()) : detection_stamp;

    auto status = diagnostic_msgs::msg::DiagnosticStatus();
    status.name = "monolidar_25d_fusion/sync_gate";
    status.hardware_id = "semantic_fusion_node";
    status.level = decision == "accepted" ?
      diagnostic_msgs::msg::DiagnosticStatus::OK :
      diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.message = decision;
    status.values.push_back(keyValue("class_key", classKey(detection)));
    status.values.push_back(keyValue("accepted", decision == "accepted"));
    status.values.push_back(keyValue("q_t", q_t));
    status.values.push_back(keyValue("time_offset_s", effective_time_offset_s));
    status.values.push_back(keyValue("raw_time_offset_s", raw_time_offset_s));
    status.values.push_back(keyValue("abs_time_offset_s", std::abs(effective_time_offset_s)));
    status.values.push_back(keyValue("artificial_detection_delay_s", artificial_detection_delay_s_));
    status.values.push_back(keyValue("tau_sync", max_abs_time_offset_s_));
    status.values.push_back(keyValue("sigma_t", sigma_time_s_));
    status.values.push_back(keyValue("final_confidence", final_confidence));
    status.values.push_back(keyValue("range_selection_mode", range_selection_mode_));
    status.values.push_back(keyValue("height_range_source", height_range_source_));
    status.values.push_back(keyValue("sector_size", sector_size));
    status.values.push_back(keyValue("valid_ratio", valid_ratio));
    status.values.push_back(keyValue("fusion_processing_latency_ms", fusion_processing_latency_ms));
    if (!rejection_reason.empty()) {
      status.values.push_back(keyValue("rejection_reason", rejection_reason));
      status.values.push_back(keyValue("rejection_detail", rejection_detail));
    }
    status.values.push_back(keyValue("accepted_count", accepted_count_));
    status.values.push_back(keyValue("rejected_count", rejected_count_));
    diagnostics.status.push_back(status);
    sync_debug_pub_->publish(diagnostics);
  }

  void rejectDetection(
    const monolidar_25d_msgs::msg::Detection2D & detection,
    const builtin_interfaces::msg::Time & detection_stamp,
    double raw_time_offset_s,
    double effective_time_offset_s,
    double q_t,
    double final_confidence,
    const std::string & reason,
    const std::string & detail,
    std::size_t sector_size,
    double valid_ratio,
    double fusion_processing_latency_ms)
  {
    ++rejected_count_;
    publishSyncDebug(
      detection, detection_stamp, raw_time_offset_s, effective_time_offset_s, q_t,
      final_confidence, "rejected_" + reason, reason, detail, sector_size, valid_ratio,
      fusion_processing_latency_ms);
    if (publish_rejection_diagnostics_) {
      publishRejectionDiagnostics(
        detection, detection_stamp, raw_time_offset_s, effective_time_offset_s, q_t,
        final_confidence, reason, detail, sector_size, valid_ratio,
        fusion_processing_latency_ms);
    }
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "Rejected detection class=%s reason=%s detail='%s' accepted=%zu rejected=%zu",
      classKey(detection).c_str(), reason.c_str(), detail.c_str(), accepted_count_,
      rejected_count_);
  }

  void publishRejectionDiagnostics(
    const monolidar_25d_msgs::msg::Detection2D & detection,
    const builtin_interfaces::msg::Time & detection_stamp,
    double raw_time_offset_s,
    double effective_time_offset_s,
    double q_t,
    double final_confidence,
    const std::string & reason,
    const std::string & detail,
    std::size_t sector_size,
    double valid_ratio,
    double fusion_processing_latency_ms)
  {
    auto diagnostics = diagnostic_msgs::msg::DiagnosticArray();
    diagnostics.header.stamp = stampIsZero(detection_stamp) ?
      timeFromNanoseconds(now().nanoseconds()) : detection_stamp;

    auto status = diagnostic_msgs::msg::DiagnosticStatus();
    status.name = "monolidar_25d_fusion/rejection";
    status.hardware_id = "semantic_fusion_node";
    status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.message = reason;
    status.values.push_back(keyValue("reason", reason));
    status.values.push_back(keyValue("detail", detail));
    status.values.push_back(keyValue("class_key", classKey(detection)));
    status.values.push_back(keyValue("class_label", displayClassName(detection)));
    status.values.push_back(keyValue("detector_confidence", detection.confidence));
    status.values.push_back(keyValue("bbox_x", std::to_string(detection.bbox_x)));
    status.values.push_back(keyValue("bbox_y", std::to_string(detection.bbox_y)));
    status.values.push_back(keyValue("bbox_width", std::to_string(detection.bbox_width)));
    status.values.push_back(keyValue("bbox_height", std::to_string(detection.bbox_height)));
    status.values.push_back(keyValue("raw_time_offset_s", raw_time_offset_s));
    status.values.push_back(keyValue("effective_time_offset_s", effective_time_offset_s));
    status.values.push_back(keyValue("q_t", q_t));
    status.values.push_back(keyValue("final_confidence", final_confidence));
    status.values.push_back(keyValue("sector_size", sector_size));
    status.values.push_back(keyValue("valid_ratio", valid_ratio));
    status.values.push_back(keyValue("fusion_processing_latency_ms", fusion_processing_latency_ms));
    status.values.push_back(keyValue("range_selection_mode", range_selection_mode_));
    status.values.push_back(keyValue("height_range_source", height_range_source_));
    status.values.push_back(keyValue("accepted_count", accepted_count_));
    status.values.push_back(keyValue("rejected_count", rejected_count_));
    diagnostics.status.push_back(status);
    rejection_debug_pub_->publish(diagnostics);
  }

  void publishSelectedSectorMarkers(
    const Sector & sector, const RangeStats & range_stats, const std::string & class_key)
  {
    if (!latest_scan_) {
      return;
    }

    auto marker_array = visualization_msgs::msg::MarkerArray();
    auto clear_marker = visualization_msgs::msg::Marker();
    clear_marker.header = latest_scan_->header;
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(clear_marker);

    auto sector_marker = visualization_msgs::msg::Marker();
    sector_marker.header = latest_scan_->header;
    sector_marker.ns = "selected_lidar_sector";
    sector_marker.id = 1;
    sector_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    sector_marker.action = visualization_msgs::msg::Marker::ADD;
    sector_marker.pose.orientation.w = 1.0;
    sector_marker.scale.x = 0.012;
    sector_marker.color.r = 0.30F;
    sector_marker.color.g = 0.70F;
    sector_marker.color.b = 1.00F;
    sector_marker.color.a = 0.35F;
    sector_marker.lifetime = durationFromSeconds(debug_marker_lifetime_s_);

    for (const auto index : sector.indices) {
      if (index >= latest_scan_->ranges.size()) {
        continue;
      }
      const double range = latest_scan_->ranges[index];
      if (!fusion::finiteRange(range)) {
        continue;
      }
      const double clipped_range =
        fusion::clampDouble(range, latest_scan_->range_min, latest_scan_->range_max);
      const double angle = fusion::wrapAngle(
        latest_scan_->angle_min + static_cast<double>(index) * latest_scan_->angle_increment);
      sector_marker.points.push_back(point(0.0, 0.0, 0.0));
      sector_marker.points.push_back(
        point(clipped_range * std::cos(angle), clipped_range * std::sin(angle), 0.0));
    }
    marker_array.markers.push_back(sector_marker);

    auto selected_marker = visualization_msgs::msg::Marker();
    selected_marker.header = latest_scan_->header;
    selected_marker.ns = "selected_lidar_cluster";
    selected_marker.id = 2;
    selected_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    selected_marker.action = visualization_msgs::msg::Marker::ADD;
    selected_marker.pose.orientation.w = 1.0;
    selected_marker.scale.x = 0.025;
    selected_marker.color.r = 0.10F;
    selected_marker.color.g = 1.00F;
    selected_marker.color.b = 0.30F;
    selected_marker.color.a = 0.85F;
    selected_marker.lifetime = durationFromSeconds(debug_marker_lifetime_s_);
    for (const auto & sample : range_stats.selected_samples) {
      selected_marker.points.push_back(point(0.0, 0.0, 0.0));
      selected_marker.points.push_back(
        point(sample.range * std::cos(sample.angle_l), sample.range * std::sin(sample.angle_l), 0.0));
    }
    marker_array.markers.push_back(selected_marker);

    auto range_marker = visualization_msgs::msg::Marker();
    range_marker.header = latest_scan_->header;
    range_marker.ns = "rho_hat";
    range_marker.id = 3;
    range_marker.type = visualization_msgs::msg::Marker::SPHERE;
    range_marker.action = visualization_msgs::msg::Marker::ADD;
    range_marker.pose.position = point(
      range_stats.selected_range * std::cos(range_stats.circular_angle_l),
      range_stats.selected_range * std::sin(range_stats.circular_angle_l), 0.0);
    range_marker.pose.orientation.w = 1.0;
    range_marker.scale.x = 0.10;
    range_marker.scale.y = 0.10;
    range_marker.scale.z = 0.10;
    range_marker.color.r = 1.00F;
    range_marker.color.g = 0.90F;
    range_marker.color.b = 0.10F;
    range_marker.color.a = 0.95F;
    range_marker.lifetime = durationFromSeconds(debug_marker_lifetime_s_);
    marker_array.markers.push_back(range_marker);

    auto label_marker = visualization_msgs::msg::Marker();
    label_marker.header = latest_scan_->header;
    label_marker.ns = "selected_lidar_sector_labels";
    label_marker.id = 4;
    label_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    label_marker.action = visualization_msgs::msg::Marker::ADD;
    label_marker.pose = range_marker.pose;
    label_marker.pose.position.z = 0.18;
    label_marker.scale.z = 0.14;
    label_marker.color.r = 1.0F;
    label_marker.color.g = 1.0F;
    label_marker.color.b = 1.0F;
    label_marker.color.a = 0.95F;
    label_marker.text = class_key;
    label_marker.lifetime = durationFromSeconds(debug_marker_lifetime_s_);
    marker_array.markers.push_back(label_marker);

    selected_sector_pub_->publish(marker_array);
  }

  void publishSemanticDebugMarkers(
    const monolidar_25d_msgs::msg::SemanticObservation & observation)
  {
    auto marker_array = visualization_msgs::msg::MarkerArray();
    auto clear_marker = visualization_msgs::msg::Marker();
    clear_marker.header = observation.header;
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(clear_marker);

    const double height_span =
      std::max(0.05, static_cast<double>(observation.height_max - observation.height_min));
    const double center_z =
      0.5 * static_cast<double>(observation.height_min + observation.height_max);

    auto band_marker = visualization_msgs::msg::Marker();
    band_marker.header = observation.header;
    band_marker.ns = "semantic_fusion_height_band";
    band_marker.id = 1;
    band_marker.type = visualization_msgs::msg::Marker::CUBE;
    band_marker.action = visualization_msgs::msg::Marker::ADD;
    band_marker.pose.position = observation.position;
    band_marker.pose.position.z = center_z;
    band_marker.pose.orientation.w = 1.0;
    band_marker.scale.x = 0.16;
    band_marker.scale.y = 0.16;
    band_marker.scale.z = height_span;
    band_marker.color.r = observation.is_dynamic ? 1.0F : 0.10F;
    band_marker.color.g = observation.is_dynamic ? 0.45F : 0.80F;
    band_marker.color.b = observation.is_dynamic ? 0.10F : 1.00F;
    band_marker.color.a = 0.32F;
    band_marker.lifetime = durationFromSeconds(debug_marker_lifetime_s_);
    marker_array.markers.push_back(band_marker);

    auto line_marker = visualization_msgs::msg::Marker();
    line_marker.header = observation.header;
    line_marker.ns = "semantic_fusion_height_line";
    line_marker.id = 2;
    line_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    line_marker.action = visualization_msgs::msg::Marker::ADD;
    line_marker.pose.orientation.w = 1.0;
    line_marker.scale.x = 0.035;
    line_marker.color.r = 1.0F;
    line_marker.color.g = 0.85F;
    line_marker.color.b = 0.10F;
    line_marker.color.a = 1.0F;
    auto low_point = observation.position;
    low_point.z = observation.height_min;
    auto high_point = observation.position;
    high_point.z = observation.height_max;
    line_marker.points.push_back(low_point);
    line_marker.points.push_back(high_point);
    line_marker.lifetime = durationFromSeconds(debug_marker_lifetime_s_);
    marker_array.markers.push_back(line_marker);

    auto text_marker = visualization_msgs::msg::Marker();
    text_marker.header = observation.header;
    text_marker.ns = "semantic_fusion_labels";
    text_marker.id = 3;
    text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text_marker.action = visualization_msgs::msg::Marker::ADD;
    text_marker.pose.position = observation.position;
    text_marker.pose.position.z = observation.height_max + 0.18F;
    text_marker.pose.orientation.w = 1.0;
    text_marker.scale.z = 0.15;
    text_marker.color.r = 1.0F;
    text_marker.color.g = 1.0F;
    text_marker.color.b = 1.0F;
    text_marker.color.a = 1.0F;
    text_marker.text = observation.class_name.empty() ? observation.class_id : observation.class_name;
    text_marker.lifetime = durationFromSeconds(debug_marker_lifetime_s_);
    marker_array.markers.push_back(text_marker);

    debug_markers_pub_->publish(marker_array);
  }

  std::string detections_topic_;
  std::string scan_topic_;
  std::string camera_info_topic_;
  std::string observations_topic_;
  std::string selected_sector_topic_;
  std::string semantic_debug_topic_;
  std::string sync_debug_topic_;
  std::string rejection_debug_topic_;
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

  double theta_c_rad_{0.0};
  double theta_l_rad_{0.0};
  double beta_c_rad_{0.0};
  double beta_b_rad_{0.0};
  std::array<double, 3> camera_xyz_in_base_{0.17, 0.0, 0.07};
  std::array<double, 2> camera_center_base_xy_{0.17, 0.0};
  std::array<double, 3> lidar_xyz_in_base_{0.08, 0.0, 0.085};
  double camera_height_m_{0.17};
  double room_height_m_{2.4};

  double detection_confidence_min_{0.20};
  int bbox_area_min_px_{64};
  double max_bbox_aspect_ratio_{0.0};
  double max_sector_width_rad_{1.20};
  double min_valid_beam_ratio_{0.10};
  double max_abs_time_offset_s_{0.50};
  double max_detection_age_s_{0.50};
  double artificial_detection_delay_s_{0.0};
  bool enable_temporal_bbox_smoothing_{false};
  double bbox_smoothing_alpha_{0.60};
  bool enable_class_confidence_prior_{false};
  bool publish_rejection_diagnostics_{true};
  double object_range_quantile_{0.20};
  double other_range_quantile_{0.20};
  double surface_range_quantile_{0.50};
  std::string sector_mode_{"bbox"};
  std::string range_selection_mode_{"quantile"};
  std::string height_range_source_{"camera_distance"};
  double cluster_range_jump_threshold_m_{0.35};
  double sigma_rho_score_m_{0.50};
  double range_sensor_stddev_m_{0.02};
  double range_quantile_stddev_m_{0.03};
  double beam_angle_stddev_rad_{0.00436};
  double yaw_extrinsic_stddev_rad_{0.01};
  double sigma_alpha_score_rad_{0.35};
  double sigma_time_s_{0.20};
  double map_sigma_m_{2.0};
  double min_final_confidence_{0.05};
  double tf_timeout_s_{0.05};
  bool allow_tf_fallback_{true};
  bool debug_publish_{true};
  double debug_marker_lifetime_s_{0.25};

  std::unordered_set<std::string> object_classes_;
  std::unordered_set<std::string> surface_classes_;
  std::unordered_set<std::string> ground_contact_classes_;
  std::unordered_set<std::string> dynamic_classes_;
  std::unordered_map<std::string, double> tau_det_by_class_;
  std::unordered_map<std::string, double> tau_area_min_by_class_;
  std::unordered_map<std::string, double> max_bbox_aspect_ratio_by_class_;
  std::unordered_map<std::string, double> class_confidence_prior_by_class_;
  std::unordered_map<std::string, SmoothedWindow> smoothed_windows_;
  std::vector<double> horizontal_lut_;
  std::vector<double> vertical_lut_;

  std::size_t accepted_count_{0};
  std::size_t rejected_count_{0};

  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
  sensor_msgs::msg::CameraInfo::SharedPtr latest_camera_info_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<monolidar_25d_msgs::msg::Detection2DArray>::SharedPtr detections_sub_;
  rclcpp::Publisher<monolidar_25d_msgs::msg::SemanticObservation>::SharedPtr observations_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr selected_sector_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr debug_markers_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr sync_debug_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr rejection_debug_pub_;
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
