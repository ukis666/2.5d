#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "monolidar_25d_msgs/msg/semantic_object.hpp"
#include "monolidar_25d_msgs/msg/semantic_object_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/header.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace
{
struct PointXYZ
{
  float x{0.0F};
  float y{0.0F};
  float z{0.0F};
};

struct Rgb
{
  float r{1.0F};
  float g{1.0F};
  float b{1.0F};
};

struct Footprint
{
  double x{0.35};
  double y{0.35};
};

bool isFinite(double value)
{
  return std::isfinite(value);
}

bool finitePointXY(const geometry_msgs::msg::Point & point)
{
  return isFinite(point.x) && isFinite(point.y);
}

bool stampIsZero(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec == 0 && stamp.nanosec == 0;
}

builtin_interfaces::msg::Time timeToMsg(const rclcpp::Time & time)
{
  auto stamp = builtin_interfaces::msg::Time();
  const auto nanoseconds = std::max<std::int64_t>(0, time.nanoseconds());
  stamp.sec = static_cast<std::int32_t>(nanoseconds / 1000000000LL);
  stamp.nanosec = static_cast<std::uint32_t>(nanoseconds % 1000000000LL);
  return stamp;
}

std::string trimCopy(const std::string & value)
{
  const auto first = value.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = value.find_last_not_of(" \t\r\n");
  return value.substr(first, last - first + 1U);
}

std::string lowerCopy(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

std::string classKey(const std::string & value)
{
  return lowerCopy(trimCopy(value));
}

std::string firstNonEmpty(
  const std::string & first, const std::string & second, const std::string & third)
{
  if (!first.empty()) {
    return first;
  }
  if (!second.empty()) {
    return second;
  }
  return third.empty() ? "unknown" : third;
}

std::vector<double> parseNumberList(std::string text)
{
  for (auto & character : text) {
    if (character == 'x' || character == 'X' || character == ';') {
      character = ',';
    }
  }

  std::vector<double> values;
  std::stringstream stream(text);
  std::string token;
  while (std::getline(stream, token, ',')) {
    token = trimCopy(token);
    if (token.empty()) {
      continue;
    }
    try {
      values.push_back(std::stod(token));
    } catch (const std::exception &) {
      values.clear();
      return values;
    }
  }
  return values;
}
}  // namespace

class Semantic25DRendererNode : public rclcpp::Node
{
public:
  Semantic25DRendererNode()
  : Node("semantic_25d_renderer_node")
  {
    loadParameters();

    objects_sub_ = create_subscription<monolidar_25d_msgs::msg::SemanticObjectArray>(
      objects_topic_, 10,
      std::bind(&Semantic25DRendererNode::onObjects, this, std::placeholders::_1));
    markers_pub_ =
      create_publisher<visualization_msgs::msg::MarkerArray>(markers_topic_, 10);
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(pointcloud_topic_, 10);

    RCLCPP_INFO(
      get_logger(),
      "Semantic 2.5D renderer listening to %s, publishing %s and %s in frame %s",
      objects_topic_.c_str(), markers_topic_.c_str(), pointcloud_topic_.c_str(),
      frame_id_.c_str());
  }

private:
  struct HeightBand
  {
    double z_min{0.0};
    double z_max{0.0};
  };

  void loadParameters()
  {
    objects_topic_ = declare_parameter<std::string>("semantic_objects_topic", "/semantic_objects");
    markers_topic_ = declare_parameter<std::string>("semantic_25d_markers_topic", "/semantic_25d_markers");
    pointcloud_topic_ =
      declare_parameter<std::string>("semantic_25d_points_topic", "/semantic_25d_points");
    frame_id_ = declare_parameter<std::string>("frame_id", "map");

    default_size_xy_ = positiveParameter("default_size_xy", 0.35, 0.03);
    z_step_m_ = positiveParameter("z_step_m", 0.10, 0.02);
    surface_step_m_ = positiveParameter("surface_step_m", 0.10, 0.02);
    min_render_height_m_ = positiveParameter("min_render_height_m", 0.03, 0.001);
    confidence_full_scale_ = positiveParameter("confidence_full_scale", 3.0, 0.01);
    min_alpha_ = clampParameter("min_alpha", 0.35, 0.05, 1.0);
    max_alpha_ = clampParameter("max_alpha", 0.90, min_alpha_, 1.0);
    marker_lifetime_s_ = nonNegativeParameter("marker_lifetime_s", 0.0);
    max_points_ =
      std::max(1, static_cast<int>(declare_parameter<int>("max_points", 180000)));
    publish_pointcloud_ = declare_parameter<bool>("publish_pointcloud", true);
    publish_markers_ = declare_parameter<bool>("publish_markers", true);
    publish_empty_on_empty_ = declare_parameter<bool>("publish_empty_on_empty", true);

    const auto class_size_entries = declare_parameter<std::vector<std::string>>(
      "class_size_xy",
      {
        "wall:0.22,0.85", "low_wall:0.22,0.80", "table:0.90,0.60",
        "chair:0.45,0.45", "box:0.55,0.55", "synthetic_box:0.55,0.55",
        "person:0.45,0.45", "dynamic_person:0.45,0.45",
        "moving_object:0.45,0.45"});
    parseClassSizes(class_size_entries);
  }

  double positiveParameter(const std::string & name, double default_value, double minimum)
  {
    const double value = declare_parameter<double>(name, default_value);
    if (!std::isfinite(value) || value < minimum) {
      RCLCPP_WARN(
        get_logger(), "Parameter %s=%.6f is invalid; using %.6f", name.c_str(), value,
        default_value);
      return default_value;
    }
    return value;
  }

  double nonNegativeParameter(const std::string & name, double default_value)
  {
    const double value = declare_parameter<double>(name, default_value);
    if (!std::isfinite(value) || value < 0.0) {
      RCLCPP_WARN(
        get_logger(), "Parameter %s=%.6f is invalid; using %.6f", name.c_str(), value,
        default_value);
      return default_value;
    }
    return value;
  }

  double clampParameter(
    const std::string & name, double default_value, double minimum, double maximum)
  {
    const double value = declare_parameter<double>(name, default_value);
    if (!std::isfinite(value) || value < minimum || value > maximum) {
      RCLCPP_WARN(
        get_logger(), "Parameter %s=%.6f is invalid; using %.6f", name.c_str(), value,
        default_value);
      return default_value;
    }
    return value;
  }

  void parseClassSizes(const std::vector<std::string> & entries)
  {
    class_size_xy_.clear();
    for (const auto & entry : entries) {
      const auto separator = entry.find_first_of(":=");
      if (separator == std::string::npos) {
        RCLCPP_WARN(get_logger(), "Ignoring malformed class_size_xy entry '%s'", entry.c_str());
        continue;
      }

      const auto key = classKey(entry.substr(0, separator));
      const auto values = parseNumberList(entry.substr(separator + 1U));
      if (key.empty() || values.empty()) {
        RCLCPP_WARN(get_logger(), "Ignoring malformed class_size_xy entry '%s'", entry.c_str());
        continue;
      }

      const double size_x = values[0];
      const double size_y = values.size() > 1U ? values[1] : values[0];
      if (
        !std::isfinite(size_x) || !std::isfinite(size_y) ||
        size_x <= 0.0 || size_y <= 0.0)
      {
        RCLCPP_WARN(get_logger(), "Ignoring invalid class_size_xy entry '%s'", entry.c_str());
        continue;
      }
      class_size_xy_[key] = Footprint{size_x, size_y};
    }
  }

  void onObjects(const monolidar_25d_msgs::msg::SemanticObjectArray::SharedPtr msg)
  {
    auto header = std_msgs::msg::Header();
    header.frame_id = frame_id_;
    header.stamp = stampIsZero(msg->header.stamp) ? timeToMsg(now()) : msg->header.stamp;

    auto markers = visualization_msgs::msg::MarkerArray();
    auto clear_marker = visualization_msgs::msg::Marker();
    clear_marker.header = header;
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear_marker);

    std::vector<PointXYZ> cloud_points;
    cloud_points.reserve(std::min<std::size_t>(
      static_cast<std::size_t>(max_points_), msg->objects.size() * 96U));

    std::size_t rendered_objects = 0U;
    for (std::size_t i = 0; i < msg->objects.size(); ++i) {
      HeightBand band;
      std::string reject_reason;
      if (!heightBand(msg->objects[i], band, reject_reason)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 3000,
          "Skipping semantic object id=%u: %s", msg->objects[i].id, reject_reason.c_str());
        continue;
      }

      if (!finitePointXY(msg->objects[i].position_map)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 3000,
          "Skipping semantic object id=%u: position_map x/y are non-finite", msg->objects[i].id);
        continue;
      }

      const auto footprint = footprintFor(msg->objects[i]);
      const auto base_id = markerBaseId(msg->objects[i], i);
      if (publish_markers_) {
        appendObjectMarkers(msg->objects[i], band, footprint, base_id, header, markers);
      }
      if (publish_pointcloud_) {
        appendObjectCloud(msg->objects[i], band, footprint, cloud_points);
      }
      ++rendered_objects;
    }

    if (publish_markers_) {
      markers_pub_->publish(markers);
    }
    if (publish_pointcloud_) {
      if (!msg->objects.empty() || publish_empty_on_empty_) {
        publishPointCloud(header, cloud_points);
      }
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "Semantic 2.5D renderer rendered %zu/%zu objects as %zu points",
      rendered_objects, msg->objects.size(), cloud_points.size());
  }

  bool heightBand(
    const monolidar_25d_msgs::msg::SemanticObject & object,
    HeightBand & band,
    std::string & reject_reason) const
  {
    const double z_min = isFinite(object.z_min) ? static_cast<double>(object.z_min) :
      static_cast<double>(object.height_min);
    const double z_max = isFinite(object.z_max) ? static_cast<double>(object.z_max) :
      static_cast<double>(object.height_max);

    if (!isFinite(z_min) || !isFinite(z_max)) {
      reject_reason = "z_min/z_max are non-finite";
      return false;
    }
    if (z_max < z_min) {
      reject_reason = "z_max is lower than z_min";
      return false;
    }

    band.z_min = z_min;
    band.z_max = z_max;
    const double height = band.z_max - band.z_min;
    if (height < min_render_height_m_) {
      const double center = 0.5 * (band.z_min + band.z_max);
      band.z_min = center - 0.5 * min_render_height_m_;
      band.z_max = center + 0.5 * min_render_height_m_;
    }
    return true;
  }

  Footprint footprintFor(const monolidar_25d_msgs::msg::SemanticObject & object) const
  {
    const auto key = classKey(firstNonEmpty(object.class_name, object.class_label, object.class_id));
    const auto it = class_size_xy_.find(key);
    if (it != class_size_xy_.end()) {
      return it->second;
    }
    return Footprint{default_size_xy_, default_size_xy_};
  }

  int markerBaseId(const monolidar_25d_msgs::msg::SemanticObject & object, std::size_t index) const
  {
    const auto stable_id = object.id == 0U ? static_cast<std::uint32_t>(index + 1U) : object.id;
    const auto limited = stable_id % 200000000U;
    return static_cast<int>(limited * 10U);
  }

  std::string stateNamespace(const monolidar_25d_msgs::msg::SemanticObject & object) const
  {
    if (object.dynamic) {
      return "dynamic";
    }
    if (object.persistent) {
      return "persistent_static";
    }
    return "candidate_static";
  }

  double normalizedConfidence(const monolidar_25d_msgs::msg::SemanticObject & object) const
  {
    const double confidence = isFinite(object.confidence) ?
      static_cast<double>(object.confidence) :
      static_cast<double>(object.weight);
    if (!isFinite(confidence)) {
      return 0.0;
    }
    return std::clamp(confidence / confidence_full_scale_, 0.0, 1.0);
  }

  void appendObjectMarkers(
    const monolidar_25d_msgs::msg::SemanticObject & object,
    const HeightBand & band,
    const Footprint & footprint,
    int base_id,
    const std_msgs::msg::Header & header,
    visualization_msgs::msg::MarkerArray & markers) const
  {
    const auto label = firstNonEmpty(object.class_name, object.class_label, object.class_id);
    const auto color = classColor(label);
    const auto state_ns = stateNamespace(object);
    const double height = std::max(min_render_height_m_, band.z_max - band.z_min);
    const double z_mid = band.z_min + 0.5 * height;
    const double confidence = normalizedConfidence(object);
    const float alpha = static_cast<float>(min_alpha_ + (max_alpha_ - min_alpha_) * confidence);
    const double footprint_scale = 0.82 + 0.18 * confidence;

    auto box = visualization_msgs::msg::Marker();
    box.header = header;
    box.ns = "semantic_25d_box_" + state_ns;
    box.id = base_id;
    box.type = visualization_msgs::msg::Marker::CUBE;
    box.action = visualization_msgs::msg::Marker::ADD;
    box.pose.position.x = object.position_map.x;
    box.pose.position.y = object.position_map.y;
    box.pose.position.z = z_mid;
    box.pose.orientation.w = 1.0;
    box.scale.x = std::max(0.03, footprint.x * footprint_scale);
    box.scale.y = std::max(0.03, footprint.y * footprint_scale);
    box.scale.z = height;
    box.color.r = color.r;
    box.color.g = color.g;
    box.color.b = color.b;
    box.color.a = alpha;
    box.lifetime = rclcpp::Duration::from_seconds(marker_lifetime_s_);
    markers.markers.push_back(box);

    auto height_line = visualization_msgs::msg::Marker();
    height_line.header = header;
    height_line.ns = "semantic_25d_height_line_" + state_ns;
    height_line.id = base_id + 1;
    height_line.type = visualization_msgs::msg::Marker::LINE_LIST;
    height_line.action = visualization_msgs::msg::Marker::ADD;
    height_line.pose.orientation.w = 1.0;
    height_line.scale.x = 0.025 + 0.040 * confidence;
    height_line.color.r = color.r;
    height_line.color.g = color.g;
    height_line.color.b = color.b;
    height_line.color.a = 1.0F;
    height_line.lifetime = rclcpp::Duration::from_seconds(marker_lifetime_s_);
    auto low_point = object.position_map;
    auto high_point = object.position_map;
    low_point.z = band.z_min;
    high_point.z = band.z_max;
    height_line.points.push_back(low_point);
    height_line.points.push_back(high_point);
    markers.markers.push_back(height_line);

    auto footprint_marker = visualization_msgs::msg::Marker();
    footprint_marker.header = header;
    footprint_marker.ns = "semantic_25d_footprint_" + state_ns;
    footprint_marker.id = base_id + 2;
    footprint_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    footprint_marker.action = visualization_msgs::msg::Marker::ADD;
    footprint_marker.pose.orientation.w = 1.0;
    footprint_marker.scale.x = 0.020 + 0.020 * confidence;
    footprint_marker.color.r = color.r;
    footprint_marker.color.g = color.g;
    footprint_marker.color.b = color.b;
    footprint_marker.color.a = 0.80F;
    footprint_marker.lifetime = rclcpp::Duration::from_seconds(marker_lifetime_s_);
    appendFootprintLoop(object.position_map, footprint, band.z_min, footprint_marker.points);
    markers.markers.push_back(footprint_marker);

    auto text = visualization_msgs::msg::Marker();
    text.header = header;
    text.ns = "semantic_25d_label_" + state_ns;
    text.id = base_id + 3;
    text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::msg::Marker::ADD;
    text.pose.position.x = object.position_map.x;
    text.pose.position.y = object.position_map.y;
    text.pose.position.z = band.z_max + 0.18;
    text.pose.orientation.w = 1.0;
    text.scale.z = 0.16;
    text.color.r = 1.0F;
    text.color.g = 1.0F;
    text.color.b = 1.0F;
    text.color.a = 1.0F;
    text.text = label;
    text.lifetime = rclcpp::Duration::from_seconds(marker_lifetime_s_);
    markers.markers.push_back(text);
  }

  void appendFootprintLoop(
    const geometry_msgs::msg::Point & center,
    const Footprint & footprint,
    double z,
    std::vector<geometry_msgs::msg::Point> & points) const
  {
    const double half_x = 0.5 * footprint.x;
    const double half_y = 0.5 * footprint.y;
    const std::array<std::pair<double, double>, 5> corners = {{
      {-half_x, -half_y},
      {half_x, -half_y},
      {half_x, half_y},
      {-half_x, half_y},
      {-half_x, -half_y},
    }};

    for (const auto & [dx, dy] : corners) {
      auto point = geometry_msgs::msg::Point();
      point.x = center.x + dx;
      point.y = center.y + dy;
      point.z = z;
      points.push_back(point);
    }
  }

  void appendObjectCloud(
    const monolidar_25d_msgs::msg::SemanticObject & object,
    const HeightBand & band,
    const Footprint & footprint,
    std::vector<PointXYZ> & points) const
  {
    const double half_x = 0.5 * footprint.x;
    const double half_y = 0.5 * footprint.y;
    const double x_min = object.position_map.x - half_x;
    const double x_max = object.position_map.x + half_x;
    const double y_min = object.position_map.y - half_y;
    const double y_max = object.position_map.y + half_y;
    const double height = std::max(min_render_height_m_, band.z_max - band.z_min);

    const int x_steps = std::max(1, static_cast<int>(std::ceil(footprint.x / surface_step_m_)));
    const int y_steps = std::max(1, static_cast<int>(std::ceil(footprint.y / surface_step_m_)));
    const int z_steps = std::max(1, static_cast<int>(std::ceil(height / z_step_m_)));

    for (int iz = 0; iz <= z_steps; ++iz) {
      const double z = band.z_min + (height * static_cast<double>(iz) / z_steps);
      for (int ix = 0; ix <= x_steps; ++ix) {
        const double x = x_min + (footprint.x * static_cast<double>(ix) / x_steps);
        appendPoint(points, x, y_min, z);
        appendPoint(points, x, y_max, z);
      }
      for (int iy = 0; iy <= y_steps; ++iy) {
        const double y = y_min + (footprint.y * static_cast<double>(iy) / y_steps);
        appendPoint(points, x_min, y, z);
        appendPoint(points, x_max, y, z);
      }
    }

    for (int ix = 0; ix <= x_steps; ++ix) {
      const double x = x_min + (footprint.x * static_cast<double>(ix) / x_steps);
      for (int iy = 0; iy <= y_steps; ++iy) {
        const double y = y_min + (footprint.y * static_cast<double>(iy) / y_steps);
        appendPoint(points, x, y, band.z_min);
        appendPoint(points, x, y, band.z_max);
      }
    }
  }

  void appendPoint(std::vector<PointXYZ> & points, double x, double y, double z) const
  {
    if (points.size() >= static_cast<std::size_t>(max_points_)) {
      return;
    }
    points.push_back(
      PointXYZ{static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)});
  }

  void publishPointCloud(
    const std_msgs::msg::Header & header,
    const std::vector<PointXYZ> & points) const
  {
    auto cloud = sensor_msgs::msg::PointCloud2();
    cloud.header = header;

    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

    for (const auto & point : points) {
      *iter_x = point.x;
      *iter_y = point.y;
      *iter_z = point.z;
      ++iter_x;
      ++iter_y;
      ++iter_z;
    }

    cloud_pub_->publish(cloud);
  }

  Rgb classColor(const std::string & class_name) const
  {
    const auto hash = std::hash<std::string>{}(classKey(class_name));
    const double hue = static_cast<double>(hash % 360U) / 360.0;
    const double saturation = 0.72;
    const double value = 0.98;
    const double h = hue * 6.0;
    const int sector = static_cast<int>(std::floor(h));
    const double fraction = h - static_cast<double>(sector);
    const double p = value * (1.0 - saturation);
    const double q = value * (1.0 - saturation * fraction);
    const double t = value * (1.0 - saturation * (1.0 - fraction));

    double r = value;
    double g = t;
    double b = p;
    switch (sector % 6) {
      case 0:
        r = value;
        g = t;
        b = p;
        break;
      case 1:
        r = q;
        g = value;
        b = p;
        break;
      case 2:
        r = p;
        g = value;
        b = t;
        break;
      case 3:
        r = p;
        g = q;
        b = value;
        break;
      case 4:
        r = t;
        g = p;
        b = value;
        break;
      default:
        r = value;
        g = p;
        b = q;
        break;
    }
    return Rgb{static_cast<float>(r), static_cast<float>(g), static_cast<float>(b)};
  }

  std::string objects_topic_;
  std::string markers_topic_;
  std::string pointcloud_topic_;
  std::string frame_id_;

  double default_size_xy_{0.35};
  double z_step_m_{0.10};
  double surface_step_m_{0.10};
  double min_render_height_m_{0.03};
  double confidence_full_scale_{3.0};
  double min_alpha_{0.35};
  double max_alpha_{0.90};
  double marker_lifetime_s_{0.0};
  int max_points_{180000};
  bool publish_pointcloud_{true};
  bool publish_markers_{true};
  bool publish_empty_on_empty_{true};

  std::unordered_map<std::string, Footprint> class_size_xy_;

  rclcpp::Subscription<monolidar_25d_msgs::msg::SemanticObjectArray>::SharedPtr objects_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Semantic25DRendererNode>());
  rclcpp::shutdown();
  return 0;
}
