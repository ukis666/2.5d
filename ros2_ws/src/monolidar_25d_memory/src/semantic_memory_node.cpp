#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "monolidar_25d_msgs/msg/semantic_object.hpp"
#include "monolidar_25d_msgs/msg/semantic_object_array.hpp"
#include "monolidar_25d_msgs/msg/semantic_observation.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/string.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace
{
constexpr double kEpsilon = 1.0e-6;

bool stampIsZero(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec == 0 && stamp.nanosec == 0;
}

bool finite(double value)
{
  return std::isfinite(value);
}

bool finitePoint(const geometry_msgs::msg::Point & point)
{
  return finite(point.x) && finite(point.y) && finite(point.z);
}

std::string lowerCopy(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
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

std::string firstNonEmpty(
  const std::string & first, const std::string & second, const std::string & third)
{
  if (!first.empty()) {
    return first;
  }
  if (!second.empty()) {
    return second;
  }
  return third;
}

double secondsBetween(const rclcpp::Time & newer, const rclcpp::Time & older)
{
  return (newer - older).seconds();
}

std::array<float, 4> covarianceArray(double xx, double xy, double yy)
{
  return {
    static_cast<float>(xx), static_cast<float>(xy), static_cast<float>(xy),
    static_cast<float>(yy)};
}

builtin_interfaces::msg::Time timeToMsg(const rclcpp::Time & time)
{
  auto stamp = builtin_interfaces::msg::Time();
  const auto nanoseconds = std::max<std::int64_t>(0, time.nanoseconds());
  stamp.sec = static_cast<std::int32_t>(nanoseconds / 1000000000LL);
  stamp.nanosec = static_cast<std::uint32_t>(nanoseconds % 1000000000LL);
  return stamp;
}
}  // namespace

class SemanticMemoryNode : public rclcpp::Node
{
public:
  SemanticMemoryNode()
  : Node("semantic_memory_node")
  {
    loadParameters();

    observations_sub_ = create_subscription<monolidar_25d_msgs::msg::SemanticObservation>(
      observations_topic_, 10,
      std::bind(&SemanticMemoryNode::onObservation, this, std::placeholders::_1));
    objects_pub_ =
      create_publisher<monolidar_25d_msgs::msg::SemanticObjectArray>(objects_topic_, 10);
    markers_pub_ =
      create_publisher<visualization_msgs::msg::MarkerArray>(markers_topic_, 10);

    if (debug_publish_) {
      association_pub_ = create_publisher<std_msgs::msg::String>(association_topic_, 10);
      stats_pub_ = create_publisher<std_msgs::msg::String>(stats_topic_, 10);
    }

    const auto marker_period = std::chrono::duration<double>(1.0 / std::max(0.1, marker_rate_hz_));
    marker_timer_ = create_wall_timer(marker_period, [this]() {
      const auto stamp = now();
      decayMemory(stamp);
      publishObjectsAndMarkers(stamp);
      publishStats();
    });

    RCLCPP_INFO(
      get_logger(),
      "Semantic memory listening to %s, publishing %s and %s in frame %s",
      observations_topic_.c_str(), objects_topic_.c_str(), markers_topic_.c_str(),
      frame_id_.c_str());
  }

private:
  struct Matrix2
  {
    double xx{0.05};
    double xy{0.0};
    double yy{0.05};
  };

  struct HashKey
  {
    std::string class_key;
    std::int64_t x{0};
    std::int64_t y{0};

    bool operator==(const HashKey & other) const
    {
      return class_key == other.class_key && x == other.x && y == other.y;
    }
  };

  struct HashKeyHasher
  {
    std::size_t operator()(const HashKey & key) const
    {
      std::size_t seed = std::hash<std::string>{}(key.class_key);
      seed ^= std::hash<std::int64_t>{}(key.x) + 0x9e3779b97f4a7c15ULL + (seed << 6) +
        (seed >> 2);
      seed ^= std::hash<std::int64_t>{}(key.y) + 0x9e3779b97f4a7c15ULL + (seed << 6) +
        (seed >> 2);
      return seed;
    }
  };

  struct ObservationData
  {
    std::string class_id;
    std::string class_label;
    std::string class_name;
    std::string class_key;
    geometry_msgs::msg::Point position_map;
    double z_min{0.0};
    double z_max{0.0};
    double confidence{0.0};
    Matrix2 covariance;
    bool dynamic{false};
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
  };

  struct MemoryObject
  {
    monolidar_25d_msgs::msg::SemanticObject object;
    std::string class_key;
    Matrix2 covariance;
    double weight{0.0};
    bool dynamic{false};
    rclcpp::Time last_decay{0, 0, RCL_ROS_TIME};
    HashKey cell;
    bool has_cell{false};
  };

  struct AssociationResult
  {
    bool matched{false};
    std::uint32_t id{0};
    double mahalanobis{std::numeric_limits<double>::infinity()};
    double euclidean{std::numeric_limits<double>::infinity()};
    std::size_t candidate_count{0};
  };

  struct Rgb
  {
    float r{1.0F};
    float g{1.0F};
    float b{1.0F};
  };

  void loadParameters()
  {
    observations_topic_ =
      declare_parameter<std::string>("semantic_observations_topic", "/semantic_observations");
    objects_topic_ = declare_parameter<std::string>("semantic_objects_topic", "/semantic_objects");
    markers_topic_ = declare_parameter<std::string>("semantic_markers_topic", "/semantic_markers");
    association_topic_ =
      declare_parameter<std::string>("semantic_association_topic", "/debug/semantic_association");
    stats_topic_ =
      declare_parameter<std::string>("semantic_memory_stats_topic", "/debug/semantic_memory_stats");
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    dynamic_marker_namespace_ =
      declare_parameter<std::string>("dynamic_marker_namespace", "semantic_memory_dynamic");
    dynamic_marker_namespace_ = trimCopy(dynamic_marker_namespace_);
    if (dynamic_marker_namespace_.empty()) {
      dynamic_marker_namespace_ = "semantic_memory_dynamic";
    }

    tau_c_default_m_ = positiveParameter("tau_C_default", 0.75, 0.05);
    tau_m_ = positiveParameter("tau_M", 3.0, 0.05);
    tau_memory_insert_ = declare_parameter<double>("tau_memory_insert", 0.20);
    w_max_ = positiveParameter("w_max", 20.0, 0.1);
    w_min_ = positiveParameter("w_min", 0.05, 0.0);
    w_persist_ = positiveParameter("w_persist", 3.0, 0.1);
    lambda_static_ = nonNegativeParameter("lambda_static", 0.005);
    lambda_dynamic_ = nonNegativeParameter("lambda_dynamic", 0.5);
    marker_rate_hz_ = positiveParameter("marker_rate", 3.0, 0.1);
    marker_rate_hz_ = positiveParameter("marker_publish_rate_hz", marker_rate_hz_, 0.1);
    room_height_m_ = positiveParameter("H_room", 2.4, 0.1);
    room_height_m_ = positiveParameter("room_height_m", room_height_m_, 0.1);
    room_height_margin_m_ = nonNegativeParameter("H_room_margin", 0.15);
    covariance_floor_m2_ = positiveParameter("covariance_floor_m2", 0.0025, 1.0e-6);
    debug_publish_ = declare_parameter<bool>("debug_publish", true);
    dynamic_never_persistent_ = declare_parameter<bool>("dynamic_never_persistent", true);

    dynamic_classes_ = toClassSet(
      declare_parameter<std::vector<std::string>>(
        "dynamic_classes", {"person", "dynamic_person", "moving_object"}));

    const auto per_class_tau_entries = declare_parameter<std::vector<std::string>>(
      "per_class_tau_C",
      {
        "wall:1.20", "low_wall:0.90", "table:0.85", "chair:0.75", "box:0.70",
        "synthetic_box:0.70", "person:0.80", "dynamic_person:0.80",
        "moving_object:0.80"});
    parsePerClassTau(per_class_tau_entries);

    if (lambda_dynamic_ < lambda_static_) {
      RCLCPP_WARN(
        get_logger(),
        "lambda_dynamic %.4f is lower than lambda_static %.4f; dynamic objects will decay slowly",
        lambda_dynamic_, lambda_static_);
    }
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

  std::unordered_set<std::string> toClassSet(const std::vector<std::string> & values) const
  {
    std::unordered_set<std::string> result;
    for (const auto & value : values) {
      const auto key = classKey(value);
      if (!key.empty()) {
        result.insert(key);
      }
    }
    return result;
  }

  void parsePerClassTau(const std::vector<std::string> & entries)
  {
    per_class_tau_c_m_.clear();
    for (const auto & entry : entries) {
      const auto separator = entry.find_first_of(":=");
      if (separator == std::string::npos) {
        RCLCPP_WARN(
          get_logger(), "Ignoring malformed per_class_tau_C entry '%s'", entry.c_str());
        continue;
      }

      const auto key = classKey(trimCopy(entry.substr(0, separator)));
      const auto value_text = trimCopy(entry.substr(separator + 1U));
      if (key.empty() || value_text.empty()) {
        RCLCPP_WARN(
          get_logger(), "Ignoring malformed per_class_tau_C entry '%s'", entry.c_str());
        continue;
      }

      try {
        const double value = std::stod(value_text);
        if (std::isfinite(value) && value >= 0.05) {
          per_class_tau_c_m_[key] = value;
        } else {
          RCLCPP_WARN(
            get_logger(), "Ignoring invalid tau_C %.6f for class '%s'", value, key.c_str());
        }
      } catch (const std::exception &) {
        RCLCPP_WARN(
          get_logger(), "Ignoring non-numeric per_class_tau_C entry '%s'", entry.c_str());
      }
    }
  }

  void onObservation(const monolidar_25d_msgs::msg::SemanticObservation::SharedPtr msg)
  {
    const auto current_time = observationTime(*msg);
    decayMemory(current_time);

    std::string reject_reason;
    ObservationData observation;
    if (!makeObservation(*msg, current_time, observation, reject_reason)) {
      publishAssociation("reject reason=\"" + reject_reason + "\"");
      return;
    }

    const auto association = associate(observation);
    if (association.matched) {
      updateObject(association.id, observation, current_time);
      publishAssociation(
        associationText("match", association, observation, objects_.at(association.id)));
    } else {
      const auto id = createObject(observation, current_time);
      AssociationResult created;
      created.id = id;
      created.candidate_count = association.candidate_count;
      publishAssociation(associationText("create", created, observation, objects_.at(id)));
    }

    publishObjectsAndMarkers(current_time);
    publishStats();
  }

  rclcpp::Time observationTime(
    const monolidar_25d_msgs::msg::SemanticObservation & observation) const
  {
    const auto clock_type = now().get_clock_type();
    if (!stampIsZero(observation.header.stamp)) {
      return rclcpp::Time(observation.header.stamp, clock_type);
    }
    return now();
  }

  bool makeObservation(
    const monolidar_25d_msgs::msg::SemanticObservation & msg,
    const rclcpp::Time & stamp,
    ObservationData & observation,
    std::string & reject_reason) const
  {
    if (!std::isfinite(msg.confidence) || msg.confidence < tau_memory_insert_) {
      std::ostringstream stream;
      stream << "confidence " << msg.confidence << " below tau_memory_insert="
             << tau_memory_insert_;
      reject_reason = stream.str();
      return false;
    }

    const double z_min = static_cast<double>(msg.height_min);
    const double z_max = static_cast<double>(msg.height_max);
    if (!std::isfinite(z_min) || !std::isfinite(z_max)) {
      reject_reason = "height band is non-finite";
      return false;
    }
    if (z_min > z_max) {
      reject_reason = "z_min greater than z_max";
      return false;
    }
    if (z_max > room_height_m_ + room_height_margin_m_) {
      std::ostringstream stream;
      stream << "z_max " << z_max << " exceeds H_room+margin="
             << room_height_m_ + room_height_margin_m_;
      reject_reason = stream.str();
      return false;
    }

    auto position = msg.position_map;
    if (
      finitePoint(msg.position) &&
      (!finitePoint(position) ||
      (position.x == 0.0 && position.y == 0.0 && position.z == 0.0 &&
      (msg.position.x != 0.0 || msg.position.y != 0.0 || msg.position.z != 0.0))))
    {
      position = msg.position;
    }
    if (!finitePoint(position)) {
      reject_reason = "position_map is non-finite";
      return false;
    }
    position.z = 0.0;

    observation.class_name = firstNonEmpty(msg.class_name, msg.class_label, msg.class_id);
    if (observation.class_name.empty()) {
      observation.class_name = "unknown";
    }
    observation.class_id = msg.class_id.empty() ? observation.class_name : msg.class_id;
    observation.class_label = msg.class_label.empty() ? observation.class_name : msg.class_label;
    observation.class_key = classKey(observation.class_name);
    observation.position_map = position;
    observation.z_min = z_min;
    observation.z_max = z_max;
    observation.confidence = static_cast<double>(msg.confidence);
    observation.covariance = covarianceFromObservation(msg);
    observation.dynamic = msg.is_dynamic || dynamic_classes_.count(observation.class_key) > 0U;
    observation.stamp = stamp;
    return true;
  }

  Matrix2 covarianceFromObservation(
    const monolidar_25d_msgs::msg::SemanticObservation & msg) const
  {
    Matrix2 covariance;
    double xx = static_cast<double>(msg.covariance_xy[0]);
    double xy = 0.5 *
      (static_cast<double>(msg.covariance_xy[1]) + static_cast<double>(msg.covariance_xy[2]));
    double yy = static_cast<double>(msg.covariance_xy[3]);

    if (!std::isfinite(xx) || xx <= 0.0) {
      xx = std::isfinite(msg.covariance_x) && msg.covariance_x > 0.0 ?
        static_cast<double>(msg.covariance_x) :
        covariance_floor_m2_;
    }
    if (!std::isfinite(yy) || yy <= 0.0) {
      yy = std::isfinite(msg.covariance_y) && msg.covariance_y > 0.0 ?
        static_cast<double>(msg.covariance_y) :
        covariance_floor_m2_;
    }
    if (!std::isfinite(xy)) {
      xy = 0.0;
    }

    xx = std::max(xx, covariance_floor_m2_);
    yy = std::max(yy, covariance_floor_m2_);
    const double max_abs_xy = std::sqrt(xx * yy) * 0.95;
    xy = std::clamp(xy, -max_abs_xy, max_abs_xy);

    covariance.xx = xx;
    covariance.xy = xy;
    covariance.yy = yy;
    return covariance;
  }

  AssociationResult associate(const ObservationData & observation) const
  {
    auto result = AssociationResult();
    const double tau_c = tauForClass(observation.class_key);
    const auto center_cell = hashCell(observation.class_key, observation.position_map, tau_c);

    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        const auto cell = HashKey{
          observation.class_key, center_cell.x + static_cast<std::int64_t>(dx),
          center_cell.y + static_cast<std::int64_t>(dy)};
        const auto bucket_it = spatial_hash_.find(cell);
        if (bucket_it == spatial_hash_.end()) {
          continue;
        }

        for (const auto id : bucket_it->second) {
          const auto object_it = objects_.find(id);
          if (object_it == objects_.end()) {
            continue;
          }
          const auto & memory_object = object_it->second;
          if (memory_object.class_key != observation.class_key) {
            continue;
          }

          ++result.candidate_count;
          const double dx_m = observation.position_map.x - memory_object.object.position_map.x;
          const double dy_m = observation.position_map.y - memory_object.object.position_map.y;
          const double euclidean = std::hypot(dx_m, dy_m);
          if (euclidean >= tau_c) {
            continue;
          }

          const double mahalanobis =
            mahalanobisDistance(dx_m, dy_m, memory_object.covariance, observation.covariance);
          if (mahalanobis < tau_m_ && mahalanobis < result.mahalanobis) {
            result.matched = true;
            result.id = id;
            result.mahalanobis = mahalanobis;
            result.euclidean = euclidean;
          }
        }
      }
    }

    return result;
  }

  double mahalanobisDistance(
    double dx, double dy, const Matrix2 & object_covariance,
    const Matrix2 & observation_covariance) const
  {
    const double xx = object_covariance.xx + observation_covariance.xx + kEpsilon;
    const double xy = object_covariance.xy + observation_covariance.xy;
    const double yy = object_covariance.yy + observation_covariance.yy + kEpsilon;
    const double determinant = xx * yy - xy * xy;
    if (!std::isfinite(determinant) || determinant <= kEpsilon) {
      return std::numeric_limits<double>::infinity();
    }

    const double inv_xx = yy / determinant;
    const double inv_xy = -xy / determinant;
    const double inv_yy = xx / determinant;
    const double squared = dx * (inv_xx * dx + inv_xy * dy) +
      dy * (inv_xy * dx + inv_yy * dy);
    if (!std::isfinite(squared) || squared < 0.0) {
      return std::numeric_limits<double>::infinity();
    }
    return std::sqrt(squared);
  }

  void updateObject(
    std::uint32_t id, const ObservationData & observation, const rclcpp::Time & stamp)
  {
    auto & memory_object = objects_.at(id);
    const double weight_observation = observation.confidence;
    const double kappa =
      weight_observation / (memory_object.weight + weight_observation + kEpsilon);

    const double old_x = memory_object.object.position_map.x;
    const double old_y = memory_object.object.position_map.y;
    const double delta_x = observation.position_map.x - old_x;
    const double delta_y = observation.position_map.y - old_y;

    memory_object.object.position_map.x = old_x + kappa * delta_x;
    memory_object.object.position_map.y = old_y + kappa * delta_y;
    memory_object.object.position_map.z = 0.0;
    memory_object.object.position = memory_object.object.position_map;

    const double height_min =
      static_cast<double>(memory_object.object.z_min) +
      kappa * (observation.z_min - static_cast<double>(memory_object.object.z_min));
    const double height_max =
      static_cast<double>(memory_object.object.z_max) +
      kappa * (observation.z_max - static_cast<double>(memory_object.object.z_max));
    memory_object.object.z_min = static_cast<float>(height_min);
    memory_object.object.z_max = static_cast<float>(height_max);
    memory_object.object.height_min = memory_object.object.z_min;
    memory_object.object.height_max = memory_object.object.z_max;

    const auto previous_covariance = memory_object.covariance;
    memory_object.covariance.xx =
      (1.0 - kappa) * previous_covariance.xx + kappa * observation.covariance.xx +
      kappa * (1.0 - kappa) * delta_x * delta_x;
    memory_object.covariance.xy =
      (1.0 - kappa) * previous_covariance.xy + kappa * observation.covariance.xy +
      kappa * (1.0 - kappa) * delta_x * delta_y;
    memory_object.covariance.yy =
      (1.0 - kappa) * previous_covariance.yy + kappa * observation.covariance.yy +
      kappa * (1.0 - kappa) * delta_y * delta_y;
    sanitizeCovariance(memory_object.covariance);

    memory_object.weight = std::min(w_max_, memory_object.weight + weight_observation);
    memory_object.dynamic = memory_object.dynamic || observation.dynamic;
    memory_object.object.dynamic = memory_object.dynamic;
    memory_object.object.persistent =
      canBecomePersistent(memory_object) && memory_object.weight > w_persist_;
    memory_object.object.confidence = static_cast<float>(memory_object.weight);
    memory_object.object.weight = static_cast<float>(memory_object.weight);
    memory_object.object.covariance_xy =
      covarianceArray(memory_object.covariance.xx, memory_object.covariance.xy, memory_object.covariance.yy);
    memory_object.object.observation_count += 1U;
    memory_object.object.last_seen = timeToMsg(stamp);
    memory_object.object.t_last = memory_object.object.last_seen;
    memory_object.object.header.stamp = timeToMsg(stamp);
    memory_object.object.header.frame_id = frame_id_;
    memory_object.last_decay = stamp;

    if (memory_object.object.class_name.empty() && !observation.class_name.empty()) {
      memory_object.object.class_name = observation.class_name;
    }
    if (memory_object.object.class_label.empty() && !observation.class_label.empty()) {
      memory_object.object.class_label = observation.class_label;
    }

    updateHashCell(id, memory_object);
  }

  std::uint32_t createObject(const ObservationData & observation, const rclcpp::Time & stamp)
  {
    const auto id = next_object_id_++;
    auto memory_object = MemoryObject();
    memory_object.object.header.stamp = timeToMsg(stamp);
    memory_object.object.header.frame_id = frame_id_;
    memory_object.object.id = id;
    memory_object.object.class_id = observation.class_id;
    memory_object.object.class_label = observation.class_label;
    memory_object.object.class_name = observation.class_name;
    memory_object.object.confidence = static_cast<float>(std::min(w_max_, observation.confidence));
    memory_object.object.position_map = observation.position_map;
    memory_object.object.position = observation.position_map;
    memory_object.object.height_min = static_cast<float>(observation.z_min);
    memory_object.object.height_max = static_cast<float>(observation.z_max);
    memory_object.object.z_min = memory_object.object.height_min;
    memory_object.object.z_max = memory_object.object.height_max;
    memory_object.object.weight = static_cast<float>(std::min(w_max_, observation.confidence));
    memory_object.object.covariance_xy =
      covarianceArray(observation.covariance.xx, observation.covariance.xy, observation.covariance.yy);
    memory_object.object.persistent = false;
    memory_object.object.dynamic = observation.dynamic;
    memory_object.object.observation_count = 1U;
    memory_object.object.last_seen = timeToMsg(stamp);
    memory_object.object.t_last = memory_object.object.last_seen;
    memory_object.class_key = observation.class_key;
    memory_object.covariance = observation.covariance;
    memory_object.weight = std::min(w_max_, observation.confidence);
    memory_object.dynamic = observation.dynamic;
    memory_object.last_decay = stamp;

    const auto [it, inserted] = objects_.emplace(id, std::move(memory_object));
    (void)inserted;
    updateHashCell(id, it->second);
    return id;
  }

  void sanitizeCovariance(Matrix2 & covariance) const
  {
    covariance.xx = std::isfinite(covariance.xx) ?
      std::max(covariance.xx, covariance_floor_m2_) :
      covariance_floor_m2_;
    covariance.yy = std::isfinite(covariance.yy) ?
      std::max(covariance.yy, covariance_floor_m2_) :
      covariance_floor_m2_;
    if (!std::isfinite(covariance.xy)) {
      covariance.xy = 0.0;
    }
    const double max_abs_xy = std::sqrt(covariance.xx * covariance.yy) * 0.95;
    covariance.xy = std::clamp(covariance.xy, -max_abs_xy, max_abs_xy);
  }

  void decayMemory(const rclcpp::Time & stamp)
  {
    std::vector<std::uint32_t> remove_ids;
    for (auto & [id, memory_object] : objects_) {
      const double dt = secondsBetween(stamp, memory_object.last_decay);
      if (std::isfinite(dt) && dt > 0.0) {
        const double lambda = memory_object.dynamic ? lambda_dynamic_ : lambda_static_;
        memory_object.weight *= std::exp(-lambda * dt);
        memory_object.weight = std::max(0.0, memory_object.weight);
        memory_object.last_decay = stamp;
      }

      memory_object.object.confidence = static_cast<float>(memory_object.weight);
      memory_object.object.weight = static_cast<float>(memory_object.weight);
      if (!canBecomePersistent(memory_object)) {
        memory_object.object.persistent = false;
      } else if (memory_object.weight > w_persist_) {
        memory_object.object.persistent = true;
      }

      if (memory_object.weight < w_min_) {
        remove_ids.push_back(id);
      }
    }

    for (const auto id : remove_ids) {
      removeObject(id);
    }
  }

  void updateHashCell(std::uint32_t id, MemoryObject & memory_object)
  {
    const double tau_c = tauForClass(memory_object.class_key);
    const auto new_cell =
      hashCell(memory_object.class_key, memory_object.object.position_map, tau_c);
    if (memory_object.has_cell && memory_object.cell == new_cell) {
      return;
    }

    if (memory_object.has_cell) {
      eraseFromHash(id, memory_object.cell);
    }
    spatial_hash_[new_cell].insert(id);
    memory_object.cell = new_cell;
    memory_object.has_cell = true;
  }

  void eraseFromHash(std::uint32_t id, const HashKey & cell)
  {
    const auto bucket_it = spatial_hash_.find(cell);
    if (bucket_it == spatial_hash_.end()) {
      return;
    }
    bucket_it->second.erase(id);
    if (bucket_it->second.empty()) {
      spatial_hash_.erase(bucket_it);
    }
  }

  void removeObject(std::uint32_t id)
  {
    const auto object_it = objects_.find(id);
    if (object_it == objects_.end()) {
      return;
    }
    if (object_it->second.has_cell) {
      eraseFromHash(id, object_it->second.cell);
    }
    objects_.erase(object_it);
  }

  HashKey hashCell(
    const std::string & class_key, const geometry_msgs::msg::Point & position,
    double cell_size) const
  {
    return HashKey{
      class_key, static_cast<std::int64_t>(std::floor(position.x / cell_size)),
      static_cast<std::int64_t>(std::floor(position.y / cell_size))};
  }

  double tauForClass(const std::string & class_key) const
  {
    const auto it = per_class_tau_c_m_.find(class_key);
    if (it != per_class_tau_c_m_.end()) {
      return it->second;
    }
    return tau_c_default_m_;
  }

  std::string classKey(const std::string & value) const
  {
    return lowerCopy(trimCopy(value));
  }

  bool canBecomePersistent(const MemoryObject & memory_object) const
  {
    return !(dynamic_never_persistent_ && memory_object.dynamic);
  }

  void publishObjectsAndMarkers(const rclcpp::Time & stamp)
  {
    auto object_array = monolidar_25d_msgs::msg::SemanticObjectArray();
    object_array.header.stamp = timeToMsg(stamp);
    object_array.header.frame_id = frame_id_;

    auto marker_array = visualization_msgs::msg::MarkerArray();
    auto clear_marker = visualization_msgs::msg::Marker();
    clear_marker.header = object_array.header;
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(clear_marker);

    for (const auto & [id, memory_object] : objects_) {
      auto object = memory_object.object;
      object.header.stamp = timeToMsg(stamp);
      object.header.frame_id = frame_id_;
      object_array.objects.push_back(object);
      appendMarkers(id, object, marker_array, object_array.header);
    }

    objects_pub_->publish(object_array);
    markers_pub_->publish(marker_array);
  }

  void appendMarkers(
    std::uint32_t id, const monolidar_25d_msgs::msg::SemanticObject & object,
    visualization_msgs::msg::MarkerArray & marker_array, const std_msgs::msg::Header & header)
  {
    const auto color = classColor(object.class_name.empty() ? object.class_id : object.class_name);
    const double z_min = static_cast<double>(object.z_min);
    const double z_max = static_cast<double>(object.z_max);
    const double height = std::max(0.05, z_max - z_min);
    const double z_mid = z_min + 0.5 * height;
    const auto state_ns = object.dynamic ? std::string("dynamic") :
      (object.persistent ? std::string("persistent") : std::string("candidate"));
    const auto ns_prefix = object.dynamic ? dynamic_marker_namespace_ : std::string("semantic_memory");
    const float normalized_weight = static_cast<float>(
      std::clamp(static_cast<double>(object.weight) / std::max(w_persist_, kEpsilon), 0.2, 1.0));

    auto center = visualization_msgs::msg::Marker();
    center.header = header;
    center.ns = ns_prefix + "_center_" + state_ns;
    center.id = static_cast<int>(id * 10U);
    center.type = object.dynamic ? visualization_msgs::msg::Marker::CUBE :
      visualization_msgs::msg::Marker::SPHERE;
    center.action = visualization_msgs::msg::Marker::ADD;
    center.pose.position = object.position_map;
    center.pose.position.z = z_mid;
    center.pose.orientation.w = 1.0;
    const double center_scale = std::clamp(0.14 + 0.03 * std::sqrt(std::max(0.0F, object.weight)), 0.12, 0.35);
    center.scale.x = center_scale;
    center.scale.y = center_scale;
    center.scale.z = center_scale;
    center.color.r = color.r;
    center.color.g = color.g;
    center.color.b = color.b;
    center.color.a = 0.55F + 0.40F * normalized_weight;
    marker_array.markers.push_back(center);

    auto line = visualization_msgs::msg::Marker();
    line.header = header;
    line.ns = ns_prefix + "_height_line_" + state_ns;
    line.id = static_cast<int>(id * 10U + 1U);
    line.type = visualization_msgs::msg::Marker::LINE_LIST;
    line.action = visualization_msgs::msg::Marker::ADD;
    line.pose.orientation.w = 1.0;
    line.scale.x = object.persistent ? 0.055 : 0.035;
    line.color.r = color.r;
    line.color.g = color.g;
    line.color.b = color.b;
    line.color.a = 1.0F;
    auto low_point = object.position_map;
    auto high_point = object.position_map;
    low_point.z = z_min;
    high_point.z = z_max;
    line.points.push_back(low_point);
    line.points.push_back(high_point);
    marker_array.markers.push_back(line);

    auto band = visualization_msgs::msg::Marker();
    band.header = header;
    band.ns = ns_prefix + "_height_band_" + state_ns;
    band.id = static_cast<int>(id * 10U + 2U);
    band.type = visualization_msgs::msg::Marker::CUBE;
    band.action = visualization_msgs::msg::Marker::ADD;
    band.pose.position = object.position_map;
    band.pose.position.z = z_mid;
    band.pose.orientation.w = 1.0;
    const double tau_c = tauForClass(memoryClassKey(object));
    const double footprint = std::clamp(tau_c * 0.20, 0.10, 0.35);
    band.scale.x = footprint;
    band.scale.y = footprint;
    band.scale.z = height;
    band.color.r = color.r;
    band.color.g = color.g;
    band.color.b = color.b;
    band.color.a = object.persistent ? 0.28F : 0.18F;
    marker_array.markers.push_back(band);

    auto text = visualization_msgs::msg::Marker();
    text.header = header;
    text.ns = ns_prefix + "_label_" + state_ns;
    text.id = static_cast<int>(id * 10U + 3U);
    text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::msg::Marker::ADD;
    text.pose.position = object.position_map;
    text.pose.position.z = z_max + 0.18;
    text.pose.orientation.w = 1.0;
    text.scale.z = 0.16;
    text.color.r = 1.0F;
    text.color.g = 1.0F;
    text.color.b = 1.0F;
    text.color.a = 1.0F;
    std::ostringstream label;
    label << (object.class_name.empty() ? object.class_id : object.class_name) << " w="
          << std::fixed << std::setprecision(2) << object.weight;
    if (object.persistent) {
      label << " persistent";
    } else if (object.dynamic) {
      label << " dynamic";
    }
    text.text = label.str();
    marker_array.markers.push_back(text);
  }

  std::string memoryClassKey(const monolidar_25d_msgs::msg::SemanticObject & object) const
  {
    return classKey(firstNonEmpty(object.class_name, object.class_label, object.class_id));
  }

  Rgb classColor(const std::string & class_name) const
  {
    const auto hash = std::hash<std::string>{}(classKey(class_name));
    const double hue = static_cast<double>(hash % 360U) / 360.0;
    const double saturation = 0.68;
    const double value = 0.95;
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

  void publishAssociation(const std::string & text) const
  {
    if (!debug_publish_ || !association_pub_) {
      return;
    }
    auto msg = std_msgs::msg::String();
    msg.data = text;
    association_pub_->publish(msg);
  }

  std::string associationText(
    const std::string & action, const AssociationResult & association,
    const ObservationData & observation, const MemoryObject & memory_object) const
  {
    std::ostringstream stream;
    stream << action << " id=" << memory_object.object.id << " class=" << observation.class_name
           << " candidates=" << association.candidate_count << " weight=" << std::fixed
           << std::setprecision(3) << memory_object.weight;
    if (association.matched) {
      stream << " d_E=" << association.euclidean << " d_M=" << association.mahalanobis;
    }
    stream << " persistent=" << (memory_object.object.persistent ? "true" : "false")
           << " dynamic=" << (memory_object.object.dynamic ? "true" : "false")
           << " dynamic_never_persistent="
           << (dynamic_never_persistent_ ? "true" : "false");
    return stream.str();
  }

  void publishStats() const
  {
    if (!debug_publish_ || !stats_pub_) {
      return;
    }

    std::size_t persistent_count = 0;
    std::size_t persistent_static_count = 0;
    std::size_t dynamic_count = 0;
    std::size_t dynamic_persistent_violation_count = 0;
    double total_weight = 0.0;
    for (const auto & [id, memory_object] : objects_) {
      (void)id;
      if (memory_object.object.persistent) {
        ++persistent_count;
      }
      if (memory_object.object.dynamic) {
        ++dynamic_count;
        if (memory_object.object.persistent) {
          ++dynamic_persistent_violation_count;
        }
      } else if (memory_object.object.persistent) {
        ++persistent_static_count;
      }
      total_weight += memory_object.weight;
    }

    auto msg = std_msgs::msg::String();
    std::ostringstream stream;
    stream << "objects=" << objects_.size() << " persistent=" << persistent_count
           << " persistent_static_count=" << persistent_static_count
           << " dynamic=" << dynamic_count
           << " dynamic_persistent_violation_count=" << dynamic_persistent_violation_count
           << " dynamic_never_persistent=" << (dynamic_never_persistent_ ? "true" : "false")
           << " lambda_static=" << std::fixed << std::setprecision(3) << lambda_static_
           << " lambda_dynamic=" << lambda_dynamic_
           << " hash_cells=" << spatial_hash_.size()
           << " total_weight=" << total_weight;
    msg.data = stream.str();
    stats_pub_->publish(msg);
  }

  std::string observations_topic_;
  std::string objects_topic_;
  std::string markers_topic_;
  std::string association_topic_;
  std::string stats_topic_;
  std::string frame_id_;
  std::string dynamic_marker_namespace_;

  double tau_c_default_m_{0.75};
  double tau_m_{3.0};
  double tau_memory_insert_{0.20};
  double w_max_{20.0};
  double w_min_{0.05};
  double w_persist_{3.0};
  double lambda_static_{0.005};
  double lambda_dynamic_{0.5};
  double marker_rate_hz_{3.0};
  double room_height_m_{2.4};
  double room_height_margin_m_{0.15};
  double covariance_floor_m2_{0.0025};
  bool debug_publish_{true};
  bool dynamic_never_persistent_{true};
  std::uint32_t next_object_id_{1};

  std::unordered_map<std::string, double> per_class_tau_c_m_;
  std::unordered_set<std::string> dynamic_classes_;
  std::unordered_map<std::uint32_t, MemoryObject> objects_;
  std::unordered_map<HashKey, std::unordered_set<std::uint32_t>, HashKeyHasher> spatial_hash_;

  rclcpp::Subscription<monolidar_25d_msgs::msg::SemanticObservation>::SharedPtr observations_sub_;
  rclcpp::Publisher<monolidar_25d_msgs::msg::SemanticObjectArray>::SharedPtr objects_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr association_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stats_pub_;
  rclcpp::TimerBase::SharedPtr marker_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SemanticMemoryNode>());
  rclcpp::shutdown();
  return 0;
}
