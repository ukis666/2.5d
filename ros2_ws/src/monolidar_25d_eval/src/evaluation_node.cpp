#include <algorithm>
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <deque>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <numeric>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "monolidar_25d_msgs/msg/semantic_object.hpp"
#include "monolidar_25d_msgs/msg/semantic_object_array.hpp"
#include "monolidar_25d_msgs/msg/semantic_observation.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
constexpr double kEpsilon = 1.0e-9;

bool stampIsZero(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec == 0 && stamp.nanosec == 0;
}

bool finite2D(const geometry_msgs::msg::Point & point)
{
  return std::isfinite(point.x) && std::isfinite(point.y);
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

std::string className(const monolidar_25d_msgs::msg::SemanticObject & object)
{
  if (!trimCopy(object.class_name).empty()) {
    return trimCopy(object.class_name);
  }
  if (!trimCopy(object.class_label).empty()) {
    return trimCopy(object.class_label);
  }
  if (!trimCopy(object.class_id).empty()) {
    return trimCopy(object.class_id);
  }
  return "unknown";
}

std::string className(const monolidar_25d_msgs::msg::SemanticObservation & observation)
{
  if (!trimCopy(observation.class_name).empty()) {
    return trimCopy(observation.class_name);
  }
  if (!trimCopy(observation.class_label).empty()) {
    return trimCopy(observation.class_label);
  }
  if (!trimCopy(observation.class_id).empty()) {
    return trimCopy(observation.class_id);
  }
  return "unknown";
}

std::string classKey(const std::string & value)
{
  return lowerCopy(trimCopy(value));
}

geometry_msgs::msg::Point objectPosition(const monolidar_25d_msgs::msg::SemanticObject & object)
{
  const bool map_is_zero =
    object.position_map.x == 0.0 && object.position_map.y == 0.0 && object.position_map.z == 0.0;
  const bool raw_is_nonzero =
    object.position.x != 0.0 || object.position.y != 0.0 || object.position.z != 0.0;
  if (finite2D(object.position_map) && (!map_is_zero || !raw_is_nonzero)) {
    return object.position_map;
  }
  return object.position;
}

double objectHeight(const monolidar_25d_msgs::msg::SemanticObject & object)
{
  const double z_height = static_cast<double>(object.z_max) - static_cast<double>(object.z_min);
  if (std::isfinite(z_height) && z_height > 0.0) {
    return z_height;
  }

  const double legacy_height =
    static_cast<double>(object.height_max) - static_cast<double>(object.height_min);
  if (std::isfinite(legacy_height) && legacy_height >= 0.0) {
    return legacy_height;
  }

  return std::numeric_limits<double>::quiet_NaN();
}

double observationHeight(const monolidar_25d_msgs::msg::SemanticObservation & observation)
{
  const double height =
    static_cast<double>(observation.height_max) - static_cast<double>(observation.height_min);
  if (std::isfinite(height) && height >= 0.0) {
    return height;
  }
  return std::numeric_limits<double>::quiet_NaN();
}

double distance2D(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return std::sqrt(dx * dx + dy * dy);
}

double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

double wrapAngle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

double secondsBetween(const rclcpp::Time & newer, const rclcpp::Time & older)
{
  return static_cast<double>((newer - older).nanoseconds()) * 1.0e-9;
}

builtin_interfaces::msg::Time timeToMsg(const rclcpp::Time & time)
{
  auto stamp = builtin_interfaces::msg::Time();
  const auto nanoseconds = std::max<std::int64_t>(0, time.nanoseconds());
  stamp.sec = static_cast<std::int32_t>(nanoseconds / 1000000000LL);
  stamp.nanosec = static_cast<std::uint32_t>(nanoseconds % 1000000000LL);
  return stamp;
}

std::string formatDouble(double value)
{
  if (!std::isfinite(value)) {
    return "nan";
  }
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(6) << value;
  return stream.str();
}

std::string formatInt(std::int64_t value)
{
  return std::to_string(value);
}

double parseDoubleOrNan(const std::string & value)
{
  try {
    std::size_t parsed = 0U;
    const double result = std::stod(value, &parsed);
    return parsed == value.size() ? result : std::numeric_limits<double>::quiet_NaN();
  } catch (const std::exception &) {
    return std::numeric_limits<double>::quiet_NaN();
  }
}

diagnostic_msgs::msg::KeyValue kv(const std::string & key, const std::string & value)
{
  auto out = diagnostic_msgs::msg::KeyValue();
  out.key = key;
  out.value = value;
  return out;
}
}  // namespace

class EvaluationNode : public rclcpp::Node
{
public:
  EvaluationNode()
  : Node("evaluation_node")
  {
    loadParameters();
    openCsv();

    semantic_objects_sub_ =
      create_subscription<monolidar_25d_msgs::msg::SemanticObjectArray>(
      semantic_objects_topic_, 10,
      std::bind(&EvaluationNode::onSemanticObjects, this, std::placeholders::_1));
    semantic_observations_sub_ =
      create_subscription<monolidar_25d_msgs::msg::SemanticObservation>(
      semantic_observations_topic_, 50,
      std::bind(&EvaluationNode::onSemanticObservation, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, 20, std::bind(&EvaluationNode::onOdom, this, std::placeholders::_1));
    gt_robot_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      gt_robot_topic_, 20, std::bind(&EvaluationNode::onGroundTruthRobot, this, std::placeholders::_1));
    gt_objects_sub_ =
      create_subscription<monolidar_25d_msgs::msg::SemanticObjectArray>(
      gt_objects_topic_, 10,
      std::bind(&EvaluationNode::onGroundTruthObjects, this, std::placeholders::_1));
    fusion_sync_sub_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      fusion_sync_debug_topic_, 50,
      std::bind(&EvaluationNode::onFusionSyncDebug, this, std::placeholders::_1));

    metrics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(metrics_topic_, 10);
    metrics_timer_ = create_wall_timer(
      std::chrono::duration<double>(publish_period_s_),
      std::bind(&EvaluationNode::publishMetrics, this));

    RCLCPP_INFO(
      get_logger(),
      "evaluation_node started. Ground truth is consumed only here: robot=%s objects=%s",
      gt_robot_topic_.c_str(), gt_objects_topic_.c_str());
    RCLCPP_INFO(
      get_logger(), "Metrics diagnostics topic=%s CSV=%s",
      metrics_topic_.c_str(), output_csv_.c_str());
  }

private:
  struct RateCounter
  {
    std::uint64_t count{0};
    rclcpp::Time first{0, 0, RCL_ROS_TIME};
    rclcpp::Time last{0, 0, RCL_ROS_TIME};
    bool has_first{false};

    void tick(const rclcpp::Time & stamp)
    {
      if (!has_first) {
        first = stamp;
        has_first = true;
      }
      last = stamp;
      ++count;
    }

    double rate(const rclcpp::Time & now) const
    {
      if (!has_first || count < 2U) {
        return 0.0;
      }
      const double duration = std::max(secondsBetween(now, first), kEpsilon);
      return static_cast<double>(count - 1U) / duration;
    }
  };

  struct ObservationSample
  {
    std::string class_key;
    geometry_msgs::msg::Point position;
    double height{std::numeric_limits<double>::quiet_NaN()};
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
  };

  struct ObjectMetrics
  {
    bool gt_available{false};
    std::size_t est_count{0};
    std::size_t gt_count{0};
    std::size_t persistent_static_count{0};
    std::size_t dynamic_persistent_violation_count{0};
    std::size_t true_positive{0};
    std::size_t false_positive{0};
    std::size_t false_negative{0};
    double precision{std::numeric_limits<double>::quiet_NaN()};
    double recall{std::numeric_limits<double>::quiet_NaN()};
    double f1{std::numeric_limits<double>::quiet_NaN()};
    double mean_object_error_m{std::numeric_limits<double>::quiet_NaN()};
    double rmse_object_error_m{std::numeric_limits<double>::quiet_NaN()};
    double mean_height_error_m{std::numeric_limits<double>::quiet_NaN()};
    double rmse_height_error_m{std::numeric_limits<double>::quiet_NaN()};
  };

  struct StabilityMetrics
  {
    bool available{false};
    std::size_t sample_count{0};
    std::size_t object_count{0};
    double mean_spatial_std_m{std::numeric_limits<double>::quiet_NaN()};
    double max_spatial_std_m{std::numeric_limits<double>::quiet_NaN()};
    double mean_height_std_m{std::numeric_limits<double>::quiet_NaN()};
  };

  void loadParameters()
  {
    semantic_objects_topic_ =
      declare_parameter<std::string>("semantic_objects_topic", "/semantic_objects");
    semantic_observations_topic_ =
      declare_parameter<std::string>("semantic_observations_topic", "/semantic_observations");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    gt_robot_topic_ =
      declare_parameter<std::string>("ground_truth_robot_topic", "/sim/ground_truth/robot");
    gt_objects_topic_ =
      declare_parameter<std::string>("ground_truth_objects_topic", "/sim/ground_truth/objects");
    metrics_topic_ = declare_parameter<std::string>("metrics_topic", "/metrics");
    fusion_sync_debug_topic_ =
      declare_parameter<std::string>("fusion_sync_debug_topic", "/debug/semantic_fusion_sync");
    output_csv_ = declare_parameter<std::string>("output_csv", "results/eval_metrics.csv");

    tau_gt_match_m_ = positiveParameter("tau_gt_match", 0.75, 0.01);
    pose_pair_max_dt_s_ = positiveParameter("pose_pair_max_dt_s", 0.20, 0.0);
    publish_period_s_ = positiveParameter("publish_period_s", 1.0, 0.05);
    warn_missing_gt_after_s_ = positiveParameter("warn_missing_gt_after_s", 5.0, 0.1);
    stability_association_radius_m_ =
      positiveParameter("stability_association_radius_m", tau_gt_match_m_, 0.01);
    stability_window_s_ = positiveParameter("stability_window_s", 30.0, 0.1);
    stability_min_observations_ =
      std::max(2, static_cast<int>(declare_parameter<int>("stability_min_observations", 3)));
    max_observation_samples_ =
      std::max(10, static_cast<int>(declare_parameter<int>("max_observation_samples", 2000)));
  }

  double positiveParameter(const std::string & name, double default_value, double minimum)
  {
    const double value = declare_parameter<double>(name, default_value);
    if (!std::isfinite(value) || value < minimum) {
      RCLCPP_WARN(
        get_logger(), "Parameter %s=%.6f is invalid; using %.6f",
        name.c_str(), value, default_value);
      return default_value;
    }
    return value;
  }

  void openCsv()
  {
    if (output_csv_.empty()) {
      RCLCPP_WARN(get_logger(), "output_csv is empty; CSV logging disabled");
      return;
    }

    const auto path = std::filesystem::path(output_csv_);
    const auto parent = path.parent_path();
    if (!parent.empty()) {
      std::error_code error;
      std::filesystem::create_directories(parent, error);
      if (error) {
        RCLCPP_ERROR(
          get_logger(), "Could not create CSV directory '%s': %s",
          parent.string().c_str(), error.message().c_str());
      }
    }

    csv_.open(output_csv_, std::ios::out | std::ios::trunc);
    if (!csv_.is_open()) {
      RCLCPP_ERROR(get_logger(), "Could not open metrics CSV for writing: %s", output_csv_.c_str());
      return;
    }

    csv_
      << "stamp_sec,"
      << "semantic_objects_available,semantic_observations_available,"
      << "gt_objects_available,gt_robot_available,odom_available,"
      << "semantic_object_count,gt_object_count,semantic_observation_samples,"
      << "persistent_static_count,dynamic_persistent_violation_count,"
      << "tp,fp,fn,precision,recall,f1,"
      << "mean_object_error_m,rmse_object_error_m,mean_height_error_m,rmse_height_error_m,"
      << "pose_samples,latest_pose_error_m,latest_yaw_error_rad,rmse_pos_m,rmse_yaw_rad,"
      << "observation_stability_objects,observation_stability_samples,"
      << "mean_observation_spatial_std_m,max_observation_spatial_std_m,"
      << "mean_observation_height_std_m,"
      << "semantic_objects_rate_hz,semantic_observations_rate_hz,odom_rate_hz,"
      << "gt_objects_rate_hz,gt_robot_rate_hz,semantic_objects_lag_s,"
      << "fusion_sync_count,fusion_sync_q_t_latest,fusion_sync_q_t_mean,"
      << "fusion_sync_q_t_min,fusion_sync_time_offset_s,artificial_detection_delay_s\n";
  }

  void onSemanticObjects(
    const monolidar_25d_msgs::msg::SemanticObjectArray::SharedPtr msg)
  {
    latest_objects_ = msg;
    objects_rate_.tick(now());
    latest_objects_lag_s_ = messageLag(msg->header.stamp);
  }

  void onSemanticObservation(
    const monolidar_25d_msgs::msg::SemanticObservation::SharedPtr msg)
  {
    observations_rate_.tick(now());

    auto sample = ObservationSample();
    sample.class_key = classKey(className(*msg));
    sample.position = finite2D(msg->position_map) ? msg->position_map : msg->position;
    sample.height = observationHeight(*msg);
    sample.stamp = stampIsZero(msg->header.stamp) ? now() : rclcpp::Time(msg->header.stamp, now().get_clock_type());
    if (finite2D(sample.position)) {
      observation_samples_.push_back(sample);
    }
    trimObservationSamples();
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    latest_odom_ = msg;
    odom_rate_.tick(now());
    maybeAddPoseSample();
  }

  void onGroundTruthRobot(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    latest_gt_robot_ = msg;
    gt_robot_rate_.tick(now());
    maybeAddPoseSample();
  }

  void onGroundTruthObjects(
    const monolidar_25d_msgs::msg::SemanticObjectArray::SharedPtr msg)
  {
    latest_gt_objects_ = msg;
    gt_objects_rate_.tick(now());
  }

  void onFusionSyncDebug(const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg)
  {
    for (const auto & status : msg->status) {
      const double q_t = valueAsDouble(status, "q_t");
      if (!std::isfinite(q_t)) {
        continue;
      }

      ++fusion_sync_count_;
      latest_fusion_sync_q_t_ = q_t;
      fusion_sync_q_t_sum_ += q_t;
      fusion_sync_q_t_min_ = std::min(fusion_sync_q_t_min_, q_t);

      const double time_offset = valueAsDouble(status, "time_offset_s");
      if (std::isfinite(time_offset)) {
        latest_fusion_sync_time_offset_s_ = time_offset;
      }
      const double artificial_delay = valueAsDouble(status, "artificial_detection_delay_s");
      if (std::isfinite(artificial_delay)) {
        latest_artificial_detection_delay_s_ = artificial_delay;
      }
    }
  }

  double valueAsDouble(
    const diagnostic_msgs::msg::DiagnosticStatus & status,
    const std::string & key) const
  {
    for (const auto & value : status.values) {
      if (value.key == key) {
        return parseDoubleOrNan(value.value);
      }
    }
    return std::numeric_limits<double>::quiet_NaN();
  }

  double messageLag(const builtin_interfaces::msg::Time & stamp) const
  {
    if (stampIsZero(stamp)) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    const auto message_time = rclcpp::Time(stamp, now().get_clock_type());
    const double lag = secondsBetween(now(), message_time);
    return std::isfinite(lag) && lag >= 0.0 ? lag : std::numeric_limits<double>::quiet_NaN();
  }

  void trimObservationSamples()
  {
    const auto current = now();
    while (
      !observation_samples_.empty() &&
      secondsBetween(current, observation_samples_.front().stamp) > stability_window_s_)
    {
      observation_samples_.pop_front();
    }
    while (static_cast<int>(observation_samples_.size()) > max_observation_samples_) {
      observation_samples_.pop_front();
    }
  }

  void maybeAddPoseSample()
  {
    if (!latest_odom_ || !latest_gt_robot_) {
      return;
    }

    const auto odom_stamp = latest_odom_->header.stamp;
    const auto gt_stamp = latest_gt_robot_->header.stamp;
    if (!stampIsZero(odom_stamp) && !stampIsZero(gt_stamp)) {
      const double dt = std::abs(
        secondsBetween(
          rclcpp::Time(odom_stamp, now().get_clock_type()),
          rclcpp::Time(gt_stamp, now().get_clock_type())));
      if (dt > pose_pair_max_dt_s_) {
        return;
      }
    }

    if (
      !stampIsZero(odom_stamp) && !stampIsZero(last_pose_odom_stamp_) &&
      odom_stamp.sec == last_pose_odom_stamp_.sec &&
      odom_stamp.nanosec == last_pose_odom_stamp_.nanosec)
    {
      return;
    }
    last_pose_odom_stamp_ = odom_stamp;

    const auto & est_pose = latest_odom_->pose.pose;
    const auto & gt_pose = latest_gt_robot_->pose.pose;
    const double dx = est_pose.position.x - gt_pose.position.x;
    const double dy = est_pose.position.y - gt_pose.position.y;
    const double e_pos = std::sqrt(dx * dx + dy * dy);
    const double e_yaw =
      std::abs(wrapAngle(yawFromQuaternion(est_pose.orientation) - yawFromQuaternion(gt_pose.orientation)));

    if (!std::isfinite(e_pos) || !std::isfinite(e_yaw)) {
      return;
    }

    latest_pose_error_m_ = e_pos;
    latest_yaw_error_rad_ = e_yaw;
    pose_error_sum_sq_ += e_pos * e_pos;
    yaw_error_sum_sq_ += e_yaw * e_yaw;
    ++pose_sample_count_;
  }

  ObjectMetrics computeObjectMetrics() const
  {
    auto metrics = ObjectMetrics();
    metrics.est_count = latest_objects_ ? latest_objects_->objects.size() : 0U;
    metrics.gt_count = latest_gt_objects_ ? latest_gt_objects_->objects.size() : 0U;
    metrics.gt_available = static_cast<bool>(latest_gt_objects_);

    if (latest_objects_) {
      for (const auto & object : latest_objects_->objects) {
        if (object.dynamic && object.persistent) {
          ++metrics.dynamic_persistent_violation_count;
        } else if (!object.dynamic && object.persistent) {
          ++metrics.persistent_static_count;
        }
      }
    }

    if (!latest_gt_objects_) {
      return metrics;
    }

    if (!latest_objects_) {
      metrics.false_negative = metrics.gt_count;
      metrics.precision = 0.0;
      metrics.recall = 0.0;
      metrics.f1 = 0.0;
      return metrics;
    }

    struct Candidate
    {
      std::size_t est_index{0};
      std::size_t gt_index{0};
      double distance{0.0};
    };

    std::vector<Candidate> candidates;
    candidates.reserve(latest_objects_->objects.size() * latest_gt_objects_->objects.size());
    for (std::size_t est_index = 0; est_index < latest_objects_->objects.size(); ++est_index) {
      const auto & estimated = latest_objects_->objects[est_index];
      const auto estimated_position = objectPosition(estimated);
      if (!finite2D(estimated_position)) {
        continue;
      }
      const auto estimated_class = classKey(className(estimated));
      for (std::size_t gt_index = 0; gt_index < latest_gt_objects_->objects.size(); ++gt_index) {
        const auto & gt = latest_gt_objects_->objects[gt_index];
        if (estimated_class != classKey(className(gt))) {
          continue;
        }
        const auto gt_position = objectPosition(gt);
        if (!finite2D(gt_position)) {
          continue;
        }
        const double distance = distance2D(estimated_position, gt_position);
        if (std::isfinite(distance) && distance <= tau_gt_match_m_) {
          candidates.push_back(Candidate{est_index, gt_index, distance});
        }
      }
    }

    std::sort(candidates.begin(), candidates.end(), [](const Candidate & a, const Candidate & b) {
      return a.distance < b.distance;
    });

    std::vector<bool> est_matched(latest_objects_->objects.size(), false);
    std::vector<bool> gt_matched(latest_gt_objects_->objects.size(), false);
    std::vector<double> object_errors;
    std::vector<double> height_errors;

    for (const auto & candidate : candidates) {
      if (est_matched[candidate.est_index] || gt_matched[candidate.gt_index]) {
        continue;
      }
      est_matched[candidate.est_index] = true;
      gt_matched[candidate.gt_index] = true;
      object_errors.push_back(candidate.distance);

      const double estimated_height = objectHeight(latest_objects_->objects[candidate.est_index]);
      const double gt_height = objectHeight(latest_gt_objects_->objects[candidate.gt_index]);
      if (std::isfinite(estimated_height) && std::isfinite(gt_height)) {
        height_errors.push_back(std::abs(estimated_height - gt_height));
      }
    }

    metrics.true_positive = object_errors.size();
    metrics.false_positive =
      static_cast<std::size_t>(std::count(est_matched.begin(), est_matched.end(), false));
    metrics.false_negative =
      static_cast<std::size_t>(std::count(gt_matched.begin(), gt_matched.end(), false));

    metrics.precision = static_cast<double>(metrics.true_positive) /
      (static_cast<double>(metrics.true_positive + metrics.false_positive) + kEpsilon);
    metrics.recall = static_cast<double>(metrics.true_positive) /
      (static_cast<double>(metrics.true_positive + metrics.false_negative) + kEpsilon);
    metrics.f1 = 2.0 * metrics.precision * metrics.recall /
      (metrics.precision + metrics.recall + kEpsilon);
    metrics.mean_object_error_m = mean(object_errors);
    metrics.rmse_object_error_m = rmse(object_errors);
    metrics.mean_height_error_m = mean(height_errors);
    metrics.rmse_height_error_m = rmse(height_errors);
    return metrics;
  }

  StabilityMetrics computeStabilityMetrics()
  {
    trimObservationSamples();

    auto metrics = StabilityMetrics();
    metrics.sample_count = observation_samples_.size();
    if (!latest_objects_ || observation_samples_.empty()) {
      return metrics;
    }

    std::vector<double> spatial_stds;
    std::vector<double> height_stds;
    for (const auto & object : latest_objects_->objects) {
      const auto object_position = objectPosition(object);
      if (!finite2D(object_position)) {
        continue;
      }
      const auto object_class = classKey(className(object));
      std::vector<double> xs;
      std::vector<double> ys;
      std::vector<double> heights;
      for (const auto & sample : observation_samples_) {
        if (sample.class_key != object_class) {
          continue;
        }
        if (distance2D(sample.position, object_position) > stability_association_radius_m_) {
          continue;
        }
        xs.push_back(sample.position.x);
        ys.push_back(sample.position.y);
        if (std::isfinite(sample.height)) {
          heights.push_back(sample.height);
        }
      }

      if (static_cast<int>(xs.size()) >= stability_min_observations_) {
        const double spatial_std = std::sqrt(variance(xs) + variance(ys));
        if (std::isfinite(spatial_std)) {
          spatial_stds.push_back(spatial_std);
          ++metrics.object_count;
        }
      }
      if (static_cast<int>(heights.size()) >= stability_min_observations_) {
        const double height_std = std::sqrt(variance(heights));
        if (std::isfinite(height_std)) {
          height_stds.push_back(height_std);
        }
      }
    }

    metrics.available = !spatial_stds.empty();
    metrics.mean_spatial_std_m = mean(spatial_stds);
    metrics.max_spatial_std_m = spatial_stds.empty() ?
      std::numeric_limits<double>::quiet_NaN() :
      *std::max_element(spatial_stds.begin(), spatial_stds.end());
    metrics.mean_height_std_m = mean(height_stds);
    return metrics;
  }

  double rmsePos() const
  {
    if (pose_sample_count_ == 0U) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    return std::sqrt(pose_error_sum_sq_ / static_cast<double>(pose_sample_count_));
  }

  double rmseYaw() const
  {
    if (pose_sample_count_ == 0U) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    return std::sqrt(yaw_error_sum_sq_ / static_cast<double>(pose_sample_count_));
  }

  double fusionSyncQtMean() const
  {
    if (fusion_sync_count_ == 0U) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    return fusion_sync_q_t_sum_ / static_cast<double>(fusion_sync_count_);
  }

  static double mean(const std::vector<double> & values)
  {
    if (values.empty()) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    const double sum = std::accumulate(values.begin(), values.end(), 0.0);
    return sum / static_cast<double>(values.size());
  }

  static double rmse(const std::vector<double> & values)
  {
    if (values.empty()) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    double sum_sq = 0.0;
    for (const auto value : values) {
      sum_sq += value * value;
    }
    return std::sqrt(sum_sq / static_cast<double>(values.size()));
  }

  static double variance(const std::vector<double> & values)
  {
    if (values.size() < 2U) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    const double avg = mean(values);
    double sum_sq = 0.0;
    for (const auto value : values) {
      const double diff = value - avg;
      sum_sq += diff * diff;
    }
    return sum_sq / static_cast<double>(values.size());
  }

  void publishMetrics()
  {
    maybeWarnMissingGroundTruth();

    const auto object_metrics = computeObjectMetrics();
    const auto stability_metrics = computeStabilityMetrics();
    const auto current = now();

    auto diagnostics = diagnostic_msgs::msg::DiagnosticArray();
    diagnostics.header.stamp = timeToMsg(current);

    auto status = diagnostic_msgs::msg::DiagnosticStatus();
    status.name = "monolidar_25d_eval/evaluation_node";
    status.hardware_id = "semantic_25d_evaluation";
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = latest_gt_objects_ || latest_gt_robot_ ?
      "metrics logging active with available ground truth" :
      "metrics logging active; waiting for ground truth topics";
    status.values.push_back(kv("semantic_objects_available", latest_objects_ ? "1" : "0"));
    status.values.push_back(kv("semantic_observations_available", observations_rate_.count > 0U ? "1" : "0"));
    status.values.push_back(kv("gt_objects_available", latest_gt_objects_ ? "1" : "0"));
    status.values.push_back(kv("gt_robot_available", latest_gt_robot_ ? "1" : "0"));
    status.values.push_back(kv("odom_available", latest_odom_ ? "1" : "0"));
    status.values.push_back(kv("semantic_object_count", formatInt(static_cast<std::int64_t>(object_metrics.est_count))));
    status.values.push_back(kv("gt_object_count", formatInt(static_cast<std::int64_t>(object_metrics.gt_count))));
    status.values.push_back(kv("persistent_static_count", formatInt(static_cast<std::int64_t>(object_metrics.persistent_static_count))));
    status.values.push_back(kv("dynamic_persistent_violation_count", formatInt(static_cast<std::int64_t>(object_metrics.dynamic_persistent_violation_count))));
    status.values.push_back(kv("tp", formatInt(static_cast<std::int64_t>(object_metrics.true_positive))));
    status.values.push_back(kv("fp", formatInt(static_cast<std::int64_t>(object_metrics.false_positive))));
    status.values.push_back(kv("fn", formatInt(static_cast<std::int64_t>(object_metrics.false_negative))));
    status.values.push_back(kv("precision", formatDouble(object_metrics.precision)));
    status.values.push_back(kv("recall", formatDouble(object_metrics.recall)));
    status.values.push_back(kv("f1", formatDouble(object_metrics.f1)));
    status.values.push_back(kv("mean_object_error_m", formatDouble(object_metrics.mean_object_error_m)));
    status.values.push_back(kv("mean_height_error_m", formatDouble(object_metrics.mean_height_error_m)));
    status.values.push_back(kv("pose_samples", formatInt(static_cast<std::int64_t>(pose_sample_count_))));
    status.values.push_back(kv("latest_pose_error_m", formatDouble(latest_pose_error_m_)));
    status.values.push_back(kv("latest_yaw_error_rad", formatDouble(latest_yaw_error_rad_)));
    status.values.push_back(kv("rmse_pos_m", formatDouble(rmsePos())));
    status.values.push_back(kv("rmse_yaw_rad", formatDouble(rmseYaw())));
    status.values.push_back(kv("mean_observation_spatial_std_m", formatDouble(stability_metrics.mean_spatial_std_m)));
    status.values.push_back(kv("semantic_objects_rate_hz", formatDouble(objects_rate_.rate(current))));
    status.values.push_back(kv("semantic_observations_rate_hz", formatDouble(observations_rate_.rate(current))));
    status.values.push_back(kv("semantic_objects_lag_s", formatDouble(latest_objects_lag_s_)));
    status.values.push_back(kv("fusion_sync_count", formatInt(static_cast<std::int64_t>(fusion_sync_count_))));
    status.values.push_back(kv("fusion_sync_q_t_latest", formatDouble(latest_fusion_sync_q_t_)));
    status.values.push_back(kv("fusion_sync_q_t_mean", formatDouble(fusionSyncQtMean())));
    status.values.push_back(kv("fusion_sync_q_t_min", formatDouble(fusion_sync_q_t_min_)));
    status.values.push_back(kv("fusion_sync_time_offset_s", formatDouble(latest_fusion_sync_time_offset_s_)));
    status.values.push_back(kv("artificial_detection_delay_s", formatDouble(latest_artificial_detection_delay_s_)));
    diagnostics.status.push_back(status);
    metrics_pub_->publish(diagnostics);

    writeCsvRow(object_metrics, stability_metrics, current);
  }

  void maybeWarnMissingGroundTruth()
  {
    if (missing_gt_warning_emitted_) {
      return;
    }
    const double wall_uptime_s = secondsBetween(rclcpp::Clock(RCL_STEADY_TIME).now(), steady_start_time_);
    if (wall_uptime_s < warn_missing_gt_after_s_) {
      return;
    }
    if (!latest_gt_objects_) {
      RCLCPP_WARN(
        get_logger(),
        "No ground-truth object messages received on %s. Object precision/recall, position, and height errors will be NaN until this evaluation-only input exists.",
        gt_objects_topic_.c_str());
    }
    if (!latest_gt_robot_) {
      RCLCPP_WARN(
        get_logger(),
        "No ground-truth robot odometry received on %s. Pose RMSE will be NaN until this evaluation-only input exists.",
        gt_robot_topic_.c_str());
    }
    missing_gt_warning_emitted_ = true;
  }

  void writeCsvRow(
    const ObjectMetrics & object_metrics,
    const StabilityMetrics & stability_metrics,
    const rclcpp::Time & current)
  {
    if (!csv_.is_open()) {
      return;
    }

    csv_ << formatDouble(static_cast<double>(current.nanoseconds()) * 1.0e-9) << ','
         << (latest_objects_ ? 1 : 0) << ','
         << (observations_rate_.count > 0U ? 1 : 0) << ','
         << (latest_gt_objects_ ? 1 : 0) << ','
         << (latest_gt_robot_ ? 1 : 0) << ','
         << (latest_odom_ ? 1 : 0) << ','
         << object_metrics.est_count << ','
         << object_metrics.gt_count << ','
         << observation_samples_.size() << ','
         << object_metrics.persistent_static_count << ','
         << object_metrics.dynamic_persistent_violation_count << ','
         << object_metrics.true_positive << ','
         << object_metrics.false_positive << ','
         << object_metrics.false_negative << ','
         << formatDouble(object_metrics.precision) << ','
         << formatDouble(object_metrics.recall) << ','
         << formatDouble(object_metrics.f1) << ','
         << formatDouble(object_metrics.mean_object_error_m) << ','
         << formatDouble(object_metrics.rmse_object_error_m) << ','
         << formatDouble(object_metrics.mean_height_error_m) << ','
         << formatDouble(object_metrics.rmse_height_error_m) << ','
         << pose_sample_count_ << ','
         << formatDouble(latest_pose_error_m_) << ','
         << formatDouble(latest_yaw_error_rad_) << ','
         << formatDouble(rmsePos()) << ','
         << formatDouble(rmseYaw()) << ','
         << stability_metrics.object_count << ','
         << stability_metrics.sample_count << ','
         << formatDouble(stability_metrics.mean_spatial_std_m) << ','
         << formatDouble(stability_metrics.max_spatial_std_m) << ','
         << formatDouble(stability_metrics.mean_height_std_m) << ','
         << formatDouble(objects_rate_.rate(current)) << ','
         << formatDouble(observations_rate_.rate(current)) << ','
         << formatDouble(odom_rate_.rate(current)) << ','
         << formatDouble(gt_objects_rate_.rate(current)) << ','
         << formatDouble(gt_robot_rate_.rate(current)) << ','
         << formatDouble(latest_objects_lag_s_) << ','
         << fusion_sync_count_ << ','
         << formatDouble(latest_fusion_sync_q_t_) << ','
         << formatDouble(fusionSyncQtMean()) << ','
         << formatDouble(fusion_sync_q_t_min_) << ','
         << formatDouble(latest_fusion_sync_time_offset_s_) << ','
         << formatDouble(latest_artificial_detection_delay_s_) << '\n';
    csv_.flush();
  }

  std::string semantic_objects_topic_;
  std::string semantic_observations_topic_;
  std::string odom_topic_;
  std::string gt_robot_topic_;
  std::string gt_objects_topic_;
  std::string metrics_topic_;
  std::string fusion_sync_debug_topic_;
  std::string output_csv_;
  double tau_gt_match_m_{0.75};
  double pose_pair_max_dt_s_{0.20};
  double publish_period_s_{1.0};
  double warn_missing_gt_after_s_{5.0};
  double stability_association_radius_m_{0.75};
  double stability_window_s_{30.0};
  int stability_min_observations_{3};
  int max_observation_samples_{2000};

  rclcpp::Subscription<monolidar_25d_msgs::msg::SemanticObjectArray>::SharedPtr semantic_objects_sub_;
  rclcpp::Subscription<monolidar_25d_msgs::msg::SemanticObservation>::SharedPtr semantic_observations_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr gt_robot_sub_;
  rclcpp::Subscription<monolidar_25d_msgs::msg::SemanticObjectArray>::SharedPtr gt_objects_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr fusion_sync_sub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr metrics_pub_;
  rclcpp::TimerBase::SharedPtr metrics_timer_;

  monolidar_25d_msgs::msg::SemanticObjectArray::SharedPtr latest_objects_;
  monolidar_25d_msgs::msg::SemanticObjectArray::SharedPtr latest_gt_objects_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;
  nav_msgs::msg::Odometry::SharedPtr latest_gt_robot_;
  std::deque<ObservationSample> observation_samples_;
  RateCounter objects_rate_;
  RateCounter observations_rate_;
  RateCounter odom_rate_;
  RateCounter gt_objects_rate_;
  RateCounter gt_robot_rate_;

  builtin_interfaces::msg::Time last_pose_odom_stamp_;
  std::uint64_t pose_sample_count_{0};
  double pose_error_sum_sq_{0.0};
  double yaw_error_sum_sq_{0.0};
  double latest_pose_error_m_{std::numeric_limits<double>::quiet_NaN()};
  double latest_yaw_error_rad_{std::numeric_limits<double>::quiet_NaN()};
  double latest_objects_lag_s_{std::numeric_limits<double>::quiet_NaN()};
  std::uint64_t fusion_sync_count_{0};
  double fusion_sync_q_t_sum_{0.0};
  double latest_fusion_sync_q_t_{std::numeric_limits<double>::quiet_NaN()};
  double fusion_sync_q_t_min_{std::numeric_limits<double>::infinity()};
  double latest_fusion_sync_time_offset_s_{std::numeric_limits<double>::quiet_NaN()};
  double latest_artificial_detection_delay_s_{std::numeric_limits<double>::quiet_NaN()};
  bool missing_gt_warning_emitted_{false};
  rclcpp::Time steady_start_time_{rclcpp::Clock(RCL_STEADY_TIME).now()};
  std::ofstream csv_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EvaluationNode>());
  rclcpp::shutdown();
  return 0;
}
