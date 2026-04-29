#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <queue>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/float64.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2/time.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace
{
constexpr double kPi = 3.14159265358979323846;

struct Point2
{
  double x{0.0};
  double y{0.0};
};

struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct TimedImuSample
{
  rclcpp::Time stamp;
  double gyro_z_base{0.0};
};

struct ImuSummary
{
  double mean_yaw_rate{0.0};
  int sample_count{0};
  bool weak{true};
  bool bias_ready{false};
  bool buffer_empty{true};
  double buffer_span_s{0.0};
};

struct HealthFlags
{
  bool scan_weak{true};
  bool pose_weak{true};
  bool imu_weak{true};
  bool bad_hessian{true};
  bool pose_fallback{true};
};

struct ScanTiming
{
  double time_increment_s{0.0};
  double scan_duration_s{0.0};
  rclcpp::Time start;
  rclcpp::Time reference;
  rclcpp::Time end;
  std::string source{"fallback"};
  bool fallback_used{true};
};

struct DeskewedScan
{
  std::vector<Point2> raw_points_base;
  std::vector<Point2> deskewed_points_base;
  std::vector<double> ranges;
  double valid_ratio{0.0};
  double max_abs_delta_yaw_rad{0.0};
  bool deskew_enabled{true};
};

struct ScanMatchResult
{
  Pose2 pose;
  double cost{std::numeric_limits<double>::quiet_NaN()};
  double hessian_condition{std::numeric_limits<double>::infinity()};
  int used_points{0};
  bool converged{false};
  bool bad_hessian{true};
  bool weak{true};
  std::string fallback_reason{"not_run"};
};

struct ImuInsertStatus
{
  bool accepted{true};
  bool out_of_order{false};
  bool duplicate_stamp{false};
  bool clock_reset{false};
};

struct KeyframeDecision
{
  bool update{false};
  bool bootstrap{false};
  std::string reason{"not_evaluated"};
};

double wrapAngle(double angle)
{
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

double clamp(double value, double lo, double hi)
{
  return std::max(lo, std::min(value, hi));
}

bool validRange(float range, float range_min, float range_max)
{
  return std::isfinite(range) && range >= range_min && range <= range_max;
}

std::string boolString(bool value)
{
  return value ? "true" : "false";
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

diagnostic_msgs::msg::KeyValue keyValue(const std::string & key, int value)
{
  return keyValue(key, std::to_string(value));
}

geometry_msgs::msg::Quaternion yawToQuaternion(double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  return tf2::toMsg(q);
}

tf2::Transform pose2ToTf(const Pose2 & pose)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, pose.yaw);
  return tf2::Transform(q, tf2::Vector3(pose.x, pose.y, 0.0));
}

class ImuBuffer
{
public:
  void configure(
    std::size_t capacity,
    std::size_t static_sample_count,
    double static_gyro_abs_threshold,
    double clock_reset_threshold_s)
  {
    capacity_ = std::max<std::size_t>(capacity, 10U);
    static_sample_count_ = std::max<std::size_t>(static_sample_count, 1U);
    static_gyro_abs_threshold_ = std::max(0.0, static_gyro_abs_threshold);
    clock_reset_threshold_s_ = std::max(0.0, clock_reset_threshold_s);
  }

  ImuInsertStatus addSample(const rclcpp::Time & stamp, double gyro_z_base)
  {
    ImuInsertStatus status;
    if (!std::isfinite(gyro_z_base)) {
      status.accepted = false;
      return status;
    }

    if (!samples_.empty() && stamp < samples_.back().stamp) {
      status.out_of_order = true;
      const double jump_back_s = (samples_.back().stamp - stamp).seconds();
      if (jump_back_s > clock_reset_threshold_s_) {
        clear();
        status.clock_reset = true;
      }
    }

    const auto lower = std::lower_bound(
      samples_.begin(),
      samples_.end(),
      stamp,
      [](const TimedImuSample & sample, const rclcpp::Time & t) {
        return sample.stamp < t;
      });

    if (lower != samples_.end() && lower->stamp == stamp) {
      lower->gyro_z_base = gyro_z_base;
      status.duplicate_stamp = true;
    } else {
      samples_.insert(lower, TimedImuSample{stamp, gyro_z_base});
    }

    while (samples_.size() > capacity_) {
      samples_.pop_front();
    }

    if (!status.duplicate_stamp && !bias_ready_ && std::abs(gyro_z_base) <= static_gyro_abs_threshold_) {
      static_samples_.push_back(gyro_z_base);
      if (static_samples_.size() >= static_sample_count_) {
        gyro_z_bias_ = median(static_samples_);
        bias_ready_ = true;
      }
    }

    return status;
  }

  ImuSummary meanYawRate(
    const rclcpp::Time & start,
    const rclcpp::Time & end,
    double fallback_yaw_rate,
    int min_samples) const
  {
    double sum = 0.0;
    int count = 0;
    const rclcpp::Time interval_start = start <= end ? start : end;
    const rclcpp::Time interval_end = end >= start ? end : start;
    for (const auto & sample : samples_) {
      if (sample.stamp < interval_start) {
        continue;
      }
      if (sample.stamp > interval_end) {
        break;
      }
      sum += sample.gyro_z_base;
      ++count;
    }

    ImuSummary summary;
    summary.sample_count = count;
    summary.bias_ready = bias_ready_;
    summary.buffer_empty = samples_.empty();
    if (samples_.size() >= 2U) {
      summary.buffer_span_s = (samples_.back().stamp - samples_.front().stamp).seconds();
    }
    if (count == 0) {
      summary.mean_yaw_rate = fallback_yaw_rate;
      summary.weak = true;
      return summary;
    }

    summary.mean_yaw_rate = sum / static_cast<double>(count);
    summary.weak = count < min_samples || !bias_ready_;
    return summary;
  }

  bool biasReady() const { return bias_ready_; }
  double gyroZBias() const { return gyro_z_bias_; }
  std::size_t size() const { return samples_.size(); }
  std::size_t staticSampleCount() const { return static_samples_.size(); }

private:
  void clear()
  {
    samples_.clear();
    static_samples_.clear();
    bias_ready_ = false;
    gyro_z_bias_ = 0.0;
  }

  static double median(std::vector<double> values)
  {
    if (values.empty()) {
      return 0.0;
    }
    const std::size_t mid = values.size() / 2U;
    std::nth_element(values.begin(), values.begin() + static_cast<long>(mid), values.end());
    double result = values[mid];
    if ((values.size() % 2U) == 0U) {
      const auto max_lower = std::max_element(values.begin(), values.begin() + static_cast<long>(mid));
      result = 0.5 * (result + *max_lower);
    }
    return result;
  }

  std::size_t capacity_{2000};
  std::size_t static_sample_count_{80};
  double static_gyro_abs_threshold_{0.05};
  double clock_reset_threshold_s_{1.0};
  bool bias_ready_{false};
  double gyro_z_bias_{0.0};
  std::deque<TimedImuSample> samples_;
  std::vector<double> static_samples_;
};

class OccupancyGrid2D
{
public:
  void configure(
    double resolution,
    double size_x_m,
    double size_y_m,
    double log_odds_occ,
    double log_odds_free,
    double log_odds_min,
    double log_odds_max,
    double occupied_log_odds_threshold,
    double distance_truncation_m)
  {
    resolution_ = std::max(0.02, resolution);
    size_x_m_ = std::max(1.0, size_x_m);
    size_y_m_ = std::max(1.0, size_y_m);
    width_ = static_cast<int>(std::ceil(size_x_m_ / resolution_));
    height_ = static_cast<int>(std::ceil(size_y_m_ / resolution_));
    origin_x_ = -0.5 * static_cast<double>(width_) * resolution_;
    origin_y_ = -0.5 * static_cast<double>(height_) * resolution_;
    log_odds_occ_ = log_odds_occ;
    log_odds_free_ = log_odds_free;
    log_odds_min_ = log_odds_min;
    log_odds_max_ = log_odds_max;
    occupied_log_odds_threshold_ = occupied_log_odds_threshold;
    distance_truncation_m_ = std::max(resolution_, distance_truncation_m);

    const std::size_t cell_count = static_cast<std::size_t>(width_ * height_);
    log_odds_.assign(cell_count, 0.0);
    update_counts_.assign(cell_count, 0U);
    distance_field_.assign(cell_count, static_cast<float>(distance_truncation_m_));
    occupied_cells_ = 0U;
    distance_field_ready_ = false;
  }

  bool hasDistanceField() const
  {
    return distance_field_ready_ && occupied_cells_ > 0U;
  }

  std::size_t occupiedCells() const { return occupied_cells_; }
  int width() const { return width_; }
  int height() const { return height_; }
  double resolution() const { return resolution_; }

  void updateFromScan(
    const Pose2 & pose_map_base,
    const std::vector<Point2> & points_base,
    int update_stride,
    double max_update_range_m)
  {
    update_stride = std::max(1, update_stride);

    int robot_ix = 0;
    int robot_iy = 0;
    if (!worldToCell(pose_map_base.x, pose_map_base.y, robot_ix, robot_iy)) {
      return;
    }

    const double c = std::cos(pose_map_base.yaw);
    const double s = std::sin(pose_map_base.yaw);
    int updated_endpoints = 0;

    for (std::size_t i = 0; i < points_base.size(); i += static_cast<std::size_t>(update_stride)) {
      const auto & p = points_base[i];
      const double range = std::hypot(p.x, p.y);
      if (!std::isfinite(range) || range <= resolution_ || range > max_update_range_m) {
        continue;
      }

      const double wx = pose_map_base.x + c * p.x - s * p.y;
      const double wy = pose_map_base.y + s * p.x + c * p.y;
      double ray_end_x = wx;
      double ray_end_y = wy;
      const bool endpoint_inside = clipSegmentToMap(
        pose_map_base.x, pose_map_base.y, wx, wy, ray_end_x, ray_end_y);
      if (!endpoint_inside && !std::isfinite(ray_end_x)) {
        continue;
      }

      int end_ix = 0;
      int end_iy = 0;
      if (!worldToCellClamped(ray_end_x, ray_end_y, end_ix, end_iy)) {
        continue;
      }

      std::vector<std::pair<int, int>> ray_cells;
      bresenham(robot_ix, robot_iy, end_ix, end_iy, ray_cells);
      if (ray_cells.size() > 1U) {
        for (std::size_t cidx = 0; cidx + 1U < ray_cells.size(); ++cidx) {
          addLogOdds(ray_cells[cidx].first, ray_cells[cidx].second, log_odds_free_);
        }
      }
      if (endpoint_inside) {
        addLogOdds(end_ix, end_iy, log_odds_occ_);
      }
      ++updated_endpoints;
    }

    if (updated_endpoints > 0) {
      rebuildDistanceField();
    }
  }

  nav_msgs::msg::OccupancyGrid toMessage(
    const builtin_interfaces::msg::Time & stamp,
    const std::string & frame_id) const
  {
    nav_msgs::msg::OccupancyGrid msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id;
    msg.info.resolution = static_cast<float>(resolution_);
    msg.info.width = static_cast<std::uint32_t>(width_);
    msg.info.height = static_cast<std::uint32_t>(height_);
    msg.info.origin.position.x = origin_x_;
    msg.info.origin.position.y = origin_y_;
    msg.info.origin.position.z = 0.0;
    msg.info.origin.orientation.w = 1.0;
    msg.data.resize(static_cast<std::size_t>(width_ * height_), -1);

    for (std::size_t i = 0; i < log_odds_.size(); ++i) {
      if (update_counts_[i] == 0U) {
        msg.data[i] = -1;
        continue;
      }
      const double odds = std::exp(log_odds_[i]);
      const double probability = odds / (1.0 + odds);
      msg.data[i] = static_cast<int8_t>(clamp(std::round(probability * 100.0), 0.0, 100.0));
    }

    return msg;
  }

  bool sampleDistanceAndGradient(
    double wx,
    double wy,
    double & distance,
    double & grad_x,
    double & grad_y) const
  {
    int ix = 0;
    int iy = 0;
    if (!worldToCell(wx, wy, ix, iy) || ix <= 0 || iy <= 0 || ix >= width_ - 1 || iy >= height_ - 1) {
      return false;
    }

    distance = static_cast<double>(distance_field_[index(ix, iy)]);
    grad_x =
      (static_cast<double>(distance_field_[index(ix + 1, iy)]) -
      static_cast<double>(distance_field_[index(ix - 1, iy)])) /
      (2.0 * resolution_);
    grad_y =
      (static_cast<double>(distance_field_[index(ix, iy + 1)]) -
      static_cast<double>(distance_field_[index(ix, iy - 1)])) /
      (2.0 * resolution_);
    return true;
  }

private:
  bool worldToCell(double wx, double wy, int & ix, int & iy) const
  {
    ix = static_cast<int>(std::floor((wx - origin_x_) / resolution_));
    iy = static_cast<int>(std::floor((wy - origin_y_) / resolution_));
    return inBounds(ix, iy);
  }

  bool worldToCellClamped(double wx, double wy, int & ix, int & iy) const
  {
    const double max_x = origin_x_ + static_cast<double>(width_) * resolution_;
    const double max_y = origin_y_ + static_cast<double>(height_) * resolution_;
    const double epsilon = 1.0e-9;
    const double clamped_x = clamp(wx, origin_x_, max_x - epsilon);
    const double clamped_y = clamp(wy, origin_y_, max_y - epsilon);
    ix = static_cast<int>(std::floor((clamped_x - origin_x_) / resolution_));
    iy = static_cast<int>(std::floor((clamped_y - origin_y_) / resolution_));
    return inBounds(ix, iy);
  }

  bool inBounds(int ix, int iy) const
  {
    return ix >= 0 && iy >= 0 && ix < width_ && iy < height_;
  }

  int index(int ix, int iy) const
  {
    return iy * width_ + ix;
  }

  void addLogOdds(int ix, int iy, double delta)
  {
    if (!inBounds(ix, iy)) {
      return;
    }
    const int idx = index(ix, iy);
    log_odds_[static_cast<std::size_t>(idx)] =
      clamp(log_odds_[static_cast<std::size_t>(idx)] + delta, log_odds_min_, log_odds_max_);
    if (update_counts_[static_cast<std::size_t>(idx)] < std::numeric_limits<std::uint16_t>::max()) {
      ++update_counts_[static_cast<std::size_t>(idx)];
    }
  }

  bool clipSegmentToMap(
    double x0,
    double y0,
    double x1,
    double y1,
    double & clipped_x1,
    double & clipped_y1) const
  {
    clipped_x1 = std::numeric_limits<double>::quiet_NaN();
    clipped_y1 = std::numeric_limits<double>::quiet_NaN();
    if (!std::isfinite(x0) || !std::isfinite(y0) || !std::isfinite(x1) || !std::isfinite(y1)) {
      return false;
    }

    const double min_x = origin_x_;
    const double min_y = origin_y_;
    const double max_x = origin_x_ + static_cast<double>(width_) * resolution_;
    const double max_y = origin_y_ + static_cast<double>(height_) * resolution_;
    const bool endpoint_inside = x1 >= min_x && x1 < max_x && y1 >= min_y && y1 < max_y;
    if (endpoint_inside) {
      clipped_x1 = x1;
      clipped_y1 = y1;
      return true;
    }

    const double dx = x1 - x0;
    const double dy = y1 - y0;
    double t0 = 0.0;
    double t1 = 1.0;
    const auto clip = [&](double p, double q) {
      if (std::abs(p) < 1.0e-12) {
        return q >= 0.0;
      }
      const double r = q / p;
      if (p < 0.0) {
        if (r > t1) {
          return false;
        }
        if (r > t0) {
          t0 = r;
        }
      } else {
        if (r < t0) {
          return false;
        }
        if (r < t1) {
          t1 = r;
        }
      }
      return true;
    };

    if (!clip(-dx, x0 - min_x) || !clip(dx, max_x - x0) ||
      !clip(-dy, y0 - min_y) || !clip(dy, max_y - y0))
    {
      return false;
    }

    const double t = clamp(t1, 0.0, 1.0);
    clipped_x1 = x0 + t * dx;
    clipped_y1 = y0 + t * dy;
    return false;
  }

  void bresenham(
    int x0,
    int y0,
    int x1,
    int y1,
    std::vector<std::pair<int, int>> & cells) const
  {
    cells.clear();
    const int dx = std::abs(x1 - x0);
    const int sx = x0 < x1 ? 1 : -1;
    const int dy = -std::abs(y1 - y0);
    const int sy = y0 < y1 ? 1 : -1;
    int error = dx + dy;
    int x = x0;
    int y = y0;

    while (true) {
      cells.emplace_back(x, y);
      if (x == x1 && y == y1) {
        break;
      }
      const int e2 = 2 * error;
      if (e2 >= dy) {
        error += dy;
        x += sx;
      }
      if (e2 <= dx) {
        error += dx;
        y += sy;
      }
    }
  }

  void rebuildDistanceField()
  {
    const float truncation = static_cast<float>(distance_truncation_m_);
    distance_field_.assign(static_cast<std::size_t>(width_ * height_), truncation);
    occupied_cells_ = 0U;

    struct QueueCell
    {
      double distance;
      int ix;
      int iy;
      bool operator>(const QueueCell & other) const
      {
        return distance > other.distance;
      }
    };

    std::priority_queue<QueueCell, std::vector<QueueCell>, std::greater<QueueCell>> queue;

    for (int iy = 0; iy < height_; ++iy) {
      for (int ix = 0; ix < width_; ++ix) {
        const int idx = index(ix, iy);
        if (log_odds_[static_cast<std::size_t>(idx)] >= occupied_log_odds_threshold_) {
          distance_field_[static_cast<std::size_t>(idx)] = 0.0F;
          queue.push(QueueCell{0.0, ix, iy});
          ++occupied_cells_;
        }
      }
    }

    if (occupied_cells_ == 0U) {
      distance_field_ready_ = false;
      return;
    }

    static constexpr std::array<std::pair<int, int>, 8> kNeighbors{{
      {-1, 0}, {1, 0}, {0, -1}, {0, 1},
      {-1, -1}, {-1, 1}, {1, -1}, {1, 1}}};

    while (!queue.empty()) {
      const auto current = queue.top();
      queue.pop();
      const int current_idx = index(current.ix, current.iy);
      if (current.distance > static_cast<double>(distance_field_[static_cast<std::size_t>(current_idx)]) + 1.0e-9) {
        continue;
      }

      for (const auto & neighbor : kNeighbors) {
        const int nx = current.ix + neighbor.first;
        const int ny = current.iy + neighbor.second;
        if (nx < 0 || ny < 0 || nx >= width_ || ny >= height_) {
          continue;
        }
        const double step =
          (neighbor.first == 0 || neighbor.second == 0) ? resolution_ : resolution_ * std::sqrt(2.0);
        const double next_distance = current.distance + step;
        if (next_distance > distance_truncation_m_) {
          continue;
        }
        const int next_idx = index(nx, ny);
        if (next_distance < static_cast<double>(distance_field_[static_cast<std::size_t>(next_idx)])) {
          distance_field_[static_cast<std::size_t>(next_idx)] = static_cast<float>(next_distance);
          queue.push(QueueCell{next_distance, nx, ny});
        }
      }
    }

    distance_field_ready_ = true;
  }

  double resolution_{0.10};
  double size_x_m_{20.0};
  double size_y_m_{20.0};
  double origin_x_{-10.0};
  double origin_y_{-10.0};
  double log_odds_occ_{0.85};
  double log_odds_free_{-0.40};
  double log_odds_min_{-4.0};
  double log_odds_max_{4.0};
  double occupied_log_odds_threshold_{0.6};
  double distance_truncation_m_{1.5};
  int width_{200};
  int height_{200};
  std::size_t occupied_cells_{0U};
  bool distance_field_ready_{false};
  std::vector<double> log_odds_;
  std::vector<std::uint16_t> update_counts_;
  std::vector<float> distance_field_;
};

bool solve3x3(
  std::array<std::array<double, 3>, 3> a,
  std::array<double, 3> b,
  std::array<double, 3> & x)
{
  for (int col = 0; col < 3; ++col) {
    int pivot = col;
    double pivot_abs = std::abs(a[col][col]);
    for (int row = col + 1; row < 3; ++row) {
      const double candidate = std::abs(a[row][col]);
      if (candidate > pivot_abs) {
        pivot_abs = candidate;
        pivot = row;
      }
    }
    if (pivot_abs < 1.0e-12) {
      return false;
    }
    if (pivot != col) {
      std::swap(a[pivot], a[col]);
      std::swap(b[pivot], b[col]);
    }
    for (int row = col + 1; row < 3; ++row) {
      const double factor = a[row][col] / a[col][col];
      for (int k = col; k < 3; ++k) {
        a[row][k] -= factor * a[col][k];
      }
      b[row] -= factor * b[col];
    }
  }

  for (int row = 2; row >= 0; --row) {
    double rhs = b[row];
    for (int col = row + 1; col < 3; ++col) {
      rhs -= a[row][col] * x[col];
    }
    if (std::abs(a[row][row]) < 1.0e-12) {
      return false;
    }
    x[row] = rhs / a[row][row];
  }

  return true;
}

std::array<double, 3> symmetricEigenvalues(std::array<std::array<double, 3>, 3> a)
{
  for (int iter = 0; iter < 32; ++iter) {
    int p = 0;
    int q = 1;
    double max_offdiag = std::abs(a[0][1]);
    if (std::abs(a[0][2]) > max_offdiag) {
      p = 0;
      q = 2;
      max_offdiag = std::abs(a[0][2]);
    }
    if (std::abs(a[1][2]) > max_offdiag) {
      p = 1;
      q = 2;
      max_offdiag = std::abs(a[1][2]);
    }
    if (max_offdiag < 1.0e-9) {
      break;
    }

    const double app = a[p][p];
    const double aqq = a[q][q];
    const double apq = a[p][q];
    const double phi = 0.5 * std::atan2(2.0 * apq, aqq - app);
    const double c = std::cos(phi);
    const double s = std::sin(phi);

    for (int k = 0; k < 3; ++k) {
      const double akp = a[k][p];
      const double akq = a[k][q];
      a[k][p] = c * akp - s * akq;
      a[k][q] = s * akp + c * akq;
    }
    for (int k = 0; k < 3; ++k) {
      const double apk = a[p][k];
      const double aqk = a[q][k];
      a[p][k] = c * apk - s * aqk;
      a[q][k] = s * apk + c * aqk;
    }
    a[p][q] = 0.0;
    a[q][p] = 0.0;
  }

  return {a[0][0], a[1][1], a[2][2]};
}

double conditionNumber(const std::array<std::array<double, 3>, 3> & hessian)
{
  const auto eig = symmetricEigenvalues(hessian);
  double min_abs = std::numeric_limits<double>::infinity();
  double max_abs = 0.0;
  for (const double value : eig) {
    const double a = std::abs(value);
    min_abs = std::min(min_abs, a);
    max_abs = std::max(max_abs, a);
  }
  if (min_abs < 1.0e-9) {
    return std::numeric_limits<double>::infinity();
  }
  return max_abs / min_abs;
}

double huberWeight(double residual, double delta)
{
  const double abs_r = std::abs(residual);
  if (abs_r <= delta || abs_r < 1.0e-12) {
    return 1.0;
  }
  return delta / abs_r;
}

double huberLoss(double residual, double delta)
{
  const double abs_r = std::abs(residual);
  if (abs_r <= delta) {
    return 0.5 * residual * residual;
  }
  return delta * (abs_r - 0.5 * delta);
}
}  // namespace

class LidarImuSlamNode : public rclcpp::Node
{
public:
  LidarImuSlamNode()
  : Node("lidar_imu_slam_node"),
    tf_buffer_(std::make_unique<tf2_ros::Buffer>(get_clock())),
    tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_)),
    tf_broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(*this))
  {
    declareParameters();
    loadParameters();

    imu_buffer_.configure(
      static_cast<std::size_t>(imu_buffer_capacity_),
      static_cast<std::size_t>(gyro_bias_static_sample_count_),
      gyro_bias_static_abs_threshold_radps_,
      imu_clock_reset_threshold_s_);
    occupancy_.configure(
      map_resolution_m_,
      map_size_x_m_,
      map_size_y_m_,
      log_odds_occ_,
      log_odds_free_,
      log_odds_min_,
      log_odds_max_,
      occupied_log_odds_threshold_,
      distance_truncation_m_);

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&LidarImuSlamNode::onImu, this, std::placeholders::_1));
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&LidarImuSlamNode::onScan, this, std::placeholders::_1));

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 20);
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      map_topic_,
      rclcpp::QoS(1).reliable().transient_local());
    raw_scan_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(raw_scan_topic_, 5);
    deskewed_scan_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(deskewed_scan_topic_, 5);
    imu_yaw_prior_pub_ = create_publisher<std_msgs::msg::Float64>(imu_yaw_prior_topic_, 10);
    scan_cost_pub_ = create_publisher<std_msgs::msg::Float64>(scan_matching_cost_topic_, 10);
    hessian_condition_pub_ = create_publisher<std_msgs::msg::Float64>(hessian_condition_topic_, 10);
    diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(diagnostics_topic_, 10);

    pose_current_.x = initial_x_m_;
    pose_current_.y = initial_y_m_;
    pose_current_.yaw = initial_yaw_rad_;
    pose_previous_ = pose_current_;

    RCLCPP_INFO(
      get_logger(),
      "LiDAR-IMU SLAM skeleton started. scan=%s imu=%s odom=%s map=%s frame=%s -> %s deskew=%s",
      scan_topic_.c_str(),
      imu_topic_.c_str(),
      odom_topic_.c_str(),
      map_topic_.c_str(),
      map_frame_id_.c_str(),
      odom_frame_id_.c_str(),
      boolString(enable_deskew_).c_str());
  }

private:
  void declareParameters()
  {
    declare_parameter<std::string>("scan_topic", "/scan");
    declare_parameter<std::string>("imu_topic", "/imu/data");
    declare_parameter<std::string>("odom_topic", "/odom");
    declare_parameter<std::string>("map_topic", "/map");
    declare_parameter<std::string>("raw_scan_topic", "/debug/raw_scan_points");
    declare_parameter<std::string>("deskewed_scan_topic", "/debug/deskewed_scan");
    declare_parameter<std::string>("imu_yaw_prior_topic", "/debug/imu_yaw_prior");
    declare_parameter<std::string>("scan_matching_cost_topic", "/debug/scan_matching_cost");
    declare_parameter<std::string>("hessian_condition_topic", "/debug/hessian_condition");
    declare_parameter<std::string>("diagnostics_topic", "/diagnostics");

    declare_parameter<std::string>("map_frame_id", "map");
    declare_parameter<std::string>("odom_frame_id", "odom");
    declare_parameter<std::string>("base_frame_id", "base_link");
    declare_parameter<std::string>("tracking_frame_id", "base_footprint");
    declare_parameter<bool>("publish_map_to_odom_tf", true);
    declare_parameter<bool>("publish_odom_to_base_tf", true);
    declare_parameter<double>("tf_timeout_s", 0.05);

    declare_parameter<double>("initial_x_m", 0.0);
    declare_parameter<double>("initial_y_m", 0.0);
    declare_parameter<double>("initial_yaw_rad", 0.0);
    declare_parameter<double>("prediction_translation_eta", 0.6);

    declare_parameter<int>("imu_buffer_capacity", 2000);
    declare_parameter<int>("gyro_bias_static_sample_count", 80);
    declare_parameter<double>("gyro_bias_static_abs_threshold_radps", 0.05);
    declare_parameter<double>("imu_clock_reset_threshold_s", 1.0);
    declare_parameter<int>("min_imu_samples_per_scan", 2);
    declare_parameter<double>("scan_time_fallback_s", 0.10);
    declare_parameter<bool>("enable_deskew", true);
    declare_parameter<std::string>("deskew_mode", "auto");

    declare_parameter<double>("map_resolution_m", 0.08);
    declare_parameter<double>("map_size_x_m", 12.0);
    declare_parameter<double>("map_size_y_m", 12.0);
    declare_parameter<double>("log_odds_occ", 0.85);
    declare_parameter<double>("log_odds_free", -0.40);
    declare_parameter<double>("log_odds_min", -4.0);
    declare_parameter<double>("log_odds_max", 4.0);
    declare_parameter<double>("occupied_log_odds_threshold", 0.6);
    declare_parameter<double>("distance_truncation_m", 1.5);
    declare_parameter<int>("occupancy_update_stride", 2);
    declare_parameter<double>("max_occupancy_update_range_m", 8.0);
    declare_parameter<double>("keyframe_translation_m", 0.20);
    declare_parameter<double>("keyframe_yaw_rad", 0.17);
    declare_parameter<int>("keyframe_min_valid_points", 30);

    declare_parameter<int>("scan_match_stride", 4);
    declare_parameter<int>("scan_match_max_iterations", 4);
    declare_parameter<int>("scan_match_min_points", 25);
    declare_parameter<double>("scan_match_huber_delta_m", 0.20);
    declare_parameter<double>("scan_match_prior_weight_xy", 4.0);
    declare_parameter<double>("scan_match_prior_weight_yaw", 8.0);
    declare_parameter<double>("max_hessian_condition", 1.0e6);
    declare_parameter<double>("max_scan_match_step_xy_m", 0.10);
    declare_parameter<double>("max_scan_match_step_yaw_rad", 0.08);
    declare_parameter<double>("min_valid_beam_ratio", 0.20);
    declare_parameter<double>("min_range_override_m", 0.0);
    declare_parameter<double>("max_range_override_m", 0.0);
  }

  void loadParameters()
  {
    scan_topic_ = get_parameter("scan_topic").as_string();
    imu_topic_ = get_parameter("imu_topic").as_string();
    odom_topic_ = get_parameter("odom_topic").as_string();
    map_topic_ = get_parameter("map_topic").as_string();
    raw_scan_topic_ = get_parameter("raw_scan_topic").as_string();
    deskewed_scan_topic_ = get_parameter("deskewed_scan_topic").as_string();
    imu_yaw_prior_topic_ = get_parameter("imu_yaw_prior_topic").as_string();
    scan_matching_cost_topic_ = get_parameter("scan_matching_cost_topic").as_string();
    hessian_condition_topic_ = get_parameter("hessian_condition_topic").as_string();
    diagnostics_topic_ = get_parameter("diagnostics_topic").as_string();

    map_frame_id_ = get_parameter("map_frame_id").as_string();
    odom_frame_id_ = get_parameter("odom_frame_id").as_string();
    base_frame_id_ = get_parameter("base_frame_id").as_string();
    tracking_frame_id_ = get_parameter("tracking_frame_id").as_string();
    publish_map_to_odom_tf_ = get_parameter("publish_map_to_odom_tf").as_bool();
    publish_odom_to_base_tf_ = get_parameter("publish_odom_to_base_tf").as_bool();
    tf_timeout_s_ = get_parameter("tf_timeout_s").as_double();

    initial_x_m_ = get_parameter("initial_x_m").as_double();
    initial_y_m_ = get_parameter("initial_y_m").as_double();
    initial_yaw_rad_ = get_parameter("initial_yaw_rad").as_double();
    prediction_translation_eta_ = get_parameter("prediction_translation_eta").as_double();

    imu_buffer_capacity_ = get_parameter("imu_buffer_capacity").as_int();
    gyro_bias_static_sample_count_ = get_parameter("gyro_bias_static_sample_count").as_int();
    gyro_bias_static_abs_threshold_radps_ =
      get_parameter("gyro_bias_static_abs_threshold_radps").as_double();
    imu_clock_reset_threshold_s_ = get_parameter("imu_clock_reset_threshold_s").as_double();
    min_imu_samples_per_scan_ = get_parameter("min_imu_samples_per_scan").as_int();
    scan_time_fallback_s_ = get_parameter("scan_time_fallback_s").as_double();
    enable_deskew_ = get_parameter("enable_deskew").as_bool();
    const std::string deskew_mode = get_parameter("deskew_mode").as_string();
    if (deskew_mode == "none") {
      enable_deskew_ = false;
    } else if (deskew_mode == "yaw_only_imu" || deskew_mode == "yaw_only" || deskew_mode == "imu") {
      enable_deskew_ = true;
    } else if (deskew_mode != "auto") {
      RCLCPP_WARN(
        get_logger(), "Unsupported deskew_mode='%s'; using enable_deskew=%s",
        deskew_mode.c_str(), boolString(enable_deskew_).c_str());
    }

    map_resolution_m_ = get_parameter("map_resolution_m").as_double();
    map_size_x_m_ = get_parameter("map_size_x_m").as_double();
    map_size_y_m_ = get_parameter("map_size_y_m").as_double();
    log_odds_occ_ = get_parameter("log_odds_occ").as_double();
    log_odds_free_ = get_parameter("log_odds_free").as_double();
    log_odds_min_ = get_parameter("log_odds_min").as_double();
    log_odds_max_ = get_parameter("log_odds_max").as_double();
    occupied_log_odds_threshold_ = get_parameter("occupied_log_odds_threshold").as_double();
    distance_truncation_m_ = get_parameter("distance_truncation_m").as_double();
    occupancy_update_stride_ = static_cast<int>(get_parameter("occupancy_update_stride").as_int());
    max_occupancy_update_range_m_ = get_parameter("max_occupancy_update_range_m").as_double();
    keyframe_translation_m_ = get_parameter("keyframe_translation_m").as_double();
    keyframe_yaw_rad_ = get_parameter("keyframe_yaw_rad").as_double();
    keyframe_min_valid_points_ = static_cast<int>(get_parameter("keyframe_min_valid_points").as_int());

    scan_match_stride_ = static_cast<int>(get_parameter("scan_match_stride").as_int());
    scan_match_max_iterations_ =
      static_cast<int>(get_parameter("scan_match_max_iterations").as_int());
    scan_match_min_points_ = static_cast<int>(get_parameter("scan_match_min_points").as_int());
    scan_match_huber_delta_m_ = get_parameter("scan_match_huber_delta_m").as_double();
    scan_match_prior_weight_xy_ = get_parameter("scan_match_prior_weight_xy").as_double();
    scan_match_prior_weight_yaw_ = get_parameter("scan_match_prior_weight_yaw").as_double();
    max_hessian_condition_ = get_parameter("max_hessian_condition").as_double();
    max_scan_match_step_xy_m_ = get_parameter("max_scan_match_step_xy_m").as_double();
    max_scan_match_step_yaw_rad_ = get_parameter("max_scan_match_step_yaw_rad").as_double();
    min_valid_beam_ratio_ = get_parameter("min_valid_beam_ratio").as_double();
    min_range_override_m_ = get_parameter("min_range_override_m").as_double();
    max_range_override_m_ = get_parameter("max_range_override_m").as_double();

    prediction_translation_eta_ = clamp(prediction_translation_eta_, 0.0, 1.5);
    min_imu_samples_per_scan_ = std::max(1, min_imu_samples_per_scan_);
    imu_clock_reset_threshold_s_ = std::max(0.0, imu_clock_reset_threshold_s_);
    scan_time_fallback_s_ = std::max(1.0e-3, scan_time_fallback_s_);
    occupancy_update_stride_ = std::max(1, occupancy_update_stride_);
    keyframe_min_valid_points_ = std::max(1, keyframe_min_valid_points_);
    scan_match_stride_ = std::max(1, scan_match_stride_);
    scan_match_max_iterations_ = std::max(1, scan_match_max_iterations_);
    scan_match_min_points_ = std::max(3, scan_match_min_points_);
    min_valid_beam_ratio_ = clamp(min_valid_beam_ratio_, 0.0, 1.0);
  }

  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    bool transformed = false;
    const double gyro_z_base = transformGyroZToBase(*msg, transformed);
    (void)transformed;
    last_imu_insert_status_ = imu_buffer_.addSample(rclcpp::Time(msg->header.stamp), gyro_z_base);
    if (last_imu_insert_status_.clock_reset) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        3000,
        "IMU timestamp jumped backward by more than %.3f s; cleared yaw-rate buffer",
        imu_clock_reset_threshold_s_);
    }
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr scan)
  {
    if (scan->ranges.empty()) {
      return;
    }

    const auto timing = computeScanTiming(*scan);
    const auto imu_summary = imu_buffer_.meanYawRate(
      timing.start,
      timing.end,
      last_mean_yaw_rate_radps_,
      min_imu_samples_per_scan_);
    last_mean_yaw_rate_radps_ = imu_summary.mean_yaw_rate;

    const double corrected_yaw_rate = imu_summary.mean_yaw_rate - imu_buffer_.gyroZBias();
    publishFloat(imu_yaw_prior_pub_, corrected_yaw_rate);

    bool scan_transform_ok = true;
    const tf2::Transform base_from_laser = lookupBaseFromLaser(*scan, scan_transform_ok);
    auto deskewed = deskewScan(*scan, timing, corrected_yaw_rate, base_from_laser);

    HealthFlags health;
    health.imu_weak = imu_summary.weak;
    health.scan_weak = !scan_transform_ok || deskewed.valid_ratio < min_valid_beam_ratio_;

    publishPointCloud(raw_scan_pub_, scan->header.stamp, base_frame_id_, deskewed.raw_points_base);
    publishPointCloud(
      deskewed_scan_pub_, scan->header.stamp, base_frame_id_, deskewed.deskewed_points_base);

    const Pose2 prediction = predictPose(timing.reference, corrected_yaw_rate);
    ScanMatchResult match;
    if (occupancy_.hasDistanceField() && !health.scan_weak) {
      match = scanMatch(prediction, deskewed.deskewed_points_base);
    } else {
      match.pose = prediction;
      match.weak = true;
      match.bad_hessian = !occupancy_.hasDistanceField();
      match.cost = std::numeric_limits<double>::quiet_NaN();
      match.hessian_condition = std::numeric_limits<double>::infinity();
      match.fallback_reason = health.scan_weak ? "weak_scan" : "map_uninitialized";
    }

    health.bad_hessian = match.bad_hessian;
    health.pose_weak = match.weak;

    Pose2 accepted_pose = prediction;
    if (!match.weak) {
      accepted_pose = match.pose;
    }
    health.pose_fallback = match.weak;

    const KeyframeDecision keyframe_decision =
      decideKeyframe(accepted_pose, health, deskewed);
    if (keyframe_decision.update) {
      occupancy_.updateFromScan(
        accepted_pose,
        deskewed.deskewed_points_base,
        occupancy_update_stride_,
        max_occupancy_update_range_m_);
      last_keyframe_pose_ = accepted_pose;
      have_keyframe_ = true;
    }

    updatePoseState(accepted_pose, timing.reference);

    publishOdom(scan->header.stamp, accepted_pose, health, match);
    if (publish_map_to_odom_tf_) {
      publishMapToOdomTf(scan->header.stamp);
    }
    if (publish_odom_to_base_tf_) {
      publishOdomToBaseTf(scan->header.stamp, accepted_pose);
    }
    publishMap(scan->header.stamp);
    publishFloat(scan_cost_pub_, match.cost);
    publishFloat(hessian_condition_pub_, match.hessian_condition);
    publishDiagnostics(
      scan->header.stamp, health, match, deskewed, imu_summary, timing, keyframe_decision);
  }

  ScanTiming computeScanTiming(const sensor_msgs::msg::LaserScan & scan) const
  {
    ScanTiming timing;
    timing.start = rclcpp::Time(scan.header.stamp);
    const std::size_t n = scan.ranges.size();
    const double beam_span = static_cast<double>(std::max<std::size_t>(n > 1U ? n - 1U : 1U, 1U));
    const bool valid_time_increment =
      std::isfinite(scan.time_increment) && scan.time_increment > 0.0F;
    const bool valid_scan_time = std::isfinite(scan.scan_time) && scan.scan_time > 0.0F;

    if (valid_time_increment) {
      timing.time_increment_s = static_cast<double>(scan.time_increment);
      timing.scan_duration_s = timing.time_increment_s * beam_span;
      timing.source = "time_increment";
      timing.fallback_used = false;
    } else if (valid_scan_time) {
      timing.scan_duration_s = static_cast<double>(scan.scan_time);
      timing.time_increment_s = timing.scan_duration_s / beam_span;
      timing.source = "scan_time";
      timing.fallback_used = false;
    } else {
      timing.scan_duration_s = scan_time_fallback_s_;
      timing.time_increment_s = timing.scan_duration_s / beam_span;
      timing.source = "fallback";
      timing.fallback_used = true;
    }

    if (!std::isfinite(timing.scan_duration_s) || timing.scan_duration_s <= 0.0 ||
      !std::isfinite(timing.time_increment_s) || timing.time_increment_s <= 0.0)
    {
      timing.scan_duration_s = scan_time_fallback_s_;
      timing.time_increment_s = timing.scan_duration_s / beam_span;
      timing.source = "fallback_invalid";
      timing.fallback_used = true;
    }

    timing.reference = timing.start + rclcpp::Duration::from_seconds(0.5 * timing.scan_duration_s);
    timing.end = timing.start + rclcpp::Duration::from_seconds(timing.scan_duration_s);
    return timing;
  }

  double transformGyroZToBase(const sensor_msgs::msg::Imu & msg, bool & transformed)
  {
    transformed = false;
    if (msg.header.frame_id.empty() || msg.header.frame_id == base_frame_id_) {
      return msg.angular_velocity.z;
    }

    geometry_msgs::msg::Vector3Stamped gyro_in;
    gyro_in.header = msg.header;
    gyro_in.vector = msg.angular_velocity;
    try {
      const auto tf_base_from_imu = tf_buffer_->lookupTransform(
        base_frame_id_,
        msg.header.frame_id,
        tf2::TimePointZero,
        tf2::durationFromSec(tf_timeout_s_));
      geometry_msgs::msg::Vector3Stamped gyro_base;
      tf2::doTransform(gyro_in, gyro_base, tf_base_from_imu);
      transformed = true;
      return gyro_base.vector.z;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        3000,
        "Cannot transform gyro %s -> %s, using raw IMU z: %s",
        msg.header.frame_id.c_str(),
        base_frame_id_.c_str(),
        ex.what());
      return msg.angular_velocity.z;
    }
  }

  tf2::Transform lookupBaseFromLaser(
    const sensor_msgs::msg::LaserScan & scan,
    bool & transform_ok)
  {
    transform_ok = true;
    if (scan.header.frame_id.empty() || scan.header.frame_id == base_frame_id_) {
      return tf2::Transform::getIdentity();
    }

    try {
      const auto tf_msg = tf_buffer_->lookupTransform(
        base_frame_id_,
        scan.header.frame_id,
        tf2::TimePointZero,
        tf2::durationFromSec(tf_timeout_s_));
      tf2::Transform transform;
      tf2::fromMsg(tf_msg.transform, transform);
      return transform;
    } catch (const tf2::TransformException & ex) {
      transform_ok = false;
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        3000,
        "Cannot transform scan %s -> %s, using identity fallback: %s",
        scan.header.frame_id.c_str(),
        base_frame_id_.c_str(),
        ex.what());
      return tf2::Transform::getIdentity();
    }
  }

  DeskewedScan deskewScan(
    const sensor_msgs::msg::LaserScan & scan,
    const ScanTiming & timing,
    double corrected_yaw_rate,
    const tf2::Transform & base_from_laser) const
  {
    DeskewedScan result;
    result.raw_points_base.reserve(scan.ranges.size());
    result.deskewed_points_base.reserve(scan.ranges.size());
    result.ranges.reserve(scan.ranges.size());
    result.deskew_enabled = enable_deskew_;

    const float range_min = static_cast<float>(
      min_range_override_m_ > 0.0 ? min_range_override_m_ : scan.range_min);
    const float range_max = static_cast<float>(
      max_range_override_m_ > 0.0 ? max_range_override_m_ : scan.range_max);

    int valid_count = 0;
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const float range = scan.ranges[i];
      if (!validRange(range, range_min, range_max)) {
        continue;
      }

      const double alpha = static_cast<double>(scan.angle_min) +
        static_cast<double>(i) * static_cast<double>(scan.angle_increment);
      const tf2::Vector3 p_laser(
        static_cast<double>(range) * std::cos(alpha),
        static_cast<double>(range) * std::sin(alpha),
        0.0);
      const tf2::Vector3 p_base = base_from_laser * p_laser;
      const Point2 raw{p_base.x(), p_base.y()};

      const double t_i_offset = static_cast<double>(i) * timing.time_increment_s;
      const double reference_offset = 0.5 * timing.scan_duration_s;
      const double delta_psi = enable_deskew_ ?
        corrected_yaw_rate * (t_i_offset - reference_offset) :
        0.0;
      const double c = std::cos(delta_psi);
      const double s = std::sin(delta_psi);
      const Point2 deskewed{c * raw.x - s * raw.y, s * raw.x + c * raw.y};

      result.raw_points_base.push_back(raw);
      result.deskewed_points_base.push_back(deskewed);
      result.ranges.push_back(static_cast<double>(range));
      result.max_abs_delta_yaw_rad =
        std::max(result.max_abs_delta_yaw_rad, std::abs(delta_psi));
      ++valid_count;
    }

    result.valid_ratio = scan.ranges.empty() ?
      0.0 :
      static_cast<double>(valid_count) / static_cast<double>(scan.ranges.size());
    return result;
  }

  Pose2 predictPose(const rclcpp::Time & reference_time, double corrected_yaw_rate) const
  {
    Pose2 prediction = pose_current_;
    const double dt = have_pose_time_ ? (reference_time - last_scan_reference_time_).seconds() : 0.0;
    prediction.x = pose_current_.x + prediction_translation_eta_ * (pose_current_.x - pose_previous_.x);
    prediction.y = pose_current_.y + prediction_translation_eta_ * (pose_current_.y - pose_previous_.y);
    prediction.yaw = wrapAngle(pose_current_.yaw + corrected_yaw_rate * dt);
    return prediction;
  }

  ScanMatchResult scanMatch(const Pose2 & prediction, const std::vector<Point2> & points_base)
  {
    ScanMatchResult result;
    result.pose = prediction;
    Pose2 q = prediction;

    std::array<std::array<double, 3>, 3> last_hessian{};
    int used_points_last = 0;
    double cost_last = std::numeric_limits<double>::quiet_NaN();

    for (int iter = 0; iter < scan_match_max_iterations_; ++iter) {
      std::array<std::array<double, 3>, 3> hessian{{
        {scan_match_prior_weight_xy_, 0.0, 0.0},
        {0.0, scan_match_prior_weight_xy_, 0.0},
        {0.0, 0.0, scan_match_prior_weight_yaw_}}};
      std::array<double, 3> gradient{
        scan_match_prior_weight_xy_ * (q.x - prediction.x),
        scan_match_prior_weight_xy_ * (q.y - prediction.y),
        scan_match_prior_weight_yaw_ * wrapAngle(q.yaw - prediction.yaw)};
      double cost = 0.5 * (
        scan_match_prior_weight_xy_ * (q.x - prediction.x) * (q.x - prediction.x) +
        scan_match_prior_weight_xy_ * (q.y - prediction.y) * (q.y - prediction.y) +
        scan_match_prior_weight_yaw_ *
        wrapAngle(q.yaw - prediction.yaw) * wrapAngle(q.yaw - prediction.yaw));
      int used_points = 0;

      const double c = std::cos(q.yaw);
      const double s = std::sin(q.yaw);
      for (std::size_t i = 0; i < points_base.size(); i += static_cast<std::size_t>(scan_match_stride_)) {
        const auto & p = points_base[i];
        const double wx = q.x + c * p.x - s * p.y;
        const double wy = q.y + s * p.x + c * p.y;

        double residual = 0.0;
        double grad_x = 0.0;
        double grad_y = 0.0;
        if (!occupancy_.sampleDistanceAndGradient(wx, wy, residual, grad_x, grad_y)) {
          continue;
        }

        const double grad_norm = std::hypot(grad_x, grad_y);
        if (grad_norm < 1.0e-6) {
          continue;
        }

        const double d_wx_d_yaw = -s * p.x - c * p.y;
        const double d_wy_d_yaw = c * p.x - s * p.y;
        const std::array<double, 3> jacobian{
          grad_x,
          grad_y,
          grad_x * d_wx_d_yaw + grad_y * d_wy_d_yaw};
        const double weight = huberWeight(residual, scan_match_huber_delta_m_);

        for (int row = 0; row < 3; ++row) {
          gradient[row] += weight * jacobian[row] * residual;
          for (int col = 0; col < 3; ++col) {
            hessian[row][col] += weight * jacobian[row] * jacobian[col];
          }
        }
        cost += huberLoss(residual, scan_match_huber_delta_m_);
        ++used_points;
      }

      last_hessian = hessian;
      used_points_last = used_points;
      cost_last = used_points > 0 ? cost / static_cast<double>(used_points) : cost;

      const double hessian_condition = conditionNumber(hessian);
      if (used_points < scan_match_min_points_ || !std::isfinite(hessian_condition) ||
        hessian_condition > max_hessian_condition_)
      {
        result.bad_hessian = true;
        result.hessian_condition = hessian_condition;
        result.used_points = used_points;
        result.cost = cost_last;
        result.pose = prediction;
        result.weak = true;
        result.fallback_reason =
          used_points < scan_match_min_points_ ? "insufficient_scan_match_points" : "weak_hessian";
        return result;
      }

      std::array<double, 3> step{};
      const std::array<double, 3> rhs{-gradient[0], -gradient[1], -gradient[2]};
      if (!solve3x3(hessian, rhs, step)) {
        result.bad_hessian = true;
        result.hessian_condition = hessian_condition;
        result.used_points = used_points;
        result.cost = cost_last;
        result.pose = prediction;
        result.weak = true;
        result.fallback_reason = "singular_hessian";
        return result;
      }

      step[0] = clamp(step[0], -max_scan_match_step_xy_m_, max_scan_match_step_xy_m_);
      step[1] = clamp(step[1], -max_scan_match_step_xy_m_, max_scan_match_step_xy_m_);
      step[2] = clamp(step[2], -max_scan_match_step_yaw_rad_, max_scan_match_step_yaw_rad_);

      q.x += step[0];
      q.y += step[1];
      q.yaw = wrapAngle(q.yaw + step[2]);

      if (std::hypot(step[0], step[1]) < 1.0e-3 && std::abs(step[2]) < 1.0e-3) {
        result.converged = true;
        break;
      }
    }

    result.pose = q;
    result.cost = cost_last;
    result.hessian_condition = conditionNumber(last_hessian);
    result.used_points = used_points_last;
    result.bad_hessian =
      used_points_last < scan_match_min_points_ ||
      !std::isfinite(result.hessian_condition) ||
      result.hessian_condition > max_hessian_condition_;
    result.weak = result.bad_hessian;
    result.fallback_reason = result.weak ? "weak_hessian" : "scan_match";
    return result;
  }

  bool isKeyframe(const Pose2 & pose) const
  {
    if (!have_keyframe_) {
      return true;
    }
    const double translation = std::hypot(pose.x - last_keyframe_pose_.x, pose.y - last_keyframe_pose_.y);
    const double yaw_delta = std::abs(wrapAngle(pose.yaw - last_keyframe_pose_.yaw));
    return translation >= keyframe_translation_m_ || yaw_delta >= keyframe_yaw_rad_;
  }

  KeyframeDecision decideKeyframe(
    const Pose2 & pose,
    const HealthFlags & health,
    const DeskewedScan & deskewed) const
  {
    KeyframeDecision decision;
    decision.bootstrap = !have_keyframe_;

    if (health.scan_weak) {
      decision.reason = "skip_weak_scan";
      return decision;
    }
    if (static_cast<int>(deskewed.deskewed_points_base.size()) < keyframe_min_valid_points_) {
      decision.reason = "skip_too_few_valid_points";
      return decision;
    }
    if (decision.bootstrap) {
      decision.update = true;
      decision.reason = "bootstrap";
      return decision;
    }
    if (health.pose_fallback || health.pose_weak || health.bad_hessian) {
      decision.reason = "skip_pose_fallback";
      return decision;
    }
    if (!isKeyframe(pose)) {
      decision.reason = "skip_motion_gate";
      return decision;
    }

    decision.update = true;
    decision.reason = "motion_gate";
    return decision;
  }

  void updatePoseState(const Pose2 & accepted_pose, const rclcpp::Time & reference_time)
  {
    pose_previous_ = pose_current_;
    pose_current_ = accepted_pose;
    last_scan_reference_time_ = reference_time;
    have_pose_time_ = true;
  }

  void publishOdom(
    const builtin_interfaces::msg::Time & stamp,
    const Pose2 & pose,
    const HealthFlags & health,
    const ScanMatchResult & match)
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_id_;
    odom.child_frame_id = tracking_frame_id_;
    odom.pose.pose.position.x = pose.x;
    odom.pose.pose.position.y = pose.y;
    odom.pose.pose.position.z = 0.0;
    odom.pose.pose.orientation = yawToQuaternion(pose.yaw);

    const double weak_variance = 10.0;
    const double strong_xy_variance = 0.05 * 0.05;
    const double strong_yaw_variance = 0.05 * 0.05;
    for (double & value : odom.pose.covariance) {
      value = 0.0;
    }
    odom.pose.covariance[0] = health.pose_weak ? weak_variance : strong_xy_variance;
    odom.pose.covariance[7] = health.pose_weak ? weak_variance : strong_xy_variance;
    odom.pose.covariance[35] = health.pose_weak ? weak_variance : strong_yaw_variance;

    odom.twist.twist.angular.z = last_mean_yaw_rate_radps_ - imu_buffer_.gyroZBias();
    for (double & value : odom.twist.covariance) {
      value = 0.0;
    }
    odom.twist.covariance[35] = match.weak ? 1.0 : 0.1;
    odom_pub_->publish(odom);
  }

  void publishMapToOdomTf(const builtin_interfaces::msg::Time & stamp)
  {
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = map_frame_id_;
    tf_msg.child_frame_id = odom_frame_id_;
    tf_msg.transform = tf2::toMsg(tf2::Transform::getIdentity());
    tf_broadcaster_->sendTransform(tf_msg);
  }

  void publishOdomToBaseTf(const builtin_interfaces::msg::Time & stamp, const Pose2 & pose_odom_base)
  {
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = odom_frame_id_;
    tf_msg.child_frame_id = tracking_frame_id_;
    tf_msg.transform = tf2::toMsg(pose2ToTf(pose_odom_base));
    tf_broadcaster_->sendTransform(tf_msg);
  }

  void publishMap(const builtin_interfaces::msg::Time & stamp)
  {
    map_pub_->publish(occupancy_.toMessage(stamp, map_frame_id_));
  }

  void publishDiagnostics(
    const builtin_interfaces::msg::Time & stamp,
    const HealthFlags & health,
    const ScanMatchResult & match,
    const DeskewedScan & deskewed,
    const ImuSummary & imu_summary,
    const ScanTiming & timing,
    const KeyframeDecision & keyframe_decision)
  {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = stamp;

    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "monolidar_25d_slam/lidar_imu_slam";
    status.hardware_id = "monolidar_25d_slam";
    const bool weak = health.scan_weak || health.pose_weak || health.imu_weak || health.bad_hessian;
    status.level = weak ?
      diagnostic_msgs::msg::DiagnosticStatus::WARN :
      diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = weak ? "SLAM skeleton running with weak health flags" : "SLAM skeleton healthy";
    status.values.push_back(keyValue("scan_weak", boolString(health.scan_weak)));
    status.values.push_back(keyValue("pose_weak", boolString(health.pose_weak)));
    status.values.push_back(keyValue("imu_weak", boolString(health.imu_weak)));
    status.values.push_back(keyValue("bad_hessian", boolString(health.bad_hessian)));
    status.values.push_back(keyValue("pose_fallback", boolString(health.pose_fallback)));
    status.values.push_back(keyValue("map_updated", boolString(keyframe_decision.update)));
    status.values.push_back(keyValue("keyframe_reason", keyframe_decision.reason));
    status.values.push_back(keyValue("keyframe_bootstrap", boolString(keyframe_decision.bootstrap)));
    status.values.push_back(keyValue("enable_deskew", boolString(deskewed.deskew_enabled)));
    status.values.push_back(keyValue("max_abs_deskew_delta_yaw_rad", deskewed.max_abs_delta_yaw_rad));
    status.values.push_back(keyValue("scan_time_source", timing.source));
    status.values.push_back(keyValue("scan_time_fallback_used", boolString(timing.fallback_used)));
    status.values.push_back(keyValue("scan_duration_s", timing.scan_duration_s));
    status.values.push_back(keyValue("scan_time_increment_s", timing.time_increment_s));
    status.values.push_back(keyValue("valid_beam_ratio", deskewed.valid_ratio));
    status.values.push_back(keyValue("valid_beams", static_cast<int>(deskewed.deskewed_points_base.size())));
    status.values.push_back(keyValue("imu_samples_in_scan", imu_summary.sample_count));
    status.values.push_back(keyValue("imu_buffer_samples", static_cast<int>(imu_buffer_.size())));
    status.values.push_back(keyValue("gyro_bias_ready", boolString(imu_buffer_.biasReady())));
    status.values.push_back(keyValue("imu_buffer_empty", boolString(imu_summary.buffer_empty)));
    status.values.push_back(keyValue("imu_buffer_span_s", imu_summary.buffer_span_s));
    status.values.push_back(keyValue("imu_out_of_order_sample", boolString(last_imu_insert_status_.out_of_order)));
    status.values.push_back(keyValue("imu_duplicate_stamp", boolString(last_imu_insert_status_.duplicate_stamp)));
    status.values.push_back(keyValue("imu_clock_reset", boolString(last_imu_insert_status_.clock_reset)));
    status.values.push_back(keyValue("gyro_bias_static_samples", static_cast<int>(imu_buffer_.staticSampleCount())));
    status.values.push_back(keyValue("gyro_z_bias_radps", imu_buffer_.gyroZBias()));
    status.values.push_back(keyValue("scan_match_used_points", match.used_points));
    status.values.push_back(keyValue("scan_matching_cost", match.cost));
    status.values.push_back(keyValue("hessian_condition", match.hessian_condition));
    status.values.push_back(keyValue("scan_match_fallback_reason", match.fallback_reason));
    status.values.push_back(keyValue("publish_map_to_odom_tf", boolString(publish_map_to_odom_tf_)));
    status.values.push_back(keyValue("publish_odom_to_base_tf", boolString(publish_odom_to_base_tf_)));
    status.values.push_back(keyValue("odom_frame_id", odom_frame_id_));
    status.values.push_back(keyValue("tracking_frame_id", tracking_frame_id_));
    status.values.push_back(keyValue("occupied_cells", static_cast<int>(occupancy_.occupiedCells())));
    status.values.push_back(keyValue("map_width", occupancy_.width()));
    status.values.push_back(keyValue("map_height", occupancy_.height()));
    status.values.push_back(keyValue("map_resolution_m", occupancy_.resolution()));
    array.status.push_back(status);

    diagnostics_pub_->publish(array);
  }

  void publishPointCloud(
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & publisher,
    const builtin_interfaces::msg::Time & stamp,
    const std::string & frame_id,
    const std::vector<Point2> & points)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = frame_id;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
    for (const auto & point : points) {
      *iter_x = static_cast<float>(point.x);
      *iter_y = static_cast<float>(point.y);
      *iter_z = 0.0F;
      ++iter_x;
      ++iter_y;
      ++iter_z;
    }

    publisher->publish(cloud);
  }

  void publishFloat(
    const rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr & publisher,
    double value)
  {
    std_msgs::msg::Float64 msg;
    msg.data = value;
    publisher->publish(msg);
  }

  std::string scan_topic_;
  std::string imu_topic_;
  std::string odom_topic_;
  std::string map_topic_;
  std::string raw_scan_topic_;
  std::string deskewed_scan_topic_;
  std::string imu_yaw_prior_topic_;
  std::string scan_matching_cost_topic_;
  std::string hessian_condition_topic_;
  std::string diagnostics_topic_;

  std::string map_frame_id_;
  std::string odom_frame_id_;
  std::string base_frame_id_;
  std::string tracking_frame_id_;
  bool publish_map_to_odom_tf_{true};
  bool publish_odom_to_base_tf_{true};
  double tf_timeout_s_{0.05};

  double initial_x_m_{0.0};
  double initial_y_m_{0.0};
  double initial_yaw_rad_{0.0};
  double prediction_translation_eta_{0.6};

  int imu_buffer_capacity_{2000};
  int gyro_bias_static_sample_count_{80};
  double gyro_bias_static_abs_threshold_radps_{0.05};
  double imu_clock_reset_threshold_s_{1.0};
  int min_imu_samples_per_scan_{2};
  double scan_time_fallback_s_{0.10};
  bool enable_deskew_{true};

  double map_resolution_m_{0.08};
  double map_size_x_m_{12.0};
  double map_size_y_m_{12.0};
  double log_odds_occ_{0.85};
  double log_odds_free_{-0.40};
  double log_odds_min_{-4.0};
  double log_odds_max_{4.0};
  double occupied_log_odds_threshold_{0.6};
  double distance_truncation_m_{1.5};
  int occupancy_update_stride_{2};
  double max_occupancy_update_range_m_{8.0};
  double keyframe_translation_m_{0.20};
  double keyframe_yaw_rad_{0.17};
  int keyframe_min_valid_points_{30};

  int scan_match_stride_{4};
  int scan_match_max_iterations_{4};
  int scan_match_min_points_{25};
  double scan_match_huber_delta_m_{0.20};
  double scan_match_prior_weight_xy_{4.0};
  double scan_match_prior_weight_yaw_{8.0};
  double max_hessian_condition_{1.0e6};
  double max_scan_match_step_xy_m_{0.10};
  double max_scan_match_step_yaw_rad_{0.08};
  double min_valid_beam_ratio_{0.20};
  double min_range_override_m_{0.0};
  double max_range_override_m_{0.0};

  ImuBuffer imu_buffer_;
  OccupancyGrid2D occupancy_;
  Pose2 pose_current_;
  Pose2 pose_previous_;
  Pose2 last_keyframe_pose_;
  bool have_keyframe_{false};
  bool have_pose_time_{false};
  rclcpp::Time last_scan_reference_time_;
  double last_mean_yaw_rate_radps_{0.0};
  ImuInsertStatus last_imu_insert_status_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr raw_scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr deskewed_scan_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr imu_yaw_prior_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr scan_cost_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr hessian_condition_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarImuSlamNode>());
  rclcpp::shutdown();
  return 0;
}
