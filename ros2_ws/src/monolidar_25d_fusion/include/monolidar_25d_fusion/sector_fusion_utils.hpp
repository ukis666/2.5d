#ifndef MONOLIDAR_25D_FUSION__SECTOR_FUSION_UTILS_HPP_
#define MONOLIDAR_25D_FUSION__SECTOR_FUSION_UTILS_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <vector>

namespace monolidar_25d_fusion
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

inline double wrapAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

inline double angularDistance(double a, double b)
{
  return std::abs(wrapAngle(a - b));
}

inline double clampDouble(double value, double low, double high)
{
  return std::max(low, std::min(value, high));
}

inline int clampInt(int value, int low, int high)
{
  return std::max(low, std::min(value, high));
}

inline std::vector<double> buildHorizontalAngleLut(int width, double fx, double cx)
{
  std::vector<double> lut;
  lut.reserve(static_cast<std::size_t>(std::max(width, 0)));
  for (int u = 0; u < width; ++u) {
    lut.push_back(std::atan((static_cast<double>(u) - cx) / fx));
  }
  return lut;
}

inline std::vector<double> buildVerticalAngleLut(int height, double fy, double cy)
{
  std::vector<double> lut;
  lut.reserve(static_cast<std::size_t>(std::max(height, 0)));
  for (int v = 0; v < height; ++v) {
    lut.push_back(std::atan((cy - static_cast<double>(v)) / fy));
  }
  return lut;
}

inline std::size_t angleToBeamIndex(
  double angle, double angle_min, double angle_increment, std::size_t beam_count)
{
  if (beam_count == 0 || angle_increment == 0.0) {
    return 0;
  }

  const double angle_max = angle_min + static_cast<double>(beam_count - 1U) * angle_increment;
  double normalized = angle;
  while (normalized < angle_min) {
    normalized += kTwoPi;
  }
  while (normalized > angle_max) {
    normalized -= kTwoPi;
  }
  normalized = clampDouble(normalized, std::min(angle_min, angle_max), std::max(angle_min, angle_max));

  const auto raw_index = static_cast<long long>(std::llround((normalized - angle_min) / angle_increment));
  const auto clamped = std::max<long long>(0, std::min<long long>(raw_index, beam_count - 1U));
  return static_cast<std::size_t>(clamped);
}

inline std::vector<std::size_t> sectorIndicesForInterval(
  double angle_a, double angle_b, double angle_min, double angle_increment, std::size_t beam_count)
{
  std::vector<std::size_t> indices;
  if (beam_count == 0 || angle_increment == 0.0) {
    return indices;
  }

  const double width = angularDistance(angle_a, angle_b);
  const double signed_half_width = 0.5 * wrapAngle(angle_b - angle_a);
  const double center = wrapAngle(angle_a + signed_half_width);
  const double tolerance = std::abs(angle_increment) * 0.5 + 1.0e-9;

  for (std::size_t i = 0; i < beam_count; ++i) {
    const double beam_angle =
      wrapAngle(angle_min + static_cast<double>(i) * angle_increment);
    if (angularDistance(beam_angle, center) <= 0.5 * width + tolerance) {
      indices.push_back(i);
    }
  }

  if (indices.empty()) {
    indices.push_back(angleToBeamIndex(angle_a, angle_min, angle_increment, beam_count));
    const auto end_index = angleToBeamIndex(angle_b, angle_min, angle_increment, beam_count);
    if (indices.front() != end_index) {
      indices.push_back(end_index);
      std::sort(indices.begin(), indices.end());
      indices.erase(std::unique(indices.begin(), indices.end()), indices.end());
    }
  }

  return indices;
}

inline bool finiteRange(double value)
{
  return std::isfinite(value) && value > 0.0;
}

inline double quantile(std::vector<double> values, double q)
{
  if (values.empty()) {
    return std::numeric_limits<double>::quiet_NaN();
  }

  std::sort(values.begin(), values.end());
  const auto m = static_cast<int>(values.size());
  const auto one_based = clampInt(static_cast<int>(std::floor(q * static_cast<double>(m))), 1, m);
  return values[static_cast<std::size_t>(one_based - 1)];
}

inline double median(const std::vector<double> & values)
{
  return quantile(values, 0.50);
}

inline double mad(const std::vector<double> & values)
{
  if (values.empty()) {
    return std::numeric_limits<double>::quiet_NaN();
  }

  const double med = median(values);
  std::vector<double> deviations;
  deviations.reserve(values.size());
  for (const auto value : values) {
    deviations.push_back(std::abs(value - med));
  }
  return median(deviations);
}

inline double circularMean(const std::vector<double> & angles)
{
  if (angles.empty()) {
    return 0.0;
  }

  double sin_sum = 0.0;
  double cos_sum = 0.0;
  for (const auto angle : angles) {
    sin_sum += std::sin(angle);
    cos_sum += std::cos(angle);
  }
  return std::atan2(sin_sum, cos_sum);
}

}  // namespace monolidar_25d_fusion

#endif  // MONOLIDAR_25D_FUSION__SECTOR_FUSION_UTILS_HPP_
