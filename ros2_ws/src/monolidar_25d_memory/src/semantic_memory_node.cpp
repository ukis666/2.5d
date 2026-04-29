#include <algorithm>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <utility>

#include "monolidar_25d_msgs/msg/semantic_object.hpp"
#include "monolidar_25d_msgs/msg/semantic_object_array.hpp"
#include "monolidar_25d_msgs/msg/semantic_observation.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

class SemanticMemoryNode : public rclcpp::Node
{
public:
  SemanticMemoryNode()
  : Node("semantic_memory_node")
  {
    observations_topic_ =
      declare_parameter<std::string>("semantic_observations_topic", "/semantic_observations");
    objects_topic_ = declare_parameter<std::string>("semantic_objects_topic", "/semantic_objects");
    markers_topic_ = declare_parameter<std::string>("semantic_markers_topic", "/semantic_markers");
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    association_radius_m_ = declare_parameter<double>("association_radius_m", 0.75);
    marker_scale_m_ = declare_parameter<double>("marker_scale_m", 0.25);
    marker_publish_rate_hz_ = declare_parameter<double>("marker_publish_rate_hz", 3.0);

    observations_sub_ = create_subscription<monolidar_25d_msgs::msg::SemanticObservation>(
      observations_topic_, 10,
      std::bind(&SemanticMemoryNode::onObservation, this, std::placeholders::_1));
    objects_pub_ =
      create_publisher<monolidar_25d_msgs::msg::SemanticObjectArray>(objects_topic_, 10);
    markers_pub_ =
      create_publisher<visualization_msgs::msg::MarkerArray>(markers_topic_, 10);
    const auto marker_period = std::chrono::duration<double>(
      1.0 / std::max(0.1, marker_publish_rate_hz_));
    marker_timer_ = create_wall_timer(marker_period, [this]() {
      if (!objects_.empty()) {
        publishObjectsAndMarkers(now());
      }
    });

    RCLCPP_INFO(
      get_logger(),
      "Pre-SLAM semantic memory smoke test listening to %s, publishing %s and %s in frame %s",
      observations_topic_.c_str(), objects_topic_.c_str(), markers_topic_.c_str(),
      frame_id_.c_str());
  }

private:
  struct MemoryObject
  {
    monolidar_25d_msgs::msg::SemanticObject object;
  };

  void onObservation(const monolidar_25d_msgs::msg::SemanticObservation::SharedPtr msg)
  {
    const auto object_id = findOrCreateObject(*msg);
    auto & memory_object = objects_.at(object_id).object;

    const auto next_count = memory_object.observation_count + 1U;
    const double old_weight = static_cast<double>(memory_object.observation_count);
    const double new_weight = 1.0 / static_cast<double>(next_count);

    // TODO: Replace nearest-neighbor class association with documented spatial-hash memory.
    // TODO: Replace this running average with weighted semantic updates, covariance gating, and decay.
    memory_object.position.x =
      memory_object.position.x * (1.0 - new_weight) + msg->position.x * new_weight;
    memory_object.position.y =
      memory_object.position.y * (1.0 - new_weight) + msg->position.y * new_weight;
    memory_object.position.z =
      memory_object.position.z * (1.0 - new_weight) + msg->position.z * new_weight;
    memory_object.height_min =
      static_cast<float>(memory_object.height_min * (1.0 - new_weight) + msg->height_min * new_weight);
    memory_object.height_max =
      static_cast<float>(memory_object.height_max * (1.0 - new_weight) + msg->height_max * new_weight);
    memory_object.confidence =
      static_cast<float>(std::max<double>(memory_object.confidence, msg->confidence));
    memory_object.observation_count = next_count;
    memory_object.last_seen = msg->header.stamp;
    memory_object.header.stamp = now();
    memory_object.header.frame_id = msg->header.frame_id.empty() ? frame_id_ : msg->header.frame_id;

    (void)old_weight;
    publishObjectsAndMarkers(memory_object.header.stamp);
  }

  std::uint32_t findOrCreateObject(const monolidar_25d_msgs::msg::SemanticObservation & observation)
  {
    std::uint32_t best_id = 0;
    auto best_distance_sq = association_radius_m_ * association_radius_m_;
    bool found = false;

    for (const auto & [id, memory_object] : objects_) {
      const auto & object = memory_object.object;
      if (object.class_id != observation.class_id) {
        continue;
      }

      const double dx = object.position.x - observation.position.x;
      const double dy = object.position.y - observation.position.y;
      const double distance_sq = dx * dx + dy * dy;
      if (distance_sq <= best_distance_sq) {
        best_distance_sq = distance_sq;
        best_id = id;
        found = true;
      }
    }

    if (found) {
      return best_id;
    }

    const auto id = next_object_id_++;
    auto object = monolidar_25d_msgs::msg::SemanticObject();
    object.header = observation.header;
    object.id = id;
    object.class_id = observation.class_id;
    object.class_label = observation.class_label;
    object.confidence = observation.confidence;
    object.position = observation.position;
    object.height_min = observation.height_min;
    object.height_max = observation.height_max;
    object.observation_count = 0;
    object.last_seen = observation.header.stamp;
    objects_.emplace(id, MemoryObject{object});
    return id;
  }

  void publishObjectsAndMarkers(const rclcpp::Time & stamp)
  {
    auto object_array = monolidar_25d_msgs::msg::SemanticObjectArray();
    object_array.header.stamp = stamp;
    object_array.header.frame_id = frame_id_;

    auto marker_array = visualization_msgs::msg::MarkerArray();
    auto clear_marker = visualization_msgs::msg::Marker();
    clear_marker.header.stamp = stamp;
    clear_marker.header.frame_id = frame_id_;
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(clear_marker);

    for (const auto & [id, memory_object] : objects_) {
      const auto & object = memory_object.object;
      object_array.objects.push_back(object);

      auto marker = visualization_msgs::msg::Marker();
      marker.header.stamp = stamp;
      marker.header.frame_id = object.header.frame_id.empty() ? frame_id_ : object.header.frame_id;
      marker.ns = "semantic_objects";
      marker.id = static_cast<int>(id * 10U);
      marker.type = visualization_msgs::msg::Marker::SPHERE;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.pose.position = object.position;
      marker.pose.position.z = 0.5 * (object.height_min + object.height_max);
      marker.pose.orientation.w = 1.0;
      marker.scale.x = marker_scale_m_;
      marker.scale.y = marker_scale_m_;
      marker.scale.z = marker_scale_m_;
      marker.color.r = 0.10F;
      marker.color.g = 0.75F;
      marker.color.b = 0.25F;
      marker.color.a = 0.85F;
      marker_array.markers.push_back(marker);

      auto height_marker = visualization_msgs::msg::Marker();
      height_marker.header = marker.header;
      height_marker.ns = "semantic_object_height_bands";
      height_marker.id = static_cast<int>(id * 10U + 1U);
      height_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
      height_marker.action = visualization_msgs::msg::Marker::ADD;
      height_marker.pose.orientation.w = 1.0;
      height_marker.scale.x = 0.04;
      height_marker.color.r = 1.0F;
      height_marker.color.g = 0.76F;
      height_marker.color.b = 0.10F;
      height_marker.color.a = 1.0F;
      auto low_point = object.position;
      auto high_point = object.position;
      low_point.z = object.height_min;
      high_point.z = object.height_max;
      height_marker.points.push_back(low_point);
      height_marker.points.push_back(high_point);
      marker_array.markers.push_back(height_marker);

      auto band_marker = visualization_msgs::msg::Marker();
      band_marker.header = marker.header;
      band_marker.ns = "semantic_object_height_boxes";
      band_marker.id = static_cast<int>(id * 10U + 2U);
      band_marker.type = visualization_msgs::msg::Marker::CUBE;
      band_marker.action = visualization_msgs::msg::Marker::ADD;
      band_marker.pose.position = object.position;
      band_marker.pose.position.z = 0.5 * (object.height_min + object.height_max);
      band_marker.pose.orientation.w = 1.0;
      band_marker.scale.x = std::max(0.08, marker_scale_m_ * 0.7);
      band_marker.scale.y = std::max(0.08, marker_scale_m_ * 0.7);
      band_marker.scale.z = std::max(0.08F, object.height_max - object.height_min);
      band_marker.color.r = 0.10F;
      band_marker.color.g = 0.65F;
      band_marker.color.b = 1.0F;
      band_marker.color.a = 0.25F;
      marker_array.markers.push_back(band_marker);

      auto text_marker = visualization_msgs::msg::Marker();
      text_marker.header = marker.header;
      text_marker.ns = "semantic_object_labels";
      text_marker.id = static_cast<int>(id * 10U + 3U);
      text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text_marker.action = visualization_msgs::msg::Marker::ADD;
      text_marker.pose = marker.pose;
      text_marker.pose.position.z += 0.35;
      text_marker.scale.z = 0.18;
      text_marker.color.r = 1.0F;
      text_marker.color.g = 1.0F;
      text_marker.color.b = 1.0F;
      text_marker.color.a = 1.0F;
      text_marker.text = object.class_label.empty() ? object.class_id : object.class_label;
      marker_array.markers.push_back(text_marker);
    }

    objects_pub_->publish(object_array);
    markers_pub_->publish(marker_array);
  }

  std::string observations_topic_;
  std::string objects_topic_;
  std::string markers_topic_;
  std::string frame_id_;
  double association_radius_m_{0.75};
  double marker_scale_m_{0.25};
  double marker_publish_rate_hz_{3.0};
  std::uint32_t next_object_id_{1};

  std::map<std::uint32_t, MemoryObject> objects_;
  rclcpp::Subscription<monolidar_25d_msgs::msg::SemanticObservation>::SharedPtr observations_sub_;
  rclcpp::Publisher<monolidar_25d_msgs::msg::SemanticObjectArray>::SharedPtr objects_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::TimerBase::SharedPtr marker_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SemanticMemoryNode>());
  rclcpp::shutdown();
  return 0;
}
