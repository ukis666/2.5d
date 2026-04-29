import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ORACLE_CONFIG_BY_WORLD = {
    "height_test": "oracle_objects_height_test.json",
}


def world_key(world_value):
    basename = os.path.basename(world_value)
    if basename.endswith(".world"):
        basename = basename[:-6]
    return basename


def resolve_oracle_config(context):
    explicit_config = LaunchConfiguration("oracle_objects_config").perform(context)
    if explicit_config:
        return explicit_config

    world = LaunchConfiguration("world").perform(context)
    config_name = ORACLE_CONFIG_BY_WORLD.get(world_key(world), "oracle_objects_empty.json")
    perception_share = get_package_share_directory("monolidar_25d_perception")
    return os.path.join(perception_share, "config", config_name)


def start_oracle_detector(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration("use_sim_time")
    detections_topic = LaunchConfiguration("detections_topic")
    camera_info_topic = LaunchConfiguration("camera_info_topic")
    debug_marker_topic = LaunchConfiguration("debug_marker_topic")
    detector_classes_config = LaunchConfiguration("detector_classes_config")

    return [
        Node(
            package="monolidar_25d_perception",
            executable="oracle_detector_node.py",
            name="oracle_detector_node",
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "detections_topic": detections_topic,
                    "camera_info_topic": camera_info_topic,
                    "object_config_path": resolve_oracle_config(context),
                    "map_frame_id": "map",
                    "camera_optical_frame_id": "camera_optical_frame",
                    "debug_marker_topic": debug_marker_topic,
                    "class_taxonomy_path": detector_classes_config,
                }
            ],
            output="screen",
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use simulation time when /clock is available.",
            ),
            DeclareLaunchArgument(
                "world",
                default_value="height_test",
                description="World name or file path used to choose controlled oracle object config.",
            ),
            DeclareLaunchArgument(
                "oracle_objects_config",
                default_value="",
                description=(
                    "Optional controlled-world oracle object JSON. Empty selects a built-in "
                    "config by world name, or an empty config when unavailable."
                ),
            ),
            DeclareLaunchArgument(
                "detections_topic",
                default_value="/detections",
                description="Oracle detector output topic.",
            ),
            DeclareLaunchArgument(
                "camera_info_topic",
                default_value="/camera/camera_info",
                description="CameraInfo topic used for projection intrinsics.",
            ),
            DeclareLaunchArgument(
                "debug_marker_topic",
                default_value="/debug/oracle_detection_markers",
                description="Image-independent debug marker boxes for visible oracle detections.",
            ),
            DeclareLaunchArgument(
                "detector_classes_config",
                default_value=os.path.join(
                    get_package_share_directory("monolidar_25d_bringup"),
                    "config",
                    "detector_classes.yaml",
                ),
                description="Canonical detector class taxonomy used to normalize /detections.",
            ),
            OpaqueFunction(function=start_oracle_detector),
        ]
    )
