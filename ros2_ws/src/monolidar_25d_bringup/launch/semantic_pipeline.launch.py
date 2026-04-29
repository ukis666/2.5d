import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


ORACLE_CONFIG_BY_WORLD = {
    "dynamic_room": "oracle_objects_dynamic_room.json",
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


def maybe_start_oracle_detector(context, *args, **kwargs):
    if LaunchConfiguration("detector_mode").perform(context) != "oracle":
        return []

    use_sim_time = LaunchConfiguration("use_sim_time")
    detector_classes_config = LaunchConfiguration("detector_classes_config")
    return [
        Node(
            package="monolidar_25d_perception",
            executable="oracle_detector_node.py",
            name="oracle_detector_node",
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "detections_topic": "/detections",
                    "camera_info_topic": "/camera/camera_info",
                    "object_config_path": resolve_oracle_config(context),
                    "map_frame_id": "map",
                    "camera_optical_frame_id": "camera_optical_frame",
                    "debug_marker_topic": "/debug/oracle_detection_markers",
                    "class_taxonomy_path": detector_classes_config,
                }
            ],
            output="screen",
        )
    ]


def maybe_start_color_detector(context, *args, **kwargs):
    detector_mode = LaunchConfiguration("detector_mode").perform(context)
    if detector_mode not in ("color", "yolo_surface"):
        return []

    use_sim_time = LaunchConfiguration("use_sim_time")
    color_detector_config = LaunchConfiguration("color_detector_config")
    detector_classes_config = LaunchConfiguration("detector_classes_config")
    detections_topic = "/detections/surface" if detector_mode == "yolo_surface" else "/detections"
    debug_image_topic = (
        "/debug/surface_detector_image"
        if detector_mode == "yolo_surface"
        else "/debug/color_detector_image"
    )
    node_name = (
        "surface_detector_node"
        if detector_mode == "yolo_surface"
        else "color_surface_detector_node"
    )
    return [
        Node(
            package="monolidar_25d_perception",
            executable="color_surface_detector_node.py",
            name=node_name,
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "image_topic": "/camera/image_raw",
                    "camera_info_topic": "/camera/camera_info",
                    "detections_topic": detections_topic,
                    "debug_image_topic": debug_image_topic,
                    "config_path": color_detector_config,
                    "publish_debug_image": True,
                    "class_taxonomy_path": detector_classes_config,
                }
            ],
            output="screen",
        )
    ]


def maybe_start_yolo_detector(context, *args, **kwargs):
    detector_mode = LaunchConfiguration("detector_mode").perform(context)
    if detector_mode not in ("yolo", "yolo_surface"):
        return []

    use_sim_time = LaunchConfiguration("use_sim_time")
    yolo_detector_config = LaunchConfiguration("yolo_detector_config")
    detector_classes_config = LaunchConfiguration("detector_classes_config")
    detections_topic = "/detections/yolo" if detector_mode == "yolo_surface" else "/detections"
    return [
        Node(
            package="monolidar_25d_perception",
            executable="yolo_detector_node.py",
            name="yolo_detector_node",
            parameters=[
                yolo_detector_config,
                {
                    "use_sim_time": use_sim_time,
                    "image_topic": "/camera/image_raw",
                    "camera_info_topic": "/camera/camera_info",
                    "detections_topic": detections_topic,
                    "class_map_yaml": detector_classes_config,
                    "class_taxonomy_path": detector_classes_config,
                },
            ],
            output="screen",
        )
    ]


def maybe_start_detector_aggregator(context, *args, **kwargs):
    if LaunchConfiguration("detector_mode").perform(context) != "yolo_surface":
        return []

    use_sim_time = LaunchConfiguration("use_sim_time")
    detector_classes_config = LaunchConfiguration("detector_classes_config")
    return [
        Node(
            package="monolidar_25d_perception",
            executable="detector_aggregator_node.py",
            name="detector_aggregator_node",
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "yolo_topic": "/detections/yolo",
                    "surface_topic": "/detections/surface",
                    "color_topic": "/detections/color",
                    "detections_topic": "/detections",
                    "debug_stats_topic": "/debug/detector_aggregator_stats",
                    "subscribe_yolo": True,
                    "subscribe_surface": True,
                    "subscribe_color": False,
                    "class_taxonomy_path": detector_classes_config,
                    "nms_policy": "per_class",
                    "nms_iou_threshold": 0.50,
                    "merge_window_sec": 0.05,
                    "aggregation_delay_sec": 0.03,
                }
            ],
            output="screen",
        )
    ]


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    detector_mode = LaunchConfiguration("detector_mode")
    semantic_fusion_config = LaunchConfiguration("semantic_fusion_config")
    semantic_memory_config = LaunchConfiguration("semantic_memory_config")
    enable_memory = LaunchConfiguration("enable_memory")
    detector_classes_config = LaunchConfiguration("detector_classes_config")
    sensor_config = PathJoinSubstitution(
        [FindPackageShare("monolidar_25d_description"), "config", "sensors.yaml"]
    )
    default_semantic_fusion_config = PathJoinSubstitution(
        [FindPackageShare("monolidar_25d_bringup"), "config", "semantic_fusion.yaml"]
    )
    default_semantic_memory_config = PathJoinSubstitution(
        [FindPackageShare("monolidar_25d_bringup"), "config", "semantic_memory.yaml"]
    )
    color_detector_config = PathJoinSubstitution(
        [FindPackageShare("monolidar_25d_bringup"), "config", "color_detector.yaml"]
    )
    yolo_detector_config = PathJoinSubstitution(
        [FindPackageShare("monolidar_25d_bringup"), "config", "yolo_detector.yaml"]
    )
    default_detector_classes_config = PathJoinSubstitution(
        [FindPackageShare("monolidar_25d_bringup"), "config", "detector_classes.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use simulation time when /clock is available.",
            ),
            DeclareLaunchArgument(
                "detector_mode",
                default_value="dummy",
                description=(
                    "Detector mode. Supported: dummy, color, oracle, yolo, "
                    "yolo_surface, none."
                ),
            ),
            DeclareLaunchArgument(
                "semantic_fusion_config",
                default_value=default_semantic_fusion_config,
                description="Parameter file for semantic_fusion_node.",
            ),
            DeclareLaunchArgument(
                "semantic_memory_config",
                default_value=default_semantic_memory_config,
                description="Parameter file for semantic_memory_node.",
            ),
            DeclareLaunchArgument(
                "enable_memory",
                default_value="true",
                description="Start the spatial-hash semantic memory node.",
            ),
            DeclareLaunchArgument(
                "world",
                default_value="empty_room",
                description="World name or file path, used to choose controlled oracle object config.",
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
                "color_detector_config",
                default_value=color_detector_config,
                description=(
                    "Simulation-only HSV/RGB threshold config for detector_mode:=color. "
                    "This detector consumes camera imagery only and does not use Gazebo ground truth."
                ),
            ),
            DeclareLaunchArgument(
                "yolo_detector_config",
                default_value=yolo_detector_config,
                description=(
                    "Runtime YOLO ONNX detector config for detector_mode:=yolo "
                    "and detector_mode:=yolo_surface. This detector consumes camera "
                    "imagery only."
                ),
            ),
            DeclareLaunchArgument(
                "detector_classes_config",
                default_value=default_detector_classes_config,
                description=(
                    "Canonical detector class taxonomy used to normalize /detections outputs."
                ),
            ),
            Node(
                package="monolidar_25d_perception",
                executable="dummy_detector_node.py",
                name="dummy_detector_node",
                condition=IfCondition(PythonExpression(["'", detector_mode, "' == 'dummy'"])),
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "detections_topic": "/detections",
                        "frame_id": "camera_optical_frame",
                        "class_taxonomy_path": detector_classes_config,
                    }
                ],
                output="screen",
            ),
            OpaqueFunction(function=maybe_start_oracle_detector),
            OpaqueFunction(function=maybe_start_color_detector),
            OpaqueFunction(function=maybe_start_yolo_detector),
            OpaqueFunction(function=maybe_start_detector_aggregator),
            Node(
                package="monolidar_25d_fusion",
                executable="semantic_fusion_node",
                name="semantic_fusion_node",
                parameters=[
                    sensor_config,
                    semantic_fusion_config,
                    {
                        "use_sim_time": use_sim_time,
                        "detections_topic": "/detections",
                        "scan_topic": "/scan",
                        "camera_info_topic": "/camera/camera_info",
                        "semantic_observations_topic": "/semantic_observations",
                    }
                ],
                output="screen",
            ),
            Node(
                package="monolidar_25d_memory",
                executable="semantic_memory_node",
                name="semantic_memory_node",
                condition=IfCondition(enable_memory),
                parameters=[
                    semantic_memory_config,
                    {
                        "use_sim_time": use_sim_time,
                        "semantic_observations_topic": "/semantic_observations",
                        "semantic_objects_topic": "/semantic_objects",
                        "semantic_markers_topic": "/semantic_markers",
                        "frame_id": "map",
                    }
                ],
                output="screen",
            ),
        ]
    )
