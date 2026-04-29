from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    start_baseline_mapper = LaunchConfiguration("start_baseline_mapper")
    start_semantic_renderer = LaunchConfiguration("start_semantic_renderer")
    scan_topic = LaunchConfiguration("scan_topic")
    map_frame = LaunchConfiguration("map_frame")
    room_height_m = LaunchConfiguration("room_height_m")
    z_step_m = LaunchConfiguration("z_step_m")
    beam_stride = LaunchConfiguration("beam_stride")
    marker_beam_stride = LaunchConfiguration("marker_beam_stride")
    max_points = LaunchConfiguration("max_points")
    semantic_memory_config = LaunchConfiguration("semantic_memory_config")
    default_semantic_memory_config = PathJoinSubstitution(
        [FindPackageShare("monolidar_25d_bringup"), "config", "semantic_memory.yaml"]
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument(
            "start_baseline_mapper",
            default_value="true",
            description="Start the LiDAR-only fixed-height baseline/debug mapper.",
        ),
        DeclareLaunchArgument(
            "start_semantic_renderer",
            default_value="true",
            description="Start the camera-conditioned semantic height-aware renderer.",
        ),
        DeclareLaunchArgument("scan_topic", default_value="/scan"),
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("room_height_m", default_value="2.4"),
        DeclareLaunchArgument("z_step_m", default_value="0.20"),
        DeclareLaunchArgument("beam_stride", default_value="3"),
        DeclareLaunchArgument("marker_beam_stride", default_value="8"),
        DeclareLaunchArgument("max_points", default_value="250000"),
        DeclareLaunchArgument(
            "semantic_memory_config",
            default_value=default_semantic_memory_config,
            description="Parameter YAML for semantic_25d_renderer_node.",
        ),

        Node(
            package="monolidar_25d_slam",
            executable="scan_25d_mapper_node",
            name="scan_25d_mapper_node",
            condition=IfCondition(start_baseline_mapper),
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "scan_topic": scan_topic,
                "map_frame": map_frame,
                "room_height_m": room_height_m,
                "z_step_m": z_step_m,
                "beam_stride": beam_stride,
                "marker_beam_stride": marker_beam_stride,
                "max_points": max_points,
                "pointcloud_topic": "/map_25d_baseline_points",
                "marker_topic": "/map_25d_baseline_markers",
                "publish_pointcloud": True,
                "publish_markers": True,
            }],
        ),

        Node(
            package="monolidar_25d_memory",
            executable="semantic_25d_renderer_node",
            name="semantic_25d_renderer_node",
            condition=IfCondition(start_semantic_renderer),
            output="screen",
            parameters=[
                semantic_memory_config,
                {
                    "use_sim_time": use_sim_time,
                    "semantic_objects_topic": "/semantic_objects",
                    "semantic_25d_markers_topic": "/semantic_25d_markers",
                    "semantic_25d_points_topic": "/semantic_25d_points",
                    "frame_id": map_frame,
                },
            ],
        ),
    ])
