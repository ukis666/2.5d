from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    scan_topic = LaunchConfiguration("scan_topic")
    map_frame = LaunchConfiguration("map_frame")
    room_height_m = LaunchConfiguration("room_height_m")
    z_step_m = LaunchConfiguration("z_step_m")
    beam_stride = LaunchConfiguration("beam_stride")
    marker_beam_stride = LaunchConfiguration("marker_beam_stride")
    max_points = LaunchConfiguration("max_points")

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("scan_topic", default_value="/scan"),
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("room_height_m", default_value="2.4"),
        DeclareLaunchArgument("z_step_m", default_value="0.20"),
        DeclareLaunchArgument("beam_stride", default_value="3"),
        DeclareLaunchArgument("marker_beam_stride", default_value="8"),
        DeclareLaunchArgument("max_points", default_value="250000"),

        Node(
            package="monolidar_25d_slam",
            executable="scan_25d_mapper_node",
            name="scan_25d_mapper_node",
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
    ])
