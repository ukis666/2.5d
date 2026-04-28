from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    detector_mode = LaunchConfiguration("detector_mode")
    sensor_config = PathJoinSubstitution(
        [FindPackageShare("monolidar_25d_description"), "config", "sensors.yaml"]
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
                description="Detector mode. Supported now: dummy.",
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
                    }
                ],
                output="screen",
            ),
            Node(
                package="monolidar_25d_fusion",
                executable="semantic_fusion_node",
                name="semantic_fusion_node",
                parameters=[
                    sensor_config,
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
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "semantic_observations_topic": "/semantic_observations",
                        "semantic_objects_topic": "/semantic_objects",
                        "semantic_markers_topic": "/semantic_markers",
                        "frame_id": "map",
                        "marker_publish_rate_hz": 3.0,
                    }
                ],
                output="screen",
            ),
        ]
    )
