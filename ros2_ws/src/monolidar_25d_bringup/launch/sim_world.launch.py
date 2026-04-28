from launch import LaunchDescription
import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


SUPPORTED_WORLD_NAMES = {
    "empty_room",
    "height_test",
    "furniture_room",
    "dynamic_room",
    "stress_sync",
}


def resolve_world(world_value):
    world_name = world_value[:-6] if world_value.endswith(".world") else world_value
    if os.path.dirname(world_value) == "" and world_name in SUPPORTED_WORLD_NAMES:
        worlds_share = get_package_share_directory("monolidar_25d_worlds")
        return os.path.join(worlds_share, "worlds", f"{world_name}.world")
    return world_value


def include_gazebo(context, *args, **kwargs):
    world = resolve_world(LaunchConfiguration("world").perform(context))
    gz_sim_launch = PathJoinSubstitution(
        [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
    )
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_sim_launch),
            launch_arguments={"gz_args": f"-r -v 3 {world}"}.items(),
        )
    ]


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")

    default_world = PathJoinSubstitution(
        [FindPackageShare("monolidar_25d_worlds"), "worlds", "empty_room.world"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=default_world,
                description=(
                    "Gazebo world name or file to load. Supported names: "
                    "empty_room, height_test, furniture_room, dynamic_room, stress_sync."
                ),
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use Gazebo /clock for ROS nodes.",
            ),
            OpaqueFunction(function=include_gazebo),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="clock_bridge",
                arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
                parameters=[{"use_sim_time": use_sim_time}],
                output="screen",
            ),
        ]
    )
