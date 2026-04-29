from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_name = LaunchConfiguration("robot_name")
    use_sim_time = LaunchConfiguration("use_sim_time")
    x = LaunchConfiguration("x")
    y = LaunchConfiguration("y")
    z = LaunchConfiguration("z")
    yaw = LaunchConfiguration("yaw")
    bridge_config = LaunchConfiguration("bridge_config")

    xacro_file = PathJoinSubstitution(
        [FindPackageShare("monolidar_25d_description"), "urdf", "monolidar_25d.urdf.xacro"]
    )
    robot_description = Command([FindExecutable(name="xacro"), " ", xacro_file])
    default_bridge_config = PathJoinSubstitution(
        [FindPackageShare("monolidar_25d_bringup"), "config", "gz_bridge.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_name", default_value="monolidar_25d"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("x", default_value="0.0"),
            DeclareLaunchArgument("y", default_value="0.0"),
            DeclareLaunchArgument("z", default_value="0.03"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            DeclareLaunchArgument(
                "bridge_config",
                default_value=default_bridge_config,
                description=(
                    "ros_gz_bridge YAML config. full_sim uses the no-odom config when "
                    "SLAM owns /odom."
                ),
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "robot_description": robot_description,
                    }
                ],
                output="screen",
            ),
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                name="joint_state_publisher",
                parameters=[{"use_sim_time": use_sim_time}],
                output="screen",
            ),
            Node(
                package="ros_gz_sim",
                executable="create",
                name="spawn_monolidar_25d",
                arguments=[
                    "-name",
                    robot_name,
                    "-topic",
                    "robot_description",
                    "-x",
                    x,
                    "-y",
                    y,
                    "-z",
                    z,
                    "-Y",
                    yaw,
                ],
                output="screen",
            ),
            Node(
                package="ros_gz_bridge",
                executable="bridge_node",
                name="gz_bridge",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "config_file": bridge_config,
                    }
                ],
                output="screen",
            ),
        ]
    )
