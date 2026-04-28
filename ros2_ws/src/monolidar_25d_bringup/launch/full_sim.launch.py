from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    world = LaunchConfiguration("world")
    detector_mode = LaunchConfiguration("detector_mode")
    oracle_objects_config = LaunchConfiguration("oracle_objects_config")
    color_detector_config = LaunchConfiguration("color_detector_config")
    rviz = LaunchConfiguration("rviz")
    pre_slam_static_map_tf = LaunchConfiguration("pre_slam_static_map_tf")

    bringup_share = FindPackageShare("monolidar_25d_bringup")
    default_world = PathJoinSubstitution(
        [FindPackageShare("monolidar_25d_worlds"), "worlds", "empty_room.world"]
    )
    sim_world_launch = PathJoinSubstitution(
        [bringup_share, "launch", "sim_world.launch.py"]
    )
    spawn_robot_launch = PathJoinSubstitution(
        [bringup_share, "launch", "spawn_robot.launch.py"]
    )
    semantic_pipeline_launch = PathJoinSubstitution(
        [bringup_share, "launch", "semantic_pipeline.launch.py"]
    )
    geometry_25d_launch = PathJoinSubstitution(
        [bringup_share, "launch", "geometry_25d.launch.py"]
    )
    rviz_config = PathJoinSubstitution(
        [bringup_share, "rviz", "semantic_25d.rviz"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use Gazebo /clock for all ROS nodes.",
            ),
            DeclareLaunchArgument(
                "world",
                default_value=default_world,
                description=(
                    "Gazebo world name or file to load. Supported names: "
                    "empty_room, height_test, furniture_room, dynamic_room, stress_sync."
                ),
            ),
            DeclareLaunchArgument(
                "detector_mode",
                default_value="dummy",
                description=(
                    "Detector mode for the semantic pipeline. Supported: dummy, color, oracle, none."
                ),
            ),
            DeclareLaunchArgument(
                "oracle_objects_config",
                default_value="",
                description=(
                    "Optional controlled-world object JSON for detector_mode:=oracle. Empty "
                    "selects a built-in config by world name when available."
                ),
            ),
            DeclareLaunchArgument(
                "color_detector_config",
                default_value=PathJoinSubstitution(
                    [bringup_share, "config", "color_detector.yaml"]
                ),
                description=(
                    "Simulation-only HSV/RGB threshold config for detector_mode:=color."
                ),
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Start RViz with the semantic 2.5D configuration.",
            ),
            DeclareLaunchArgument(
                "pre_slam_static_map_tf",
                default_value="true",
                description=(
                    "Publish a temporary identity map->odom transform for pre-SLAM "
                    "visualization. Disable when a SLAM node owns map->odom."
                ),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(sim_world_launch),
                launch_arguments={
                    "world": world,
                    "use_sim_time": use_sim_time,
                }.items(),
            ),
            TimerAction(
                period=2.0,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(spawn_robot_launch),
                        launch_arguments={"use_sim_time": use_sim_time}.items(),
                    )
                ],
            ),
            LogInfo(
                condition=IfCondition(pre_slam_static_map_tf),
                msg=(
                    "Pre-SLAM visualization: publishing identity static TF map -> odom. "
                    "Disable pre_slam_static_map_tf when SLAM owns map -> odom."
                ),
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="pre_slam_map_to_odom_tf",
                arguments=[
                    "--x",
                    "0.0",
                    "--y",
                    "0.0",
                    "--z",
                    "0.0",
                    "--roll",
                    "0.0",
                    "--pitch",
                    "0.0",
                    "--yaw",
                    "0.0",
                    "--frame-id",
                    "map",
                    "--child-frame-id",
                    "odom",
                ],
                parameters=[{"use_sim_time": use_sim_time}],
                condition=IfCondition(pre_slam_static_map_tf),
                output="screen",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(semantic_pipeline_launch),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "detector_mode": detector_mode,
                    "world": world,
                    "oracle_objects_config": oracle_objects_config,
                    "color_detector_config": color_detector_config,
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(geometry_25d_launch),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "start_baseline_mapper": "true",
                    "start_semantic_renderer": PythonExpression(
                        ["'", detector_mode, "' != 'none'"]
                    ),
                }.items(),
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": use_sim_time}],
                condition=IfCondition(rviz),
                output="screen",
            ),
        ]
    )
