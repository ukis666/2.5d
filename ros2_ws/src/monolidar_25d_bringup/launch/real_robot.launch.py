from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def equals(name, value):
    return PythonExpression(["'", LaunchConfiguration(name), "' == '", value, "'"])


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    lidar_driver = LaunchConfiguration("lidar_driver")
    camera_driver = LaunchConfiguration("camera_driver")
    imu_driver = LaunchConfiguration("imu_driver")
    detector_mode = LaunchConfiguration("detector_mode")
    slam_mode = LaunchConfiguration("slam_mode")
    publish_robot_description = LaunchConfiguration("publish_robot_description")
    start_semantic_pipeline = LaunchConfiguration("start_semantic_pipeline")
    start_semantic_renderer = LaunchConfiguration("start_semantic_renderer")
    hardware_config = LaunchConfiguration("hardware_config")
    slam_config = LaunchConfiguration("slam_config")
    yolo_detector_config = LaunchConfiguration("yolo_detector_config")
    detector_classes_config = LaunchConfiguration("detector_classes_config")
    semantic_fusion_config = LaunchConfiguration("semantic_fusion_config")
    semantic_memory_config = LaunchConfiguration("semantic_memory_config")

    bringup_share = FindPackageShare("monolidar_25d_bringup")
    xacro_file = PathJoinSubstitution(
        [
            FindPackageShare("monolidar_25d_description"),
            "urdf",
            "monolidar_25d.urdf.xacro",
        ]
    )
    robot_description = Command([FindExecutable(name="xacro"), " ", xacro_file])
    semantic_pipeline_launch = PathJoinSubstitution(
        [bringup_share, "launch", "semantic_pipeline.launch.py"]
    )
    default_hardware_config = PathJoinSubstitution(
        [bringup_share, "config", "real_robot", "rpi5_a1m8_camera3.yaml"]
    )
    default_slam_config = PathJoinSubstitution(
        [bringup_share, "config", "lidar_imu_slam.yaml"]
    )
    default_yolo_config = PathJoinSubstitution(
        [bringup_share, "config", "yolo_detector.yaml"]
    )
    default_detector_classes_config = PathJoinSubstitution(
        [bringup_share, "config", "detector_classes.yaml"]
    )
    default_semantic_fusion_config = PathJoinSubstitution(
        [bringup_share, "config", "semantic_fusion.yaml"]
    )
    default_semantic_memory_config = PathJoinSubstitution(
        [bringup_share, "config", "semantic_memory.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulated time. Keep false for live hardware.",
                choices=["true", "false"],
            ),
            DeclareLaunchArgument(
                "lidar_driver",
                default_value="placeholder",
                description=(
                    "Physical LiDAR driver selection. Supported values: placeholder, "
                    "rplidar_ros. This skeleton does not launch external driver packages."
                ),
                choices=["placeholder", "rplidar_ros"],
            ),
            DeclareLaunchArgument(
                "camera_driver",
                default_value="placeholder",
                description=(
                    "Physical camera driver selection. Supported values: placeholder, "
                    "camera_ros, libcamera. This skeleton does not launch external driver packages."
                ),
                choices=["placeholder", "camera_ros", "libcamera"],
            ),
            DeclareLaunchArgument(
                "imu_driver",
                default_value="placeholder",
                description=(
                    "Physical IMU driver selection. Only placeholder is wired in this "
                    "repository; start the real IMU driver separately."
                ),
                choices=["placeholder"],
            ),
            DeclareLaunchArgument(
                "detector_mode",
                default_value="none",
                description=(
                    "Real-hardware detector mode. Supported values: none, yolo. "
                    "none starts no detector; yolo consumes only camera image and CameraInfo."
                ),
                choices=["none", "yolo"],
            ),
            DeclareLaunchArgument(
                "slam_mode",
                default_value="lidar_imu",
                description="Real-hardware SLAM mode. Supported values: lidar_imu, none.",
                choices=["lidar_imu", "none"],
            ),
            DeclareLaunchArgument(
                "publish_robot_description",
                default_value="true",
                description=(
                    "Publish nominal URDF fixed transforms. Disable during bag replay "
                    "if the bag already contains /tf_static."
                ),
                choices=["true", "false"],
            ),
            DeclareLaunchArgument(
                "start_semantic_pipeline",
                default_value="true",
                description="Start fusion and memory, plus YOLO only when detector_mode:=yolo.",
                choices=["true", "false"],
            ),
            DeclareLaunchArgument(
                "start_semantic_renderer",
                default_value="true",
                description="Start the semantic 2.5D renderer. The baseline/debug mapper stays off.",
                choices=["true", "false"],
            ),
            DeclareLaunchArgument(
                "hardware_config",
                default_value=default_hardware_config,
                description=(
                    "Real robot frame/topic/rate/calibration placeholder YAML. "
                    "This file documents expected hardware contracts."
                ),
            ),
            DeclareLaunchArgument(
                "slam_config",
                default_value=default_slam_config,
                description="Parameter YAML for slam_mode:=lidar_imu.",
            ),
            DeclareLaunchArgument(
                "yolo_detector_config",
                default_value=default_yolo_config,
                description="YOLO ONNX detector config used only when detector_mode:=yolo.",
            ),
            DeclareLaunchArgument(
                "detector_classes_config",
                default_value=default_detector_classes_config,
                description="Canonical detector class taxonomy.",
            ),
            DeclareLaunchArgument(
                "semantic_fusion_config",
                default_value=default_semantic_fusion_config,
                description="Parameter YAML for semantic_fusion_node.",
            ),
            DeclareLaunchArgument(
                "semantic_memory_config",
                default_value=default_semantic_memory_config,
                description="Parameter YAML for semantic_memory_node and renderer.",
            ),
            LogInfo(
                msg=(
                    "Real robot launch skeleton: no Gazebo, no dummy/oracle sensor data, "
                    "and no external sensor driver nodes are started by default."
                )
            ),
            LogInfo(msg=["Hardware contract/config placeholder: ", hardware_config]),
            LogInfo(
                condition=IfCondition(equals("lidar_driver", "placeholder")),
                msg="LiDAR driver placeholder selected; expecting a real /scan publisher in laser_frame.",
            ),
            LogInfo(
                condition=IfCondition(equals("lidar_driver", "rplidar_ros")),
                msg=(
                    "lidar_driver:=rplidar_ros selected. Start the installed rplidar_ros "
                    "driver separately until it is explicitly wired into this launch file."
                ),
            ),
            LogInfo(
                condition=IfCondition(equals("camera_driver", "placeholder")),
                msg=(
                    "Camera driver placeholder selected; expecting real /camera/image_raw "
                    "and /camera/camera_info publishers in camera_optical_frame."
                ),
            ),
            LogInfo(
                condition=IfCondition(equals("camera_driver", "camera_ros")),
                msg=(
                    "camera_driver:=camera_ros selected. Start camera_ros separately and "
                    "remap it to /camera/image_raw plus /camera/camera_info."
                ),
            ),
            LogInfo(
                condition=IfCondition(equals("camera_driver", "libcamera")),
                msg=(
                    "camera_driver:=libcamera selected. Start the ROS libcamera bridge "
                    "separately and remap it to /camera/image_raw plus /camera/camera_info."
                ),
            ),
            LogInfo(
                condition=IfCondition(equals("imu_driver", "placeholder")),
                msg="IMU driver placeholder selected; expecting a real /imu/data publisher in imu_link.",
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
                condition=IfCondition(publish_robot_description),
                output="screen",
            ),
            Node(
                package="monolidar_25d_slam",
                executable="lidar_imu_slam_node",
                name="lidar_imu_slam_node",
                parameters=[
                    slam_config,
                    {
                        "use_sim_time": use_sim_time,
                    },
                ],
                condition=IfCondition(equals("slam_mode", "lidar_imu")),
                output="screen",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(semantic_pipeline_launch),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "detector_mode": detector_mode,
                    "yolo_detector_config": yolo_detector_config,
                    "detector_classes_config": detector_classes_config,
                    "semantic_fusion_config": semantic_fusion_config,
                    "semantic_memory_config": semantic_memory_config,
                }.items(),
                condition=IfCondition(start_semantic_pipeline),
            ),
            Node(
                package="monolidar_25d_memory",
                executable="semantic_25d_renderer_node",
                name="semantic_25d_renderer_node",
                parameters=[
                    semantic_memory_config,
                    {
                        "use_sim_time": use_sim_time,
                        "semantic_objects_topic": "/semantic_objects",
                        "semantic_25d_markers_topic": "/semantic_25d_markers",
                        "semantic_25d_points_topic": "/semantic_25d_points",
                        "frame_id": "map",
                    },
                ],
                condition=IfCondition(start_semantic_renderer),
                output="screen",
            ),
        ]
    )
