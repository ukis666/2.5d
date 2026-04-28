import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration


RECORD_TOPICS = [
    "/clock",
    "/tf",
    "/tf_static",
    "/scan",
    "/imu/data",
    "/camera/image_raw",
    "/camera/camera_info",
    "/detections",
    "/semantic_observations",
    "/semantic_objects",
    "/semantic_markers",
    "/map_25d_baseline_points",
    "/map_25d_baseline_markers",
    "/semantic_25d_points",
    "/semantic_25d_markers",
    "/map",
    "/odom",
    "/diagnostics",
    "/sim/ground_truth/robot",
    "/sim/ground_truth/objects",
]


def start_recorder(context, *args, **kwargs):
    output = LaunchConfiguration("output").perform(context)
    storage = LaunchConfiguration("storage").perform(context)

    output_parent = os.path.dirname(output)
    if output_parent:
        os.makedirs(output_parent, exist_ok=True)

    return [
        LogInfo(msg=f"Recording semantic 2.5D experiment bag to: {output}"),
        ExecuteProcess(
            cmd=[
                "ros2",
                "bag",
                "record",
                "--output",
                output,
                "--storage",
                storage,
                "--use-sim-time",
                "--disable-keyboard-controls",
                "--topics",
                *RECORD_TOPICS,
            ],
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "output",
                default_value="bags/semantic_25d_experiment",
                description="Output rosbag2 directory for the experiment recording.",
            ),
            DeclareLaunchArgument(
                "storage",
                default_value="mcap",
                description="rosbag2 storage backend. Jazzy supports mcap and sqlite3.",
            ),
            OpaqueFunction(function=start_recorder),
        ]
    )
