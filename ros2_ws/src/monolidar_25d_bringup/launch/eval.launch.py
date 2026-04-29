from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    output_csv = LaunchConfiguration("output_csv")
    eval_config = LaunchConfiguration("eval_config")
    publish_sim_ground_truth = LaunchConfiguration("publish_sim_ground_truth")
    sim_ground_truth_config = LaunchConfiguration("sim_ground_truth_config")
    publish_robot_ground_truth_from_tf = LaunchConfiguration("publish_robot_ground_truth_from_tf")
    sim_ground_truth_publish_period_s = LaunchConfiguration("sim_ground_truth_publish_period_s")
    default_eval_config = PathJoinSubstitution(
        [FindPackageShare("monolidar_25d_bringup"), "config", "eval.yaml"]
    )
    default_sim_ground_truth_config = PathJoinSubstitution(
        [
            FindPackageShare("monolidar_25d_perception"),
            "config",
            "oracle_objects_height_test.json",
        ]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use simulation time when /clock is available.",
            ),
            DeclareLaunchArgument(
                "eval_config",
                default_value=default_eval_config,
                description="Parameter file for evaluation_node.",
            ),
            DeclareLaunchArgument(
                "output_csv",
                default_value="results/eval_metrics.csv",
                description="CSV file for evaluation metrics. Relative paths resolve from the launch cwd.",
            ),
            DeclareLaunchArgument(
                "publish_sim_ground_truth",
                default_value="false",
                description=(
                    "Start the evaluation-only controlled-world ground-truth publisher. "
                    "These topics are forbidden for SLAM, fusion, memory, and rendering."
                ),
            ),
            DeclareLaunchArgument(
                "sim_ground_truth_config",
                default_value=default_sim_ground_truth_config,
                description=(
                    "Controlled-world object descriptor JSON for "
                    "/sim/ground_truth/objects. Defaults to the height_test descriptor; "
                    "override it for other evaluation worlds."
                ),
            ),
            DeclareLaunchArgument(
                "publish_robot_ground_truth_from_tf",
                default_value="false",
                description=(
                    "Optionally publish /sim/ground_truth/robot from TF. Enable only "
                    "when TF is Gazebo/control truth, not an estimated SLAM transform."
                ),
            ),
            DeclareLaunchArgument(
                "sim_ground_truth_publish_period_s",
                default_value="1.0",
                description="Publish period for evaluation-only ground-truth topics.",
            ),
            Node(
                package="monolidar_25d_eval",
                executable="sim_ground_truth_publisher_node.py",
                name="sim_ground_truth_publisher_node",
                condition=IfCondition(publish_sim_ground_truth),
                output="screen",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "object_config_path": sim_ground_truth_config,
                        "objects_topic": "/sim/ground_truth/objects",
                        "robot_topic": "/sim/ground_truth/robot",
                        "map_frame_id": "map",
                        "robot_gt_child_frame_id": "base_footprint",
                        "publish_robot_pose_from_tf": publish_robot_ground_truth_from_tf,
                        "publish_period_s": sim_ground_truth_publish_period_s,
                    },
                ],
            ),
            Node(
                package="monolidar_25d_eval",
                executable="evaluation_node",
                name="evaluation_node",
                output="screen",
                parameters=[
                    eval_config,
                    {
                        "use_sim_time": use_sim_time,
                        "output_csv": output_csv,
                    },
                ],
            ),
        ]
    )
