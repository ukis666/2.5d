from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    output_csv = LaunchConfiguration("output_csv")
    eval_config = LaunchConfiguration("eval_config")
    default_eval_config = PathJoinSubstitution(
        [FindPackageShare("monolidar_25d_bringup"), "config", "eval.yaml"]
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
