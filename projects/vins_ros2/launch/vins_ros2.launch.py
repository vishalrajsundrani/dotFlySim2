from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_file = LaunchConfiguration("config_file")
    default_config = PathJoinSubstitution(
        [FindPackageShare("vins_ros2"), "config", "vins_sim.yaml"]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value=default_config,
            description="VINS YAML config (wrapper topics are set there)",
        ),
        Node(
            package="vins_ros2",
            executable="vins_node",
            name="vins_estimator",
            output="screen",
            parameters=[{"config_file": config_file}],
        ),
    ])
