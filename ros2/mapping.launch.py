"""Use the project's scan pipeline with the mapping team's SLAM configuration."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    stack = Path(__file__).with_name("navigation") / "stack.launch.py"
    mapping = PathJoinSubstitution([
        FindPackageShare("toilet_robot_mapping"), "launch", "mapping.launch.py",
    ])
    return LaunchDescription([
        DeclareLaunchArgument("lidar"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(stack)),
            launch_arguments={"lidar": LaunchConfiguration("lidar"), "odometry_only": "true"}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(mapping),
            launch_arguments={"start_lidar": "false", "mask_rear": "false", "odometry_source": "external",
                              "use_rviz": LaunchConfiguration("use_rviz")}.items(),
        ),
    ])
