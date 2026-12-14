"""LiDAR, vehicle TF and the fixed-map Nav2 stack."""

from pathlib import Path
from runpy import run_path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    params = LaunchConfiguration("params")
    lidar = LaunchConfiguration("lidar")
    odometry_only = LaunchConfiguration("odometry_only")
    # ROS launches this file by path, including when the mapping launcher includes it.
    geometry = run_path(str(Path(__file__).with_name("nav_config.py")))
    scan_relay = Path(__file__).with_name("scan_relay.py")
    localization = [
        ("nav2_map_server", "map_server", "map_server"),
        ("nav2_amcl", "amcl", "amcl"),
    ]
    navigation = [
        ("nav2_planner", "planner_server", "planner_server"),
        ("nav2_controller", "controller_server", "controller_server"),
        ("nav2_bt_navigator", "bt_navigator", "bt_navigator"),
        ("nav2_collision_monitor", "collision_monitor", "collision_monitor"),
    ]
    return LaunchDescription([
        DeclareLaunchArgument("params", default_value=""),
        DeclareLaunchArgument("lidar"),
        DeclareLaunchArgument("odometry_only", default_value="false"),
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--x", str(geometry["LIDAR_FORWARD"]), "--y", str(geometry["LIDAR_LEFT"]),
                        "--z", "0", "--yaw", str(geometry["LIDAR_YAW"]),
                        "--frame-id", "base_link", "--child-frame-id", "laser"]),
        Node(package="sllidar_ros2", executable="sllidar_node", name="sllidar_node", output="screen",
             remappings=[("scan", "/scan_raw")],
             parameters=[{"channel_type": "serial", "serial_port": ParameterValue(lidar, value_type=str),
                          "serial_baudrate": 115200, "frame_id": "laser",
                          "inverted": False, "angle_compensate": True}]),
        ExecuteProcess(cmd=[sys.executable, "-u", str(scan_relay)], name="scan_relay", output="screen"),
        Node(package="rf2o_laser_odometry", executable="rf2o_laser_odometry_node",
             name="rf2o_laser_odometry_node", output="screen",
             arguments=["--ros-args", "--log-level", "rf2o_laser_odometry_node:=warn"],
             parameters=[{"laser_scan_topic": "/scan", "odom_topic": "/odom_rf2o", "publish_tf": True,
                          "base_frame_id": "base_link", "odom_frame_id": "odom",
                          "init_pose_from_topic": "", "freq": 20.0}]),
        *(Node(package=package, executable=executable, name=name, parameters=[params], output="screen",
               condition=UnlessCondition(odometry_only),
               remappings=[("cmd_vel", "/cmd_vel_dwb")] if name == "controller_server" else [])
          for package, executable, name in localization + navigation),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="localization_manager",
             condition=UnlessCondition(odometry_only),
             parameters=[{"autostart": True, "node_names": [name for _, _, name in localization]}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager",
             condition=UnlessCondition(odometry_only),
             parameters=[{"autostart": False, "node_names": [name for _, _, name in navigation]}]),
    ])
