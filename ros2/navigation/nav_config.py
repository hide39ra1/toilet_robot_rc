"""Configuration for the Jazzy navigation nodes used by the prototype."""

import math
from pathlib import Path


COLLISION_SCAN_MAX_AGE = 0.70
COLLISION_SCAN_TOPIC = "/collision_scan"
GOAL_XY_TOLERANCE = 0.10
VEHICLE_LENGTH = 0.48
VEHICLE_WIDTH = 0.44
STOP_MARGIN = 0.05

# base_link is at the center of the wheel layout. +X is forward and +Y is left.
LIDAR_FORWARD = -0.22
LIDAR_LEFT = 0.20
LIDAR_YAW = math.pi


def protected_half_extents(length, width):
    return (round(length / 2 + STOP_MARGIN, 6), round(width / 2 + STOP_MARGIN, 6))


def parameters(args, map_path):
    vx, vy, wz = args.max_forward, args.max_sideways, args.max_turn
    half_x, half_y = protected_half_extents(args.length, args.width)
    footprint = str([[half_x, half_y], [half_x, -half_y], [-half_x, -half_y], [-half_x, half_y]])
    # Nav2 recomputes the inscribed radius from the polygon using floating point.
    inflation_radius = min(half_x, half_y) + 0.000001

    def costmap(frame, rolling):
        values = {
            "global_frame": frame, "robot_base_frame": "base_link", "rolling_window": rolling,
            "update_frequency": 10.0 if rolling else 3.0, "publish_frequency": 2.0,
            "footprint": footprint, "footprint_padding": 0.0,
            "transform_tolerance": 0.4, "always_send_full_costmap": True,
            "track_unknown_space": True,
            "plugins": ["static_layer", "obstacle_layer", "inflation_layer"],
            "static_layer": {"plugin": "nav2_costmap_2d::StaticLayer", "map_topic": "/map",
                             "map_subscribe_transient_local": True},
            "obstacle_layer": {"plugin": "nav2_costmap_2d::ObstacleLayer", "observation_sources": "scan",
                               "scan": {"topic": "/scan", "data_type": "LaserScan", "marking": True,
                                        "clearing": True, "obstacle_max_range": 3.5, "raytrace_max_range": 4.0}},
            "inflation_layer": {"plugin": "nav2_costmap_2d::InflationLayer",
                                "inflation_radius": inflation_radius, "cost_scaling_factor": 3.0},
        }
        if rolling:
            edge = max(4, math.ceil(2 * (max(half_x, half_y) + 1)))
            values.update(width=edge, height=edge, resolution=0.05)
        return {"ros__parameters": values}

    return {
        "map_server": {"ros__parameters": {"yaml_filename": str(map_path), "frame_id": "map"}},
        "amcl": {"ros__parameters": {
            "robot_model_type": "nav2_amcl::OmniMotionModel", "base_frame_id": "base_link",
            "global_frame_id": "map", "odom_frame_id": "odom", "scan_topic": "/scan",
            "tf_broadcast": True, "transform_tolerance": 0.35,
            "update_min_d": 0.04, "update_min_a": 0.06, "set_initial_pose": False,
        }},
        "planner_server": {"ros__parameters": {
            "planner_plugins": ["GridBased"], "expected_planner_frequency": 2.0,
            "GridBased": {"plugin": "nav2_navfn_planner::NavfnPlanner", "tolerance": 0.0,
                          "use_astar": True, "allow_unknown": False},
        }},
        "controller_server": {"ros__parameters": {
            "controller_frequency": 20.0, "odom_topic": "/odom_rf2o", "failure_tolerance": 0.6,
            "enable_stamped_cmd_vel": False, "min_x_velocity_threshold": 0.001,
            "min_y_velocity_threshold": 0.001, "min_theta_velocity_threshold": 0.001,
            "progress_checker_plugins": ["progress_checker"], "goal_checker_plugins": ["goal_checker"],
            "controller_plugins": ["FollowPath"],
            "progress_checker": {"plugin": "nav2_controller::PoseProgressChecker",
                                 "required_movement_radius": 0.06, "required_movement_angle": 0.10,
                                 "movement_time_allowance": 3.0},
            "goal_checker": {"plugin": "nav2_controller::SimpleGoalChecker", "stateful": False,
                             "xy_goal_tolerance": GOAL_XY_TOLERANCE, "yaw_goal_tolerance": 0.20},
            "FollowPath": {
                "plugin": "dwb_core::DWBLocalPlanner",
                "min_vel_x": 0.0, "max_vel_x": vx, "min_vel_y": -vy, "max_vel_y": vy,
                "max_vel_theta": wz, "min_speed_xy": 0.0, "max_speed_xy": max(vx, vy),
                "min_speed_theta": 0.0, "acc_lim_x": vx * 2, "acc_lim_y": vy * 2, "acc_lim_theta": wz * 2,
                "decel_lim_x": -vx * 2, "decel_lim_y": -vy * 2, "decel_lim_theta": -wz * 2,
                "vx_samples": 12, "vy_samples": 13, "vtheta_samples": 15, "sim_time": 1.5,
                "linear_granularity": 0.04, "angular_granularity": 0.04, "transform_tolerance": 0.4,
                "xy_goal_tolerance": GOAL_XY_TOLERANCE, "trans_stopped_velocity": 0.04, "stateful": False,
                "critics": ["RotateToGoal", "Oscillation", "ObstacleFootprint", "PathDist", "GoalDist"],
                "RotateToGoal": {"scale": 20.0}, "ObstacleFootprint": {"scale": 0.03},
                "PathDist": {"scale": 24.0}, "GoalDist": {"scale": 20.0},
            },
        }},
        "global_costmap": {"global_costmap": costmap("map", False)},
        "local_costmap": {"local_costmap": costmap("odom", True)},
        "bt_navigator": {"ros__parameters": {
            "global_frame": "map", "robot_base_frame": "base_link", "odom_topic": "/odom_rf2o",
            "default_nav_to_pose_bt_xml": str(Path(__file__).with_name("navigate.xml").resolve()),
            "error_code_names": ["compute_path_error_code", "follow_path_error_code"],
            "transform_tolerance": 0.4, "navigators": ["navigate_to_pose"],
            "navigate_to_pose": {"plugin": "nav2_bt_navigator::NavigateToPoseNavigator"},
        }},
        "collision_monitor": {"ros__parameters": {
            "base_frame_id": "base_link", "odom_frame_id": "odom", "enable_stamped_cmd_vel": False,
            "cmd_vel_in_topic": "/cmd_vel_nav", "cmd_vel_out_topic": "/cmd_vel",
            "state_topic": "/collision_monitor_state",
            # The input points are already corrected using the latest measured base transform.
            "base_shift_correction": False, "source_timeout": COLLISION_SCAN_MAX_AGE, "stop_pub_timeout": 1.0,
            "polygons": ["stop_zone"],
            "stop_zone": {"type": "polygon", "action_type": "stop", "min_points": 1,
                          "points": footprint},
            "observation_sources": ["scan"],
            "scan": {"type": "pointcloud", "topic": COLLISION_SCAN_TOPIC, "min_height": 0.0, "max_height": 0.01},
        }},
    }
