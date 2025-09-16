#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # ---- Launch args
    use_sim_time     = LaunchConfiguration("use_sim_time")
    scan_topic       = LaunchConfiguration("scan_topic")
    frame_id         = LaunchConfiguration("frame_id")
    start_delay_sec  = LaunchConfiguration("start_delay_sec")

    # tracker/publisher 옵션
    enable_tracker   = LaunchConfiguration("enable_tracker")
    tracker_active   = LaunchConfiguration("tracker_active")
    tracker_sensor_rate = LaunchConfiguration("tracker_sensor_rate")
    tracker_comp_vel = LaunchConfiguration("tracker_compensate_robot_velocity")

    enable_publisher = LaunchConfiguration("enable_publisher")
    enable_rviz      = LaunchConfiguration("enable_rviz")

    # 1) 장애물 추출기 (LaserScan 한 개 사용)
    extractor_node = Node(
        package="obstacle_detector",
        executable="obstacle_extractor_node",
        name="obstacle_extractor",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,

            "active": True,
            "use_scan": True,
            "use_pcl": False,

            "use_split_and_merge": True,
            "circles_from_visibles": True,
            "discard_converted_segments": True,
            "transform_coordinates": True,
            
            # ADD
            "min_circle_arc_angle": 0.40,
            "circle_segment_clearance": 0.2,
            "min_wall_length_for_veto": 0.6,
            # "min_x_limit": -10.0,
            # "max_x_limit":  10.0,
            # "min_y_limit": -10.0,
            # "max_y_limit":  10.0,

            "min_group_points": 6,
            "max_group_distance": 0.22,
            "distance_proportion": 0.00628, # lidar angle increment
            "max_split_distance": 0.13,
            "max_merge_separation": 0.20,
            "max_merge_spread": 0.12,
            "max_circle_radius": 0.6,
            "radius_enlargement": 0.12,

            "frame_id": frame_id,   # 보통 map(Nav2+AMCL), 필요시 odom
        }],
        remappings=[("scan", scan_topic)],
    )

    # 2) 트래커 (KF 속도 추정 + MarkerArray 시각화)
    tracker_node = Node(
        package="obstacle_detector",
        executable="obstacle_tracker_node",
        name="obstacle_tracker",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,

            "active": tracker_active,                 # 내부 active 파라미터
            "sensor_rate": tracker_sensor_rate,       # /scan 주기에 맞춤
            "loop_rate": 100.0,
            "tracking_duration": 3.0,
            "min_correspondence_cost": 0.8,
            "std_correspondence_dev": 0.15,
            "process_variance": 0.05,
            "process_rate_variance": 0.13,
            "measurement_variance": 0.6,
            "track_sticky_bonus": 0.15,   # 0.10~0.25 권장
            "dir_pen_min_disp":  0.20,    # 0.15~0.30 권장(가까우면 방향 페널티 약화)

            # ADD
            "cost_w_radius": 0.7,
            "cost_w_dir":    0.7,
            "enable_fusion": False,
            "publish_segment_velocity": False,   # 기본적으로 벽 속도 0

            "frame_id": frame_id,
            "copy_segments": True,
            "compensate_robot_velocity": tracker_comp_vel,  # true면 /odom을 구독하여 보정
        }],
        remappings=[("tracked_obstacles", "obstacles")],    # XML과 동일
        condition=IfCondition(enable_tracker),
    )

    # 3) (옵션) 데모 퍼블리셔 — 실제 센서 사용 시 기본 OFF
    publisher_node = Node(
        package="obstacle_detector",
        executable="obstacle_publisher_node",
        name="obstacle_publisher",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,

            "active": True,
            "reset": False,
            "fusion_example": False,
            "fission_example": False,

            "loop_rate": 10.0,
            "radius_margin": 0.25,

            "x_vector":  [-3.0, -2.5, -2.5, -1.0, -1.0, -0.5,  2.5, 0.2, 2.0, 4.5, 4.0, 1.5],
            "y_vector":  [ 1.5,  0.0, -2.5,  3.0,  1.0, -4.0, -3.0,-0.9, 0.0, 0.0, 2.0, 2.0],
            "r_vector":  [ 0.5,  0.5,  1.5,  0.5,  0.7,  0.5,  1.5, 0.7, 0.7, 1.0, 0.5, 1.0],
            "vx_vector": [ 0.0]*12,
            "vy_vector": [ 0.0]*12,

            "frame_id": frame_id,
        }],
        condition=IfCondition(enable_publisher),
    )

    # 4) (옵션) RViz2 — 기본 레이아웃로 기동
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(enable_rviz),
    )

    return LaunchDescription([
        # ---- 공통 인자
        DeclareLaunchArgument("use_sim_time",     default_value="true",  description="Use /clock"),
        DeclareLaunchArgument("scan_topic",       default_value="/scan", description="LaserScan topic"),
        DeclareLaunchArgument("frame_id",         default_value="map",   description="Target frame (map/odom/...)"),
        DeclareLaunchArgument("start_delay_sec",  default_value="3.0",   description="Delay before starting nodes (sec)"),

        # 트래커/퍼블리셔/RViz 토글 & 파라미터
        DeclareLaunchArgument("enable_tracker",   default_value="true",  description="Start obstacle_tracker"),
        DeclareLaunchArgument("tracker_active",   default_value="true",  description="Tracker 'active' param"),
        DeclareLaunchArgument("tracker_sensor_rate", default_value="5.0", description="Sensor rate [Hz] for tracker"),
        DeclareLaunchArgument("tracker_compensate_robot_velocity", default_value="false",
                              description="Compensate obstacle velocity by /odom (robot-frame use)"),
        DeclareLaunchArgument("enable_publisher", default_value="false", description="Start demo obstacle_publisher"),
        DeclareLaunchArgument("enable_rviz",      default_value="false", description="Start RViz2"),

        # 시작 지연 후 기동 (TF/clock 준비 시간 확보)
        TimerAction(period=start_delay_sec, actions=[extractor_node, tracker_node, publisher_node, rviz_node]),
    ])
