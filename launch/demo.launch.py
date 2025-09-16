#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS 2 Humble launch: obstacle_detector demo
- rosbag2 재생(옵션, --loop/--clock)
- TF static transform 3개
- scans_merger -> obstacle_extractor -> obstacle_tracker -> obstacle_publisher
- RViz2 구성 파일 로드
주의:
  • ROS1 .bag은 rosbag2로 바로 재생되지 않습니다. (rosbag2 포맷의 디렉토리/metadata.yaml 필요)
  • 이 레포는 scans_merger를 별도 패키지(예: scan_merger_2)로 분리했습니다.
"""

from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression, TextSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError

def _first_existing_share(pkgnames):
    for name in pkgnames:
        try:
            return get_package_share_directory(name)
        except PackageNotFoundError:
            continue
    raise PackageNotFoundError(f"None of these packages found: {pkgnames}")

def _resolve_default_bag_dir(obst_share: Path) -> str:
    """
    resources/ 안에서 rosbag2 디렉토리를 추정합니다.
    - metadata.yaml 이 들어있는 디렉토리를 우선 선택
    - 없으면 빈 문자열 반환(=재생 생략)
    """
    cand_dirs = []
    res = obst_share / "resources"
    if res.exists():
        # 'scans_demo*' 하위에서 metadata.yaml 포함한 디렉토리 탐색
        for p in res.iterdir():
            if p.is_dir() and (p / "metadata.yaml").exists():
                cand_dirs.append(p)
    return str(cand_dirs[0]) if cand_dirs else ""

def generate_launch_description():

    # ---- Launch args
    use_sim_time   = LaunchConfiguration("use_sim_time")
    play_bag       = LaunchConfiguration("play_bag")
    bag_path_arg   = LaunchConfiguration("bag")
    obstacle_pkg   = LaunchConfiguration("obstacle_pkg")
    scan_merger_pkg= LaunchConfiguration("scan_merger_pkg")

    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time", default_value="true",
        description="Use simulated time from /clock (rosbag2 or simulator)."
    )
    declare_play_bag = DeclareLaunchArgument(
        "play_bag", default_value="false",
        description="If true, play a rosbag2 dataset (directory with metadata.yaml)."
    )
    declare_obstacle_pkg = DeclareLaunchArgument(
        "obstacle_pkg", default_value="obstacle_detector_2",
        description="Package name that provides obstacle_extractor/tracker/publisher nodes."
    )
    declare_scan_merger_pkg = DeclareLaunchArgument(
        "scan_merger_pkg", default_value="scan_merger_2",
        description="Package name that provides laser_scan merger node."
    )

    # obstacle_detector(_2) share dir과 기본 RViz 설정/Bag 경로 계산
    def _late_setup(context, *args, **kwargs):
        # 패키지 share 찾기 (둘 중 설치된 쪽 사용)
        obst_share = Path(_first_existing_share(["obstacle_detector_2", "obstacle_detector"]))
        rviz_cfg = str(obst_share / "resources" / "obstacle_detector.rviz")

        # bag 경로: 인자로 주어지면 그대로, 비었으면 resources에서 자동 탐색
        bag_from_arg = bag_path_arg.perform(context)
        default_bag_dir = _resolve_default_bag_dir(obst_share)
        bag_dir = bag_from_arg if bag_from_arg else default_bag_dir

        nodes = []

        # 실행 스레드 힌트(멀티스레드 노드들이 많은 파이프라인에서 유용)
        nodes.append(SetEnvironmentVariable(name="RCUTILS_COLORIZED_OUTPUT", value="1"))

        # --- rosbag2 player (옵션)
        if IfCondition(play_bag).evaluate(context):
            if bag_dir:
                nodes.append(
                    Node(
                        package="rosbag2_transport",
                        executable="play",
                        name="scans_demo",
                        output="screen",
                        arguments=[bag_dir, "--loop", "--clock"],  # ros2 bag play <dir> --loop --clock
                    )
                )
            else:
                # bag 재생이 true인데 디폴트 디렉토리를 못 찾은 경우, 경고만 출력하고 계속
                nodes.append(
                    Node(
                        package="rosbag2_transport",
                        executable="info",  # 가벼운 no-op 대용
                        name="scans_demo_info",
                        output="screen",
                        arguments=[],
                        condition=IfCondition(TextSubstitution(text="false")),
                    )
                )

        # --- TF static transforms
        nodes += [
            Node(
                package="tf2_ros", executable="static_transform_publisher", name="map_to_scanner_base",
                arguments=["0", "0", "0", "0", "0", "0", "map", "robot"],
                output="screen"
            ),
            Node(
                package="tf2_ros", executable="static_transform_publisher", name="scanner_base_to_front_scanner",
                arguments=["0.23565", "-0.0005", "0.06795", "0", "0", "0", "robot", "front_scanner"],
                output="screen"
            ),
            Node(
                package="tf2_ros", executable="static_transform_publisher", name="scanner_base_to_rear_scanner",
                arguments=["-0.23832", "0.00542", "0.09888", "3.141592", "0", "0", "robot", "rear_scanner"],
                output="screen"
            )
        ]

        # 공통 파라미터(가능한 노드에만 적용됨)
        common_params = [{"use_sim_time": PythonExpression([use_sim_time])}]

        # --- scans_merger (ROS2에서는 별도 패키지, PointCloud2를 퍼블리시)
        nodes.append(
            Node(
                package=scan_merger_pkg.perform(context),
                executable="laser_scan_merger_node",  # 보편적 실행 파일명 패턴
                name="scans_merger",
                output="screen",
                parameters=common_params + [
                    {"active": True,
                     "publish_scan": False,
                     "publish_pcl": True,
                     "ranges_num": 1000,
                     "min_scanner_range": 0.05,
                     "max_scanner_range": 10.0,
                     "min_x_range": -10.0,
                     "max_x_range": 10.0,
                     "min_y_range": -10.0,
                     "max_y_range": 10.0,
                     "fixed_frame_id": "map",
                     "target_frame_id": "robot"}
                ],
                # 토픽명은 기본값 사용(front_scan, rear_scan, pcl 등)
            )
        )

        # --- obstacle_extractor
        nodes.append(
            Node(
                package=obstacle_pkg.perform(context),
                executable="obstacle_extractor_node",
                name="obstacle_extractor",
                output="screen",
                parameters=common_params + [
                    {"active": True,
                     "use_scan": False,
                     "use_pcl": True,
                     "use_split_and_merge": True,
                     "circles_from_visibles": True,
                     "discard_converted_segments": True,
                     "transform_coordinates": True,
                     "min_group_points": 5,
                     "max_group_distance": 0.1,
                     "distance_proportion": 0.00628,
                     "max_split_distance": 0.2,
                     "max_merge_separation": 0.2,
                     "max_merge_spread": 0.2,
                     "max_circle_radius": 0.6,
                     "radius_enlargement": 0.3,
                     "frame_id": "map"}
                ],
                # 입력: pcl (scans_merger 출력), 출력: raw_obstacles
            )
        )

        # --- obstacle_tracker (tracked_obstacles -> obstacles 로 remap)
        nodes.append(
            Node(
                package=obstacle_pkg.perform(context),
                executable="obstacle_tracker_node",
                name="obstacle_tracker",
                output="screen",
                parameters=common_params + [
                    {"active": True,
                     "loop_rate": 100.0,
                     "tracking_duration": 2.0,
                     "min_correspondence_cost": 0.6,
                     "std_correspondence_dev": 0.15,
                     "process_variance": 0.1,
                     "process_rate_variance": 0.1,
                     "measurement_variance": 1.0,
                     "frame_id": "map"}
                ],
                remappings=[("tracked_obstacles", "obstacles")]
            )
        )

        # --- obstacle_publisher (데모용 정적 객체 벡터 파라미터 포함)
        nodes.append(
            Node(
                package=obstacle_pkg.perform(context),
                executable="obstacle_publisher_node",
                name="obstacle_publisher",
                output="screen",
                parameters=common_params + [
                    {"active": False,
                     "reset": False,
                     "fusion_example": False,
                     "fission_example": False,
                     "loop_rate": 10.0,
                     "radius_margin": 0.25,
                     "x_vector":  [-3.0, -2.5, -2.5, -1.0, -1.0, -0.5, 2.5, 0.2, 2.0, 4.5, 4.0, 1.5],
                     "y_vector":  [ 1.5,  0.0, -2.5,  3.0,  1.0, -4.0,-3.0,-0.9, 0.0, 0.0, 2.0, 2.0],
                     "r_vector":  [ 0.5,  0.5,  1.5,  0.5,  0.7,  0.5, 1.5, 0.7, 0.7, 1.0, 0.5, 1.0],
                     "vx_vector": [ 0.0]*12,
                     "vy_vector": [ 0.0]*12,
                     "frame_id": "map"}
                ],
            )
        )

        # --- RViz2
        nodes.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz",
                output="screen",
                arguments=["-d", rviz_cfg],
                parameters=common_params
            )
        )
        return nodes

    return LaunchDescription([
        declare_use_sim_time,
        declare_play_bag,
        DeclareLaunchArgument(
            "bag",
            default_value="",
            description="rosbag2 dataset directory (metadata.yaml 포함). 비어있으면 패키지 resources에서 자동 탐색을 시도."
        ),
        declare_obstacle_pkg,
        declare_scan_merger_pkg,

        # 멀티스레드 실행기에서 로그 색상 켜기
        SetEnvironmentVariable(name="RCUTILS_COLORIZED_OUTPUT", value="1"),

        # 지연 설정: 패키지 share, 디폴트 bag 디렉토리, 각 노드 생성
        OpaqueFunction(function=_late_setup),
    ])
