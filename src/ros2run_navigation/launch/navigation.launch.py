import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_ros2run_navigation = get_package_share_directory("ros2run_navigation")
    default_map_file = os.path.join(
        pkg_ros2run_navigation, "config", "mod_project_map.yaml"
    )

    # 실행 인자(Launch Arguments) 선언
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="시뮬레이션(Gazebo) 클록 사용 여부",
    )

    declare_use_mock_cmd = DeclareLaunchArgument(
        "use_mock",
        default_value="false",
        description="실제 Nav2 대신 mock_nav_server 실행 여부 (기본값: false - 실제 주행)",
    )

    declare_travel_time_cmd = DeclareLaunchArgument(
        "travel_time",
        default_value="10.0",
        description="가상 내비게이션 목표 지점 이동 소요 시간 (초 단위)",
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map",
        default_value=default_map_file,
        description="로딩할 지도(Map) YAML 파일의 전체 경로",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart", default_value="true", description="Nav2 스택 자동 시작 여부"
    )

    # LIMO PRO Nav2 diff 드라이브 파라미터 파일 경로 설정 (map_server 블록 포함된 자체 설정 우선 사용)
    default_params_file = os.path.join(
        pkg_ros2run_navigation, "config", "diff_navigation_params.yaml"
    )
    if not os.path.exists(default_params_file):
        try:
            wego_nav_share_dir = get_package_share_directory("wego_2d_nav")
            default_params_file = os.path.join(
                wego_nav_share_dir, "params", "diff_navigation_params.yaml"
            )
        except Exception:
            default_params_file = os.path.expanduser(
                "~/wego_ws/src/wego_2d_nav/params/diff_navigation_params.yaml"
            )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=default_params_file,
        description="Nav2 커스텀 파라미터 YAML 파일의 전체 경로 (LIMO diff_navigation_params.yaml)",
    )

    # Launch Configurations
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_mock = LaunchConfiguration("use_mock")
    travel_time = LaunchConfiguration("travel_time")
    map_yaml = LaunchConfiguration("map")
    autostart = LaunchConfiguration("autostart")
    params_file = LaunchConfiguration("params_file")

    # 가짜 내비게이션 서버 노드 (use_mock이 true일 때 실행)
    mock_nav_server_node = Node(
        condition=IfCondition(use_mock),
        package="ros2run_navigation",
        executable="mock_nav_server",
        name="mock_nav_server",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "travel_time": travel_time,
            }
        ],
    )

    # ros2run_patrol의 ros_project_waypoints.yaml에서 initial_pose 읽어와서 시작 위치 파라미터로 주입
    start_x = -1.8036
    start_y = 10.9605
    start_yaw = -0.7105
    start_frame_id = "map"

    try:
        import yaml

        pkg_ros2run_patrol = get_package_share_directory("ros2run_patrol")
        waypoints_file = os.path.join(
            pkg_ros2run_patrol, "waypoints", "ros_project_waypoints.yaml"
        )
        if os.path.exists(waypoints_file):
            with open(waypoints_file, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f)
                if isinstance(data, dict):
                    init_pose = data.get("initial_pose", {})
                    start_x = float(init_pose.get("x", start_x))
                    start_y = float(init_pose.get("y", start_y))
                    start_yaw = float(init_pose.get("yaw", start_yaw))
                    start_frame_id = str(data.get("frame_id", start_frame_id))
    except Exception:
        pass

    # 실제 내비게이션 관리 노드 (use_mock이 false일 때 실행)
    navigation_manager_node = Node(
        condition=UnlessCondition(use_mock),
        package="ros2run_navigation",
        executable="navigation_manager",
        name="navigation_manager",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "autostart": autostart,
                "map": map_yaml,
                "start_x": start_x,
                "start_y": start_y,
                "start_yaw": start_yaw,
                "start_frame_id": start_frame_id,
            }
        ],
    )

    # 실제 Nav2 Bringup Launch (params_file 인자를 통해 LIMO diff_navigation_params.yaml 파라미터를 Nav2 스택 전체에 전달)
    nav2_stack_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [FindPackageShare("nav2_bringup"), "launch", "bringup_launch.py"]
                )
            ]
        ),
        condition=UnlessCondition(use_mock),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "autostart": autostart,
            "map": map_yaml,
            "params_file": params_file,
        }.items(),
    )

    log_start = LogInfo(
        msg=[
            "ros2run_navigation 실행 (use_mock: ",
            use_mock,
            ", map: ",
            map_yaml,
            ", params_file: ",
            params_file,
            ")",
        ]
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_use_mock_cmd)
    ld.add_action(declare_travel_time_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_params_file_cmd)

    ld.add_action(log_start)
    ld.add_action(mock_nav_server_node)
    ld.add_action(navigation_manager_node)
    ld.add_action(nav2_stack_launch)

    return ld
