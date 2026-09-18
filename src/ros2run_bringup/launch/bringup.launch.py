import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """ros2run_bringup 전체 시스템 통합 Launch 생성 함수"""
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
        description="모의(Mock) 네비게이션 서버 사용 여부 (실제 주행시 false)",
    )

    declare_travel_time_cmd = DeclareLaunchArgument(
        "travel_time",
        default_value="10.0",
        description="가상 내비게이션 목표 지점 이동 소요 시간 (초 단위)",
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map",
        default_value=default_map_file,
        description="로딩할 지도(Map) YAML 파일 경로",
    )

    declare_route_id_cmd = DeclareLaunchArgument(
        "route_id", default_value="Corridor", description="순찰 경로 식별자(ID)"
    )

    declare_initial_state_cmd = DeclareLaunchArgument(
        "initial_state",
        default_value="IDLE",
        description="로봇 상태 머신의 초기 상태 (IDLE, PATROL 등)",
    )

    declare_use_hardware_cmd = DeclareLaunchArgument(
        "use_hardware",
        default_value="false",
        description="LIMO 하드웨어(Base, LiDAR, URDF, EKF) 통합 실행 여부 (단일 터미널 원터치 실행시 true)",
    )

    # Launch Configuration 변수 참조
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_mock = LaunchConfiguration("use_mock")
    travel_time = LaunchConfiguration("travel_time")
    map_yaml = LaunchConfiguration("map")
    route_id = LaunchConfiguration("route_id")
    initial_state = LaunchConfiguration("initial_state")
    use_hardware = LaunchConfiguration("use_hardware")

    # 0. LIMO 하드웨어 패키지 (Base, LiDAR, URDF, EKF) Launch 포함 (use_hardware가 true일 때 실행)
    limo_hardware_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare("ros2run_bringup"),
                        "launch",
                        "limo_hardware.launch.py",
                    ]
                )
            ]
        ),
        condition=IfCondition(use_hardware),
    )

    # 1. State Manager 패키지 Launch 포함
    state_manager_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare("ros2run_state_manager"),
                        "launch",
                        "state_manager.launch.py",
                    ]
                )
            ]
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "initial_state": initial_state,
            "route_id": route_id,
        }.items(),
    )

    # 2. Mission 패키지 Launch 포함
    mission_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [FindPackageShare("ros2run_mission"), "launch", "mission.launch.py"]
                )
            ]
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
        }.items(),
    )

    # 3. Navigation 패키지 Launch 포함
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare("ros2run_navigation"),
                        "launch",
                        "navigation.launch.py",
                    ]
                )
            ]
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "map": map_yaml,
        }.items(),
    )

    # 4. Patrol 패키지 Launch 포함
    patrol_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [FindPackageShare("ros2run_patrol"), "launch", "patrol.launch.py"]
                )
            ]
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "route_id": route_id,
        }.items(),
    )

    # 5. HMI (Audio/LED) 패키지 Launch 포함
    hmi_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [FindPackageShare("ros2run_hmi"), "launch", "hmi.launch.py"]
                )
            ]
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
        }.items(),
    )

    # 6. Safety 센서/환경 감시 패키지 Launch 포함
    safety_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [FindPackageShare("ros2run_safety"), "launch", "safety.launch.py"]
                )
            ]
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
        }.items(),
    )

    # 7. Docking 패키지 Launch 포함
    docking_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [FindPackageShare("ros2run_docking"), "launch", "docking.launch.py"]
                )
            ]
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
        }.items(),
    )

    # 8. ros2run_perception (perception.launch.py) 포함
    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare("ros2run_perception"),
                        "launch",
                        "perception.launch.py",
                    ]
                )
            ]
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
        }.items(),
    )

    # 실행 시작 로그 출력
    log_start = LogInfo(
        msg=[
            "=== [ros2run_bringup] 전체 시스템 통합 실행 시작 ===\n",
            " - use_sim_time: ",
            use_sim_time,
            "\n",
            " - use_mock: ",
            use_mock,
            "\n",
            " - travel_time: ",
            travel_time,
            "초\n",
            " - map: ",
            map_yaml,
            "\n",
            " - route_id: ",
            route_id,
            "\n",
            " - initial_state: ",
            initial_state,
        ]
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_use_mock_cmd)
    ld.add_action(declare_travel_time_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_route_id_cmd)
    ld.add_action(declare_initial_state_cmd)
    ld.add_action(declare_use_hardware_cmd)

    ld.add_action(log_start)
    ld.add_action(limo_hardware_launch)
    ld.add_action(state_manager_launch)
    ld.add_action(mission_launch)
    ld.add_action(navigation_launch)
    ld.add_action(patrol_launch)
    ld.add_action(hmi_launch)
    ld.add_action(safety_launch)
    ld.add_action(docking_launch)
    ld.add_action(perception_launch)

    return ld
