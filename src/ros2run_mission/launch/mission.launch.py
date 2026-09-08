from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """ros2run_mission 패키지의 mission_manager 노드 Launch 생성 함수"""

    # 실행 인자(Launch Arguments) 선언
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='시뮬레이션(Gazebo) 클록 사용 여부'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')

    # mission_manager 노드 설정
    mission_manager_node = Node(
        package='ros2run_mission',
        executable='mission_manager',
        name='mission_manager',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
        }]
    )

    # 실행 시작 로그 출력
    log_info = LogInfo(msg=['ros2run_mission (mission_manager) 노드를 실행합니다.'])

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(log_info)
    ld.add_action(mission_manager_node)

    return ld
