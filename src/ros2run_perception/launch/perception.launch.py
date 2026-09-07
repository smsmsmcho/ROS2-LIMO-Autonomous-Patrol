from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """ros2run_perception 패키지 전용 Launch 설명 생성 함수"""
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="시뮬레이션(Gazebo) 클록 사용 여부",
    )

    declare_flip_camera_cmd = DeclareLaunchArgument(
        "flip_camera",
        default_value="true",
        description="카메라 이미지 180도 상하반전(flip) 적용 여부",
    )

    declare_invert_rotation_cmd = DeclareLaunchArgument(
        "invert_rotation",
        default_value="false",
        description="P제어 회전 조향 방향 반전 여부",
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    flip_camera = LaunchConfiguration("flip_camera")
 

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_flip_camera_cmd)
    ld.add_action(declare_invert_rotation_cmd)

    return ld
