from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """ros2run_perception 패키지 전용 Launch 설명 생성 함수"""
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="시뮬레이션(Gazebo) 클록 사용 여부",
    )

    use_sim_time = LaunchConfiguration("use_sim_time")

    yolo_detection_node = Node(
        package="ros2run_perception",
        executable="yolo_detection_node",
        name="yolo_object_detection_node",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time},
        ],
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(yolo_detection_node)

    return ld
