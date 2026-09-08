import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """
    ros2run_bringup 전용 RViz2 뷰어 Launch
    ======================================================================
    - Map (/map)
    - LaserScan (/scan)
    - Local & Global Costmaps
    - AMCL Pose & Particle Cloud
    - Robot Footprint & Path
    """
    nav2_bringup_dir = get_package_share_directory("nav2_bringup")
    default_rviz_config = os.path.join(
        nav2_bringup_dir, "rviz", "nav2_default_view.rviz"
    )

    declare_rviz_config_cmd = DeclareLaunchArgument(
        "rviz_config",
        default_value=default_rviz_config,
        description="불러올 RViz2 설정 파일 (.rviz) 전체 경로",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        output="screen",
    )

    return LaunchDescription([
        declare_rviz_config_cmd,
        rviz_node
    ])

