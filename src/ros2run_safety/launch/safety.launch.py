from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock if true",
    )
  
    network_safety_monitor = Node(
        package="ros2run_safety",
        executable="network_safety_monitor",
        name="network_safety_monitor",
        output="screen",
    )

    network_controller = Node(
        package="ros2run_safety",
        executable="network_controller",
        name="network_controller",
        output="screen",
    )
    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time)
    ld.add_action(network_safety_monitor)
    ld.add_action(network_controller)

    return ld
