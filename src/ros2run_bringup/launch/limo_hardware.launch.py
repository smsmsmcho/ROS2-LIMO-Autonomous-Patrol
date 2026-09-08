from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """
    LIMO PRO 하드웨어 통합 Bringup Launch
    ======================================================================
    리모 로봇 구동에 필요한 모든 필수 하드웨어 노드를 한 번에 실행합니다:
    1. limo_base        : 모터 제어, 엔코더 오도메트리(/odom), 배터리 전압(/limo_status)
    2. limo_description : 로봇 모델 및 URDF TF (base_footprint -> base_link -> laser_link)
    3. ydlidar          : 2D 라이다 센서 드라이버 (/scan)
    4. limo_ekf         : Robot Localization EKF (odom -> base_footprint/base_link TF)
    5. orbbec_camera    : (옵션, use_camera:=true) 카메라 영상 스트림 드라이버
    """

    declare_use_camera_cmd = DeclareLaunchArgument(
        "use_camera",
        default_value="true",
        description="카메라(Orbbec astra_stereo_u3) 노드 실행 여부 (기본값: true)",
    )
    use_camera = LaunchConfiguration("use_camera")

    # 1. LIMO Base (바퀴 모터, /odom, /limo_status)
    limo_base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [FindPackageShare("limo_base"), "launch", "limo_base.launch.py"]
                )
            ]
        )
    )

    # 2. LIMO Description (URDF 로봇 모델 및 링크 TF)
    load_urdf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare("limo_description"),
                        "launch",
                        "load_urdf.launch.py",
                    ]
                )
            ]
        )
    )

    # 3. YDLiDAR (/scan)
    ydlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare("ydlidar_ros2_driver"),
                        "launch",
                        "ydlidar.launch.py",
                    ]
                )
            ]
        )
    )

    # 4. Robot Localization (EKF: odom -> base_link TF)
    limo_ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare("robot_localization"),
                        "launch",
                        "limo_ekf_launch.py",
                    ]
                )
            ]
        )
    )

    # 5. 카메라 센서 (옵션)
    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare("orbbec_camera"),
                        "launch",
                        "astra_stereo_u3.launch.py",
                    ]
                )
            ]
        ),
        condition=IfCondition(use_camera),
    )

    log_start = LogInfo(
        msg=[
            "=== [ros2run_bringup] LIMO PRO 하드웨어 통합 실행 시작 ===\n",
            " - 1. LIMO Base (limo_base.launch.py)\n",
            " - 2. LIMO URDF (load_urdf.launch.py)\n",
            " - 3. YDLiDAR (/scan)\n",
            " - 4. EKF (limo_ekf_launch.py)\n",
            " - 5. Camera: ",
            use_camera,
        ]
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_camera_cmd)
    ld.add_action(log_start)
    ld.add_action(limo_base_launch)
    ld.add_action(load_urdf_launch)
    ld.add_action(ydlidar_launch)
    ld.add_action(limo_ekf_launch)
    ld.add_action(camera_launch)

    return ld

