import os
import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def get_running_pids(keywords):
    """현재 런치 및 부모 프로세스를 제외하고 keyword가 포함된 실행 중인 PID 목록 반환"""
    if isinstance(keywords, str):
        keywords = [keywords]
    current_pid = os.getpid()
    parent_pid = os.getppid()
    found = []
    for kw in keywords:
        try:
            output = subprocess.check_output(
                ["pgrep", "-f", kw],
                text=True,
                stderr=subprocess.DEVNULL,
            ).strip()
            pids = [
                int(p)
                for p in output.split()
                if int(p) not in (current_pid, parent_pid)
            ]
            found.extend(pids)
        except (subprocess.CalledProcessError, FileNotFoundError, ValueError):
            pass
    return sorted(list(set(found)))


def generate_launch_description():
    """
    LIMO PRO 하드웨어 통합 Bringup Launch (중복 방지 방어 코드 내장)
    ======================================================================
    리모 로봇 구동에 필요한 모든 필수 하드웨어 노드를 실행합니다:
    1. limo_base        : 모터 제어, 엔코더 오도메트리(/odom), 배터리 전압(/limo_status)
    2. limo_description : 로봇 모델 및 URDF TF (base_footprint -> base_link -> laser_link)
    3. ydlidar          : 2D 라이다 센서 드라이버 (/scan)
    4. limo_ekf         : Robot Localization EKF (odom -> base_footprint/base_link TF)
    5. orbbec_camera    : (옵션, use_camera:=true) 카메라 영상 스트림 드라이버

    ※ 방어 코드:
      pm2, tmux, 백그라운드 터미널에 이미 실행 중인 하드웨어 노드가 있다면
      직렬 포트 충돌(Device busy) 및 중복 노드 생성을 방지하기 위해 해당 런치를 자동으로 건너뜁니다(SKIP).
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

    # 하드웨어 컴포넌트별 프로세스 실행 여부 검사 (중복 방어)
    base_pids = get_running_pids(["limo_base.launch.py", "limo_base/limo_base"])
    urdf_pids = get_running_pids(
        ["load_urdf.launch.py", "robot_state_publisher/robot_state_publisher"]
    )
    lidar_pids = get_running_pids(["ydlidar.launch.py", "ydlidar_ros2_driver"])
    ekf_pids = get_running_pids(["limo_ekf_launch.py", "robot_localization/ekf_node"])
    camera_pids = get_running_pids(
        ["astra_stereo_u3.launch.py", "astra_camera", "orbbec_camera"]
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_camera_cmd)

    # 기동 상태 요약 로그 및 개별 액션 목록 구성
    log_lines = [
        "\n======================================================================",
        " [ros2run_bringup] LIMO PRO 하드웨어 통합 Bringup (중복 방지 가동)",
        "----------------------------------------------------------------------",
    ]
    actions_to_add = []

    # 1. LIMO Base
    if base_pids:
        log_lines.append(
            f" - [1] LIMO Base   : [중복 방지: SKIP] (실행 중 PID: {base_pids})"
        )
        actions_to_add.append(
            LogInfo(
                msg=f"[ros2run_bringup] [방어 코드] limo_base가 이미 실행 중입니다 (PID: {base_pids}). 중복 실행을 건너뜁니다."
            )
        )
    else:
        log_lines.append(" - [1] LIMO Base   : [신규 실행: LAUNCH]")
        actions_to_add.append(limo_base_launch)

    # 2. LIMO URDF
    if urdf_pids:
        log_lines.append(
            f" - [2] LIMO URDF   : [중복 방지: SKIP] (실행 중 PID: {urdf_pids})"
        )
        actions_to_add.append(
            LogInfo(
                msg=f"[ros2run_bringup] [방어 코드] load_urdf가 이미 실행 중입니다 (PID: {urdf_pids}). 중복 실행을 건너뜁니다."
            )
        )
    else:
        log_lines.append(" - [2] LIMO URDF   : [신규 실행: LAUNCH]")
        actions_to_add.append(load_urdf_launch)

    # 3. YDLiDAR
    if lidar_pids:
        log_lines.append(
            f" - [3] YDLiDAR     : [중복 방지: SKIP] (실행 중 PID: {lidar_pids})"
        )
        actions_to_add.append(
            LogInfo(
                msg=f"[ros2run_bringup] [방어 코드] ydlidar가 이미 실행 중입니다 (PID: {lidar_pids}). 중복 실행을 건너뜁니다."
            )
        )
    else:
        log_lines.append(" - [3] YDLiDAR     : [신규 실행: LAUNCH]")
        actions_to_add.append(ydlidar_launch)

    # 4. LIMO EKF
    if ekf_pids:
        log_lines.append(
            f" - [4] LIMO EKF    : [중복 방지: SKIP] (실행 중 PID: {ekf_pids})"
        )
        actions_to_add.append(
            LogInfo(
                msg=f"[ros2run_bringup] [방어 코드] limo_ekf가 이미 실행 중입니다 (PID: {ekf_pids}). 중복 실행을 건너뜁니다."
            )
        )
    else:
        log_lines.append(" - [4] LIMO EKF    : [신규 실행: LAUNCH]")
        actions_to_add.append(limo_ekf_launch)

    # 5. Camera
    if camera_pids:
        log_lines.append(
            f" - [5] Camera      : [중복 방지: SKIP] (실행 중 PID: {camera_pids})"
        )
        actions_to_add.append(
            LogInfo(
                msg=f"[ros2run_bringup] [방어 코드] camera가 이미 실행 중입니다 (PID: {camera_pids}). 중복 실행을 건너뜁니다."
            )
        )
    else:
        log_lines.append(" - [5] Camera      : [신규 실행: LAUNCH] (use_camera 조건부)")
        actions_to_add.append(camera_launch)

    log_lines.append(
        "======================================================================"
    )

    # 시작 시 전체 상태 요약 배너 먼저 출력 후 개별 액션 추가
    ld.add_action(LogInfo(msg="\n".join(log_lines)))
    for act in actions_to_add:
        ld.add_action(act)

    return ld
