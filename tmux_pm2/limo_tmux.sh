#!/usr/bin/env bash
set -Eeuo pipefail

SESSION_NAME="limo_sys"
ROS_SETUP="/opt/ros/humble/setup.bash"
WEGO_WS="${HOME}/wego_ws/install/setup.bash"
PROJECT_WS="${HOME}/ros2run_main_project_02/install/setup.bash" 

# tmux 창에서 ROS 명령어를 실행하기 위한 헬퍼 함수
ros_shell() {
  local cmd="$1"
  # CycloneDDS 세팅 경로
  local cyclone_envs="export CYCLONEDDS_URI=file:///home/wego/.cyclone_dds/cyclone_settings.xml"
  
  
  printf '/bin/bash -lc %q' "source ${ROS_SETUP} && source ${WEGO_WS} && source ${PROJECT_WS} && ${cyclone_envs} && ${cmd}"
}

create_session() {
  # 1. 기본 껍데기
  tmux new-session -d -s "${SESSION_NAME}" -n base "bash"
  tmux set-option -t "${SESSION_NAME}" remain-on-exit on

  # 2. 하드웨어 브링업
  tmux new-window -t "${SESSION_NAME}" -n hw_bringup \
    "$(ros_shell 'exec ros2 launch ros2run_bringup limo_hardware.launch.py')"
  tmux set-window-option -t "${SESSION_NAME}:hw_bringup" remain-on-exit on

  # 3. 프로젝트 브링업
  tmux new-window -t "${SESSION_NAME}" -n sys_bringup \
    "$(ros_shell 'sleep 5 && exec ros2 launch ros2run_bringup bringup.launch.py')"
  tmux set-window-option -t "${SESSION_NAME}:sys_bringup" remain-on-exit on

  echo "[OK] LIMO tmux 세션(${SESSION_NAME}) 생성 완료!"
}

COMMAND="${1:-start}"

case "${COMMAND}" in
  start)
    if ! tmux has-session -t "${SESSION_NAME}" 2>/dev/null; then
      create_session
    fi
    exec tmux attach-session -t "${SESSION_NAME}"
    ;;
  boot)
    if ! tmux has-session -t "${SESSION_NAME}" 2>/dev/null; then
      create_session
    else
      echo "${SESSION_NAME} 세션이 이미 실행 중입니다."
    fi
    ;;
  attach)
    exec tmux attach-session -t "${SESSION_NAME}"
    ;;
  stop)
    tmux kill-session -t "${SESSION_NAME}" 2>/dev/null || true
    echo "${SESSION_NAME} 세션을 종료했습니다."
    ;;
  *)
    echo "사용법: $0 {start|boot|attach|stop}" >&2
    exit 2
    ;;
esac