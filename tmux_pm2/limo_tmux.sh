#!/usr/bin/env bash
set -Eeuo pipefail

SESSION_NAME="limo_sys"
ROS_SETUP="/opt/ros/humble/setup.bash"
WEGO_WS="${HOME}/wego_ws/install/setup.bash"

# tmux 창에서 ROS 명령어를 실행하기 위한 헬퍼 함수
ros_shell() {
  local cmd="$1"
  # [추가됨] CycloneDDS 네트워크 설정을 위한 환경 변수
  local cyclone_envs="export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && export CYCLONEDDS_URI=file:///home/wego/.cyclone_settings.xml"
  
  # 기존 source 명령어들 뒤에 cyclone_envs를 함께 실행하도록 묶어줍니다.
  printf '/bin/bash -lc %q' "source ${ROS_SETUP} && source ${WEGO_WS} && ${cyclone_envs} && ${cmd}"
}

create_session() {
  tmux new-session -d -s "${SESSION_NAME}" -n bringup "bash"
  
  tmux set-option -t "${SESSION_NAME}" remain-on-exit on

  #tmux new-session -d -s "${SESSION_NAME}" -n bringup \
  #  "$(ros_shell 'exec ros2 launch limo_base limo_base.launch.py')"
  
  #tmux set-option -t "${SESSION_NAME}" remain-on-exit on

  # ==========================================================
  # [미구현 노드 주석 처리] 
  # 팀원 코드 완성시 아래 주석을 풀고 파일명을 수정
  # ==========================================================
  
  # 2. Nav2 창
  # tmux new-window -t "${SESSION_NAME}" -n nav2 \
  #   "$(ros_shell 'sleep 5 && exec ros2 launch team_navigation nav2.launch.py')"
  # tmux set-window-option -t "${SESSION_NAME}:nav2" remain-on-exit on

  # 3. Mission 창
  # tmux new-window -t "${SESSION_NAME}" -n mission \
  #   "$(ros_shell 'sleep 10 && exec ros2 run team_mission mission_node')"
  # tmux set-window-option -t "${SESSION_NAME}:mission" remain-on-exit on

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