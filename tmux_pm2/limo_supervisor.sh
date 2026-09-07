#!/usr/bin/env bash
set -Eeuo pipefail

SESSION_NAME="limo_sys"
ROBOT_CONTROL_SCRIPT="${HOME}/limo_scripts/limo_tmux.sh"

shutdown_robot() {
  trap - INT TERM HUP
  echo "[INFO] PM2 종료 신호 수신. LIMO 시스템을 안전하게 종료합니다."
  "${ROBOT_CONTROL_SCRIPT}" stop || true
  exit 0
}

restart_robot() {
  local reason="$1"
  echo "[ERROR] ${reason}" >&2
  echo "[INFO] 에러 감지됨! 기존 세션 정리 후 PM2 재시작을 요청합니다." >&2
  "${ROBOT_CONTROL_SCRIPT}" stop || true
  exit 1
}

is_window_alive() {
  local window_name="$1"
  local pane_dead
  pane_dead="$(tmux display-message -p -t "${SESSION_NAME}:${window_name}" '#{pane_dead}' 2>/dev/null || true)"
  [[ "${pane_dead}" == "0" ]]
}

trap shutdown_robot INT TERM HUP

# 1. 네트워크(와이파이) 연결 대기 (최대 120초)
for ((count = 1; count <= 60; count++)); do
  if ip route show default 2>/dev/null | grep -qE '^default[[:space:]]'; then
    echo "[OK] 네트워크가 준비되었습니다!"
    break
  fi
  echo "[WAIT] 네트워크 대기 중... (${count}/60)"
  sleep 2
done

# 2. 찌꺼기 세션 정리 후 부팅
"${ROBOT_CONTROL_SCRIPT}" stop >/dev/null 2>&1 || true
echo "[INFO] LIMO 자율주행 시스템(tmux)을 시작합니다."
"${ROBOT_CONTROL_SCRIPT}" boot

# 3. 무한 감시 루프 (5초 주기)
while true; do
  if ! tmux has-session -t "${SESSION_NAME}" 2>/dev/null; then
    restart_robot "tmux 세션 전체가 증발했습니다."
  fi

  # 현재는 'bringup' 창만 감시합니다. (나중에 nav2 mission 등 추가)
  for window_name in bringup; do
    if ! is_window_alive "${window_name}"; then
      restart_robot "중요 프로세스 사망: ${window_name} 창이 종료되었습니다."
    fi
  done

  sleep 5
done
