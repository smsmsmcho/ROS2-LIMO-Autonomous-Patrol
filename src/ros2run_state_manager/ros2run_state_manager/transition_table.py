"""
robot_state_manager/transition_table.py

Robot State Transition Table
============================

RobotStateMachine에서 사용하는 상태 전이 규칙이다.

Key
    (현재 상태, Event)

Value
    다음 상태(RobotState)

※ 상태(State)만 정의한다.
※ 실제 동작(Service / Action 호출)은 robot_state_manager에서 수행한다.
"""

from .events import Event
from .states import RobotState

GLOBAL_TRANSITIONS = {
    # 어떤 상태(ANY)에서든 해당 이벤트 발생 시 전이되는 공통 전이 규칙
    # (CONNECTION_LOST는 자율 주행 지속을 위해 전역 전이에서 제외되며, REMOTE_CONTROL에서만 EMERGENCY_STOP으로 전이됨)
    Event.EMERGENCY: RobotState.EMERGENCY_STOP,
    Event.SYSTEM_ERROR: RobotState.ERROR,
    Event.RC_REMOTE: RobotState.REMOTE_CONTROL,
}

TRANSITIONS = {
    # ==========================================================
    # STARTUP
    #
    # STARTUP
    #   │ 시스템 초기화 완료
    #   ▼
    # STANDBY
    # ==========================================================
    (
        RobotState.STARTUP,
        Event.BOOT_COMPLETED,
    ): RobotState.STANDBY,
    # ==========================================================
    # STANDBY
    #
    # STANDBY
    #   ├─ 미션 시작
    #   │      ↓
    #   │ MISSION
    #   │
    #   └─ 시스템 오류
    #          ↓
    #        ERROR
    # ==========================================================
    (
        RobotState.STANDBY,
        Event.START_MISSION,
    ): RobotState.MISSION,
    (
        RobotState.STANDBY,
        Event.ADMIN_RETURN_HOME,
    ): RobotState.RETURN_HOME,
    (
        RobotState.STANDBY,
        Event.SYSTEM_ERROR,
    ): RobotState.ERROR,
    (
        RobotState.STANDBY,
        Event.ADMIN_REMOTE,
    ): RobotState.REMOTE_CONTROL,
    # ==========================================================
    # MISSION
    #
    # MISSION
    #   ├─ 정상 주행 중
    #   │      ↓
    #   │ (MissionManager가 단위 작업 수행)
    #   │
    #   ├─ 미션 완료
    #   │      ↓
    #   │ RETURN_HOME
    #   │
    #   ├─ 이상 감지
    #   │      ↓
    #   │ ANOMALY_CHECK
    #   │
    #   ├─ 이동 실패
    #   │      ↓
    #   │ WAIT_ADMIN
    #   │
    #   ├─ 배터리 부족
    #   │      ↓
    #   │ RETURN_HOME
    #   │
    #   └─ 비상 상황
    #          ↓
    #   EMERGENCY_STOP
    # ==========================================================
    (
        RobotState.MISSION,
        Event.MISSION_FINISHED,
    ): RobotState.RETURN_HOME,
    (
        RobotState.MISSION,
        Event.ANOMALY_DETECTED,
    ): RobotState.ANOMALY_CHECK,
    (
        RobotState.MISSION,
        Event.NAVIGATION_FAILED,
    ): RobotState.WAIT_ADMIN,
    (
        RobotState.MISSION,
        Event.BATTERY_LOW,
    ): RobotState.RETURN_HOME,
    (
        RobotState.MISSION,
        Event.ADMIN_RETURN_HOME,
    ): RobotState.RETURN_HOME,
    # 미션 취소 시 시작점 복귀 상태로 전이
    (
        RobotState.MISSION,
        Event.CANCEL_MISSION,
    ): RobotState.RETURN_START,
    # 시작점 복귀 완료 시 STANDBY로 전이
    (
        RobotState.RETURN_START,
        Event.START_ARRIVED,
    ): RobotState.STANDBY,
    # 원격 제어 요청 시 원격 제어 상태로 전이
    (
        RobotState.MISSION,
        Event.ADMIN_REMOTE,
    ): RobotState.REMOTE_CONTROL,
    # ==========================================================
    # ANOMALY_CHECK
    #
    # ANOMALY_CHECK
    #   ├─ 오검출
    #   │      ↓
    #   │ MISSION
    #   │
    #   ├─ 이상 확정
    #   │      ↓
    #   │ WAIT_ADMIN
    #   │
    #   └─ 위험 상황
    #          ↓
    #   EMERGENCY_STOP
    # ==========================================================
    (
        RobotState.ANOMALY_CHECK,
        Event.FALSE_ALARM,
    ): RobotState.MISSION,
    (
        RobotState.ANOMALY_CHECK,
        Event.ANOMALY_CONFIRMED,
    ): RobotState.WAIT_ADMIN,
    # ==========================================================
    # WAIT_ADMIN
    #
    # WAIT_ADMIN
    #   ├─ 정상 처리
    #   │      ↓
    #   │ MISSION
    #   │
    #   ├─ 현장 대기
    #   │      ↓
    #   │ WAIT_ADMIN
    #   │
    #   ├─ 원격 제어 요청
    #   │      ↓
    #   │ REMOTE_CONTROL
    #   │
    #   ├─ 홈 복귀 요청
    #   │      ↓
    #   │ RETURN_HOME
    #   │
    #   └─ 비상정지 요청
    #          ↓
    #   EMERGENCY_STOP
    # ==========================================================
    (
        RobotState.WAIT_ADMIN,
        Event.ADMIN_RESUME,
    ): RobotState.MISSION,
    (
        RobotState.WAIT_ADMIN,
        Event.ADMIN_REMOTE,
    ): RobotState.REMOTE_CONTROL,
    (
        RobotState.WAIT_ADMIN,
        Event.ADMIN_RETURN_HOME,
    ): RobotState.RETURN_HOME,
    # ==========================================================
    # REMOTE_CONTROL
    #
    # REMOTE_CONTROL
    #   ├─ 원격 제어 종료
    #   │      ↓
    #   │ STANDBY
    #   │
    #   ├─ 홈 복귀 요청
    #   │      ↓
    #   │ RETURN_HOME
    #   │
    #   ├─ 통신 단절
    #   │      ↓
    #   │ EMERGENCY_STOP
    #   │
    #   └─ 비상 상황
    #          ↓
    #   EMERGENCY_STOP
    # ==========================================================
    (
        RobotState.REMOTE_CONTROL,
        Event.REMOTE_FINISHED,
    ): RobotState.STANDBY,
    (
        RobotState.REMOTE_CONTROL,
        Event.RC_REMOTE_FINISHED,
    ): RobotState.STANDBY,
    (
        RobotState.REMOTE_CONTROL,
        Event.ADMIN_RETURN_HOME,
    ): RobotState.RETURN_HOME,
    (
        RobotState.REMOTE_CONTROL,
        Event.CONNECTION_LOST,
    ): RobotState.EMERGENCY_STOP,
    # 원격 제어 종료 후 미션 복귀
    (
        RobotState.REMOTE_CONTROL,
        Event.ADMIN_RESUME,
    ): RobotState.MISSION,
    # ==========================================================
    # RETURN_HOME
    #
    # RETURN_HOME
    #   │ 홈 위치 도착
    #   ▼
    # CHARGING
    # ==========================================================
    (
        RobotState.RETURN_HOME,
        Event.HOME_ARRIVED,
    ): RobotState.CHARGING,
    # ==========================================================
    # CHARGING
    #
    # CHARGING
    #   │ 충전 완료
    #   ▼
    # STANDBY
    # ==========================================================
    (
        RobotState.CHARGING,
        Event.CHARGING_COMPLETED,
    ): RobotState.STANDBY,
    (
        RobotState.CHARGING,
        Event.START_MISSION,
    ): RobotState.MISSION,
    (
        RobotState.CHARGING,
        Event.ADMIN_REMOTE,
    ): RobotState.REMOTE_CONTROL,
    # ==========================================================
    # ERROR
    #
    # ERROR
    #   │ 오류 복구
    #   ▼
    # STANDBY
    # ==========================================================
    (
        RobotState.ERROR,
        Event.RECOVER,
    ): RobotState.STANDBY,
    # ==========================================================
    # EMERGENCY_STOP
    #
    # EMERGENCY_STOP
    #   │ 관리자 해제
    #   ▼
    # STANDBY
    # ==========================================================
    (
        RobotState.EMERGENCY_STOP,
        Event.RECOVER,
    ): RobotState.STANDBY,
}
