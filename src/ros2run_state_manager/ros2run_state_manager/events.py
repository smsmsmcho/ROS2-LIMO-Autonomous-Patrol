from enum import Enum, auto


class Event(Enum):
    # ===========================
    # STARTUP → STANDBY
    # 시스템 초기화 완료
    # ===========================
    BOOT_COMPLETED = auto()

    # ===========================
    # STANDBY → MISSION
    # 미션 시작
    # ===========================
    START_MISSION = auto()

    # ===========================
    # MISSION → RETURN_START
    # 미션 취소
    # ===========================
    CANCEL_MISSION = auto()

    # ===========================
    # MISSION -> RETURN_HOME
    # 미션 정상 종료
    # ===========================
    MISSION_FINISHED = auto()

    # ===========================
    # MISSION → ANOMALY_CHECK
    # anomaly_monitor가 이상 감지
    # ===========================
    ANOMALY_DETECTED = auto()

    # ===========================
    # ANOMALY_CHECK → WAIT_ADMIN
    # 이상 상황이 최종 확인됨
    # ===========================
    ANOMALY_CONFIRMED = auto()

    # ===========================
    # MISSION -> NAVIGATION_FAILED
    # ===========================
    NAVIGATION_FAILED = auto()

    # ===========================
    # ANOMALY_CHECK → MISSION
    # 오탐으로 판정
    # ===========================
    FALSE_ALARM = auto()

    # ===========================
    # WAIT_ADMIN → REMOTE_CONTROL
    # 관리자가 원격 제어 선택
    # ===========================
    ADMIN_REMOTE = auto()

    # ===========================
    # WAIT_ADMIN → MISSION
    # 관리자가 미션 재개 지시
    # ===========================
    ADMIN_RESUME = auto()

    # ===========================
    # WAIT_ADMIN / REMOTE_CONTROL
    # → RETURN_HOME
    # 관리자가 복귀 명령
    # ===========================
    ADMIN_RETURN_HOME = auto()

    # ===========================
    # ANY → RETURN_HOME
    # 배터리 부족
    # ===========================
    BATTERY_LOW = auto()

    # ===========================
    # RETURN_HOME → CHARGING
    # 홈(충전 위치) 도착
    # ===========================
    HOME_ARRIVED = auto()

    # ===========================
    # CHARGING → STANDBY
    # 충전 완료
    # ===========================
    CHARGING_COMPLETED = auto()

    # ===========================
    # ANY → EMERGENCY_STOP
    # 비상 정지 버튼
    # ===========================
    EMERGENCY = auto()

    # ===========================
    # ANY → ERROR
    # 시스템 오류
    # ===========================
    SYSTEM_ERROR = auto()

    # ===========================
    # ERROR → STANDBY
    # 오류 복구 완료
    # ===========================
    RECOVER = auto()

    REMOTE_FINISHED = auto()

    # ===========================
    # ANY → REMOTE_CONTROL
    # 하드웨어 RC 조종기 강제 개입 및 해제
    # ===========================
    RC_REMOTE = auto()
    RC_REMOTE_FINISHED = auto()

    CONNECTION_LOST = auto()

    # ===========================
    # RETURN_START → STANDBY
    # 시작점 복귀 완료
    # ===========================
    START_ARRIVED = auto()
