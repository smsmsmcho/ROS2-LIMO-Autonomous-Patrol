"""
mission_types.py
ros2run_mission - Mission Manager Types and Enums
======================================================================
MissionStatus.msg 및 ROS2 메시지 인터페이스 규격과 1:1 대응되는 타입 정의
"""

from enum import Enum, IntEnum


class MissionType(str, Enum):
    """
    미션 유형 정의 (ROS2 string 인터페이스와 1:1 매핑)
    """
    NONE = "NONE"
    PATROL = "PATROL"
    DOCKING = "DOCKING"
    RETURN_START = "RETURN_START"


class MissionState(IntEnum):
    """
    MissionStatus.msg의 uint8 state 필드와 1:1 일치하는 상태 정의
    """
    IDLE = 0
    RUNNING = 1
    PAUSED = 2
    COMPLETED = 3
    FAILED = 4
    CANCELLED = 5


class MissionEvent(IntEnum):
    """
    MissionStatus.msg의 uint8 event 필드와 1:1 일치하는 이벤트 정의
    """
    NONE = 0
    STARTED = 1
    COMPLETED = 2          # MissionStatus.COMPLETED_EVENT
    FAILED = 3             # MissionStatus.FAILED_EVENT
    CANCELLED = 4          # MissionStatus.CANCELLED_EVENT
    PAUSED = 5             # MissionStatus.PAUSED_EVENT
    RESUMED = 6            # MissionStatus.RESUMED_EVENT
    LOST_OBJECT_DETECTED = 7 # MissionStatus.LOST_OBJECT_DETECTED_EVENT
