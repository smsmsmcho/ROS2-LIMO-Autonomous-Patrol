#!/usr/bin/env python3
"""
robot_state_publisher.py
ros2run_state_manager - Robot State Publisher Module
======================================================================
- FSM 메인 상태, 상세 사유, 순찰 진행 정보 및 배터리 정보를 종합하여
  /robot_status 토픽으로 퍼블리시하는 전담 모듈입니다.
"""

from collections import deque

from rclpy.node import Node

try:
    from limo_msgs.msg import LimoStatus
except ImportError:
    LimoStatus = None

from ros2run_interfaces.msg import MissionStatus, PatrolStatus, RobotStatus

from .events import Event
from .states import RobotState


class RobotStatePublisher:
    """
    로봇 통합 상태 퍼블리시 전담 클래스
    """

    def __init__(self, node: Node) -> None:
        self.node = node

        # 상세 사유 및 미션 상태 내부 변수
        self.detailed_reason: str = "System Initialized"
        self.mission_type: str = "NONE"
        self.route_id: str = "Corridor"
        self.current_waypoint_index: int = 0
        self.total_waypoints: int = 0

        # LIMO 하드웨어 제어 모드 추적 (1: Command/ROS 모드, 2: Remote/조종기 모드)
        self._last_control_mode: int = 1

        # 배터리 변수 및 이동 평균(Moving Average) 필터 버퍼 (최근 20개 샘플)
        self.battery_percentage: float = 100.0
        self.battery_voltage: float = 0.0
        self._battery_window = deque(maxlen=20)
        self._voltage_window = deque(maxlen=20)

        # ----------------------------------------------------------------------
        # 1. 퍼블리셔 설정 (/robot_status)
        # ----------------------------------------------------------------------
        self.robot_status_pub = self.node.create_publisher(
            RobotStatus, "/robot_status", 10
        )

        # ----------------------------------------------------------------------
        # 2. 서브스크립션 설정 (/limo_status)
        # ----------------------------------------------------------------------
        if LimoStatus is not None:
            self.node.create_subscription(
                LimoStatus, "/limo_status", self._on_limo_status_received, 10
            )
        else:
            self.node.get_logger().info(
                "limo_msgs 패키지가 설치되지 않은 환경입니다. (/limo_status 구독 비활성화)"
            )

        # 1.0초 주기 상태 통합 퍼블리시 타이머
        self.timer = self.node.create_timer(1.0, self.publish_status)

    def _on_limo_status_received(self, msg) -> None:
        """LIMO PRO의 /limo_status 토픽으로부터 배터리 전압 및 조종기 모드(control_mode) 수신"""
        voltage = float(getattr(msg, "battery_voltage", 0.0))
        self.battery_voltage = voltage

        # LIMO PRO 3S Li-ion 배터리 전압 -> 퍼센트(%) 변환 (10.2V ~ 12.6V 기준)
        # 12.6V 이상: 100%, 10.2V 이하: 0%
        V_MIN = 10.2
        V_MAX = 12.6
        if voltage > 0.0:
            calc_pct = (voltage - V_MIN) / (V_MAX - V_MIN) * 100.0
            raw_percentage = max(0.0, min(100.0, calc_pct))
        else:
            raw_percentage = 0.0

        self._process_battery_data(raw_percentage, voltage=voltage)

        # LIMO 하드웨어 조종기 모드(control_mode) 감지 및 전역 이벤트 연동
        control_mode = int(getattr(msg, "control_mode", 1))
        self._handle_control_mode_transition(control_mode)

    def _handle_control_mode_transition(self, current_mode: int) -> None:
        """하드웨어 조종기 스위치 ON/OFF 에지(Edge) 검출 및 FSM 전역 이벤트 전달"""
        if current_mode == self._last_control_mode:
            return

        # 1 -> 3 : 조종기 스위치 ON (하드웨어 조종기 강제 개입)
        if current_mode == 3 and self._last_control_mode != 3:
            self.node.get_logger().warn(
                "🎮 [RC_REMOTE] LIMO 하드웨어 조종기 스위치 ON 감지 -> 전역 원격 제어 모드로 강제 전이"
            )
            self.update_detailed_reason("RC_REMOTE: Physical Controller Override")
            if hasattr(self.node, "_receive_event"):
                self.node._receive_event(Event.RC_REMOTE)

        # 3 -> 1 : 조종기 스위치 OFF (하드웨어 조종기 해제 및 복귀)
        elif current_mode != 3 and self._last_control_mode == 3:
            self.node.get_logger().info(
                "🎮 [RC_REMOTE_FINISHED] LIMO 하드웨어 조종기 스위치 OFF 감지 -> 이전 작업 복귀"
            )
            self.update_detailed_reason("RC_REMOTE: Controller Released")
            if hasattr(self.node, "_receive_event"):
                self.node._receive_event(Event.RC_REMOTE_FINISHED)

        self._last_control_mode = current_mode

    def _process_battery_data(
        self, raw_percentage: float, voltage: float = 0.0
    ) -> None:
        """배터리 상세 데이터 갱신 (이동 평균 + 정수 반올림 가공) 및 저전량 모니터링 연동"""
        # 이동 평균(SMA, 윈도우 20개) 필터링으로 노이즈 흡수
        self._battery_window.append(raw_percentage)
        sma_percentage = sum(self._battery_window) / len(self._battery_window)

        # 전압(V) 이동 평균(SMA, 윈도우 20개) 필터링으로 순간 부하 Sag 스파이크 제거
        if voltage > 0.0:
            self._voltage_window.append(voltage)
            sma_voltage = sum(self._voltage_window) / len(self._voltage_window)
        else:
            sma_voltage = 0.0

        # 정수 단위 반올림(round) 가공으로 깔끔한 0~100% 정수 퍼센티지 완성
        rounded_percentage = float(round(sma_percentage))
        self.battery_percentage = rounded_percentage
        self.battery_voltage = round(sma_voltage, 2)

        # RobotStateManager 노드의 배터리 저전량 감지 메커니즘 호출 (필터링된 퍼센트 및 전압 전달)
        if hasattr(self.node, "_on_battery_state"):
            self.node._on_battery_state(rounded_percentage, voltage=sma_voltage)

    def update_detailed_reason(self, reason: str) -> None:
        self.detailed_reason = reason

    def update_mission_info(self, mission_status: MissionStatus) -> None:
        if mission_status.mission_type:
            self.mission_type = mission_status.mission_type
        if mission_status.route_id:
            self.route_id = mission_status.route_id
        self.current_waypoint_index = mission_status.current_waypoint_index
        self.total_waypoints = mission_status.total_waypoints
        if mission_status.detail_message:
            self.detailed_reason = mission_status.detail_message

    def update_patrol_info(self, patrol_status: PatrolStatus) -> None:
        self.mission_type = "PATROL"
        if patrol_status.route_id:
            self.route_id = patrol_status.route_id
        self.current_waypoint_index = patrol_status.current_waypoint_index
        self.total_waypoints = patrol_status.total_waypoints
        if patrol_status.detail_message:
            self.detailed_reason = patrol_status.detail_message

    def publish_status(self) -> None:
        """현재 FSM 상태 및 배터리/순찰 정보를 통합 퍼블리시"""
        current_state_name = "IDLE"
        if hasattr(self.node, "fsm") and self.node.fsm is not None:
            current_state_name = self.node.fsm.state.name

        # RobotStatus 메시지 생성 및 퍼블리시
        status_msg = RobotStatus()
        status_msg.header.stamp = self.node.get_clock().now().to_msg()
        status_msg.state = current_state_name
        status_msg.detailed_reason = self.detailed_reason

        # 미션 상태일 경우 현재 미션 유형 적용
        if current_state_name == "MISSION":
            status_msg.mission_type = (
                self.mission_type
                if self.mission_type != "NONE"
                else getattr(self.node, "current_mission_type", "PATROL")
            )
        elif current_state_name == "RETURN_HOME":
            status_msg.mission_type = "DOCKING"
        elif current_state_name == "RETURN_START":
            status_msg.mission_type = "RETURN_START"
        else:
            status_msg.mission_type = "NONE"

        status_msg.route_id = self.route_id
        status_msg.current_waypoint_index = self.current_waypoint_index
        status_msg.total_waypoints = self.total_waypoints

        status_msg.battery_percentage = float(self.battery_percentage)
        status_msg.battery_voltage = float(self.battery_voltage)
        status_msg.is_battery_low = bool(
            getattr(self.node, "_battery_low_triggered", False)
        )
        status_msg.is_error = current_state_name == RobotState.ERROR.name

        self.robot_status_pub.publish(status_msg)
