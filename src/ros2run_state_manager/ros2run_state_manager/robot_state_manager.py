import subprocess

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_srvs.srv import Trigger

from ros2run_interfaces.msg import MissionStatus
from ros2run_interfaces.srv import (
    CancelMission,
    DispatchEvent,
    SetInitialPose,
    StartMission,
)

from .events import Event
from .robot_health_checker import RobotHealthChecker
from .robot_state_publisher import RobotStatePublisher
from .state_machine import RobotStateMachine
from .states import RobotState

"""
robot_state_manager/
├── robot_state_manager.py      # ROS2 Node (오케스트레이터)
├── robot_state_publisher.py    # 헬스 체크 & 상태 퍼블리셔 모듈
├── state_machine.py            # 상태 머신
├── transition_table.py         # 상태 전이 정의
├── states.py                   # RobotState
└── events.py                   # Event
"""


class RobotStateManager(Node):
    def __init__(self):

        super().__init__("robot_state_manager")

        if not self.has_parameter("route_id"):
            self.declare_parameter("route_id", "class")
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", False)
        if not self.has_parameter("low_battery_threshold"):
            self.declare_parameter("low_battery_threshold", 35.0)
        if not self.has_parameter("low_battery_voltage_threshold"):
            self.declare_parameter("low_battery_voltage_threshold", 10.6)

        # FSM
        self.fsm = RobotStateMachine()

        self.current_mission_type = "PATROL"
        self.current_route_id = "class"
        self.current_event = None
        self._battery_low_triggered = False
        self._amcl_auto_initialized = False
        self.remote_entry_previous_state = None
        self.remote_entry_event = None

        self._set_clients()
        self._set_publisher()
        self._set_subcriptions()

        self.health_checker = RobotHealthChecker(self)
        self._startup_timer = self.create_timer(0.5, self._check_startup_ready)

        # Emergency Stop 서비스
        self.create_service(
            Trigger,
            "/emergency_stop",
            self._on_emergency_stop,
        )

        # 긴급 정지 속도 제어 퍼블리셔 (/cmd_vel)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)

    def _check_startup_ready(self):

        if self.fsm.state != RobotState.STARTUP:
            return

        if not self.health_checker.is_ready():
            status = self.health_checker.get_status()
            missing = [k for k, v in status.items() if not v]
            self.get_logger().info(
                f"⏳ [STARTUP 대기 중] 하드웨어/토픽 미수신 대기 중 (미수신: {', '.join(missing)})",
                throttle_duration_sec=3.0,
            )
            return

        if not self.set_initial_pose_client.service_is_ready():
            self.get_logger().info(
                "⏳ [STARTUP 대기 중] Navigation (/set_initial_pose) 서비스 준비 대기 중...",
                throttle_duration_sec=3.0,
            )
            return

        self._startup_timer.cancel()

        self.get_logger().info(
            "시스템 및 모든 노드 초기화 완료: STARTUP -> STANDBY 전환"
        )
        self._dispatch_event(Event.BOOT_COMPLETED)

    def _set_clients(self):
        # MissionManager 인터페이스 클라이언트 등록
        self.start_mission_client = self.create_client(StartMission, "/start_mission")
        self.cancel_mission_client = self.create_client(
            CancelMission, "/cancel_mission"
        )

        # AMCL 초기 위치 설정 클라이언트 등록 (STARTUP 완료 후 최초 1회)
        self.set_initial_pose_client = self.create_client(
            SetInitialPose, "/set_initial_pose"
        )

    def _set_publisher(self):
        # robot_state_publisher 모듈 인스턴스화 (상태 및 하드웨어 헬스 체크 퍼블리시)
        self.state_publisher = RobotStatePublisher(self)

    def _set_subcriptions(self):
        # debug & reset service
        self.create_service(DispatchEvent, "/dispatch_event", self._on_dispatch_event)

        self.create_service(
            Trigger,
            "/reset_to_standby",
            self._on_reset_to_standby,
        )

        # MissionManager 통합 상태 수신 (/mission_status)
        self.create_subscription(
            MissionStatus,
            "/mission_status",
            self._on_mission_status,
            10,
        )

    def _on_emergency_stop(self, request, response):
        self.get_logger().error(
            "🚨 [EMERGENCY STOP] 비상 정지 요청 수신! 정지 및 시스템 종료를 진행합니다."
        )

        # 0. 상세 사유 갱신 및 안내
        self.state_publisher.update_detailed_reason(
            "EMERGENCY_STOP: System Shutting Down"
        )

        # 1. FSM 상태 강제 리셋 (EMERGENCY_STOP) 및 모든 작업 취소 (테이블 조회 없이 즉시 집행)
        self.fsm.reset(RobotState.EMERGENCY_STOP)
        self._publish_state()
        self.call_cancel_mission()

        # 2. 속도 0 퍼블리시 (/cmd_vel)
        self._stop_robot()

        # 3. 서비스 응답 생성
        response.success = True
        response.message = "Emergency stop executed. System will shutdown shortly."

        # 4. 1.0초 후 시스템 종료 타이머 실행 (응답 전달을 위한 약간의 지연)
        self.create_timer(5.0, self._execute_system_shutdown)

        return response

    def _stop_robot(self):
        """로봇 속도를 0으로 강제 정지"""
        for _ in range(5):
            self.cmd_vel_pub.publish(Twist())

    def _execute_system_shutdown(self):
        """sudo shutdown -h now 명령 실행 및 상세 실패 원인 로깅"""
        self.get_logger().error("⚠️ [SHUTDOWN] Executing 'sudo -n shutdown -h now'...")
        try:
            result = subprocess.run(
                ["sudo", "-n", "shutdown", "-h", "now"],
                capture_output=True,
                text=True,
                timeout=5.0,
            )
            if result.returncode != 0:
                stderr_msg = (
                    result.stderr.strip() or result.stdout.strip() or "Unknown error"
                )
                self.get_logger().error(
                    f"❌ [SHUTDOWN FAILED] returncode={result.returncode}, error: '{stderr_msg}'"
                )
                if "password" in stderr_msg.lower() or result.returncode == 1:
                    self.get_logger().error(
                        "💡 [TIP] sudo 비밀번호 권한이 필요합니다. 터틀봇 계정에 NOPASSWD 권한을 설정하세요. (/etc/sudoers.d/ros_shutdown)"
                    )
            else:
                self.get_logger().info(
                    "✅ [SHUTDOWN] System shutdown command issued successfully."
                )
        except Exception as e:
            self.get_logger().error(
                f"❌ [SHUTDOWN EXCEPTION] Failed to execute shutdown command: {e}"
            )

    def _on_reset_to_standby(self, request, response):
        self.get_logger().warn(
            "⚠️ [FORCE RESET] 로봇 상태를 STANDBY로 강제 초기화합니다."
        )
        self.call_cancel_mission()
        self.fsm.reset(RobotState.STANDBY)
        self.current_event = None
        self._publish_state()
        response.success = True
        response.message = "로봇 상태가 STANDBY로 강제 초기화되었습니다."
        return response

    def _on_mission_status(self, msg: MissionStatus):
        self.state_publisher.update_mission_info(msg)

        # 1. 미션(MISSION) 진행 중 이벤트/상태 처리
        if self.fsm.state == RobotState.MISSION:
            # 미션 완수
            if (
                msg.event == MissionStatus.COMPLETED_EVENT
                or msg.state == MissionStatus.COMPLETED
            ):
                self.get_logger().info(
                    f"{msg.mission_type} 미션 완수 상태 수신: FSM MISSION_FINISHED 전이 진행"
                )
                self._dispatch_event(Event.MISSION_FINISHED)

            # 미션 실패 (이동 실패 또는 태스크 실패)
            elif (
                msg.event == MissionStatus.FAILED_EVENT
                or msg.state == MissionStatus.FAILED
            ):
                self.get_logger().warn(
                    f"{msg.mission_type} 미션 실패 상태 수신 ({msg.detail_message}): FSM NAVIGATION_FAILED 전이"
                )
                self._dispatch_event(Event.NAVIGATION_FAILED)

            # 미션 취소
            elif msg.event == MissionStatus.CANCELLED_EVENT:
                self.get_logger().info(
                    f"{msg.mission_type} 미션 취소 이벤트 수신: FSM CANCEL_MISSION 전이"
                )
                self._dispatch_event(Event.CANCEL_MISSION)

        # 2. 도킹(DOCKING) 미션 완료 처리 (RETURN_HOME 상태)
        elif self.fsm.state == RobotState.RETURN_HOME and msg.mission_type == "DOCKING":
            if (
                msg.event == MissionStatus.COMPLETED_EVENT
                or msg.state == MissionStatus.COMPLETED
            ):
                self.get_logger().info(
                    "도킹 완료 메시지 수신: FSM HOME_ARRIVED 전이 진행"
                )
                self._dispatch_event(Event.HOME_ARRIVED)

        # 3. 시작점 복귀(RETURN_START) 미션 완료 처리
        elif (
            self.fsm.state == RobotState.RETURN_START
            and msg.mission_type == "RETURN_START"
        ):
            if (
                msg.event == MissionStatus.COMPLETED_EVENT
                or msg.state == MissionStatus.COMPLETED
            ):
                self.get_logger().info(
                    "시작점 복귀 완료 메시지 수신: FSM START_ARRIVED 전이 진행"
                )
                self._dispatch_event(Event.START_ARRIVED)
            elif (
                msg.event == MissionStatus.FAILED_EVENT
                or msg.state == MissionStatus.FAILED
            ):
                self.get_logger().warn(
                    "시작점 복귀 실패 수신: FSM 상태를 STANDBY로 복구합니다."
                )
                self._dispatch_event(Event.START_ARRIVED)

    def _on_dispatch_event(self, request, response):
        try:
            event = Event[request.event_name]

            # 동반된 파라미터(request.parameters)가 있는 경우 미션 종류 및 경로 갱신
            if hasattr(request, "parameters") and request.parameters:
                for param in request.parameters:
                    if param.name == "route_id":
                        route_val = getattr(param.value, "string_value", None) or str(
                            getattr(param, "value", "")
                        )
                        if route_val and route_val.strip():
                            self.current_route_id = route_val.strip()
                            self.get_logger().info(
                                f"⚡ DispatchEvent 경로 적용: route_id='{self.current_route_id}'"
                            )
                    elif param.name == "mission_type":
                        m_val = getattr(param.value, "string_value", None) or str(
                            getattr(param, "value", "")
                        )
                        if m_val and m_val.strip():
                            self.current_mission_type = m_val.strip()
                            self.get_logger().info(
                                f"⚡ DispatchEvent 미션 타입 적용: mission_type='{self.current_mission_type}'"
                            )

            # FSM 상태 전이가 유효한지 확인
            next_state = self.fsm.get_next_state(event)
            if next_state is None:
                err_msg = f"Invalid transition from {self.fsm.state.name} with event {event.name}"
                self.get_logger().warn(err_msg)
                response.success = False
                response.message = err_msg
                return response

            # 유효하면 이벤트 처리
            self._receive_event(event)
            response.success = True
            response.message = f"FSM Event {event.name} dispatched successfully"
        except KeyError:
            err_msg = f"Unknown event name: '{request.event_name}'"
            self.get_logger().error(err_msg)
            response.success = False
            response.message = err_msg
        except Exception as e:
            self.get_logger().error(f"Error dispatching event: {e}")
            response.success = False
            response.message = str(e)
        return response

    def on_anomaly_event(self, msg):
        self._receive_event(Event.ANOMALY_DETECTED)

    def on_patrol_event(self, msg):
        self._receive_event(msg.event)

    def _on_battery_state(self, percentage: float, voltage: float = 0.0):
        low_threshold = float(self.get_parameter("low_battery_threshold").value)
        low_voltage_threshold = float(
            self.get_parameter("low_battery_voltage_threshold").value
        )

        # 복구 히스테리시스 (임계값 + 5% 초과 및 전압 기준 복구)
        if percentage > (low_threshold + 5.0) and (
            voltage <= 0.0 or voltage > (low_voltage_threshold + 0.3)
        ):
            self._battery_low_triggered = False

        # 배터리 저전량 조건 판단 (퍼센트 또는 전압 기준)
        is_low_pct = 0.0 < percentage <= low_threshold
        is_low_volt = 0.0 < voltage <= low_voltage_threshold
        is_low = is_low_pct or is_low_volt

        if is_low and not self._battery_low_triggered:
            self._battery_low_triggered = True

            v_info = f" ({voltage:.2f}V)" if voltage > 0.0 else ""
            if self.fsm.state == RobotState.MISSION:
                # 1) 미션 수행 중인 경우: FSM BATTERY_LOW 전이 발동 (RETURN_HOME 전이 -> 미션 취소 및 도킹 수행)
                self.get_logger().warn(
                    f"⚠️ [BATTERY LOW DETECTED] 미션 수행 중 배터리 부족({percentage:.1f}%{v_info}) 감지! "
                    f"미션 취소 및 RETURN_HOME 전이를 실행합니다."
                )
                self._dispatch_event(Event.BATTERY_LOW)
            else:
                self.get_logger().warn(
                    f"⚠️ [BATTERY LOW DETECTED] 배터리 부족({percentage:.1f}%{v_info}) 감지 (상태: {self.fsm.state.name})"
                )

    def _determine_post_remote_state(
        self, previous_entry_state: RobotState
    ) -> RobotState:
        """
        원격 제어 종료(REMOTE_FINISHED / RC_REMOTE_FINISHED) 후 진입할 차기 상태 결정 핸들러
        1. 미션 중(MISSION) 또는 관리자 대기(WAIT_ADMIN)에서 원격 제어 진입 -> 원격 종료 시 미션 재개(MISSION)
        2. 복귀 중(RETURN_HOME)에서 원격 제어 진입 -> 복귀 재개(RETURN_HOME)
        3. 그 외의 상태 -> STANDBY로 전환
        """
        match previous_entry_state:
            case RobotState.MISSION | RobotState.WAIT_ADMIN:
                return RobotState.MISSION
            case RobotState.RETURN_HOME:
                return RobotState.RETURN_HOME
            case _:
                return RobotState.STANDBY

    def _receive_event(self, event: Event):
        self._dispatch_event(event)

    def _dispatch_event(self, event: Event):
        self.get_logger().info(f"[EVENT] {event.name}")

        # BATTERY_LOW 이벤트 발동 시 _battery_low_triggered 플래그 동기화 (외부 테스트 CLI / 디버그 서비스 호출 대응)
        if event == Event.BATTERY_LOW:
            self._battery_low_triggered = True

        # 원격 제어 진입 시 진입 전 상태 및 이벤트 기록 (ADMIN_REMOTE 또는 RC_REMOTE)
        if (
            event in [Event.ADMIN_REMOTE, Event.RC_REMOTE]
            and self.fsm.state != RobotState.REMOTE_CONTROL
        ):
            self.remote_entry_previous_state = self.fsm.state
            self.remote_entry_event = event
            self.get_logger().info(
                f"원격 제어 진입 전 상태 기록: {self.remote_entry_previous_state.name} (이벤트: {event.name})"
            )

        # 원격 제어 종료 시 진입 전 상태에 따라 차기 상태 분기 (REMOTE_FINISHED 또는 RC_REMOTE_FINISHED)
        if (
            event in [Event.REMOTE_FINISHED, Event.RC_REMOTE_FINISHED]
            and self.fsm.state == RobotState.REMOTE_CONTROL
        ):
            entry_prev = getattr(
                self, "remote_entry_previous_state", RobotState.STANDBY
            )
            self.remote_entry_event = None
            target_state = self._determine_post_remote_state(entry_prev)
            self.get_logger().info(
                f"원격 제어 종료({event.name}): 진입전 상태={entry_prev.name} -> 전환 상태={target_state.name}"
            )
            previous = self.fsm.state
            self.fsm.state = target_state
            current = target_state
            self.on_enter_state(current, previous)
            self._publish_state()
            return

        # 통신 유실(CONNECTION_LOST) 발생 시 상태별 처리
        # - MISSION 상태: 오프라인 자율 주행 지속 (전이 없이 속행)
        # - REMOTE_CONTROL 상태:
        #   * 물리 RC 조종기(RC_REMOTE) 개입 중: 2.4GHz RF 무선 제어이므로 비상 정지 없이 조종 지속
        #   * 관제 GUI(ADMIN_REMOTE) 제어 중: 안전을 위해 FSM 전이(EMERGENCY_STOP) 진행
        # - 기타 상태: 현재 상태 유지
        if event == Event.CONNECTION_LOST:
            if self.fsm.state == RobotState.MISSION:
                self.get_logger().warn(
                    "⚠️ 네트워크 연결 유실 감지: 자율 주행 모드이므로 현재 미션을 중단 없이 그대로 속행합니다."
                )
                return
            elif self.fsm.state == RobotState.REMOTE_CONTROL:
                if getattr(self, "remote_entry_event", None) == Event.RC_REMOTE:
                    self.get_logger().warn(
                        "⚠️ 네트워크 연결 유실 감지: 물리 RC 조종기(2.4GHz RF) 제어 중이므로 비상 정지 없이 원격 조종을 유지합니다."
                    )
                    return
            else:
                self.get_logger().warn(
                    f"⚠️ 네트워크 연결 유실 감지: 현재 상태({self.fsm.state.name})를 유지합니다."
                )
                return

        next_state = self.fsm.get_next_state(event)

        if next_state is None:
            self.get_logger().warn(
                f"Invalid transition: {self.fsm.state.name} --({event.name})--> ?"
            )
            return

        previous, current = self.fsm.dispatch(event)
        self.get_logger().info(f"[STATE] {previous.name} -> {current.name}")
        self.on_enter_state(current, previous)
        self._publish_state()

    def _publish_state(self):
        self.state_publisher.publish_status()

    def on_enter_state(self, state, previous_state=None):
        self.get_logger().info(
            f"[ENTER] {state.name} (from {previous_state.name if previous_state else 'NONE'})"
        )

        match state:
            case RobotState.STANDBY:
                if (
                    previous_state == RobotState.STARTUP
                    and not self._amcl_auto_initialized
                ):
                    self._amcl_auto_initialized = True
                    self._trigger_auto_initial_pose()

            case RobotState.MISSION:
                # REMOTE_CONTROL에서 돌아온 경우 하위 매니저가 하이브리드 이벤트로 이어서 재개하므로 /start_mission 재호출 생략
                if previous_state != RobotState.REMOTE_CONTROL:
                    self.call_start_mission(
                        self.current_mission_type, self.current_route_id
                    )

            case RobotState.REMOTE_CONTROL:
                self._stop_robot()
                if previous_state == RobotState.CHARGING:
                    self.call_cancel_mission("DOCKING")

            case RobotState.RETURN_HOME:
                self.get_logger().info(
                    "RETURN_HOME 상태 진입: MissionManager를 통해 도킹(DOCKING) 미션 요청"
                )
                if previous_state == RobotState.MISSION and self._battery_low_triggered:
                    self.state_publisher.update_detailed_reason("BATTERY_LOW_RETURN")
                elif previous_state == RobotState.MISSION:
                    self.state_publisher.update_detailed_reason(
                        "MISSION_COMPLETED_RETURN"
                    )
                else:
                    self.state_publisher.update_detailed_reason("ADMIN_RETURN_HOME")

                self.call_start_mission("DOCKING")

            case RobotState.EMERGENCY_STOP:
                self.call_cancel_mission()
                self._stop_robot()

            case RobotState.RETURN_START:
                self.get_logger().info(
                    "RETURN_START 상태 진입: MissionManager를 통해 시작점 복귀(RETURN_START) 미션 요청"
                )
                self.call_start_mission("RETURN_START")

    def _trigger_auto_initial_pose(self):
        self.get_logger().info(
            "📍 [AUTO-AMCL] 브링업 완료 및 모든 노드 준비 완료 -> 최초 1회 AMCL 초기 위치 자동 설정 진행"
        )
        if not self.set_initial_pose_client.service_is_ready():
            self.get_logger().warn(
                "AMCL 자동 위치 설정 실패: /set_initial_pose 서비스 준비 안됨"
            )
            return

        req = SetInitialPose.Request()
        req.x = 0.0
        req.y = 0.0
        req.yaw = 0.0
        req.frame_id = "map"

        future = self.set_initial_pose_client.call_async(req)
        future.add_done_callback(self._on_auto_initial_pose_response)

    def _on_auto_initial_pose_response(self, future):
        try:
            res = future.result()
            if res and res.success:
                self.get_logger().info(
                    f"✅ [AUTO-AMCL] AMCL 초기 위치 자동 설정 성공: {res.message}"
                )
            else:
                msg = res.message if res else "No response"
                self.get_logger().warn(
                    f"⚠️ [AUTO-AMCL] AMCL 초기 위치 자동 설정 실패: {msg}"
                )
        except Exception as e:
            self.get_logger().error(
                f"❌ [AUTO-AMCL] AMCL 초기 위치 자동 설정 예외 발생: {e}"
            )

    def call_start_mission(self, mission_type: str, route_id: str = ""):
        self.get_logger().info(
            f"Calling /start_mission (mission_type='{mission_type}', route_id='{route_id}')..."
        )
        if not self.start_mission_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn("/start_mission service not available")
            return

        req = StartMission.Request()
        req.mission_type = str(mission_type)
        req.route_id = str(route_id or "")

        future = self.start_mission_client.call_async(req)
        future.add_done_callback(self._on_start_mission_response)

    def _on_start_mission_response(self, future):
        try:
            response = future.result()
            if response and response.success:
                self.get_logger().info(
                    f"✅ /start_mission response: success={response.success}, message='{response.message}'"
                )
            else:
                msg = response.message if response else "No response"
                self.get_logger().warn(
                    f"⚠️ /start_mission response: success=False, message='{msg}'"
                )
        except Exception as e:
            self.get_logger().error(f"❌ /start_mission exception: {e}")

    def call_cancel_mission(self, mission_type: str = ""):
        self.get_logger().info(
            f"Calling /cancel_mission (mission_type='{mission_type}')..."
        )
        if not self.cancel_mission_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn("/cancel_mission service not available")
            return

        req = CancelMission.Request()
        req.mission_type = str(mission_type or "")

        future = self.cancel_mission_client.call_async(req)
        future.add_done_callback(self._on_cancel_mission_response)

    def _on_cancel_mission_response(self, future):
        try:
            response = future.result()
            if response and response.success:
                self.get_logger().info(
                    f"✅ /cancel_mission response: success={response.success}, message='{response.message}'"
                )
            else:
                msg = response.message if response else "No response"
                self.get_logger().warn(
                    f"⚠️ /cancel_mission response: success=False, message='{msg}'"
                )
        except Exception as e:
            self.get_logger().error(f"❌ /cancel_mission exception: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = RobotStateManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
