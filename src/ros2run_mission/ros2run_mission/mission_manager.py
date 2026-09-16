"""
mission_manager.py
ros2run_mission - Mission Manager Node
======================================================================
역할
- 미션 선택 / 라우팅 (PATROL, DOCKING, RETURN_START 등)
- 현재 미션 lifecycle 관리 (START, CANCEL, PAUSE, RESUME)
- 하위 매니저(PatrolManager, DockingManager, NavigationManager)로 미션 시작/취소/제어 요청
- 하위 상태를 상위 RobotStateManager용 표준 미션 상태(/mission_status)로 변환/발행

주의
- 순찰의 waypoint, 경로, 주행 로직은 PatrolManager가 전담한다.
- 도킹 주행 및 정밀 제어는 DockingManager가 전담한다.
- MissionManager는 하위 매니저의 내부 구현에 결합하지 않고 서비스/토픽 인터페이스를 조율한다.
"""

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from ros2run_interfaces.msg import (
    MissionStatus,
    PatrolStatus,
)
from ros2run_interfaces.srv import (
    CancelMission,
    StartMission,
    StartPatrol,
)

from .mission_types import (
    MissionEvent,
    MissionState,
    MissionType,
)


class MissionManager(Node):
    """
    Mission Selector + Mission Lifecycle Manager

    상위:
        RobotStateManager

    하위:
        PatrolManager
        DockingManager
        NavigationManager
    """

    def __init__(self):
        super().__init__("mission_manager")

        self.cb_group = ReentrantCallbackGroup()

        # =========================================================
        # Current Mission State
        # =========================================================
        self.current_mission = MissionType.NONE
        self.current_state = MissionState.IDLE
        self.current_route_id = ""
        self._is_cancelling = False

        # =========================================================
        # ROS Interfaces
        # =========================================================
        self._set_services()
        self._set_clients()
        self._set_subscriptions()
        self._set_publishers()

        self.get_logger().info("MissionManager 노드가 정상적으로 시작되었습니다.")

    # =============================================================
    # ROS Interface Setup
    # =============================================================

    def _set_services(self):
        self.start_mission_srv = self.create_service(
            StartMission,
            "/start_mission",
            self._handle_start_mission,
            callback_group=self.cb_group,
        )

        self.cancel_mission_srv = self.create_service(
            CancelMission,
            "/cancel_mission",
            self._handle_cancel_mission,
            callback_group=self.cb_group,
        )

        self.pause_mission_srv = self.create_service(
            Trigger,
            "/pause_mission",
            self._handle_pause_mission,
            callback_group=self.cb_group,
        )

        self.resume_mission_srv = self.create_service(
            Trigger,
            "/resume_mission",
            self._handle_resume_mission,
            callback_group=self.cb_group,
        )

    def _set_clients(self):
        # ---------------------------------------------------------
        # Patrol
        # ---------------------------------------------------------
        self.start_patrol_client = self.create_client(
            StartPatrol,
            "/start_patrol",
            callback_group=self.cb_group,
        )

        self.cancel_patrol_client = self.create_client(
            Trigger,
            "/cancel_patrol",
            callback_group=self.cb_group,
        )

        self.stop_patrol_client = self.create_client(
            Trigger,
            "/stop_patrol",
            callback_group=self.cb_group,
        )

        self.resume_patrol_client = self.create_client(
            Trigger,
            "/resume_patrol",
            callback_group=self.cb_group,
        )

        # ---------------------------------------------------------
        # Docking
        # ---------------------------------------------------------
        self.start_docking_client = self.create_client(
            Trigger,
            "/start_docking",
            callback_group=self.cb_group,
        )

        self.cancel_docking_client = self.create_client(
            Trigger,
            "/cancel_docking",
            callback_group=self.cb_group,
        )

        # ---------------------------------------------------------
        # Navigation / Return Start
        # ---------------------------------------------------------
        self.nav_to_start_client = self.create_client(
            Trigger,
            "/navigate_to_start",
            callback_group=self.cb_group,
        )

        self.cancel_nav_client = self.create_client(
            Trigger,
            "/cancel_navigation",
            callback_group=self.cb_group,
        )

    def _set_subscriptions(self):
        # PatrolManager 진행 상태 수신
        self.create_subscription(
            PatrolStatus,
            "/patrol_status",
            self._on_patrol_status,
            10,
            callback_group=self.cb_group,
        )

        # Docking 상태 수신
        self.create_subscription(
            Bool,
            "/charging_dock/docked",
            self._on_docked_status,
            10,
            callback_group=self.cb_group,
        )

    def _set_publishers(self):
        # RobotStateManager 및 외부(GUI 등)가 구독할 표준화된 Mission 상태
        self.mission_status_pub = self.create_publisher(
            MissionStatus,
            "/mission_status",
            10,
        )

    # =============================================================
    # Mission Start
    # =============================================================

    async def _handle_start_mission(self, request, response):
        mission_type = self._parse_mission_type(request.mission_type)

        if mission_type is None or mission_type == MissionType.NONE:
            response.success = False
            response.message = (
                f"지원하지 않거나 유효하지 않은 mission_type: '{request.mission_type}'"
            )
            self.get_logger().warn(response.message)
            return response

        # 이미 미션 실행/일시정지 중인 경우
        if self.current_state in [MissionState.RUNNING, MissionState.PAUSED]:
            if self.current_mission == mission_type:
                if self.current_state == MissionState.PAUSED:
                    self.get_logger().info(
                        f"PAUSED 상태인 {mission_type.value} 미션에 대해 start_mission 수신 -> 재개(resume) 처리 진행"
                    )
                    return await self._handle_resume_mission(
                        Trigger.Request(), response
                    )

                response.success = False
                response.message = (
                    f"현재 이미 {self.current_mission.value} 미션이 실행 중입니다."
                )
                self.get_logger().warn(response.message)
                return response

            # 다른 미션으로 전환 요청인 경우 (예: PATROL -> DOCKING 또는 RETURN_START)
            self.get_logger().info(
                f"🔄 미션 자동 전환 감지: {self.current_mission.value} -> {mission_type.value}. "
                "기존 미션을 취소하고 신규 미션을 개시합니다."
            )
            self._is_cancelling = True
            cancel_success, cancel_msg = await self._dispatch_cancel_mission(
                self.current_mission
            )
            self._is_cancelling = False

            if not cancel_success:
                response.success = False
                response.message = (
                    f"기존 미션({self.current_mission.value}) 취소 실패로 인해 "
                    f"신규 미션({mission_type.value})을 시작할 수 없습니다: {cancel_msg}"
                )
                self.get_logger().error(response.message)
                return response

        self.current_mission = mission_type
        self.current_route_id = str(request.route_id or "").strip()
        self.current_state = MissionState.RUNNING

        # 하위 미션 매니저로 시작 요청 비동기 대기
        success, message = await self._dispatch_start_mission(
            mission_type, self.current_route_id
        )

        if not success:
            self.current_state = MissionState.FAILED

            self._publish_status(
                event=MissionEvent.FAILED,
                detail_message=f"{mission_type.value} 미션 시작 실패: {message}",
            )

            # 시작 요청 자체가 거절되었으므로 상태를 즉시 IDLE로 정리
            self.current_mission = MissionType.NONE
            self.current_route_id = ""
            self.current_state = MissionState.IDLE
            self._publish_status(
                event=MissionEvent.NONE,
                detail_message="미션 시작 실패 후 IDLE 복귀",
            )

            response.success = False
            response.message = f"{mission_type.value} 미션 시작 실패: {message}"
            return response

        self._publish_status(
            event=MissionEvent.STARTED,
            detail_message=f"{mission_type.value} 미션 시작 (route_id='{self.current_route_id}')",
        )

        response.success = True
        response.message = f"{mission_type.value} 미션 시작 요청 성공"
        return response

    # =============================================================
    # Mission Cancel
    # =============================================================

    async def _handle_cancel_mission(self, request, response):
        requested_type = self._parse_mission_type(request.mission_type)

        raw_type = str(request.mission_type or "").strip()
        if raw_type and requested_type is None:
            response.success = False
            response.message = f"알 수 없는 mission_type: '{request.mission_type}'"
            return response

        # 특정 미션 지정 취소 시 현재 미션과의 일치 여부 확인
        if requested_type is not None and requested_type != MissionType.NONE:
            if requested_type != self.current_mission:
                response.success = False
                response.message = (
                    f"현재 실행 중인 미션은 {self.current_mission.value}입니다. "
                    f"(요청된 미션: {requested_type.value})"
                )
                return response

        # 현재 실행 중인 미션이 없음
        if (
            self.current_mission == MissionType.NONE
            or self.current_state == MissionState.IDLE
        ):
            # 만약 명시적으로 특정 미션 취소가 요청되었을 경우 하위 노드 잔여 상태 방어적 청소
            if requested_type == MissionType.PATROL:
                await self._cancel_patrol()
            elif requested_type == MissionType.DOCKING:
                await self._cancel_docking()

            response.success = True
            response.message = "현재 실행 중인 미션이 없습니다."
            return response

        if self._is_cancelling:
            response.success = False
            response.message = "이미 미션 취소 처리가 진행 중입니다."
            return response

        self._is_cancelling = True
        previous_mission = self.current_mission

        success, message = await self._dispatch_cancel_mission(previous_mission)
        self._is_cancelling = False

        if success:
            self.current_state = MissionState.CANCELLED
            self._publish_status(
                event=MissionEvent.CANCELLED,
                detail_message=f"{previous_mission.value} 미션 취소 완료",
            )

            self.current_mission = MissionType.NONE
            self.current_route_id = ""
            self.current_state = MissionState.IDLE
            self._publish_status(
                event=MissionEvent.NONE,
                detail_message="미션 취소 완료 후 IDLE 복귀",
            )

            response.success = True
            response.message = f"{previous_mission.value} 미션 취소 완료"
        else:
            response.success = False
            response.message = f"{previous_mission.value} 미션 취소 실패: {message}"

        return response

    # =============================================================
    # Mission Pause / Resume
    # =============================================================

    async def _handle_pause_mission(self, request, response):
        if self.current_mission != MissionType.PATROL:
            response.success = False
            response.message = f"현재 미션({self.current_mission.value})은 일시정지를 지원하지 않거나 실행 중이 아닙니다."
            return response

        if self.current_state != MissionState.RUNNING:
            response.success = False
            response.message = f"RUNNING 상태에서만 일시정지가 가능합니다. (현재 상태: {self.current_state.name})"
            return response

        if not self.stop_patrol_client.wait_for_service(timeout_sec=1.0):
            response.success = False
            response.message = "/stop_patrol 서비스가 준비되지 않았습니다."
            return response

        future = self.stop_patrol_client.call_async(Trigger.Request())
        res = await future

        if res and res.success:
            self.current_state = MissionState.PAUSED
            self._publish_status(
                event=MissionEvent.PAUSED,
                detail_message=res.message or "PATROL 미션 일시정지 완료",
            )
            response.success = True
            response.message = res.message
        else:
            msg = res.message if res else "서비스 응답 없음"
            response.success = False
            response.message = f"순찰 일시정지 실패: {msg}"

        return response

    async def _handle_resume_mission(self, request, response):
        if self.current_mission != MissionType.PATROL:
            response.success = False
            response.message = (
                f"현재 미션({self.current_mission.value})은 재개를 지원하지 않습니다."
            )
            return response

        if self.current_state != MissionState.PAUSED:
            response.success = False
            response.message = f"PAUSED 상태에서만 재개가 가능합니다. (현재 상태: {self.current_state.name})"
            return response

        if not self.resume_patrol_client.wait_for_service(timeout_sec=1.0):
            response.success = False
            response.message = "/resume_patrol 서비스가 준비되지 않았습니다."
            return response

        future = self.resume_patrol_client.call_async(Trigger.Request())
        res = await future

        if res and res.success:
            self.current_state = MissionState.RUNNING
            self._publish_status(
                event=MissionEvent.RESUMED,
                detail_message=res.message or "PATROL 미션 재개 완료",
            )
            response.success = True
            response.message = res.message
        else:
            msg = res.message if res else "서비스 응답 없음"
            response.success = False
            response.message = f"순찰 재개 실패: {msg}"

        return response

    # =============================================================
    # Mission Dispatcher
    # =============================================================

    async def _dispatch_start_mission(
        self,
        mission_type: MissionType,
        route_id: str,
    ) -> tuple[bool, str]:

        match mission_type:
            case MissionType.PATROL:
                return await self._start_patrol(route_id)
            case MissionType.DOCKING:
                return await self._start_docking()
            case MissionType.RETURN_START:
                return await self._start_return_start()
            case _:
                return False, f"미구현 미션 유형: {mission_type.value}"

    async def _dispatch_cancel_mission(
        self,
        mission_type: MissionType,
    ) -> tuple[bool, str]:

        match mission_type:
            case MissionType.PATROL:
                return await self._cancel_patrol()
            case MissionType.DOCKING:
                return await self._cancel_docking()
            case MissionType.RETURN_START:
                return await self._cancel_return_start()
            case _:
                self.get_logger().warn(f"{mission_type.value} 미션 취소 구현 없음")
                return False, f"미구현 미션 취소 유형: {mission_type.value}"

    # =============================================================
    # Patrol
    # =============================================================

    async def _start_patrol(self, route_id: str) -> tuple[bool, str]:
        if not self.start_patrol_client.wait_for_service(timeout_sec=1.5):
            err_msg = "/start_patrol 서비스가 준비되지 않았습니다."
            self.get_logger().error(err_msg)
            return False, err_msg

        request = StartPatrol.Request()
        request.route_id = route_id or "Corridor"

        self.get_logger().info(
            f"PATROL 미션 요청 전송 → PatrolManager (route_id={request.route_id})"
        )

        future = self.start_patrol_client.call_async(request)
        res = await future

        if res is None:
            err_msg = "PatrolManager 응답 없음"
            self.get_logger().error(err_msg)
            return False, err_msg

        if not res.success:
            self.get_logger().error(f"PatrolManager 시작 거절: {res.message}")
            return False, res.message

        self.get_logger().info(f"PatrolManager 순찰 시작 수락: {res.message}")
        return True, res.message

    async def _cancel_patrol(self) -> tuple[bool, str]:
        if not self.cancel_patrol_client.wait_for_service(timeout_sec=1.5):
            err_msg = "/cancel_patrol 서비스가 준비되지 않았습니다."
            self.get_logger().warn(err_msg)
            return False, err_msg

        self.get_logger().info("PATROL 미션 취소 요청 전송 → PatrolManager")
        future = self.cancel_patrol_client.call_async(Trigger.Request())
        res = await future

        if res is None:
            err_msg = "PatrolManager 취소 응답 없음"
            self.get_logger().error(err_msg)
            return False, err_msg

        if not res.success:
            self.get_logger().warn(f"PatrolManager 순찰 취소 실패: {res.message}")
            return False, res.message

        self.get_logger().info(f"PatrolManager 순찰 취소 성공: {res.message}")
        return True, res.message

    # =============================================================
    # Docking & Return Start (robot_state_manager로부터 이관 대비)
    # =============================================================

    async def _start_docking(self) -> tuple[bool, str]:
        if not self.start_docking_client.wait_for_service(timeout_sec=1.5):
            msg = "/start_docking 서비스 미제공 환경입니다."
            self.get_logger().warn(msg)
            return False, msg

        future = self.start_docking_client.call_async(Trigger.Request())
        res = await future
        if res and res.success:
            return True, res.message
        msg = res.message if res else "응답 없음"
        return False, msg

    async def _cancel_docking(self) -> tuple[bool, str]:
        if not self.cancel_docking_client.wait_for_service(timeout_sec=1.0):
            return False, "/cancel_docking 서비스 미제공"
        future = self.cancel_docking_client.call_async(Trigger.Request())
        res = await future
        if res and res.success:
            return True, res.message
        return False, res.message if res else "응답 없음"

    async def _start_return_start(self) -> tuple[bool, str]:
        if not self.nav_to_start_client.wait_for_service(timeout_sec=1.5):
            msg = "/navigate_to_start 서비스 미제공 환경입니다."
            self.get_logger().warn(msg)
            return False, msg

        self.get_logger().info("시작점 복귀 자율주행(/navigate_to_start) 요청 전송...")
        future = self.nav_to_start_client.call_async(Trigger.Request())

        # /navigate_to_start 는 목적지 도착 시까지 블로킹되므로,
        # 서비스 핸들러가 지연되지 않도록 완료 콜백으로 비동기 처리합니다.
        future.add_done_callback(self._on_return_start_done)
        return True, "시작점 복귀 주행이 시작되었습니다."

    def _on_return_start_done(self, future):
        try:
            res = future.result()
            if res and res.success:
                self.get_logger().info("✅ NavigationManager → RETURN_START COMPLETED")
                self.current_state = MissionState.COMPLETED
                self._publish_status(
                    event=MissionEvent.COMPLETED,
                    detail_message="시작점 복귀 완료",
                )
            else:
                msg = res.message if res else "응답 없음"
                self.get_logger().warn(
                    f"❌ NavigationManager → RETURN_START FAILED: {msg}"
                )
                self.current_state = MissionState.FAILED
                self._publish_status(
                    event=MissionEvent.FAILED,
                    detail_message=f"시작점 복귀 실패: {msg}",
                )
        except Exception as e:
            self.get_logger().error(f"시작점 복귀 결과 처리 예외: {e}")
            self.current_state = MissionState.FAILED
            self._publish_status(
                event=MissionEvent.FAILED,
                detail_message=f"시작점 복귀 예외 발생: {e}",
            )
        finally:
            self.current_mission = MissionType.NONE
            self.current_route_id = ""
            self.current_state = MissionState.IDLE
            self._publish_status(
                event=MissionEvent.NONE,
                detail_message="시작점 복귀 종료 후 대기 상태 복귀",
            )

    async def _cancel_return_start(self) -> tuple[bool, str]:
        if not self.cancel_nav_client.wait_for_service(timeout_sec=1.0):
            return False, "/cancel_navigation 서비스 미제공"
        self.get_logger().info("시작점 복귀 주행 취소(/cancel_navigation) 요청 전송...")
        future = self.cancel_nav_client.call_async(Trigger.Request())
        res = await future
        if res and res.success:
            return True, res.message
        msg = res.message if res else "응답 없음"
        return False, msg

    # =============================================================
    # Status Callbacks
    # =============================================================

    def _on_docked_status(self, msg: Bool):
        """도킹 완료 메시지 수신 시 처리"""
        if self.current_mission == MissionType.DOCKING and msg.data:
            if self.current_state != MissionState.COMPLETED:
                self.get_logger().info("✅ Docking 완료 신호 수신 → DOCKING COMPLETED")
                self.current_state = MissionState.COMPLETED
                self._publish_status(
                    event=MissionEvent.COMPLETED,
                    detail_message="DOCKING 미션 완료",
                )
                self.current_mission = MissionType.NONE
                self.current_route_id = ""
                self.current_state = MissionState.IDLE
                self._publish_status(
                    event=MissionEvent.NONE,
                    detail_message="도킹 완료 후 IDLE 복귀",
                )

    def _on_patrol_status(self, msg: PatrolStatus):
        # 현재 미션이 PATROL이 아니거나, 이미 취소 처리 중이면 간섭 차단
        if self.current_mission != MissionType.PATROL or self._is_cancelling:
            return

        # ---------------------------------------------------------
        # 1. Patrol 완료 (PatrolStatus.EVENT_PATROL_FINISHED == 1, STATE_COMPLETED == 4)
        # ---------------------------------------------------------
        if (
            msg.event == PatrolStatus.EVENT_PATROL_FINISHED
            or msg.state == PatrolStatus.STATE_COMPLETED
        ):
            if self.current_state != MissionState.COMPLETED:
                self.get_logger().info("✅ PatrolManager → PATROL COMPLETED")
                self.current_state = MissionState.COMPLETED

                self._publish_status(
                    event=MissionEvent.COMPLETED,
                    detail_message="PATROL 미션 완료",
                    patrol_msg=msg,
                )

                self.current_mission = MissionType.NONE
                self.current_route_id = ""
                self.current_state = MissionState.IDLE

                self._publish_status(
                    event=MissionEvent.NONE,
                    detail_message="순찰 완료 후 대기 상태 복귀",
                )
            return

        # ---------------------------------------------------------
        # 2. Patrol 이동 실패로 인한 일시정지 (EVENT_NAVIGATION_FAILED == 2)
        #    PatrolManager는 이동 실패 시 상태를 PAUSED로 유지하여 관리자 개입 후 재개(/resume) 또는 취소(/cancel)를 허용함
        # ---------------------------------------------------------
        if msg.event == PatrolStatus.EVENT_NAVIGATION_FAILED:
            if self.current_state != MissionState.PAUSED:
                self.get_logger().warn(
                    f"⚠️ PatrolManager → NAVIGATION FAILED (PAUSED) ({msg.detail_message})"
                )
                self.current_state = MissionState.PAUSED
                self._publish_status(
                    event=MissionEvent.FAILED,
                    detail_message=f"이동 실패로 인한 순찰 일시정지: {msg.detail_message}",
                    patrol_msg=msg,
                )
            return

        # ---------------------------------------------------------
        # 3. Patrol 완전 실패 (PatrolStatus.STATE_FAILED == 5, EVENT_TASK_FAILED == 3)
        # ---------------------------------------------------------
        if (
            msg.state == PatrolStatus.STATE_FAILED
            or msg.event == PatrolStatus.EVENT_TASK_FAILED
        ):
            if self.current_state != MissionState.FAILED:
                self.get_logger().warn(
                    f"❌ PatrolManager → PATROL FAILED ({msg.detail_message})"
                )
                self.current_state = MissionState.FAILED

                self._publish_status(
                    event=MissionEvent.FAILED,
                    detail_message=f"PATROL 미션 실패: {msg.detail_message}",
                    patrol_msg=msg,
                )

                # 실패 처리 후 미션 및 상태를 정리하여 1초 주기 타이머에 의한 반복 발행 방지
                self.current_mission = MissionType.NONE
                self.current_route_id = ""
                self.current_state = MissionState.IDLE

                self._publish_status(
                    event=MissionEvent.NONE,
                    detail_message="순찰 실패 후 대기 상태 복귀",
                )
            return

        # ---------------------------------------------------------
        # 3. Patrol 취소 (PatrolStatus.EVENT_PATROL_CANCELLED == 4)
        # ---------------------------------------------------------
        if msg.event == PatrolStatus.EVENT_PATROL_CANCELLED:
            if self.current_state != MissionState.CANCELLED:
                self.get_logger().info("🛑 PatrolManager → PATROL CANCELLED")
                self.current_state = MissionState.CANCELLED

                self._publish_status(
                    event=MissionEvent.CANCELLED,
                    detail_message="PATROL 미션 취소",
                    patrol_msg=msg,
                )

                self.current_mission = MissionType.NONE
                self.current_route_id = ""
                self.current_state = MissionState.IDLE

                self._publish_status(
                    event=MissionEvent.NONE,
                    detail_message="순찰 취소 후 대기 상태 복귀",
                )
            return

        # ---------------------------------------------------------
        # 4. Patrol 일시정지 (PatrolStatus.STATE_PAUSED == 3, EVENT_HAZARD_DETECTED == 5)
        # ---------------------------------------------------------


        if msg.event == PatrolStatus.EVENT_LOST_OBJECT_DETECTED:
            self.get_logger().warn(
                f"🔎 PatrolManager → LOST OBJECT DETECTED ({msg.detail_message})"
            )

            self.current_state = MissionState.PAUSED

            self._publish_status(
                event=MissionEvent.LOST_OBJECT_DETECTED,
                detail_message=(
                    msg.detail_message
                    or "분실물이 감지되어 순찰이 일시정지되었습니다."
                ),
                patrol_msg=msg,
            )
            return

        if (
            msg.state == PatrolStatus.STATE_PAUSED
            or msg.event == PatrolStatus.EVENT_HAZARD_DETECTED
        ):
            if self.current_state != MissionState.PAUSED:
                self.get_logger().warn(
                    f"⚠️ PatrolManager → PATROL PAUSED ({msg.detail_message})"
                )
                self.current_state = MissionState.PAUSED
                self._publish_status(
                    event=MissionEvent.PAUSED,
                    detail_message=msg.detail_message or "PATROL 미션 일시정지",
                    patrol_msg=msg,
                )
            return

        # ---------------------------------------------------------
        # 5. Patrol 일시정지 상태에서 재개 감지
        # ---------------------------------------------------------
        if self.current_state == MissionState.PAUSED and msg.state in [
            PatrolStatus.STATE_MOVING,
            PatrolStatus.STATE_EXECUTING_TASK,
        ]:
            self.get_logger().info("▶️ PatrolManager → PATROL RESUMED")
            self.current_state = MissionState.RUNNING
            self._publish_status(
                event=MissionEvent.RESUMED,
                detail_message="PATROL 미션 재개",
                patrol_msg=msg,
            )
            return

        # ---------------------------------------------------------
        # 6. 일반 순찰 진행 중 상태 중계
        # ---------------------------------------------------------
        if self.current_state == MissionState.RUNNING:
            self._publish_status(
                event=MissionEvent.NONE,
                patrol_msg=msg,
            )

    # =============================================================
    # Message Conversion & Publishing
    # =============================================================

    def _publish_status(
        self,
        event: MissionEvent = MissionEvent.NONE,
        detail_message: str = "",
        patrol_msg: PatrolStatus | None = None,
    ):
        msg = MissionStatus()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = int(self.current_state)
        msg.event = int(event)
        msg.mission_type = self.current_mission.value
        msg.route_id = self.current_route_id

        if patrol_msg is not None:
            msg.current_waypoint_index = int(patrol_msg.current_waypoint_index)
            msg.total_waypoints = int(patrol_msg.total_waypoints)
            if not detail_message:
                detail_message = patrol_msg.detail_message
        else:
            msg.current_waypoint_index = 0
            msg.total_waypoints = 0

        msg.detail_message = detail_message or ""

        self.mission_status_pub.publish(msg)

    # =============================================================
    # Utility
    # =============================================================

    def _parse_mission_type(self, value) -> MissionType | None:
        if value is None:
            return None

        val_str = str(value).strip().upper()
        if not val_str:
            return None

        if val_str == "NONE":
            return MissionType.NONE

        try:
            return MissionType[val_str]
        except KeyError:
            return None


def main(args=None):
    rclpy.init(args=args)

    node = MissionManager()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
