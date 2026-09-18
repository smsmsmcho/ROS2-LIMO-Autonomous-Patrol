import math
import os
import sys
import time
from pathlib import Path

import PyQt5

# OpenCV(cv2)가 PyQt5의 Qt 플랫폼 플러그인을 오염시키는 현상 방지
_pyqt_plugins = os.path.join(os.path.dirname(PyQt5.__file__), "Qt5", "plugins")
if os.path.exists(_pyqt_plugins):
    os.environ["QT_QPA_PLATFORM_PLUGIN_PATH"] = _pyqt_plugins

import cv2
import rclpy
import yaml
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from ros2run_gui.main import MainWindow
from ros2run_gui.ros_workers.handler_control import ControlHandler
from ros2run_gui.ros_workers.handler_logging import LoggingHandler
from ros2run_gui.ros_workers.handler_status import StatusHandler
from ros2run_gui.ros_workers.handler_telemetry import TelemetryHandler
from ros2run_gui.ros_workers.handler_visual import VisualHandler
from ros2run_interfaces.msg import MissionStatus, PatrolStatus, RobotStatus
from ros2run_interfaces.srv import (
    CancelMission,
    GetWaypoints,
    SetRemoteControl,
    StartMission,
)

ROBOT = "csm@192.168.250.27"


class MainROSNode(Node):
    def __init__(self, ui_window):
        super().__init__("ros2run_gui_main_node")
        self.ui = ui_window

        self.declare_parameter("publish_debug_image", True)
        self.declare_parameter("image_topic", "/yolo_image/compressed")
        self.declare_parameter("raw_image_topic", "/camera/color/image_raw/compressed")
        self.image_topic = self.get_parameter("image_topic").value
        self.raw_image_topic = self.get_parameter("raw_image_topic").value
        self._last_yolo_time = 0.0

        self.bridge = CvBridge()
        self.frame_count = 0
        self.frame_skip = 2
        self.fire_alert_played = False
        self.safe_alert_played = True
        self.last_camera_time = time.time()
        self.last_fire_detected_time = time.time()
        self.last_robot_state = ""
        self._last_is_rc_override = False
        self.last_mission_log = ""
        self.current_progress = 0
        self._is_requesting_waypoints = False
        self.check_timer = None

        self.camera_error_logged = False
        self._latest_cv_frame = None

        self.visual_handler = VisualHandler(self.ui)
        self.status_handler = StatusHandler(self.ui)
        self.telemetry_handler = TelemetryHandler(self.ui)
        self.control_handler = ControlHandler(self.ui, self)
        self.logging_handler = LoggingHandler(self.ui)

        self.ros_timer = QTimer()
        self.ros_timer.timeout.connect(self.spin_ros)
        self.ros_timer.start(30)

        self.connection_timer = QTimer()
        self.connection_timer.timeout.connect(self.check_connection_timeout)
        self.connection_timer.start(1000)

        self.estop_pub = self.create_publisher(Bool, "/estop", 10)
        self.led_pub = self.create_publisher(Int32, "/cmd/led_color", 10)
        self.cmd_vel_pub = self.create_publisher(Twist, "/gui/cmd_vel", 10)
        self.fire_detected_pub = self.create_publisher(Bool, "/fire_detected", 10)

        self.start_mission_client = self.create_client(
            StartMission, "/gui/start_mission"
        )
        self.set_initial_pose_client = self.create_client(
            Trigger, "/gui/init_amcl_pose"
        )
        self.cli_get_waypoints = self.create_client(GetWaypoints, "/gui/get_waypoints")
        self.remote_srv_client = self.create_client(
            SetRemoteControl, "/gui/set_remote_control"
        )
        self.resume_mission_client = self.create_client(Trigger, "/gui/resume_mission")
        self.emergency_stop_client = self.create_client(Trigger, "/gui/emergency_stop")
        self.reset_standby_client = self.create_client(Trigger, "/gui/reset_to_standby")
        self.cancel_mission_client = self.create_client(
            CancelMission, "/gui/cancel_mission"
        )

        self.camera_watchdog = self.create_timer(1.0, self.check_camera_alive)

        self.request_waypoints()

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # 1순위: YOLO 디버그 영상 구독
        self.image_sub = self.create_subscription(
            CompressedImage, self.image_topic, self._yolo_image_callback, qos_profile
        )
        # 2순위 (Fallback): 원본 카메라 영상 구독
        if self.raw_image_topic and self.raw_image_topic != self.image_topic:
            self.raw_image_sub = self.create_subscription(
                CompressedImage,
                self.raw_image_topic,
                self._raw_image_callback,
                qos_profile,
            )
        self.heartbeat_sub = self.create_subscription(
            String, "/heartbeat", self.heartbeat_callback, 10
        )
        self.status_sub = self.create_subscription(
            RobotStatus, "/robot_status", self.robot_status_callback, 10
        )
        self.sub_mission_status = self.create_subscription(
            MissionStatus, "/mission_status", self.mission_status_callback, 10
        )
        self.fire_detected_sub = self.create_subscription(
            Bool, "/fire_detected", self.fire_detected_callback, 10
        )
        self._last_hazard_popup_wp = ""
        self._hazard_dialog = None
        self.patrol_status_sub = self.create_subscription(
            PatrolStatus, "/patrol_status", self._patrol_status_callback, 10
        )
        self.ui.btn_clear_fire.clicked.connect(self.handle_fire_cleared)
        self.ui.btn_lost_object_confirm.clicked.connect(
        self.handle_lost_object_confirmed
        )

        # TF 버퍼 및 리스너 (현재 위치 조회용)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # AMCL 포즈 백업 서브스크립션
        self._latest_amcl_pose = None
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            self._amcl_pose_callback,
            10,
        )

    def handle_remote_mode_toggle(self, checked):
        if checked:
            self.logging_handler.append_log(
                "[안내] 원격 조종 모드 ON 요청 신호를 전송합니다."
            )
        else:
            self.logging_handler.append_log(
                "[안내] 원격 조종 모드 OFF 요청 신호를 전송합니다."
            )

        self.request_remote_control(checked)

    def request_remote_control(self, enable: bool):
        if not self.remote_srv_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error("원격 제어 서비스를 찾을 수 없습니다.")
            return

        req = SetRemoteControl.Request()
        req.enable = enable

        future = self.remote_srv_client.call_async(req)
        future.add_done_callback(self.remote_control_callback)

    def remote_control_callback(self, future):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info(f"원격 제어 변경 성공: {response.message}")
            else:
                self.get_logger().error(f"원격 제어 변경 실패: {response.message}")
        except Exception as e:
            self.get_logger().error(f"서비스 호출 예외: {e}")

    def publish_cmd_vel(self, linear_x: float, angular_z: float):
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self.cmd_vel_pub.publish(msg)

    def request_waypoints(self):
        """백그라운드에서 주기적으로 경로 서비스 연결 및 로드를 시도"""
        if self.control_handler.loaded_routes:
            return

        self.get_logger().info(
            "백그라운드에서 경로 서비스(/gui/get_waypoints) 연결 및 데이터 로드를 시도합니다..."
        )
        if not hasattr(self, "check_timer") or self.check_timer is None:
            self.check_timer = self.create_timer(1.0, self.check_service_and_request)

    def check_service_and_request(self):
        """경로 데이터가 비어있고 요청 중이 아니면 서비스 가용성 확인 후 요청 전송"""
        if self.control_handler.loaded_routes:
            if hasattr(self, "check_timer") and self.check_timer is not None:
                self.check_timer.cancel()
                self.check_timer = None
            return

        if self._is_requesting_waypoints:
            return

        if self.cli_get_waypoints.service_is_ready():
            self.get_logger().info("경로 서비스 연결 확인! 경로 데이터를 요청합니다.")
            self._is_requesting_waypoints = True
            req = GetWaypoints.Request()
            future = self.cli_get_waypoints.call_async(req)
            future.add_done_callback(self.get_waypoints_callback)
        else:
            self.get_logger().info(
                "경로 데이터 서비스(/gui/get_waypoints) 대기 중...",
                throttle_duration_sec=3.0,
            )

    def get_waypoints_callback(self, future):
        self._is_requesting_waypoints = False
        try:
            response = future.result()

            if response and response.success and response.yaml_raw:
                self.get_logger().info("경로 데이터 수신 완료! 파싱을 시작합니다.")

                yaml_data = yaml.safe_load(response.yaml_raw)

                self.control_handler.setup_routes_from_yaml(yaml_data)
                if self.control_handler.loaded_routes:
                    self.logging_handler.append_log(
                        f"[안내] 경로 데이터 {len(self.control_handler.loaded_routes)}개 로드 완료!"
                    )
                    if hasattr(self, "check_timer") and self.check_timer is not None:
                        self.check_timer.cancel()
                        self.check_timer = None

            else:
                msg = response.message if response else "응답 없음"
                self.get_logger().warn(f"경로 로드 응답 실패: {msg}")

        except Exception as e:
            self.get_logger().error(f"YAML 통신/파싱 중 에러 발생: {e}")

    def mission_status_callback(self, msg: MissionStatus):
        if msg.detail_message:
            if self.last_mission_log != msg.detail_message:
                self.logging_handler.append_log(
                    f"[{msg.mission_type}] {msg.detail_message}"
                )
                self.last_mission_log = msg.detail_message

        if msg.event == MissionStatus.LOST_OBJECT_DETECTED_EVENT:
            detail = msg.detail_message or "분실물이 감지되었습니다."
            self.logging_handler.append_log(
                f"🔎 [분실물 감지]"
            )
            self.get_logger().warn(
                f"🔎 [분실물 감지]"
            )
            object_name = "알 수 없는 분실물"

            if "phone" in detail.lower():
                object_name = "phone"
            elif "wallet" in detail.lower():
                object_name = "wallet"
            elif "bag" in detail.lower():
                object_name = "bag"

            self.ui.show_lost_object_dialog(object_name)

            return

        # MissionStatus.COMPLETED == 3
        if msg.state == 3:
            self.current_progress = 100
            self.status_handler.update_progress(100)
            self.status_handler.update_led_color("gray")
            return

        if msg.total_waypoints > 0:
            adjusted_index = msg.current_waypoint_index
            calculated_progress = int((adjusted_index / msg.total_waypoints) * 100)

            if calculated_progress == 0 and msg.current_waypoint_index == 0:
                self.current_progress = 0
            elif calculated_progress > self.current_progress:
                self.current_progress = calculated_progress

            self.status_handler.update_progress(self.current_progress)

    def handle_set_initial_pose(self):
        if not self.set_initial_pose_client.service_is_ready():
            self.logging_handler.append_log(
                "[에러] 초기 위치 설정 서비스가 연결되지 않았습니다!"
            )
            return

        req = Trigger.Request()
        future = self.set_initial_pose_client.call_async(req)
        future.add_done_callback(self.set_initial_pose_callback)

        self.logging_handler.append_log("[명령] AMCL 초기화 요청을 보냅니다...")

    def set_initial_pose_callback(self, future):
        try:
            response = future.result()
            if response.success:
                self.logging_handler.append_log(
                    "[완료] 로봇의 AMCL 초기화가 완료되었습니다."
                )

            else:
                self.logging_handler.append_log(
                    f"[실패] 초기화 실패: {response.message}"
                )  # 로봇과 통신은 되나 실패
        except Exception as e:
            self.logging_handler.append_log(
                f"[오류] 초기 위치 설정 실패: {e!s}"
            )  # 아예 로봇과 통신 자체가 안됌

    def handle_start_mission(self):
        path_type = self.ui.cb_path.currentText().strip()
        if not path_type and self.ui.cb_path.count() > 0:
            self.ui.cb_path.setCurrentIndex(0)
            path_type = (
                self.ui.cb_path.currentText().strip() or self.ui.cb_path.itemText(0)
            )

        if not path_type:
            self.logging_handler.append_log(
                "[경고] 선택된 경로가 없습니다. 경로 데이터 수신을 재시도합니다."
            )
            self.request_waypoints()
            return

        if not self.start_mission_client.service_is_ready():
            self.logging_handler.append_log(
                "[에러] 미션 관리 서비스(/gui/start_mission)가 응답하지 않습니다!"
            )
            return

        mission_type = "PATROL"

        req = StartMission.Request()
        req.mission_type = mission_type
        req.route_id = path_type

        self.logging_handler.append_log(
            f"[명령] 로봇에 미션 시작 요청 중... (유형: {mission_type}, 경로: {path_type})"
        )

        future = self.start_mission_client.call_async(req)
        future.add_done_callback(self.start_mission_callback)

        self.current_progress = 0
        self.status_handler.update_progress(0)

    def start_mission_callback(self, future):
        try:
            response = future.result()

            if response.success:
                self.logging_handler.append_log(
                    f"[완료] 로봇이 {self.ui.cb_path.currentText()} 경로로 미션을 시작했습니다!"
                )
                self.status_handler.update_led_color("blue")
            else:
                self.logging_handler.append_log(
                    f"[실패] 로봇이 미션 시작을 거부했습니다. 이유: {response.message}"
                )
        except Exception as e:
            self.logging_handler.append_log(f"[오류] 미션 시작 명령 전달 실패: {e!s}")

    def handle_estop(self):
        if self.last_robot_state == "EMERGENCY_STOP":
            if not self.reset_standby_client.service_is_ready():
                self.logging_handler.append_log(
                    "[에러] 비상 정지 해제(STANDBY 복귀) 서비스가 응답하지 않습니다!"
                )
                return

            req = Trigger.Request()
            future = self.reset_standby_client.call_async(req)
            future.add_done_callback(self.reset_standby_callback)

            self.logging_handler.append_log(
                "[명령] 비상 정지 해제 버튼 눌림! STANDBY 복귀 요청 중..."
            )
        else:
            if not self.emergency_stop_client.service_is_ready():
                self.logging_handler.append_log(
                    "[에러] 비상 정지(E-STOP) 서비스가 응답하지 않습니다!"
                )
                return

            req = Trigger.Request()
            future = self.emergency_stop_client.call_async(req)
            future.add_done_callback(self.emergency_stop_callback)

            self.status_handler.update_led_color("red")
            self.logging_handler.append_log(
                "[긴급] 비상 정지(E-STOP) 버튼 눌림! 순찰 강제 정지!"
            )
            QTimer.singleShot(3000, lambda: self.status_handler.update_led_color("red"))

    def emergency_stop_callback(self, future):
        try:
            response = future.result()
            if response.success:
                self.logging_handler.append_log(
                    "[완료] 로봇이 성공적으로 비상 정지(E-STOP) 되었습니다."
                )
            else:
                self.logging_handler.append_log(
                    f"[실패] 비상 정지 실패: {response.message}"
                )
        except Exception as e:
            self.logging_handler.append_log(
                f"[오류] 비상 정지 명령 전달 중 통신 에러: {e!s}"
            )

    def reset_standby_callback(self, future):
        try:
            response = future.result()
            if response.success:
                self.logging_handler.append_log(
                    "[완료] 로봇 비상 정지가 해제되어 STANDBY 상태로 복귀했습니다."
                )
            else:
                self.logging_handler.append_log(
                    f"[실패] 비상 정지 해제 실패: {response.message}"
                )
        except Exception as e:
            self.logging_handler.append_log(
                f"[오류] 비상 정지 해제 명령 전달 중 통신 에러: {e!s}"
            )

    def handle_cancel_mission(self):
        if not self.cancel_mission_client.service_is_ready():
            self.logging_handler.append_log(
                "[에러] 임무 취소 서비스(/gui/cancel_mission)가 응답하지 않습니다!"
            )
            return

        req = CancelMission.Request()
        req.mission_type = "PATROL"
        future = self.cancel_mission_client.call_async(req)
        future.add_done_callback(self.cancel_mission_callback)

        self.logging_handler.append_log("[명령] 임무 취소 요청을 전송합니다...")

    def cancel_mission_callback(self, future):
        try:
            response = future.result()
            if response.success:
                self.logging_handler.append_log(
                    f"[완료] 임무가 성공적으로 취소되었습니다. ({response.message})"
                )
            else:
                self.logging_handler.append_log(
                    f"[실패] 임무 취소 실패: {response.message}"
                )
        except Exception as e:
            self.logging_handler.append_log(
                f"[오류] 임무 취소 명령 전달 중 통신 에러: {e!s}"
            )

    def spin_ros(self):
        rclpy.spin_once(self, timeout_sec=0)

    def check_connection_timeout(self):
        if hasattr(self, "status_handler"):
            self.status_handler.check_heartbeat()

    def publish_estop(self, is_stop: bool):
        msg = Bool()
        msg.data = is_stop
        self.estop_pub.publish(msg)

    def _yolo_image_callback(self, msg):
        """1순위: YOLO 디버그 영상 수신 시 타임스탬프 갱신 후 화면 표시"""
        self._last_yolo_time = time.time()
        self.image_callback(msg)

    def _raw_image_callback(self, msg):
        """2순위 (Fallback): 최근 1.5초간 YOLO 영상이 없을 때만 원본 카메라 영상 화면 표시"""
        if time.time() - self._last_yolo_time > 1.5:
            self.image_callback(msg)

    def _patrol_status_callback(self, msg: PatrolStatus):
        """순찰 상태 및 이상 이벤트 수신 콜백 (온라인 상태 관리자 팝업 연동)"""
        if msg.event == PatrolStatus.EVENT_HAZARD_DETECTED:
            wp_id = msg.current_waypoint_id or f"{msg.current_waypoint_index + 1}번"
            if self._last_hazard_popup_wp != wp_id:
                self._last_hazard_popup_wp = wp_id
                log_msg = f"🚨 [시설물 이상 감지] 경유지 '{wp_id}' 이상 확인! 관리자 확인이 필요합니다."
                self.logging_handler.append_log(log_msg)
                self.get_logger().warn(log_msg)

                try:
                    self.ui.show_hazard_dialog(wp_id)
                except Exception as e:
                    self.get_logger().error(f"관리자 이상 알림 팝업 표시 실패: {e}")

    def image_callback(self, msg):
        self.last_camera_time = time.time()
        self.frame_count += 1
        self.status_handler.receive_heartbeat()
        if self.frame_skip > 1:
            if self.frame_count % self.frame_skip != 0:
                return
        try:
            frame = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding="bgr8")
            self._latest_cv_frame = frame
            self.visual_handler.update_camera_frame(frame)
        except Exception as e:
            self.get_logger().error(f"cv_bridge conversion failed: {e}")
            return

    def check_camera_alive(self):
        current_time = time.time()
        camera_disconnected = current_time - self.last_camera_time > 3.0

        # ==========================================================
        # 카메라 상태 확인
        # ==========================================================
        if camera_disconnected:
            if not self.camera_error_logged:
                self.logging_handler.append_log("[경고] 카메라 영상 수신 단절!")
                self.status_handler.update_led_color("green")
                self.camera_error_logged = True
        else:
            if self.camera_error_logged:
                self.logging_handler.append_log(
                    "[안내] 카메라 영상 수신이 복구되었습니다."
                )
                if not self.fire_alert_played:
                    self.status_handler.update_led_color("blue")
                self.camera_error_logged = False

    def heartbeat_callback(self, msg):
        self.status_handler.receive_heartbeat()
        # 브링업 실행 감지: 경로 데이터가 비어있으면 백그라운드 재요청
        if not self.control_handler.loaded_routes:
            self.check_service_and_request()

    def led_callback(self, msg):
        if not self.fire_alert_played:
            self.status_handler.update_led_color(msg.data)

    def robot_status_callback(self, msg):
        current_state = msg.state
        detailed_reason = getattr(msg, "detailed_reason", "")
        is_rc_override = "RC_REMOTE" in detailed_reason

        state_changed = self.last_robot_state != current_state
        rc_override_changed = self._last_is_rc_override != is_rc_override

        if state_changed or (current_state == "REMOTE_CONTROL" and rc_override_changed):
            print(
                f"[디버그] 상태 로그 수신됨: {current_state} (상세: {detailed_reason})"
            )
            reason_info = f" ({detailed_reason})" if detailed_reason else ""
            self.logging_handler.append_log(f"[상태 전환] {current_state}{reason_info}")

            # E-STOP 버튼 토글 UI 동기화
            self.ui.set_estop_state(current_state == "EMERGENCY_STOP")

            # 1. 비상 정지 상태 시 수동 조종 방향키 잠금
            if current_state == "EMERGENCY_STOP":
                self.ui.set_directional_buttons_enabled(False)

            # 2. 원격 제어 모드(REMOTE_CONTROL) 진입 및 갱신
            elif current_state == "REMOTE_CONTROL":
                self._last_is_rc_override = is_rc_override
                self.ui.btn_remote_mode.blockSignals(True)
                self.ui.btn_remote_mode.setChecked(True)
                if is_rc_override:
                    self.ui.btn_remote_mode.setText("원격 조종 모드 (하드웨어 조종기)")
                    self.ui.set_directional_buttons_enabled(False)
                    self.status_handler.update_led_color("orange")
                    self.logging_handler.append_log(
                        "🎮 [하드웨어 개입] LIMO 물리 조종기 스위치 ON -> 수동 제어로 전환됨 (UI 방향키 잠금)"
                    )
                else:
                    self.ui.btn_remote_mode.setText("원격 조종 모드 (ON)")
                    self.ui.set_directional_buttons_enabled(True)
                    self.status_handler.update_led_color("orange")
                self.ui.btn_remote_mode.blockSignals(False)

            # 2. 원격 제어 모드에서 다른 상태로 복귀
            elif self.last_robot_state == "REMOTE_CONTROL":
                self._last_is_rc_override = False
                self.ui.btn_remote_mode.blockSignals(True)
                self.ui.btn_remote_mode.setChecked(False)
                self.ui.btn_remote_mode.setText("원격 조종 모드 on/off")
                self.ui.btn_remote_mode.blockSignals(False)
                self.ui.set_directional_buttons_enabled(False)

                if current_state == "MISSION":
                    self.status_handler.update_led_color("blue")
                    self.logging_handler.append_log(
                        "🤖 [자동 복귀] 조종기 제어 해제 -> 자율 주행/미션 이어서 재개"
                    )
                elif current_state == "STANDBY":
                    self.status_handler.update_led_color("green")
                    self.logging_handler.append_log(
                        "✅ [상태 복귀] 조종기 제어 해제 -> 대기(STANDBY) 모드 복귀"
                    )
                elif current_state == "RETURN_HOME":
                    self.status_handler.update_led_color("blue")
                    self.logging_handler.append_log(
                        "🏠 [상태 복귀] 조종기 제어 해제 -> 복귀/도킹(RETURN_HOME) 재개"
                    )

            self.last_robot_state = current_state

        # /robot_status 토픽으로부터 배터리 정보 갱신
        if hasattr(msg, "battery_percentage"):
            self.battery = int(msg.battery_percentage)
            self.battery = max(0, min(100, self.battery))
            self.voltage = getattr(msg, "battery_voltage", 0.0)
            self.telemetry_handler.update_battery(self.battery)
            self.status_handler.receive_heartbeat()

            if self.battery <= 35:
                self.status_handler.update_led_color("green")

        # 브링업 실행 감지: 경로 데이터가 비어있으면 백그라운드 재요청
        if not self.control_handler.loaded_routes:
            self.check_service_and_request()

    def handle_fire_detected(self):
        if self.fire_alert_played:
            return

        current_time = time.strftime("%Y-%m-%d %H:%M:%S")

        self.logging_handler.append_log(
            "[긴급] 화재 감지! 로봇 주행을 강제 정지합니다."
        )

        with open("event_log.txt", "a", encoding="utf-8") as f:
            f.write(f"[{current_time}] FIRE_EVENT : 화재 발생\n")

        self.status_handler.update_led_color("red")
        self.ui.fire_dialog.show()

        self.fire_alert_played = True

    def handle_fire_cleared(self):
        self.ui.fire_dialog.hide()
        self.publish_estop(False)
        self.status_handler.update_led_color("blue")
        if not self.resume_mission_client.wait_for_service(timeout_sec=1.0):
            self.logging_handler.append_log(
                "[에러] 미션 재개 서비스를 찾을 수 없습니다! (/gui/resume_mission)"
            )
        else:
            req = Trigger.Request()
            future = self.resume_mission_client.call_async(req)
            future.add_done_callback(self.resume_mission_callback)
        self.logging_handler.append_log("[안내] 화재상황 종료. 로봇 주행을 재개합니다")

        current_time = time.strftime("%Y-%m-%d %H:%M:%S")
        with open("event_log.txt", "a", encoding="utf-8") as f:
            f.write(
                f"[{current_time}] FIRE_EVENT_CLEARED : 관리자 확인 완료 및 미션 재개\n"
            )
        self.fire_alert_played = False

        status_msg = Bool()
        status_msg.data = False
        self.fire_detected_pub.publish(status_msg)

    def handle_lost_object_confirmed(self):
        """분실물 확인 완료 후 순찰 재개"""
        self.ui.lost_object_dialog.hide()

        if not self.resume_mission_client.wait_for_service(timeout_sec=1.0):
            self.logging_handler.append_log(
                "[에러] 미션 재개 서비스를 찾을 수 없습니다! "
                "(/gui/resume_mission)"
            )
            return

        req = Trigger.Request()
        future = self.resume_mission_client.call_async(req)
        future.add_done_callback(self.resume_mission_callback)

        self.logging_handler.append_log(
            "[안내] 분실물 확인 완료. 로봇 순찰을 재개합니다."
        )

    def fire_detected_callback(self, msg: Bool):
        if msg.data:
            # 카메라에서 화재 감지 → 즉시 긴급정지
            self.handle_fire_detected()

    def resume_mission_callback(self, future):
        try:
            response = future.result()

            if response.success:
                self.logging_handler.append_log(
                    f"[완료] 로봇 미션 재개 성공: {response.message}"
                )
            else:
                self.logging_handler.append_log(
                    f"[실패] 로봇 미션 재개 거부: {response.message}"
                )

        except Exception as e:
            self.logging_handler.append_log(
                f"[오류] 미션 재개 명령 전달 중 통신 에러: {e!s}"
            )

    def _amcl_pose_callback(self, msg: PoseWithCovarianceStamped):
        self._latest_amcl_pose = msg

    def handle_record_waypoint(self):
        """카메라 뷰 하단 버튼 클릭 시 현재 로봇 위치를 recorded_waypoints.yaml에 기록"""
        x, y, yaw = None, None, None

        # 1. TF 룩업 시도 (map -> base_link 또는 base_footprint)
        for target_frame in ["base_link", "base_footprint"]:
            try:
                transform = self.tf_buffer.lookup_transform(
                    "map",
                    target_frame,
                    rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=0.5),
                )
                t = transform.transform.translation
                q = transform.transform.rotation
                x = round(float(t.x), 3)
                y = round(float(t.y), 3)
                yaw = round(
                    float(
                        math.atan2(
                            2.0 * (q.w * q.z + q.x * q.y),
                            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
                        )
                    ),
                    3,
                )
                break
            except TransformException:
                continue

        # 2. TF 실패 시 AMCL 포즈 캐시 fallback
        if x is None and self._latest_amcl_pose is not None:
            p = self._latest_amcl_pose.pose.pose.position
            q = self._latest_amcl_pose.pose.pose.orientation
            x = round(float(p.x), 3)
            y = round(float(p.y), 3)
            yaw = round(
                float(
                    math.atan2(
                        2.0 * (q.w * q.z + q.x * q.y),
                        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
                    )
                ),
                3,
            )

        # 3. 위치 획득 실패 처리
        if x is None:
            self.logging_handler.append_log(
                "❌ [위치 획득 실패] TF(map->base_link) 및 /amcl_pose를 찾을 수 없습니다."
            )
            self.get_logger().warn("웨이포인트 기록 실패: 로봇 현재 위치 획득 불가")
            return

        # 4. YAML 파일 경로 결정 및 읽기/생성
        yaml_path = self._get_recorded_waypoints_path()
        try:
            data = {}
            if yaml_path.exists():
                with open(yaml_path, "r", encoding="utf-8") as f:
                    content = yaml.safe_load(f)
                    if isinstance(content, dict):
                        data = content

            if "frame_id" not in data:
                data["frame_id"] = "map"
            if "waypoints" not in data or not isinstance(data["waypoints"], list):
                data["waypoints"] = []

            # 자동 넘버링 (Inspection 1, Inspection 2, ...)
            existing_count = len(data["waypoints"])
            wp_name = f"Inspection {existing_count + 1}"
            safe_name = wp_name.replace(" ", "_")

            # 사진 저장 (inspection_logs/waypoint_images/ 폴더 분리)
            rel_image_path = ""
            if self._latest_cv_frame is not None:
                img_dir = self._get_waypoint_images_dir()
                img_path = img_dir / f"{safe_name}.jpg"
                if cv2.imwrite(str(img_path), self._latest_cv_frame):
                    rel_image_path = f"inspection_logs/waypoint_images/{safe_name}.jpg"

            new_wp = {
                "name": wp_name,
                "x": x,
                "y": y,
                "yaw": yaw,
                "task_type": "FACILITY_INSPECTION",
                "task_param": 0.0,
                "target_objects": [],
                "image": rel_image_path,
            }
            data["waypoints"].append(new_wp)

            yaml_path.parent.mkdir(parents=True, exist_ok=True)
            with open(yaml_path, "w", encoding="utf-8") as f:
                yaml.dump(data, f, allow_unicode=True, sort_keys=False)

            img_info = f", 사진={safe_name}.jpg" if rel_image_path else ""
            log_msg = f"📍 [경유점 기록 완료] {wp_name}: (x={x}, y={y}, yaw={yaw}{img_info}) -> {yaml_path.name}"
            self.logging_handler.append_log(log_msg)
            self.get_logger().info(log_msg)

            # 버튼 시각적 피드백
            self.ui.btn_record_waypoint.setText(
                f"✅ {wp_name} 기록 완료! (x={x}, y={y})"
            )
            self.ui.btn_record_waypoint.setStyleSheet("""
                QPushButton {
                    background-color: #2E7D32;
                    color: white;
                    font-size: 16px;
                    font-weight: bold;
                    border-radius: 8px;
                    padding: 10px;
                    border: 2px solid #1B5E20;
                }
            """)
            QTimer.singleShot(1800, self._restore_record_button_style)

        except Exception as e:
            err_msg = f"❌ [파일 저장 실패] {yaml_path}: {e}"
            self.logging_handler.append_log(err_msg)
            self.get_logger().error(err_msg)

    def _restore_record_button_style(self):
        """웨이포인트 기록 버튼 기본 스타일 복구"""
        self.ui.btn_record_waypoint.setText("📍 현재 위치 경유점 기록 (Inspection WP)")
        self.ui.btn_record_waypoint.setStyleSheet("""
            QPushButton {
                background-color: #1976D2;
                color: white;
                font-size: 16px;
                font-weight: bold;
                border-radius: 8px;
                padding: 10px;
                border: 2px solid #1565C0;
            }
            QPushButton:hover {
                background-color: #2196F3;
            }
            QPushButton:pressed {
                background-color: #0D47A1;
            }
        """)

    def _get_recorded_waypoints_path(self) -> Path:
        """저장 대상 recorded_waypoints.yaml 경로 탐색"""
        try:
            current_file = Path(__file__).resolve()
            # main_node.py -> ros2run_gui -> src -> workspace_root
            ws_root = current_file.parents[3]
            target_dir = ws_root / "src" / "ros2run_patrol" / "waypoints"
            if target_dir.exists():
                return target_dir / "recorded_waypoints.yaml"
        except Exception:
            pass

        return Path("recorded_waypoints.yaml")

    def _get_waypoint_images_dir(self) -> Path:
        """inspection_logs/waypoint_images 디렉터리 경로 반환 및 생성"""
        try:
            current_file = Path(__file__).resolve()
            # main_node.py -> ros2run_gui -> src -> workspace_root
            ws_root = current_file.parents[3]
            img_dir = ws_root / "inspection_logs" / "waypoint_images"
            img_dir.mkdir(parents=True, exist_ok=True)
            return img_dir
        except Exception:
            pass

        img_dir = Path("inspection_logs/waypoint_images")
        img_dir.mkdir(parents=True, exist_ok=True)
        return img_dir


def main(args=None):
    rclpy.init(args=args)
    app = QApplication(sys.argv)

    window = MainWindow()
    ros_node = MainROSNode(window)

    window.show()
    exit_code = app.exec_()

    ros_node.ros_timer.stop()
    ros_node.connection_timer.stop()
    ros_node.destroy_node()
    rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
