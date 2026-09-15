"""
patrol_task_node.py
ros2run_patrol.patrol_task - Patrol Task Execution ROS 2 Node
======================================================================
- Waypoint 도착 후 대기/촬영 등 세부 작업 요청(/execute_waypoint_task)을 받아 처리하는 전담 노드입니다.
- wp8 집중 감시 구역 도착 시 센서 데이터(/sensor/flame 등) 및 카메라 캡처를 기록하고 화재 여부를 점검합니다.
"""

import re

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from ros2run_interfaces.srv import WaypointTask

from .waypoint_task_processor import WaypointTaskProcessor


class PatrolTaskNode(Node):
    """경유지 도착 후 세부 태스크 수행 ROS 2 노드"""

    def __init__(self):
        super().__init__("patrol_task_node")

        # 멀티스레드 콜백 그룹 설정 (병렬 처리 지원)
        self.cb_group = ReentrantCallbackGroup()
        self.bridge = CvBridge()

        # 세부 태스크 처리기 (의존성 주입)
        self.task_processor = WaypointTaskProcessor(
            logger_callback=self.get_logger().info
        )

        # 센서 데이터 상태 관리
        self.latest_image_msg = None

        # 센서 서브스크라이버 QoS 설정
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(
            Image,
            "/camera/image_raw",
            self._image_callback,
            sensor_qos,
            callback_group=self.cb_group,
        )

        # HMI 명령 퍼블리셔 (/hmi/command 로 TTS 도착 멘트 발송)
        self.hmi_pub = self.create_publisher(String, "/hmi/command", 10)

        # WaypointTask 서비스 서버
        self.task_service = self.create_service(
            WaypointTask,
            "/execute_waypoint_task",
            self.handle_execute_waypoint_task,
            callback_group=self.cb_group,
        )

        self.get_logger().info("PatrolTaskNode가 성공적으로 기동되었습니다.")

    def _image_callback(self, msg: Image):
        # 이동 중 연산 자원 보호: 30FPS 실시간 변환을 지양하고 원시 메시지 참조만 가볍게 저장
        self.latest_image_msg = msg

    def _get_latest_image(self) -> np.ndarray | None:
        """점검/촬영 필요 시점에만 온디맨드(On-Demand)로 변환 처리"""
        if self.latest_image_msg is None:
            return None
        try:
            return self.bridge.imgmsg_to_cv2(
                self.latest_image_msg, desired_encoding="bgr8"
            )
        except Exception as e:
            self.get_logger().error(f"온디맨드 이미지 변환 실패: {e}")
            return None

    def _publish_arrival_tts(self, wp_id: str):
        """경유지 도착 음성 안내 TTS 명령을 /hmi/command 로 전송 (괄호 및 보조 설명 제거)"""
        clean_name = re.sub(r"\(.*?\)", "", wp_id).strip()
        tts_cmd = f"TTS:{clean_name} 경유지에 도착했습니다."
        self.get_logger().info(
            f"[PATROL_TASK] /hmi/command 로 도착 TTS 전달: '{tts_cmd}' (원본: '{wp_id}')"
        )
        msg = String()
        msg.data = tts_cmd
        self.hmi_pub.publish(msg)

    def handle_execute_waypoint_task(self, request, response) -> WaypointTask.Response:
        wp_id = request.waypoint_id
        task_type = request.task_type
        wait_duration = float(getattr(request, "wait_duration", 0.0))
        target_objects = list(getattr(request, "target_objects", []))

        self.get_logger().info(
            f"===> [TASK SERVICE] 수신: waypoint_id='{wp_id}', task_type={task_type}, wait={wait_duration}s, targets={target_objects}"
        )

        if task_type == WaypointTask.Request.TASK_TYPE_NONE:
            response.success = True
            response.message = f"경유지 '{wp_id}' 단순 통과 (태스크 없음)"
            return response

        # 센서 데이터 획득 및 경유지 도착 음성 TTS 명령 발송
        self._publish_arrival_tts(wp_id)

        # 비즈니스 로직을 WaypointTaskProcessor로 위임
        success, message = self.task_processor.process_task(
            wp_id=wp_id,
            task_type=task_type,
            latest_image_supplier=self._get_latest_image,
            wait_sec=wait_duration,
            target_objects=target_objects,
        )

        response.success = success
        response.message = message
        return response


def main(args=None):
    rclpy.init(args=args)
    node = PatrolTaskNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
