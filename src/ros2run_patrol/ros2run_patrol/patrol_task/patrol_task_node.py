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
from geometry_msgs.msg import Twist
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

try:
    from dl_ros2_msgs.msg import BoundingBoxes
except ImportError:
    BoundingBoxes = None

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
            logger_callback=self.get_logger().info,
            hmi_callback=self._publish_tts,
        )

        # 센서 데이터 상태 관리
        self.latest_yolo_image_msg: CompressedImage | None = None
        self.latest_boxes_msg = None

        # 센서 서브스크라이버 QoS 설정
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # 1. YOLO 디버그 이미지 단일 구독
        self.create_subscription(
            CompressedImage,
            "/yolo_image/compressed",
            self._yolo_image_callback,
            sensor_qos,
            callback_group=self.cb_group,
        )

        # 2. YOLO BoundingBoxes 토픽 구독
        if BoundingBoxes is not None:
            self.create_subscription(
                BoundingBoxes,
                "/yolo_bounding_boxes",
                self._boxes_callback,
                10,
                callback_group=self.cb_group,
            )
            self.get_logger().info(
                "YOLO BoundingBoxes 토픽 구독 활성화 (/yolo_bounding_boxes)"
            )
        else:
            self.get_logger().warn(
                "dl_ros2_msgs 모듈 부재로 BoundingBoxes 구독이 비활성화되었습니다."
            )

        # HMI 명령 퍼블리셔 (/hmi/command 로 TTS 도착 멘트 발송)
        self.hmi_pub = self.create_publisher(String, "/hmi/command", 10)

        # 모터 제어 퍼블리셔 (/cmd_vel 로 시설물 중앙 정렬 회전 명령 발송)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        # WaypointTask 서비스 서버
        self.task_service = self.create_service(
            WaypointTask,
            "/execute_waypoint_task",
            self.handle_execute_waypoint_task,
            callback_group=self.cb_group,
        )

        self.get_logger().info("PatrolTaskNode가 성공적으로 기동되었습니다.")

    def _yolo_image_callback(self, msg: CompressedImage):
        self.latest_yolo_image_msg = msg

    def _boxes_callback(self, msg):
        self.latest_boxes_msg = msg

    def _get_latest_boxes(self) -> list:
        """최신 BoundingBoxes 메시지 내 박스 객체 목록 반환"""
        if self.latest_boxes_msg is None:
            return []
        return list(getattr(self.latest_boxes_msg, "bounding_boxes", []))

    def _get_latest_image(self) -> np.ndarray | None:
        """점검/촬영 필요 시점에만 온디맨드(On-Demand)로 변환 처리"""
        if self.latest_yolo_image_msg is not None:
            try:
                return self.bridge.compressed_imgmsg_to_cv2(
                    self.latest_yolo_image_msg, "bgr8"
                )
            except Exception as e:
                self.get_logger().warn(f"YOLO 압축 이미지 변환 예외: {e}")
        return None

    def _publish_cmd_vel(self, linear_x: float, angular_z: float):
        """모터 회전/정지 제어 명령 전송 (/cmd_vel)"""
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.angular.z = float(angular_z)
        self.cmd_vel_pub.publish(twist)

    def _publish_tts(self, text: str):
        """TTS 명령을 /hmi/command 로 전송"""
        msg = String()
        msg.data = f"TTS:{text}"
        self.hmi_pub.publish(msg)

    def _publish_arrival_tts(self, wp_id: str):
        """경유지 도착 음성 안내 TTS 명령을 /hmi/command 로 전송 (오프라인 표준 멘트 우선)"""
        if "Inspection" in wp_id:
            self._publish_tts("점검 경유지에 도착했습니다.")
        else:
            clean_name = re.sub(r"\(.*?\)", "", wp_id).strip()
            self._publish_tts(f"{clean_name} 경유지에 도착했습니다.")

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

        # 비즈니스 로직을 WaypointTaskProcessor로 위임 (모터 제어 콜백 포함)
        success, message = self.task_processor.process_task(
            wp_id=wp_id,
            task_type=task_type,
            latest_image_supplier=self._get_latest_image,
            latest_boxes_supplier=self._get_latest_boxes,
            wait_sec=wait_duration,
            target_objects=target_objects,
            cmd_vel_publisher=self._publish_cmd_vel,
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
