"""
yolo_detection_node.py
ros2run_perception - YOLO Object Detection ROS 2 Node
======================================================
SRP 원칙에 따라 ROS 2 통신, 토픽 중계, 파라미터 관리 및 오케스트레이션을 전담하는 노드.
추론 로직은 YoloLockDetector, 시각화는 DebugViewDrawer에 위임합니다.
"""

import os
import sys

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image

try:
    from ament_index_python.packages import get_package_share_directory

    HAS_AMENT = True
except ImportError:
    HAS_AMENT = False

try:
    from dl_ros2_msgs.msg import BoundingBox, BoundingBoxes
except ImportError as err:
    print(
        f"[ERROR] 'dl_ros2_msgs' 패키지를 찾을 수 없습니다: {err}\n"
        "실행 전 'source ~/wego_ws/install/setup.bash'를 확인하십시오."
    )
    BoundingBox = None
    BoundingBoxes = None

from .detector import YoloLockDetector
from .visualizer import DebugViewDrawer


class YoloObjectDetectionNode(Node):
    """ROS 2 YOLO 객체 탐지 및 디버그 뷰 오케스트레이션 노드"""

    def __init__(self):
        super().__init__("yolo_object_detection_node")

        if BoundingBoxes is None:
            self.get_logger().error(
                "dl_ros2_msgs 메시지 타입을 로드하지 못해 노드를 종료합니다."
            )
            sys.exit(1)

        self.bridge = CvBridge()
        self.tmp_image: np.ndarray | None = None

        # 1. 기본 모델 파일 경로 탐색
        default_model_dir = ""
        if HAS_AMENT:
            try:
                pkg_share = get_package_share_directory("ros2run_perception")
                default_model_dir = os.path.join(pkg_share, "models")
            except Exception:
                pass

        if not default_model_dir or not os.path.exists(default_model_dir):
            pkg_src_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
            default_model_dir = os.path.join(pkg_src_dir, "models")

        default_yolo_path = os.path.join(default_model_dir, "best.engine")
        default_lock_path = os.path.join(
            default_model_dir, "lock_classifier_limo_3112.keras"
        )

        # 2. ROS 2 파라미터 선언
        self.declare_parameter("model_weight_path", default_yolo_path)
        self.declare_parameter("lock_classifier_path", default_lock_path)
        self.declare_parameter("conf_threshold", 0.5)
        self.declare_parameter("timer_period", 0.05)
        self.declare_parameter("camera_topic", "/camera/color/image_raw/compressed")
        self.declare_parameter("refine_lock_class", True)

        model_path = (
            self.get_parameter("model_weight_path").get_parameter_value().string_value
        )
        lock_path = (
            self.get_parameter("lock_classifier_path")
            .get_parameter_value()
            .string_value
        )
        self.conf_threshold = (
            self.get_parameter("conf_threshold").get_parameter_value().double_value
        )
        self.timer_period = (
            self.get_parameter("timer_period").get_parameter_value().double_value
        )
        camera_topic = (
            self.get_parameter("camera_topic").get_parameter_value().string_value
        )
        self.refine_lock_class = (
            self.get_parameter("refine_lock_class").get_parameter_value().bool_value
        )

        # 3. SRP 컴포넌트 초기화 (추론 엔진 & 시각화 렌더러)
        try:
            self.detector = YoloLockDetector(
                model_path=model_path,
                lock_classifier_path=lock_path,
                logger=self.get_logger().info,
            )
        except Exception as e:
            self.get_logger().error(f"YoloLockDetector 초기화 실패: {e}")
            sys.exit(1)

        self.visualizer = DebugViewDrawer()

        # 4. ROS 2 퍼블리셔 구성
        self.box_publisher = self.create_publisher(
            BoundingBoxes, "yolo_bounding_boxes", 10
        )
        self.yolo_publisher = self.create_publisher(Image, "yolo_image", 10)
        self.yolo_compressed_publisher = self.create_publisher(
            CompressedImage, "yolo_image/compressed", 10
        )

        # 5. 카메라 이미지 구독자 구성
        self.image_sub = self.create_subscription(
            CompressedImage,
            camera_topic,
            self.image_callback,
            10,
        )

        # 6. 주기적 추론 타이머 기동
        self.timer = self.create_timer(self.timer_period, self.timer_callback)

        self.get_logger().info(
            f"YOLO 탐지 노드 기동 완료 (구독: '{camera_topic}', 모델: '{model_path}', Lock: '{lock_path}')"
        )

    def image_callback(self, msg: CompressedImage):
        """카메라 원시 압축 이미지 수신 및 버퍼링"""
        try:
            self.tmp_image = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"압축 이미지 디코딩 실패: {e}")

    def timer_callback(self):
        """추론 파이프라인 수행 (Detector -> Visualizer -> Publishers)"""
        if self.tmp_image is None:
            return

        image = self.tmp_image.copy()
        self.tmp_image = None

        try:
            # 1. 객체 탐지 및 상태 분류 (추론 전담)
            detections = self.detector.detect(
                image,
                conf_threshold=self.conf_threshold,
                refine_lock_class=self.refine_lock_class,
            )

            # 2. 디버그 뷰 생성 (시각화 전담)
            image_annotated = self.visualizer.draw(image, detections)

            # 3. BoundingBoxes 메시지 생성 및 발행
            now_stamp = self.get_clock().now().to_msg()
            b_boxes = BoundingBoxes()
            b_boxes.header.stamp = now_stamp
            b_boxes.header.frame_id = "camera_color_optical_frame"

            for det in detections:
                bbox = BoundingBox()
                bbox.class_name = det.class_name
                bbox.probability = float(det.probability)
                bbox.xmin = int(det.xmin)
                bbox.ymin = int(det.ymin)
                bbox.xmax = int(det.xmax)
                bbox.ymax = int(det.ymax)
                b_boxes.bounding_boxes.append(bbox)

            self.box_publisher.publish(b_boxes)

            # 4. 시각화 이미지 발행
            out_raw_msg = self.bridge.cv2_to_imgmsg(image_annotated, encoding="bgr8")
            out_raw_msg.header.stamp = now_stamp
            out_raw_msg.header.frame_id = "camera_color_optical_frame"
            self.yolo_publisher.publish(out_raw_msg)

            out_comp_msg = self.bridge.cv2_to_compressed_imgmsg(image_annotated)
            out_comp_msg.header.stamp = now_stamp
            out_comp_msg.header.frame_id = "camera_color_optical_frame"
            self.yolo_compressed_publisher.publish(out_comp_msg)

        except Exception as e:
            self.get_logger().error(f"추론/발행 파이프라인 오류: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = YoloObjectDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"노드 실행 중 예외 발생: {e}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
