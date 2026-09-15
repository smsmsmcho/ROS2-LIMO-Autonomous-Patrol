"""
visualizer.py
ros2run_perception - Debug View and Bounding Box Drawing Engine
================================================================
SRP 원칙에 따라 딥러닝 추론 및 ROS 2 통신과 분리된 시각화 전담 모듈.
"""

from collections.abc import Sequence

import cv2
import numpy as np

from .detector import DetectionResult


class DebugViewDrawer:
    """객체 감지 결과(DetectionResult)를 이미지 상에 시각화하는 전담 클래스"""

    # 기본 클래스별 색상 맵 (BGR)
    COLOR_MAP = {
        "phone": (255, 128, 0),
        "wallet": (0, 165, 255),
        "umbrella": (255, 0, 255),
        "bag": (128, 0, 128),
        "fire_extinguisher": (0, 0, 255),
        "trash_bin": (0, 255, 0),
        "window": (255, 255, 0),
        "locks": (0, 255, 255),
        "locks_OPEN": (0, 0, 255),  # 열림: 빨간색
        "locks_CLOSED": (0, 255, 0),  # 닫힘: 초록색
    }
    DEFAULT_COLOR = (255, 0, 0)

    def __init__(self, default_thickness: int | None = None):
        self.default_thickness = default_thickness

    def get_color_for_class(self, class_name: str) -> tuple[int, int, int]:
        """클래스명에 대응하는 BGR 색상 반환"""
        return self.COLOR_MAP.get(class_name, self.DEFAULT_COLOR)

    def draw(
        self, image: np.ndarray, detections: Sequence[DetectionResult]
    ) -> np.ndarray:
        """
        입력 이미지의 복사본에 모든 감지 객체의 바운딩 박스와 라벨을 그려 반환.
        """
        if image is None or image.size == 0:
            return image

        annotated = image.copy()
        for det in detections:
            color = self.get_color_for_class(det.class_name)
            box = (det.xmin, det.ymin, det.xmax, det.ymax)
            label = det.display_label or f"{det.class_name}:{det.probability:.2f}"
            self.plot_one_box(box, annotated, color=color, label=label)

        return annotated

    def plot_one_box(
        self,
        box: tuple[int, int, int, int],
        img: np.ndarray,
        color: tuple[int, int, int] = (255, 0, 0),
        label: str | None = None,
        line_thickness: int | None = None,
    ):
        """
        단일 바운딩 박스 및 라벨 태그 렌더링.
        box: (x1, y1, x2, y2)
        """
        x1, y1, x2, y2 = box
        img_h, img_w = img.shape[:2]

        tl = (
            line_thickness
            or self.default_thickness
            or round(0.002 * (img_h + img_w) / 2) + 1
        )

        c1 = (int(x1), int(y1))
        c2 = (int(x2), int(y2))

        # 1. 외곽 사각 바운딩 박스
        cv2.rectangle(img, c1, c2, color, thickness=tl, lineType=cv2.LINE_AA)

        # 2. 라벨 텍스트 및 배경 박스
        if label:
            tf = max(tl - 1, 1)
            font_scale = tl / 3
            t_size = cv2.getTextSize(label, 0, fontScale=font_scale, thickness=tf)[0]
            c2_label = (c1[0] + t_size[0], c1[1] - t_size[1] - 3)

            # 배경 사각형 채우기
            cv2.rectangle(img, c1, c2_label, color, -1, cv2.LINE_AA)
            # 텍스트 쓰기
            cv2.putText(
                img,
                label,
                (c1[0], c1[1] - 2),
                0,
                font_scale,
                [255, 255, 255],
                thickness=tf,
                lineType=cv2.LINE_AA,
            )
