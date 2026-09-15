"""
detector.py
ros2run_perception - YOLO & Keras Object Detection and Classification Engine
=============================================================================
딥러닝 추론 전담 모듈.
"""

import os
from collections.abc import Callable
from dataclasses import dataclass

import cv2
import numpy as np

# TensorFlow 로그 및 라이브러리 프리로드
os.environ.setdefault("TF_CPP_MIN_LOG_LEVEL", "2")
os.environ.setdefault("LD_PRELOAD", "/usr/lib/aarch64-linux-gnu/libgomp.so.1")


@dataclass
class DetectionResult:
    """개별 객체 검출 결과 데이터 구조"""

    class_name: str
    raw_class_name: str
    probability: float
    xmin: int
    ymin: int
    xmax: int
    ymax: int
    lock_state: str | None = None  # 'OPEN', 'CLOSED', 'UNKNOWN' or None
    lock_probability: float = 0.0
    display_label: str = ""


class YoloLockDetector:
    """
    YOLO 객체 검출 및 잠금장치(locks) Keras 2차 분류기 통합 추론 클래스.
    ROS 2 의존성 없이 독립적으로 단위 테스트 및 실행 가능.
    """

    def __init__(
        self,
        model_path: str,
        lock_classifier_path: str | None = None,
        logger: Callable[[str], None] | None = None,
    ):
        self._log = logger if logger else print
        self.model = None
        self.lock_classifier = None

        self._load_yolo_model(model_path)
        if lock_classifier_path:
            self._load_lock_classifier(lock_classifier_path)

    def _load_yolo_model(self, model_path: str):
        if not model_path or not os.path.exists(model_path):
            raise FileNotFoundError(f"YOLO 모델 파일을 찾을 수 없습니다: {model_path}")

        try:
            from ultralytics import YOLO

            self.model = YOLO(model_path)
            self._log(f"[Detector] YOLO 모델 로드 완료: {model_path}")
        except Exception as e:
            raise RuntimeError(f"YOLO 모델 로드 실패: {e}") from e

    def _load_lock_classifier(self, lock_path: str):
        if not os.path.exists(lock_path):
            self._log(f"[Detector] Lock 분류기 파일 없음 (스킵): {lock_path}")
            return

        try:
            import tensorflow as tf

            self.lock_classifier = tf.keras.models.load_model(lock_path, compile=False)
            self._log(f"[Detector] Lock 분류기 로드 완료: {lock_path}")
        except Exception as e:
            self._log(f"[Detector] Lock 분류기 로드 예외 (스킵): {e}")

    def classify_lock(self, lock_crop: np.ndarray) -> tuple[str, float, float, float]:
        """
        Crop된 잠금장치 이미지에 대해 MobileNetV2 기반 열림/닫힘(OPEN/CLOSED) 분류 수행.
        반환값: (state, state_probability, open_probability, closed_probability)
        """
        if self.lock_classifier is None or lock_crop.size == 0:
            return ("UNKNOWN", 0.0, 0.0, 0.0)

        try:
            import tensorflow as tf

            # 1. 이미지 크기 변경 (224, 224)
            lock_input = cv2.resize(lock_crop, (224, 224))
            # 2. BGR -> RGB
            lock_input = cv2.cvtColor(lock_input, cv2.COLOR_BGR2RGB)
            # 3. float32 변환
            lock_input = lock_input.astype(np.float32)
            # 4. MobileNetV2 preprocessing ([-1, 1] 스케일링)
            lock_input = tf.keras.applications.mobilenet_v2.preprocess_input(lock_input)
            # 5. Batch dimension 추가
            lock_input = np.expand_dims(lock_input, axis=0)

            # 6. Keras inference
            prediction = self.lock_classifier.predict(lock_input, verbose=0)[0][0]
            open_probability = float(prediction)
            closed_probability = float(1.0 - prediction)

            if open_probability >= 0.5:
                state = "OPEN"
                state_prob = open_probability
            else:
                state = "CLOSED"
                state_prob = closed_probability

            return (state, state_prob, open_probability, closed_probability)

        except Exception as e:
            self._log(f"[Detector] Lock 분류 추론 실패: {e}")
            return ("UNKNOWN", 0.0, 0.0, 0.0)

    def detect(
        self,
        image: np.ndarray,
        conf_threshold: float = 0.5,
        refine_lock_class: bool = True,
    ) -> list[DetectionResult]:
        """
        단일 프레임에 대해 객체 탐지 및 2차 분류 수행 후 DetectionResult 리스트 반환.
        """
        if self.model is None or image is None or image.size == 0:
            return []

        results = self.model(image, verbose=False)
        if not results:
            return []

        result = results[0]
        if result.boxes is None or result.boxes.xywh is None:
            return []

        xywh = result.boxes.xywh.cpu().numpy()
        confs = result.boxes.conf.cpu().numpy()
        classes = result.boxes.cls.cpu().numpy()

        img_h, img_w = image.shape[:2]
        detections: list[DetectionResult] = []

        for i in range(len(xywh)):
            conf = float(confs[i])
            if conf < conf_threshold:
                continue

            x, y, w, h = xywh[i]
            class_id = int(classes[i])
            raw_class_name = str(self.model.names.get(class_id, f"class_{class_id}"))

            x1 = max(0, int(x - w / 2))
            y1 = max(0, int(y - h / 2))
            x2 = min(img_w, int(x + w / 2))
            y2 = min(img_h, int(y + h / 2))

            lock_state = None
            lock_prob = 0.0
            resolved_class_name = raw_class_name
            display_label = f"{raw_class_name}:{conf:.2f}"

            # 'locks' 클래스인 경우 Keras 2차 분류 수행
            if raw_class_name == "locks" and self.lock_classifier is not None:
                lock_crop = image[y1:y2, x1:x2]
                if lock_crop.size > 0 and x2 > x1 and y2 > y1:
                    lock_state, lock_prob, open_p, closed_p = self.classify_lock(
                        lock_crop
                    )
                    display_label = f"LOCK {lock_state} {lock_prob:.2f}"
                    if refine_lock_class and lock_state in ("OPEN", "CLOSED"):
                        resolved_class_name = f"locks_{lock_state}"

            detections.append(
                DetectionResult(
                    class_name=resolved_class_name,
                    raw_class_name=raw_class_name,
                    probability=conf,
                    xmin=x1,
                    ymin=y1,
                    xmax=x2,
                    ymax=y2,
                    lock_state=lock_state,
                    lock_probability=lock_prob,
                    display_label=display_label,
                )
            )

        return detections
