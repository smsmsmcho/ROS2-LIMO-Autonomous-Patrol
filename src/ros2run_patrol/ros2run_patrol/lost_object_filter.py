"""
lost_object_filter.py
ros2run_patrol - Lost Object Validation & Noise Filtering Component
===================================================================
- 분실물(bag, wallet, phone 등) 객체 검출 데이터의 유효성 검증을 전담하는 독립 컴포넌트.
- 신뢰도(Confidence) 임계값 검증, 바닥면 영역(ROI) 필터, 최소 크기(Area) 필터,
  시간축 슬라이딩 윈도우(M-out-of-N) 검증을 수행하여 오탐지(False Positive)를 차단합니다.
"""

from collections import deque
from dataclasses import dataclass, field


@dataclass
class LostObjectDetection:
    """필터링을 통과하여 확정된 분실물 데이터"""

    class_name: str
    probability: float


@dataclass
class LostObjectFilterConfig:
    """분실물 필터 설정 파라미터"""

    min_confidences: dict[str, float] = field(
        default_factory=lambda: {
            "bag": 0.6,
            "wallet": 0.7,
            "phone": 0.7,
        }
    )
    min_y_ratio: float = 0.20  # 화면 상단 20% 배제 (천장/벽 상단 노이즈 차단)
    min_area: int = 900  # 최소 면적 (30x30 픽셀 이상)
    window_size: int = 10  # 슬라이딩 윈도우 크기 (프레임 단위)
    hit_threshold: int = 2  # 윈도우 내 최소 검출 횟수


class LostObjectFilter:
    """YOLO BoundingBoxes 메시지로부터 분실물 유효성을 검증하는 독립 필터"""

    def __init__(self, config: LostObjectFilterConfig | None = None):
        self.config = config or LostObjectFilterConfig()
        self._history: deque[LostObjectDetection | None] = deque(
            maxlen=self.config.window_size
        )

    @property
    def target_classes(self) -> set[str]:
        """필터링 대상 분실물 클래스 세트"""
        return set(self.config.min_confidences.keys())

    def filter(
        self, bounding_boxes, image_height: int = 480
    ) -> LostObjectDetection | None:
        """
        단일 프레임의 바운딩 박스를 검사하고,
        시간축(M-out-of-N) 검증을 통과한 경우 LostObjectDetection 객체를 반환.
        통과하지 못한 경우 None 반환.
        """
        min_y_pixel = int(image_height * self.config.min_y_ratio)
        current_candidate: LostObjectDetection | None = None

        for bbox in bounding_boxes:
            class_name = str(bbox.class_name).strip().lower()
            probability = float(bbox.probability)

            # 1. 대상 클래스 및 클래스별 신뢰도 검증
            if class_name not in self.config.min_confidences:
                continue
            if probability < self.config.min_confidences[class_name]:
                continue

            # 2. 바닥 위치(ROI) 검증 (박스 하단 ymax 기준: 공중/천장 노이즈 배제)
            if bbox.ymax < min_y_pixel:
                continue

            # 3. 최소 면적 검증
            width = max(0, int(bbox.xmax) - int(bbox.xmin))
            height = max(0, int(bbox.ymax) - int(bbox.ymin))
            if (width * height) < self.config.min_area:
                continue

            # 가장 높은 확률의 후보 선택
            if current_candidate is None or probability > current_candidate.probability:
                current_candidate = LostObjectDetection(
                    class_name=class_name, probability=probability
                )

        # 4. 시간축(M-out-of-N) 슬라이딩 윈도우 검증
        self._history.append(current_candidate)

        if current_candidate is not None:
            target_class = current_candidate.class_name
            hit_count = sum(
                1
                for item in self._history
                if item is not None and item.class_name == target_class
            )

            if hit_count >= self.config.hit_threshold:
                self.reset()
                return current_candidate

        return None

    def reset(self):
        """윈도우 이력 초기화"""
        self._history.clear()
