"""
waypoint_task_processor.py
ros2run_patrol.patrol_task - Waypoint Task Processor
======================================================================
- 경유지 도착 후 수행하는 세부 작업(기본 점검/센서수집, wp8 집중 감시 등)의
  구체적인 로직을 전담하여 처리하는 프로세서 클래스입니다.
- wp8 집중 감시/불꽃 탐지는 경유지 도착 후 센서 데이터 및 카메라 캡처를 기록하여 처리합니다.
"""

import re
import time
from collections.abc import Callable
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from ..patrol_types import WaypointTaskType
from .facility_alignment_controller import FacilityAlignmentController
from .inspection_logger import InspectionLogger


class WaypointTaskProcessor:
    """경유지 세부 태스크 구체 로직 수행기"""

    def __init__(
        self,
        logger_callback: Callable[[str], None] | None = None,
        hmi_callback: Callable[[str], None] | None = None,
    ):
        self._log = logger_callback if logger_callback else print
        self._hmi = hmi_callback
        self.inspection_logger = InspectionLogger()
        self.alignment_controller = FacilityAlignmentController(logger=self._log)
        self.image_save_dir = Path("inspection_logs/images")
        self.image_save_dir.mkdir(parents=True, exist_ok=True)

    def process_task(
        self,
        wp_id: str,
        task_type: int,
        latest_image_supplier: Callable[[], np.ndarray | None],
        latest_boxes_supplier: Callable[[], list] | None = None,
        wait_sec: float = 0.0,
        target_objects: list[str] | None = None,
        cmd_vel_publisher: Callable[[float, float], None] | None = None,
    ) -> tuple[bool, str]:
        """
        요청받은 태스크 유형(task_type)에 따라 알맞은 작업 핸들러로 분기 실행
        """
        self._log(
            f"[TaskProcessor] 태스크 처리 개시 (Waypoint: '{wp_id}', Type: {task_type}, Wait: {wait_sec}s, Targets: {target_objects})"
        )

        if task_type == WaypointTaskType.FACILITY_INSPECTION:
            return self.execute_facility_inspection(
                wp_id=wp_id,
                latest_image_supplier=latest_image_supplier,
                latest_boxes_supplier=latest_boxes_supplier,
                wait_sec=wait_sec,
                target_objects=target_objects,
                cmd_vel_publisher=cmd_vel_publisher,
            )
        elif task_type == WaypointTaskType.NONE:
            msg = f"경유지 '{wp_id}' 작업 없음(NONE) -> 즉시 완료"
            self._log(f"[TaskProcessor] {msg}")
            return True, msg
        else:
            self._log(
                f"[TaskProcessor] 알 수 없는 태스크 타입({task_type}) -> 스킵 처리"
            )
            return True, f"경유지 '{wp_id}' 알 수 없는 태스크 스킵"

    def execute_facility_inspection(
        self,
        wp_id: str,
        latest_image_supplier: Callable[[], np.ndarray | None],
        latest_boxes_supplier: Callable[[], list] | None = None,
        wait_sec: float = 0.0,
        target_objects: list[str] | None = None,
        cmd_vel_publisher: Callable[[float, float], None] | None = None,
    ) -> tuple[bool, str]:
        """
        시설물 점검:
        - 비전 영상 캡처 및 타깃 객체(target_objects) 다수결 판정 수행
        - 복수 수량 요구(예: 2개) 및 깜빡임(Flickering) 필터링 지원
        - 점검 결과 정상 시 success=True, 이상 감지/미검출 시 success=False 반환
        """
        self._log(
            f"경유지 '{wp_id}' 시설물 점검 시작 (관측 대기: {wait_sec:.1f}초, 대상: {target_objects})"
        )

        # 1. 대상 객체 정규화 및 요구 수량 카운트 구성 (자물쇠 별칭 및 공백 치환 대응)
        LOCK_ALIASES = {
            "locks",
            "lock",
            "자물쇠",
            "locks_closed",
            "locks_open",
            "doorlock",
            "padlock",
        }
        norm_targets: list[str] = []
        if target_objects:
            for obj in target_objects:
                raw_t = str(obj).strip().replace(" ", "_")
                if raw_t.lower() in LOCK_ALIASES:
                    norm_targets.append("locks")
                elif raw_t:
                    norm_targets.append(raw_t)

        expected_counts: dict[str, int] = {}
        for target in norm_targets:
            expected_counts[target] = expected_counts.get(target, 0) + 1

        is_facility_normal: bool = True
        inspection_details: list[str] = []

        # 2. 시설물 점검 안내 음성 출력 및 비전 회전 정렬 수행
        if self._hmi:
            self._hmi("시설물 점검을 시작합니다.")

        # 타깃 객체가 정의되어 있고 모터 제어가 가능한 경우 제자리 회전 중앙 정렬 실행 (사전 준비 단계)
        if (
            expected_counts
            and latest_boxes_supplier is not None
            and cmd_vel_publisher is not None
        ):
            target_classes = set(expected_counts.keys())
            alignment_classes = set(target_classes)
            if "locks" in target_classes:
                alignment_classes.update(
                    {"locks", "lock", "locks_OPEN", "locks_CLOSED"}
                )

            self.alignment_controller.align_to_facility(
                latest_boxes_supplier=latest_boxes_supplier,
                cmd_vel_func=cmd_vel_publisher,
                target_classes=alignment_classes,
                timeout_sec=12.5,
            )

        if expected_counts and latest_boxes_supplier is not None:
            # 본 관측 샘플링: 마지막 멘트 재생 시간(약 1.0초)을 제외한 나머지 시간 동안 관측 수행
            observation_sec = max(wait_sec - 1.0, 3.0)
            sample_interval = 0.2  # 200ms 간격 (약 20~25회 샘플링)
            total_samples = max(1, int(observation_sec / sample_interval))

            # 요구 수량 충족 횟수 및 최대 검출 수량 카운트
            satisfied_counts: dict[str, int] = {k: 0 for k in expected_counts}
            max_detected_counts: dict[str, int] = {k: 0 for k in expected_counts}
            open_lock_count = 0
            closed_lock_count = 0

            self._log(
                f"[{wp_id}] 관측 샘플링 개시 ({observation_sec:.1f}초, 요구수량: {expected_counts})"
            )

            for _ in range(total_samples):
                boxes = latest_boxes_supplier() or []
                sample_counts: dict[str, int] = {}
                sample_open_locks = 0
                sample_closed_locks = 0

                for b in boxes:
                    cls_name = getattr(b, "class_name", "").strip().replace(" ", "_")
                    prob = float(getattr(b, "probability", 0.0))

                    if prob >= 0.5:
                        sample_counts[cls_name] = sample_counts.get(cls_name, 0) + 1
                        if cls_name == "locks_OPEN":
                            sample_open_locks += 1
                        elif cls_name == "locks_CLOSED":
                            sample_closed_locks += 1
                        elif cls_name in ("locks", "lock"):
                            sample_counts["locks"] = sample_counts.get("locks", 0) + 1

                if sample_open_locks > 0:
                    open_lock_count += 1
                if sample_closed_locks > 0:
                    closed_lock_count += 1

                # locks 클래스는 닫힘(잠김: locks_CLOSED) 상태 수량을 기준으로 정상 충족 집계
                if "locks" in expected_counts:
                    sample_counts["locks"] = sample_closed_locks

                for target_cls, req_cnt in expected_counts.items():
                    cnt = sample_counts.get(target_cls, 0)
                    max_detected_counts[target_cls] = max(
                        max_detected_counts[target_cls], cnt
                    )
                    if cnt >= req_cnt:
                        satisfied_counts[target_cls] += 1

                time.sleep(sample_interval)

            # 판정 기준: 1회성 노이즈를 배제하기 위해 최소 2회 이상 요구 수량 충족 시 정상으로 판정
            MIN_CONFIRM_COUNT = 2
            for target_cls, req_cnt in expected_counts.items():
                satisfied_cnt = satisfied_counts.get(target_cls, 0)
                max_cnt = max_detected_counts.get(target_cls, 0)
                if target_cls == "locks":
                    if satisfied_cnt >= MIN_CONFIRM_COUNT:
                        inspection_details.append(
                            f"[locks] 자물쇠 잠김 정상 확인 (locks_CLOSED, 요구 {req_cnt}개, 최대 {max_cnt}개, 충족 {satisfied_cnt}/{total_samples}회)"
                        )
                    elif open_lock_count < MIN_CONFIRM_COUNT:
                        is_facility_normal = False
                        inspection_details.append(
                            f"[locks] 자물쇠 미검출/수량부족 (요구 {req_cnt}개, 최대 {max_cnt}개, 충족 {satisfied_cnt}/{total_samples}회)"
                        )
                else:
                    if satisfied_cnt >= MIN_CONFIRM_COUNT:
                        inspection_details.append(
                            f"[{target_cls}] 정상 확인 (요구 {req_cnt}개, 최대 {max_cnt}개, 충족 {satisfied_cnt}/{total_samples}회)"
                        )
                    else:
                        is_facility_normal = False
                        inspection_details.append(
                            f"[{target_cls}] 미검출/수량부족 (요구 {req_cnt}개, 최대 {max_cnt}개, 충족 {satisfied_cnt}/{total_samples}회)"
                        )

            # 잠금장치 열림(locks_OPEN) 이상 감지 (2회 이상 확인 시)
            if open_lock_count >= MIN_CONFIRM_COUNT:
                is_facility_normal = False
                inspection_details.append(
                    f"🚨 [경고] 자물쇠 열림(locks_OPEN) 감지됨 ({open_lock_count}/{total_samples}회)"
                )
        else:
            # target_objects가 없거나 BoundingBoxes 공급자가 없는 경우 대기 시간 소요
            if wait_sec > 0.0:
                self._log(
                    f"경유지 '{wp_id}' 단순 대기 시간({wait_sec:.1f}초) 대기 중..."
                )
                time.sleep(wait_sec)
            inspection_details.append("지정된 대상 객체 없음(단순 통과/촬영)")

        # 3. 사진 저장 및 로그 기록
        final_frame = latest_image_supplier()
        common_image_path = self.save_inspection_record(
            wp_id, True, is_facility_normal, final_frame
        )

        detail_str = " | ".join(inspection_details)
        if is_facility_normal:
            if self._hmi:
                self._hmi("시설물 점검이 완료되었습니다.")
            msg = f"경유지 '{wp_id}' 시설물 점검 정상 완료 -> ({detail_str}) (사진: {common_image_path})"
            self._log(f"[점검성공] {msg}")
            time.sleep(1.0)  # 안내 음성 재생 대기 시간 단축 (2.5 -> 1.0초)
            return True, msg
        else:
            if self._hmi:
                self._hmi("시설물 이상이 감지되었습니다.")
            msg = f"경유지 '{wp_id}' 시설물 이상/미검출 확인 -> ({detail_str}) (사진: {common_image_path})"
            self._log(f"[점검이상] {msg}")
            time.sleep(1.0)  # 안내 음성 재생 대기 시간 단축 (2.5 -> 1.0초)
            return False, msg

    def save_inspection_record(
        self,
        wp_id: str,
        is_facility_inspected: bool,
        is_facility_normal: bool,
        frame: np.ndarray | None,
    ) -> str:
        """현재 센서 데이터 및 이미지를 InspectionLogger로 기록"""
        filepath_str = ""
        if frame is not None:
            safe_id = re.sub(r"[^\w\-]", "_", wp_id)
            filename = f"{safe_id}_{datetime.now():%Y%m%d_%H%M%S}.jpg"
            filepath = self.image_save_dir / filename
            if cv2.imwrite(str(filepath), frame):
                filepath_str = str(filepath)

        try:
            self.inspection_logger.save(
                waypoint=wp_id,
                is_facility_inspected=is_facility_inspected,
                is_facility_normal=is_facility_normal,
                image=filepath_str,
            )
        except Exception as e:
            self._log(f"InspectionLogger 저장 예외 (스킵): {e}")

        return filepath_str
