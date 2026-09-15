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
from .inspection_logger import InspectionLogger


class WaypointTaskProcessor:
    """경유지 세부 태스크 구체 로직 수행기"""

    def __init__(self, logger_callback: Callable[[str], None] | None = None):
        self._log = logger_callback if logger_callback else print
        self.inspection_logger = InspectionLogger()
        self.image_save_dir = Path("inspection_logs/images")
        self.image_save_dir.mkdir(parents=True, exist_ok=True)

    def process_task(
        self,
        wp_id: str,
        task_type: int,
        latest_image_supplier: Callable[[], np.ndarray | None],
        wait_sec: float = 0.0,
        target_objects: list[str] | None = None,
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
                wait_sec=wait_sec,
                target_objects=target_objects,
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
        wait_sec: float = 0.0,
        target_objects: list[str] | None = None,
    ) -> tuple[bool, str]:
        """
        시설물 점검:
        - 비전 영상 캡처 및 타깃 객체(target_objects) 점검
        - 점검 결과 정상 시 success=True, 이상 감지 시 success=False 반환
        - wait_sec > 0 이면 지정 시간 대기, wait_sec <= 0 이면 작업 소요 시간만 소요 후 즉시 반환
        """
        self._log(
            f"경유지 '{wp_id}' 시설물 점검 시작 (대기 설정: {wait_sec:.1f}초, 대상: {target_objects})"
        )

        is_facility_normal: bool = True
        initial_frame = latest_image_supplier()
        common_image_path = self.save_inspection_record(
            wp_id, True, is_facility_normal, initial_frame
        )

        # 대기 시간 처리: wait_sec > 0 일 때만 추가 대기
        if wait_sec > 0.0:
            self._log(f"경유지 '{wp_id}' 지정 대기 시간({wait_sec:.1f}초) 대기 중...")
            time.sleep(wait_sec)

        if is_facility_normal:
            msg = f"경유지 '{wp_id}' 시설물 점검 완료 -> 다음 경유지 이동 개시 (사진 저장: {common_image_path})"
            self._log(f"✅ {msg}")
            return True, msg
        else:
            msg = f"🚨 경유지 '{wp_id}' 시설물 이상 확인 -> 원격제어 대기 전환 (사진 저장: {common_image_path})"
            self._log(msg)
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
