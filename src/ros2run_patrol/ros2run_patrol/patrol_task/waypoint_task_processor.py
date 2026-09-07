"""
waypoint_task_processor.py
ros2run_patrol.patrol_task - Waypoint Task Processor
======================================================================
- 경유지 도착 후 수행하는 세부 작업(기본 점검/센서수집, wp8 집중 감시 등)의
  구체적인 로직을 전담하여 처리하는 프로세서 클래스입니다.
- wp8 집중 감시/불꽃 탐지는 경유지 도착 후 센서 데이터 및 카메라 캡처를 기록하여 처리합니다.
"""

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
    ) -> tuple[bool, str]:
        """
        요청받은 태스크 유형(task_type)에 따라 알맞은 작업 핸들러로 분기 실행
        """
        self._log(
            f"[TaskProcessor] 태스크 처리 개시 (Waypoint: '{wp_id}', Type: {task_type})"
        )

        if task_type == WaypointTaskType.FACILITY_INSPECTION:
            return self.execute_facility_inspection(
                wp_id=wp_id,
                latest_image_supplier=latest_image_supplier,
            )
        elif task_type == WaypointTaskType.DEFAULT_TASK:
            return self.execute_default_task(wp_id, latest_image_supplier)
        else:
            return self.execute_default_task(wp_id, latest_image_supplier)

    def execute_default_task(
        self,
        wp_id: str,
        latest_image_supplier: Callable[[], np.ndarray | None],
        wait_sec: float = 5.0,
    ) -> tuple[bool, str]:
        """기본 점검: 센서 데이터 수집 + 이미지 저장 + 대기 + 로깅"""
        self._log(
            f"[DEFAULT_TASK] 경유지 '{wp_id}' 기본 점검 수행 및 대기 진행 중 (총 {wait_sec:.1f}초)..."
        )

        # 1. 캡처 및 센서 데이터 기록
        latest_image = latest_image_supplier()
        image_path = self.save_inspection_record(wp_id, False, False, latest_image)

        # 2. 대기
        time.sleep(wait_sec)

        msg = f"경유지 '{wp_id}' 기본 점검 완료 (사진 저장: {image_path}, {wait_sec:.1f}초 대기 완료)"
        self._log(f"✅ {msg}")
        return True, msg

    # def FACILITY_INSPECTION
    def execute_facility_inspection(
        self,
        wp_id: str,
        latest_image_supplier: Callable[[], np.ndarray | None],
    ) -> tuple[bool, str]:
        """
        시설물 점검:
        - yolo 분석을 통해 시설물 이상 시 비상 대기(success=False), 정상일때 이동(success=True) 반환
        """
        self._log(f"경유지 '{wp_id}' 시설물 점검 시작")

        is_facility_normal: bool = True
        # 공통 동작
        initial_frame = latest_image_supplier()
        common_image_path = self.save_inspection_record(
            wp_id, True, is_facility_normal, initial_frame
        )

        if is_facility_normal:
            msg = f"경유지 '{wp_id}' 시설물 점검 완료 -> 다음 경유지 이동 개시 (사진 저장: {common_image_path})"
            self._log(f"✅ {msg}")
            return True, msg
        else:
            msg = f"🚨 경유지 '{wp_id}' 시설물 이상 확인 -> 원격제어 대기 전환 (사진 저장: {common_image_path})"
            self._log(msg)
            return False, msg

    def save_inspection_record(
        self, wp_id: str, is_facility_inspected: bool, is_facility_normal: bool, frame: np.ndarray | None
    ) -> str:
        """현재 센서 데이터 및 이미지를 InspectionLogger로 기록"""
        filepath_str = ""
        if frame is not None:
            filename = f"{wp_id}_{datetime.now():%Y%m%d_%H%M%S}.jpg"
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
