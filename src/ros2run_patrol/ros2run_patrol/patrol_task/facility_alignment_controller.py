"""
facility_alignment_controller.py
ros2run_patrol - Facility Visual Alignment Motion Controller
======================================================================
경유지 도착 후 카메라 시야 내 타깃 시설물을 중앙(Center-X, 320px)으로 조준하는
제자리 P제어 회전 정렬 및 제한 각도(좌우 ±45도) 스캔 제어기.
"""

import time
from collections.abc import Callable


class FacilityAlignmentController:
    """시설물 중앙 정렬 모션 제어기"""

    def __init__(
        self,
        kp: float = 0.0025,
        tolerance_px: float = 40.0,
        max_rot_speed: float = 0.30,
        min_rot_speed: float = 0.08,
        scan_speed: float = 0.40,
        max_scan_angle_rad: float = 1.05,  # 약 60도 스캔
        logger: Callable[[str], None] | None = None,
    ):
        self.kp = kp
        self.tolerance_px = tolerance_px
        self.max_rot_speed = max_rot_speed
        self.min_rot_speed = min_rot_speed
        self.scan_speed = scan_speed
        self.max_scan_angle_rad = max_scan_angle_rad
        self._log = logger if logger else print

    def compute_target_center(
        self, boxes: list, target_classes: set[str]
    ) -> float | None:
        """
        바운딩 박스 목록 중 target_classes에 해당하는 박스들의 화면 중심 X좌표 계산.
        - 복수 개 검출 시(예: 소화기 2개): 두 객체를 모두 감싸는 합성 중심 계산.
        - 단일 객체 검출 시: 해당 객체의 중심 계산.
        - 최소 크기(가로/세로 20px) 이상인 유효 박스만 필터링.
        """
        # 자물쇠 타깃 지정 시 2차 분류 상태(locks_OPEN, locks_CLOSED)도 함께 매칭
        match_classes = set(target_classes)
        if any(
            c in ("locks", "lock", "자물쇠", "locks_closed", "locks_open")
            for c in target_classes
        ):
            match_classes.update(
                {
                    "locks",
                    "lock",
                    "locks_OPEN",
                    "locks_CLOSED",
                    "locks_closed",
                    "locks_open",
                }
            )

        valid_boxes = []
        for b in boxes:
            cls_name = getattr(b, "class_name", "").strip().replace(" ", "_")
            prob = float(getattr(b, "probability", 0.0))
            xmin = int(getattr(b, "xmin", 0))
            xmax = int(getattr(b, "xmax", 0))
            ymin = int(getattr(b, "ymin", 0))
            ymax = int(getattr(b, "ymax", 0))

            # 원거리 극소 노이즈(가로/세로 20px 미만) 필터링
            if (
                prob >= 0.5
                and cls_name in match_classes
                and (xmax - xmin) >= 20
                and (ymax - ymin) >= 20
            ):
                valid_boxes.append(b)

        if not valid_boxes:
            return None

        # 복수 객체인 경우 전체 영역의 합성 중심 X 계산
        min_x = min(int(getattr(b, "xmin", 0)) for b in valid_boxes)
        max_x = max(int(getattr(b, "xmax", 0)) for b in valid_boxes)
        return (min_x + max_x) / 2.0

    def compute_alignment_cmd(
        self, center_x: float, frame_width: float = 640.0
    ) -> tuple[bool, float, float]:
        """
        중심 X좌표 기반 제자리 P제어 각속도 계산.
        :return: (is_aligned, angular_z, err_x)
        """
        frame_center_x = frame_width / 2.0
        err_x = frame_center_x - center_x  # (+)면 타깃이 좌측, (-)면 타깃이 우측

        if abs(err_x) <= self.tolerance_px:
            return True, 0.0, err_x

        raw_speed = self.kp * err_x
        sign = 1.0 if err_x > 0 else -1.0

        # 모터 정지 마찰력 극복 최소 속도 보장 및 최대 속도 클램핑
        angular_z = sign * max(abs(raw_speed), self.min_rot_speed)
        angular_z = max(min(angular_z, self.max_rot_speed), -self.max_rot_speed)

        return False, angular_z, err_x

    def align_to_facility(
        self,
        latest_boxes_supplier: Callable[[], list],
        cmd_vel_func: Callable[[float, float], None],
        target_classes: set[str],
        timeout_sec: float = 12.5,
    ) -> bool:
        """
        시설물 중앙 조준 전체 시퀀스 실행:
        1. 현재 시야에 타깃이 보이면 즉시 P제어 중앙 정렬.
        2. 타깃 미보유 시 좌우 제한 각도(약 ±60도) 범위 내에서 스캔 회전 수행하며 포착 즉시 조준 전환.
        3. 정렬 완료 혹은 타임아웃 시 모터 완전 정지 보장.
        """
        if not target_classes or latest_boxes_supplier is None or cmd_vel_func is None:
            return False

        start_time = time.time()
        self._log(
            f"[VisualAlign] 시설물 중앙 정렬 시작 (대상: {target_classes}, 타임아웃: {timeout_sec:.1f}초)"
        )

        aligned = False
        target_spotted = False

        # 스캔 단일 방향(약 60도) 회전에 필요한 시간 계산 (1.05 rad / 0.40 rad/s = 2.625초)
        scan_step_time = self.max_scan_angle_rad / self.scan_speed

        # -------------------------------------------------------------
        # 1단계: 초기 정지 상태에서 타깃 포착 여부 확인
        # -------------------------------------------------------------
        boxes = latest_boxes_supplier() or []
        target_cx = self.compute_target_center(boxes, target_classes)
        if target_cx is not None:
            target_spotted = True
            self._log(
                f"[VisualAlign] 초기 시야에서 타깃 포착 완료 (cx={target_cx:.1f}px) -> 정렬 시작"
            )

        # -------------------------------------------------------------
        # 2단계: 미포착 시 좌우 스캔 (좌 60도 -> 우 120도 -> 원점 복귀 60도)
        # -------------------------------------------------------------
        if not target_spotted:
            # (2-1) 좌측 60도 회전 스캔 (+angular_z)
            self._log("[VisualAlign] 타깃 미인식 -> 좌측 60도 스캔 시작")
            scan_left_start = time.time()
            while (time.time() - scan_left_start) < scan_step_time and (
                time.time() - start_time
            ) < timeout_sec:
                boxes = latest_boxes_supplier() or []
                target_cx = self.compute_target_center(boxes, target_classes)
                if target_cx is not None:
                    target_spotted = True
                    self._log(
                        f"[VisualAlign] 좌측 스캔 중 타깃 포착 (cx={target_cx:.1f}px)"
                    )
                    break
                cmd_vel_func(0.0, self.scan_speed)
                time.sleep(0.05)

            # (2-2) 좌측 미발견 시 우측 120도 반대 회전 스캔 (-angular_z)
            if not target_spotted and (time.time() - start_time) < timeout_sec:
                self._log("[VisualAlign] 좌측 미발견 -> 우측 120도 반대 스캔 시작")
                scan_right_start = time.time()
                while (time.time() - scan_right_start) < (scan_step_time * 2.0) and (
                    time.time() - start_time
                ) < timeout_sec:
                    boxes = latest_boxes_supplier() or []
                    target_cx = self.compute_target_center(boxes, target_classes)
                    if target_cx is not None:
                        target_spotted = True
                        self._log(
                            f"[VisualAlign] 우측 스캔 중 타깃 포착 (cx={target_cx:.1f}px)"
                        )
                        break
                    cmd_vel_func(0.0, -self.scan_speed)
                    time.sleep(0.05)

            # (2-3) 미발견 시 원래 도착 헤딩(중앙)으로 복귀 (+angular_z)
            if not target_spotted and (time.time() - start_time) < timeout_sec:
                self._log("[VisualAlign] 시설물 미발견 -> 원래 헤딩(0점)으로 복귀")
                scan_return_start = time.time()
                while (time.time() - scan_return_start) < scan_step_time and (
                    time.time() - start_time
                ) < timeout_sec:
                    cmd_vel_func(0.0, self.scan_speed)
                    time.sleep(0.05)

        # -------------------------------------------------------------
        # 3단계: 포착된 타깃에 대해 정밀 P제어 중앙 조준 수행
        # -------------------------------------------------------------
        if target_spotted:
            cmd_vel_func(0.0, 0.0)
            time.sleep(0.1)

            align_start = time.time()
            while (time.time() - align_start) < 2.5 and (
                time.time() - start_time
            ) < timeout_sec:
                boxes = latest_boxes_supplier() or []
                target_cx = self.compute_target_center(boxes, target_classes)

                if target_cx is not None:
                    is_done, ang_z, err_x = self.compute_alignment_cmd(target_cx)
                    if is_done:
                        cmd_vel_func(0.0, 0.0)
                        aligned = True
                        self._log(
                            f"[VisualAlign] 시설물 중앙 조준 완료 (err_x={err_x:.1f}px)"
                        )
                        break
                    cmd_vel_func(0.0, ang_z)
                else:
                    cmd_vel_func(0.0, 0.0)

                time.sleep(0.05)

        # -------------------------------------------------------------
        # 4단계: 안전 정지 보장
        # -------------------------------------------------------------
        cmd_vel_func(0.0, 0.0)
        time.sleep(0.2)  # 차체 흔들림 안정화

        if aligned:
            self._log("[VisualAlign] 시설물 정면 중앙 정렬 성공")
        elif target_spotted:
            self._log("[VisualAlign] 시설물 포착되었으나 조준 시간 초과 (정지 완료)")
        else:
            self._log("[VisualAlign] 스캔 범위 내 시설물 미발견 (정지 완료)")

        return aligned
