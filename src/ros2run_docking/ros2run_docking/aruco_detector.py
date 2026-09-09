#!/usr/bin/env python3
"""
aruco_detector.py
ros2run_docking - ArUco Visual Detector Module
======================================================================
- OpenCV 기반 ArUco 마커 검출 및 3D Pose Estimation 전담 비전 모듈입니다.
- DockingManager의 FSM 제어 로직과 비전 처리 코드를 분리하여 단일 책임 원칙(SRP)을 준수합니다.
"""

import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class ArucoObservation:
    """
    카메라 세션에서 감지된 ArUco 마커의 3차원 위치 및 방위각 관측 정보
    """

    marker_id: int
    x_m: float
    y_m: float
    z_m: float
    bearing_rad: float
    marker_normal_yaw_rad: float
    center_x: float
    center_y: float
    image_width: int
    image_height: int
    area: float


class ArucoVisualDetector:
    """
    ArUco 마커 검출 및 디버그 이미지 렌더링 전담 클래스
    """

    def __init__(
        self,
        aruco_dictionary_name: str = "DICT_4X4_50",
        target_marker_id: int = 16,
        marker_size_m: float = 0.10,
    ) -> None:
        self.aruco_dictionary_name = aruco_dictionary_name
        self.target_marker_id = target_marker_id
        self.marker_size_m = marker_size_m

        self.camera_matrix: np.ndarray | None = None
        self.dist_coeffs: np.ndarray | None = None

        self.aruco_dict, self.aruco_params, self.aruco_detector = (
            self._create_aruco_detector(self.aruco_dictionary_name)
        )

    def set_camera_info(
        self,
        camera_matrix: np.ndarray,
        dist_coeffs: np.ndarray,
        image_width: int = 640,
        image_height: int = 480,
    ) -> None:
        """카메라 내장 행렬 및 왜곡 계수 설정 (K가 0인 미교정 카메라 감지 시 가상 행렬 자동 생성)"""
        if (
            camera_matrix is None
            or camera_matrix.shape != (3, 3)
            or camera_matrix[0, 0] <= 0.0
            or camera_matrix[1, 1] <= 0.0
        ):
            focal_len = float(image_width * 0.8)
            camera_matrix = np.array(
                [
                    [focal_len, 0.0, float(image_width) / 2.0],
                    [0.0, focal_len, float(image_height) / 2.0],
                    [0.0, 0.0, 1.0],
                ],
                dtype=np.float64,
            )
            dist_coeffs = np.zeros(5, dtype=np.float64)

        self.camera_matrix = camera_matrix
        self.dist_coeffs = dist_coeffs

    def is_camera_info_ready(self) -> bool:
        """CameraInfo 준비 여부 확인"""
        if self.camera_matrix is None or self.dist_coeffs is None:
            return False
        if self.camera_matrix.shape != (3, 3):
            return False
        if self.camera_matrix[0, 0] <= 0.0 or self.camera_matrix[1, 1] <= 0.0:
            return False
        return True

    def process_frame(
        self,
        frame: np.ndarray,
    ) -> tuple[ArucoObservation | None, np.ndarray | None, int | None, list[int]]:
        """
        입력받은 정방향 OpenCV 이미지를 기반으로 마커를 검출하고 관측 정보를 반환
        Returns:
            (observation, corners, selected_index, detected_ids)
        """
        image_height, image_width = frame.shape[:2]
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # ArUco 마커 인식
        if self.aruco_detector is not None:
            corners, ids, _ = self.aruco_detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.aruco_dict, parameters=self.aruco_params
            )

        if ids is None or len(ids) == 0:
            return None, corners, None, []

        ids_flat = ids.flatten().astype(int)
        detected_ids = ids_flat.tolist()
        selected_index = self._select_marker_index(ids_flat, corners)

        if selected_index is None:
            return None, corners, None, detected_ids

        observation = self._make_observation(
            ids_flat, corners, selected_index, image_width, image_height
        )

        return observation, corners, selected_index, detected_ids

    def draw_debug_image(
        self,
        frame: np.ndarray,
        corners,
        observation: ArucoObservation | None,
        selected_index: int | None,
        state_name: str,
        retry_count: int,
        max_retry_count: int,
        detected_ids: list[int] | None = None,
    ) -> np.ndarray:
        """디버그 시각화 레이어 렌더링"""
        debug = frame.copy()

        h, w = debug.shape[:2]
        cv2.line(debug, (w // 2, 0), (w // 2, h), (255, 255, 255), 1)

        state_text = f"state={state_name}"
        cv2.putText(
            debug,
            state_text,
            (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.60,
            (255, 255, 0),
            2,
            cv2.LINE_AA,
        )

        if observation is not None:
            cx = int(observation.center_x)
            cy = int(observation.center_y)
            cv2.circle(debug, (cx, cy), 5, (0, 0, 255), -1)

            info_1 = f"id={observation.marker_id} z={observation.z_m:.2f}m x={observation.x_m:.2f}m"
            info_2 = f"bearing={observation.bearing_rad:.2f} retry={retry_count}/{max_retry_count}"

            cv2.putText(
                debug,
                info_1,
                (10, 55),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.60,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )
            cv2.putText(
                debug,
                info_2,
                (10, 85),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.60,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )

            if (
                selected_index is not None
                and self.is_camera_info_ready()
                and corners is not None
            ):
                rvec, tvec = self._estimate_marker_pose(corners[selected_index])
                if rvec is not None and tvec is not None:
                    self._draw_axes(debug, rvec, tvec, self.marker_size_m * 0.5)
        else:
            seen_text = f" (seen={detected_ids})" if detected_ids else ""
            cv2.putText(
                debug,
                f"target marker({self.target_marker_id}) not found{seen_text}",
                (10, 55),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.60,
                (0, 0, 255),
                2,
                cv2.LINE_AA,
            )
            if (
                corners is not None
                and detected_ids is not None
                and len(corners) == len(detected_ids)
            ):
                for corner, mid in zip(corners, detected_ids):
                    pts = corner.reshape(4, 2).astype(int)
                    cv2.polylines(debug, [pts], True, (0, 165, 255), 2)
                    cv2.putText(
                        debug,
                        f"ID:{mid}",
                        (pts[0][0], max(15, pts[0][1] - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        (0, 165, 255),
                        2,
                        cv2.LINE_AA,
                    )

        return debug

    def _select_marker_index(self, ids_flat: np.ndarray, corners) -> int | None:
        """target_marker_id와 엄격하게 일치하는 마커 인덱스만 선택"""
        target_indices = np.where(ids_flat == self.target_marker_id)[0]
        if len(target_indices) > 0:
            return int(target_indices[0])

        if self.target_marker_id < 0:
            areas = [
                abs(cv2.contourArea(corner.reshape(4, 2).astype(np.float32)))
                for corner in corners
            ]
            return int(np.argmax(areas))

        return None

    def _estimate_marker_pose(
        self, corner: np.ndarray
    ) -> tuple[np.ndarray | None, np.ndarray | None]:
        """
        OpenCV 버전 호환(4.7+ estimatePoseSingleMarkers 제거 대응) 3D 포즈 추정
        Returns: (rvec, tvec) - 1D ndarray (shape (3,))
        """
        if not self.is_camera_info_ready():
            return None, None

        corner_2d = corner.reshape(4, 2).astype(np.float32)
        half_size = self.marker_size_m / 2.0
        obj_points = np.array(
            [
                [-half_size, half_size, 0.0],
                [half_size, half_size, 0.0],
                [half_size, -half_size, 0.0],
                [-half_size, -half_size, 0.0],
            ],
            dtype=np.float32,
        )

        # 1. 최신/구버전 공통 표준 cv2.solvePnP (IPPE_SQUARE 또는 ITERATIVE)
        try:
            flags = (
                cv2.SOLVEPNP_IPPE_SQUARE
                if hasattr(cv2, "SOLVEPNP_IPPE_SQUARE")
                else cv2.SOLVEPNP_ITERATIVE
            )
            success, rvec, tvec = cv2.solvePnP(
                obj_points,
                corner_2d,
                self.camera_matrix,
                self.dist_coeffs,
                False,
                flags,
            )
            if success and rvec is not None and tvec is not None:
                return rvec.flatten(), tvec.flatten()
        except Exception:
            pass

        # 2. 구버전 cv2.aruco.estimatePoseSingleMarkers fallback
        if hasattr(cv2, "aruco") and hasattr(cv2.aruco, "estimatePoseSingleMarkers"):
            try:
                rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                    corner_2d.reshape(1, 4, 2),
                    self.marker_size_m,
                    self.camera_matrix,
                    self.dist_coeffs,
                )
                if rvecs is not None and tvecs is not None and len(rvecs) > 0:
                    return rvecs[0].flatten(), tvecs[0].flatten()
            except Exception:
                pass

        return None, None

    def _draw_axes(
        self,
        image: np.ndarray,
        rvec: np.ndarray,
        tvec: np.ndarray,
        length: float,
    ) -> None:
        """OpenCV 버전 호환 축 렌더링"""
        try:
            if hasattr(cv2, "drawFrameAxes"):
                cv2.drawFrameAxes(
                    image,
                    self.camera_matrix,
                    self.dist_coeffs,
                    rvec,
                    tvec,
                    length,
                )
            elif hasattr(cv2, "aruco") and hasattr(cv2.aruco, "drawAxis"):
                cv2.aruco.drawAxis(
                    image,
                    self.camera_matrix,
                    self.dist_coeffs,
                    rvec,
                    tvec,
                    length,
                )
        except Exception:
            pass

    def _make_observation(
        self,
        ids_flat: np.ndarray,
        corners,
        selected_index: int,
        image_width: int,
        image_height: int,
    ) -> ArucoObservation | None:
        """3D Pose Estimation 계산 및 관측 데이터 생성"""
        if not self.is_camera_info_ready():
            return None

        corner = corners[selected_index].reshape(4, 2)
        rvec, tvec = self._estimate_marker_pose(corner)
        if rvec is None or tvec is None:
            return None

        center = corner.mean(axis=0)
        area = abs(cv2.contourArea(corner.astype(np.float32)))

        z_m = max(float(tvec[2]), 1e-3)
        y_m = float(tvec[1])

        # 2D 이미지 센터 기반 방위각 계산 (카메라 프레임 중앙 정렬 시 100% 완전 직진 보장)
        pixel_dx = float(center[0] - image_width / 2.0)
        focal_px = (
            float(self.camera_matrix[0, 0])
            if self.is_camera_info_ready()
            else float(image_width * 0.8)
        )
        bearing_rad = math.atan2(pixel_dx, focal_px)
        x_m = z_m * math.tan(bearing_rad)

        rotation_matrix, _ = cv2.Rodrigues(rvec)
        marker_normal = rotation_matrix[:, 2].astype(np.float64)

        if marker_normal[2] > 0.0:
            marker_normal = -marker_normal

        marker_normal_yaw_rad = math.atan2(
            float(marker_normal[0]),
            float(-marker_normal[2]),
        )
        marker_normal_yaw_rad = math.atan2(
            math.sin(marker_normal_yaw_rad), math.cos(marker_normal_yaw_rad)
        )

        return ArucoObservation(
            marker_id=int(ids_flat[selected_index]),
            x_m=x_m,
            y_m=y_m,
            z_m=z_m,
            bearing_rad=bearing_rad,
            marker_normal_yaw_rad=marker_normal_yaw_rad,
            center_x=float(center[0]),
            center_y=float(center[1]),
            image_width=image_width,
            image_height=image_height,
            area=float(area),
        )

    def _create_aruco_detector(self, dictionary_name: str) -> tuple:
        """OpenCV ArUco Detector 생성"""
        if not hasattr(cv2, "aruco"):
            raise RuntimeError("cv2.aruco 모듈이 존재하지 않습니다.")

        if not hasattr(cv2.aruco, dictionary_name):
            raise RuntimeError(f"지원하지 않는 ArUco dictionary: {dictionary_name}")

        aruco_dict = cv2.aruco.getPredefinedDictionary(
            getattr(cv2.aruco, dictionary_name)
        )

        if hasattr(cv2.aruco, "DetectorParameters"):
            aruco_params = cv2.aruco.DetectorParameters()
        else:
            aruco_params = cv2.aruco.DetectorParameters_create()

        aruco_detector = None
        if hasattr(cv2.aruco, "ArucoDetector"):
            aruco_detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)

        return aruco_dict, aruco_params, aruco_detector
