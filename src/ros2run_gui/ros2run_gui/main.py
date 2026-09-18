import os
import sys

import PyQt5

# OpenCV(cv2)가 PyQt5의 Qt 플랫폼 플러그인을 오염시키는 현상 방지
_pyqt_plugins = os.path.join(os.path.dirname(PyQt5.__file__), "Qt5", "plugins")
if os.path.exists(_pyqt_plugins):
    os.environ["QT_QPA_PLATFORM_PLUGIN_PATH"] = _pyqt_plugins

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtWidgets import (
    QApplication,
    QComboBox,
    QDialog,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QProgressBar,
    QPushButton,
    QSizePolicy,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)


class MainWindow(QMainWindow):
    sig_remote_mode = pyqtSignal(bool)
    sig_cmd_vel = pyqtSignal(float, float)

    def __init__(self):
        super().__init__()
        self.setWindowTitle("자율 순찰 및 시설물 점검 / 분실물 탐색 관제 시스템")
        self.resize(1200, 800)  # 창 초기 크기 설정

        # 메인 도화지 (Central Widget) 설정
        self.centralwidget = QWidget()
        self.setCentralWidget(self.centralwidget)

        # 전체 레이아웃 (가로로 2분할: 좌측 Visual / 우측 나머지)
        self.main_layout = QHBoxLayout(self.centralwidget)

        # 원격 조종 10Hz 연속 명령 타이머 설정
        self.cmd_timer = QTimer(self)
        self.cmd_timer.setInterval(100)  # 100ms (10Hz)
        self.current_linear_x = 0.0
        self.current_angular_z = 0.0
        self.cmd_timer.timeout.connect(self._on_cmd_timer_tick)

        self.setup_fire_dialog()
        self.setup_hazard_dialog()
        self.setup_lost_object_dialog()

        # UI 생성 함수들 호출
        self.init_left_panel()
        self.init_right_panel()

    def setup_fire_dialog(self):
        """화재 경고 다이얼로그 UI 구성"""
        self.fire_dialog = QDialog(self)
        self.fire_dialog.setWindowFlags(Qt.FramelessWindowHint | Qt.Dialog)
        self.fire_dialog.setModal(True)  # 다른 버튼 클릭 잠금
        self.fire_dialog.resize(500, 200)

        self.fire_dialog.setStyleSheet("""
            QDialog { background-color: #fff3f3; border: 3px solid #ff4444; border-radius: 10px; }
            QLabel { font-size: 22px; font-weight: bold; color: #cc0000; margin: 20px; }
            QPushButton { background-color: #ff4444; color: white; font-size: 18px; font-weight: bold; padding: 15px; border-radius: 5px; }
            QPushButton:hover { background-color: #cc0000; }
        """)

        layout = QVBoxLayout()

        lbl_warning = QLabel("🔥 화재가 감지되어 확인이 필요합니다 🔥")
        lbl_warning.setAlignment(Qt.AlignCenter)
        layout.addWidget(lbl_warning)

        # 버튼을 나중에 main_node.py에서 연결할 수 있도록 self 변수로 만듭니다.
        self.btn_clear_fire = QPushButton("확인 완료 및 순찰 재개")
        layout.addWidget(self.btn_clear_fire)

        self.fire_dialog.setLayout(layout)

    def setup_hazard_dialog(self):
        """시설물 이상 경고 다이얼로그 UI 구성 (리모 디스플레이 및 우측 배치 최적화)"""
        self.hazard_dialog = QDialog(self)
        self.hazard_dialog.setWindowFlags(Qt.FramelessWindowHint | Qt.Dialog)
        self.hazard_dialog.setModal(False)
        self.hazard_dialog.resize(460, 270)

        self.hazard_dialog.setStyleSheet("""
            QDialog {
                background-color: #fffbe6;
                border: 3px solid #faad14;
                border-radius: 12px;
            }
            QLabel#hazard_title {
                font-size: 21px;
                font-weight: bold;
                color: #d46b08;
                margin-top: 5px;
            }
            QLabel#hazard_info {
                font-size: 16px;
                color: #1f1f1f;
                padding: 8px 12px;
            }
            QPushButton {
                background-color: #faad14;
                color: white;
                font-size: 18px;
                font-weight: bold;
                padding: 10px;
                min-height: 48px;
                border-radius: 8px;
                border: none;
            }
            QPushButton:hover {
                background-color: #d48806;
            }
            QPushButton:pressed {
                background-color: #ad6800;
            }
        """)

        layout = QVBoxLayout()
        layout.setContentsMargins(18, 18, 18, 18)
        layout.setSpacing(10)

        self.lbl_hazard_title = QLabel("[시설물 이상 감지 알림]")
        self.lbl_hazard_title.setObjectName("hazard_title")
        self.lbl_hazard_title.setAlignment(Qt.AlignCenter)
        layout.addWidget(self.lbl_hazard_title)

        self.lbl_hazard_info = QLabel("경유지에서 시설물 이상이 감지되었습니다.")
        self.lbl_hazard_info.setObjectName("hazard_info")
        self.lbl_hazard_info.setAlignment(Qt.AlignCenter)
        self.lbl_hazard_info.setWordWrap(True)
        layout.addWidget(self.lbl_hazard_info)

        self.btn_hazard_confirm = QPushButton("확인 (닫기)")
        self.btn_hazard_confirm.clicked.connect(self.hazard_dialog.hide)
        layout.addWidget(self.btn_hazard_confirm)

        self.hazard_dialog.setLayout(layout)

    def setup_lost_object_dialog(self):
        """분실물 감지 경고 다이얼로그 UI 구성"""
        self.lost_object_dialog = QDialog(self)
        self.lost_object_dialog.setWindowFlags(
            Qt.FramelessWindowHint | Qt.Dialog
        )
        self.lost_object_dialog.setModal(True)
        self.lost_object_dialog.resize(500, 260)

        self.lost_object_dialog.setStyleSheet("""
            QDialog {
                background-color: #f3f8ff;
                border: 3px solid #1976D2;
                border-radius: 12px;
            }
            QLabel#lost_object_title {
                font-size: 23px;
                font-weight: bold;
                color: #1565C0;
                margin-top: 10px;
            }
            QLabel#lost_object_info {
                font-size: 18px;
                color: #222222;
                padding: 10px;
            }
            QPushButton {
                background-color: #1976D2;
                color: white;
                font-size: 18px;
                font-weight: bold;
                padding: 14px;
                border-radius: 8px;
                border: none;
            }
            QPushButton:hover {
                background-color: #1565C0;
            }
            QPushButton:pressed {
                background-color: #0D47A1;
            }
        """)

        layout = QVBoxLayout()
        layout.setContentsMargins(20, 20, 20, 20)
        layout.setSpacing(12)

        self.lbl_lost_object_title = QLabel(
            "🔎 분실물이 감지되었습니다"
        )
        self.lbl_lost_object_title.setObjectName("lost_object_title")
        self.lbl_lost_object_title.setAlignment(Qt.AlignCenter)
        layout.addWidget(self.lbl_lost_object_title)

        self.lbl_lost_object_info = QLabel(
            "분실물 확인이 필요합니다."
        )
        self.lbl_lost_object_info.setObjectName("lost_object_info")
        self.lbl_lost_object_info.setAlignment(Qt.AlignCenter)
        self.lbl_lost_object_info.setWordWrap(True)
        layout.addWidget(self.lbl_lost_object_info)

        self.btn_lost_object_confirm = QPushButton(
            "확인 완료 및 순찰 재개"
        )
        layout.addWidget(self.btn_lost_object_confirm)

        self.lost_object_dialog.setLayout(layout)

    def show_lost_object_dialog(self, object_name: str):
        """분실물 감지 팝업 표시"""
        self.lbl_lost_object_info.setText(
            f"분실물 [{object_name}]이 감지되었습니다.\n\n"
            "현장 확인 후 순찰을 재개할 수 있습니다."
        )

        geo = self.geometry()

        x = geo.x() + (
            geo.width() - self.lost_object_dialog.width()
        ) // 2

        y = geo.y() + (
            geo.height() - self.lost_object_dialog.height()
        ) // 2

        self.lost_object_dialog.move(
            max(0, x),
            max(0, y)
        )

        self.lost_object_dialog.show()
        self.lost_object_dialog.raise_()
        self.lost_object_dialog.activateWindow()

    def show_hazard_dialog(self, wp_id: str):
        """시설물 이상 다이얼로그 표시 (우측 배치: 좌측 카메라 화면 가림 방지)"""
        self.lbl_hazard_info.setText(
            f"경유점 [{wp_id}]에서 시설물 이상이 감지되었습니다.\n\n"
            "현장 사진 및 로그 기록 후 순찰을 계속 진행 중입니다.\n"
            "필요시 원격 제어로 현장 상황을 확인하십시오."
        )
        geo = self.geometry()
        # 우측 끝 여백 25px 기준 배치 (좌측 카메라 화면 보호)
        x = geo.x() + geo.width() - self.hazard_dialog.width() - 25
        y = geo.y() + (geo.height() - self.hazard_dialog.height()) // 2
        self.hazard_dialog.move(max(0, x), max(0, y))
        self.hazard_dialog.show()
        self.hazard_dialog.raise_()
        self.hazard_dialog.activateWindow()

    def init_left_panel(self):
        """1. 좌측 패널 (상단: 카메라 / 하단: 원격 조종)"""
        # 좌측 전체를 담을 빈 컨테이너 생성
        self.left_container = QWidget()
        left_layout = QVBoxLayout(self.left_container)
        left_layout.setContentsMargins(0, 0, 0, 0)  # 컨테이너 여백 제거
        left_layout.setSpacing(6)

        # ==========================================
        # [상단] Visual 그룹박스 (카메라 전용 - 영역 최대화)
        # ==========================================
        self.gb_visual = QGroupBox("Detection Camera")
        self.gb_visual.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        visual_layout = QVBoxLayout(self.gb_visual)
        visual_layout.setContentsMargins(6, 6, 6, 6)
        visual_layout.setSpacing(6)

        self.lbl_camera = QLabel("실시간 감시 스트리밍")
        self.lbl_camera.setStyleSheet(
            "background-color: #1e1e1e; color: white; font-size: 20px; font-weight: bold;"
        )
        self.lbl_camera.setAlignment(Qt.AlignCenter)
        self.lbl_camera.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.lbl_camera.setMinimumSize(320, 240)

        visual_layout.addWidget(self.lbl_camera, stretch=1)

        # 현재 위치 웨이포인트 기록 버튼 (터치 친화적 대형 버튼)
        self.btn_record_waypoint = QPushButton(
            "📍 현재 위치 경유점 기록 (Inspection WP)"
        )
        self.btn_record_waypoint.setMinimumHeight(44)
        self.btn_record_waypoint.setCursor(Qt.PointingHandCursor)
        self.btn_record_waypoint.setStyleSheet("""
            QPushButton {
                background-color: #1976D2;
                color: white;
                font-size: 15px;
                font-weight: bold;
                border-radius: 6px;
                padding: 8px;
                border: 2px solid #1565C0;
            }
            QPushButton:hover {
                background-color: #2196F3;
            }
            QPushButton:pressed {
                background-color: #0D47A1;
            }
        """)
        visual_layout.addWidget(self.btn_record_waypoint, stretch=0)

        # ==========================================
        # [하단] Teleop 그룹박스 (원격 조종 - 컴팩트 배치)
        # ==========================================
        self.gb_teleop = QGroupBox("원격 조종 및 주행 (Teleop)")
        self.gb_teleop.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)
        teleop_layout = QVBoxLayout(self.gb_teleop)
        teleop_layout.setContentsMargins(8, 6, 8, 6)
        teleop_layout.setSpacing(4)

        # 1. 원격 조정 모드 버튼
        self.btn_remote_mode = QPushButton("원격 조종 모드 on/off")
        self.btn_remote_mode.setCheckable(True)  # ON/OFF 상태를 가질 수 있게 설정
        self.btn_remote_mode.setMinimumHeight(34)
        self.btn_remote_mode.setStyleSheet("""
            QPushButton {
                font-size: 14px;
                font-weight: bold;
            }
            QPushButton:checked {
                background-color: #4CAF50;
                color: white;
            }
        """)
        teleop_layout.addWidget(self.btn_remote_mode)

        grid_pad = QGridLayout()
        grid_pad.setSpacing(4)

        self.btn_up = QPushButton("▲ 앞")
        self.btn_down = QPushButton("▼ 뒤")
        self.btn_left = QPushButton("◀ 좌")
        self.btn_right = QPushButton("▶ 우")

        # 버튼들 크기 통일 (터치 및 공간 절약: 70 x 40)
        for btn in [self.btn_up, self.btn_down, self.btn_left, self.btn_right]:
            btn.setMinimumSize(70, 40)
            btn.setCursor(Qt.PointingHandCursor)

        # 그리드 좌표에 버튼 배치 (행, 열)
        grid_pad.addWidget(self.btn_up, 0, 1)
        grid_pad.addWidget(self.btn_left, 1, 0)
        grid_pad.addWidget(self.btn_right, 1, 2)
        grid_pad.addWidget(self.btn_down, 2, 1)

        # 십자키를 가운데로 정렬하기 위해 좌우에 빈 공간(Spacer) 추가
        h_spacer_layout = QHBoxLayout()
        h_spacer_layout.addStretch()
        h_spacer_layout.addLayout(grid_pad)
        h_spacer_layout.addStretch()

        teleop_layout.addLayout(h_spacer_layout)

        # ==========================================
        # 좌측 레이아웃에 상/하단 결합 (카메라가 남는 모든 세로 공간 확보)
        # ==========================================
        left_layout.addWidget(self.gb_visual, stretch=1)
        left_layout.addWidget(self.gb_teleop, stretch=0)

        # 완성된 좌측 패널을 메인 레이아웃에 추가 (기존처럼 가로 비율 6 유지)
        self.main_layout.addWidget(self.left_container, stretch=6)

        self.set_directional_buttons_enabled(False)
        self.btn_remote_mode.toggled.connect(self.on_remote_mode_toggled)

        self.btn_up.pressed.connect(lambda: self._on_direction_pressed(0.2, 0.0))
        self.btn_up.released.connect(self._on_direction_released)
        self.btn_down.pressed.connect(lambda: self._on_direction_pressed(-0.2, 0.0))
        self.btn_down.released.connect(self._on_direction_released)
        self.btn_left.pressed.connect(lambda: self._on_direction_pressed(0.0, 0.5))
        self.btn_left.released.connect(self._on_direction_released)
        self.btn_right.pressed.connect(lambda: self._on_direction_pressed(0.0, -0.5))
        self.btn_right.released.connect(self._on_direction_released)

    def _on_direction_pressed(self, linear_x: float, angular_z: float):
        """방향 버튼을 누르고 있는 동안 10Hz 속도 명령 지속 전송 시작"""
        self.current_linear_x = linear_x
        self.current_angular_z = angular_z
        self.sig_cmd_vel.emit(self.current_linear_x, self.current_angular_z)
        if not self.cmd_timer.isActive():
            self.cmd_timer.start()

    def _on_direction_released(self):
        """방향 버튼에서 손을 떼었을 때 타이머 중단 및 안전 정지 명령 전송"""
        if self.cmd_timer.isActive():
            self.cmd_timer.stop()
        self.current_linear_x = 0.0
        self.current_angular_z = 0.0
        self.sig_cmd_vel.emit(0.0, 0.0)

    def _on_cmd_timer_tick(self):
        """100ms(10Hz) 주기 타이머 틱: 현재 활성화된 방향 속도 스트리밍"""
        self.sig_cmd_vel.emit(self.current_linear_x, self.current_angular_z)

    def set_directional_buttons_enabled(self, state: bool):
        self.btn_up.setEnabled(state)
        self.btn_down.setEnabled(state)
        self.btn_left.setEnabled(state)
        self.btn_right.setEnabled(state)

    def on_remote_mode_toggled(self, checked: bool):
        if not checked and self.cmd_timer.isActive():
            self._on_direction_released()
        self.set_directional_buttons_enabled(checked)
        self.btn_remote_mode.setText(
            "원격 조종 모드 (ON)" if checked else "원격 조종 모드 (OFF)"
        )
        self.sig_remote_mode.emit(checked)

    def init_right_panel(self):
        """우측 패널 (Status, Telemetry, Control, Logging)"""
        right_panel_layout = QVBoxLayout()

        # ----------------------------------------------------
        # 2. Mission & Status 그룹박스
        # ----------------------------------------------------
        self.gb_status = QGroupBox("Mission & Status")
        status_layout = QGridLayout(self.gb_status)  # 바둑판 정렬

        self.cb_mission = QComboBox()
        self.cb_mission.addItems(["시설물 점검 및 분실물 탐색"])
        status_layout.addWidget(QLabel("임무 선택 :"), 0, 0)
        status_layout.addWidget(self.cb_mission, 0, 1)

        self.cb_path = QComboBox()
        status_layout.addWidget(QLabel("임무 경로 :"), 1, 0)
        status_layout.addWidget(self.cb_path, 1, 1)

        self.prog_patrol = QProgressBar()
        self.prog_patrol.setValue(0)
        status_layout.addWidget(QLabel("임무 진행률 :"), 2, 0)
        status_layout.addWidget(self.prog_patrol, 2, 1)

        self.lbl_led_status = QLabel()
        self.lbl_led_status.setFixedSize(30, 30)
        self.lbl_led_status.setStyleSheet(
            "background-color: gray; border-radius: 15px;"
        )
        status_layout.addWidget(QLabel("상태 (LED) :"), 3, 0)
        status_layout.addWidget(self.lbl_led_status, 3, 1)

        right_panel_layout.addWidget(self.gb_status)

        # ----------------------------------------------------
        # 3. Telemetry & Health 그룹박스
        # ----------------------------------------------------
        self.gb_telemetry = QGroupBox("Telemetry & Health")
        telemetry_layout = QFormLayout(self.gb_telemetry)

        self.prog_battery = QProgressBar()
        self.prog_battery.setValue(0)
        telemetry_layout.addRow("배터리 잔량 :", self.prog_battery)

        self.lbl_heartbeat = QLabel("통신 대기 중...")
        telemetry_layout.addRow("통신 상태 :", self.lbl_heartbeat)

        right_panel_layout.addWidget(self.gb_telemetry)

        # ----------------------------------------------------
        # 4. Control 그룹박스
        # ----------------------------------------------------
        self.gb_control = QGroupBox("Control")
        control_layout = QGridLayout(self.gb_control)

        self.btn_set_initial = QPushButton("Initial Pose 설정")
        self.btn_start_mission = QPushButton("임무 시작")
        control_layout.addWidget(self.btn_set_initial, 0, 0)
        control_layout.addWidget(self.btn_start_mission, 0, 1)

        self.btn_estop = QPushButton("비상 정지 (E-STOP)")
        self.btn_estop.setStyleSheet(
            "background-color: #d9534f; color: white; font-weight: bold; height: 35px;"
        )

        control_layout.addWidget(self.btn_estop, 1, 0)

        self.btn_cancel_mission = QPushButton("임무 취소")
        self.btn_cancel_mission.setStyleSheet(
            "background-color: #f0ad4e; color: white; font-weight: bold; height: 35px;"
        )
        control_layout.addWidget(self.btn_cancel_mission, 1, 1)

        right_panel_layout.addWidget(self.gb_control)

        # ----------------------------------------------------
        # 5. Logging 그룹박스
        # ----------------------------------------------------
        self.gb_logging = QGroupBox("System Logging")
        logging_layout = QVBoxLayout(self.gb_logging)

        self.lbl_save_status = QLabel("데이터 기록 : 대기 중...")
        logging_layout.addWidget(self.lbl_save_status)

        self.txt_event_log = QTextEdit()
        self.txt_event_log.setReadOnly(True)
        self.txt_event_log.append("[시스템] 관제 GUI 시스템이 시작되었습니다.")
        logging_layout.addWidget(self.txt_event_log)

        right_panel_layout.addWidget(self.gb_logging)

        # 우측 패널을 메인 레이아웃에 추가 (가로 비율 4 차지)
        self.main_layout.addLayout(right_panel_layout, stretch=4)

    def set_estop_state(self, is_estop: bool):
        """비상 정지 체결 여부에 따른 버튼 텍스트 및 스타일 토글"""
        if is_estop:
            self.btn_estop.setText("비상정지 해제 (STANDBY 복귀)")
            self.btn_estop.setStyleSheet(
                "background-color: #5cb85c; color: white; font-weight: bold; height: 35px;"
            )
        else:
            self.btn_estop.setText("비상 정지 (E-STOP)")
            self.btn_estop.setStyleSheet(
                "background-color: #d9534f; color: white; font-weight: bold; height: 35px;"
            )

    def closeEvent(self, event):
        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())
