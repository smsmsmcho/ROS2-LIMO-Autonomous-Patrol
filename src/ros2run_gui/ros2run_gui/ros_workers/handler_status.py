import time


class StatusHandler:
    def __init__(self, ui):
        self.ui = ui
        self.last_heartbeat_time = time.time()
        self.is_disconnected = False

    def receive_heartbeat(self):
        """ROS 노드로부터 Heartbeat 수신 시 시간 갱신"""
        self.last_heartbeat_time = time.time()
        self.is_disconnected = False
        self.ui.lbl_heartbeat.setText("통신 정상")
        self.ui.lbl_heartbeat.setStyleSheet("color: green; font-weight: bold;")

    def check_heartbeat(self):
        """UR-038 통신 단절 감지 (타이머에 의해 주기적으로 호출됨)"""
        if time.time() - self.last_heartbeat_time > 3.0:
            if not self.is_disconnected:
                self.is_disconnected = True
                self.ui.lbl_heartbeat.setText("통신 단절 (3초 초과!)")
                self.ui.lbl_heartbeat.setStyleSheet("color: red; font-weight: bold;")
                self.update_led_color("gray")

    def update_led_color(self, color_str):
        """UR-011, UR-023, UR-033, UR-038 상태별 LED 색상 반영"""
        color_map = {
            "green": "green",  # 준비 완료
            "blue": "blue",  # 주행 중
            "red": "red",  # 화재/비상 감지
            "yellow": "yellow",  # 센서 이상
            "orange": "#ff8c00",  # 원격/수동 조종 개입
            "purple": "purple",  # 카메라 이상
            "pink": "pink",  # 통신 단절
            "gray": "gray",  # 대기 또는 기본 상태
        }
        hex_color = color_map.get(color_str.lower(), "gray")
        self.ui.lbl_led_status.setStyleSheet(
            f"background-color: {hex_color}; border-radius: 15px;"
        )

    def update_progress(self, value):
        """순찰 진행 상태(%) 업데이트"""
        if 0 <= value <= 100:
            self.ui.prog_patrol.setValue(value)
