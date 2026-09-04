import os
from datetime import datetime


class LoggingHandler:
    def __init__(self, ui):
        self.ui = ui

        # 외부 클라우드가 아닌 내부 로컬 스토리지 저장 (제한 조건 반영)
        self.log_dir = "robot_logs"
        if not os.path.exists(self.log_dir):
            os.makedirs(self.log_dir)

    def append_log(self, text):
        """UI 텍스트 상자에 로그 추가 후 자동 스크롤"""
        timestamp = datetime.now().strftime("[%H:%M:%S]")
        self.ui.txt_event_log.append(f"{timestamp} {text}")

        scroll_bar = self.ui.txt_event_log.verticalScrollBar()
        scroll_bar.setValue(scroll_bar.maximum())

        self.ui.lbl_save_status.setText("데이터 기록 : 기록 중 (정상)")
        self.ui.lbl_save_status.setStyleSheet("color: blue; font-weight: bold;")

    def save_event_log(self, event_type, details):
        """UR-024, UR-043 이상 상황 발생 이력 관리 (.txt)"""
        timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        filename = os.path.join(self.log_dir, "exception_events.txt")

        log_str = f"[{timestamp}] [{event_type}] {details}\n"

        with open(filename, "a", encoding="utf-8") as f:
            f.write(log_str)

        self.append_log(f"[경고/{event_type}] {details}")
