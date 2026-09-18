"""
test_cli.py
ros2run_bringup - 순찰 및 상태 제어 대화형 CLI 도구
"""

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rclpy.node import Node
from std_srvs.srv import Trigger

from ros2run_interfaces.srv import (
    CancelMission,
    DispatchEvent,
    SetRemoteControl,
    StartMission,
)


class TestCLI(Node):
    def __init__(self):
        super().__init__("test_cli")
        self.start_mission_client = self.create_client(
            StartMission, "/gui/start_mission"
        )
        self.pause_mission_client = self.create_client(Trigger, "/gui/pause_mission")
        self.resume_mission_client = self.create_client(Trigger, "/gui/resume_mission")
        self.cancel_mission_client = self.create_client(
            CancelMission, "/gui/cancel_mission"
        )
        self.set_remote_control_client = self.create_client(
            SetRemoteControl, "/gui/set_remote_control"
        )
        self.dispatch_event_client = self.create_client(
            DispatchEvent, "/dispatch_event"
        )
        self.init_amcl_pose_client = self.create_client(Trigger, "/gui/init_amcl_pose")
        self.start_docking_client = self.create_client(Trigger, "/start_docking")
        self.start_visual_docking_client = self.create_client(
            Trigger, "/start_visual_docking"
        )
        self.reset_standby_client = self.create_client(Trigger, "/reset_to_standby")
        self.toggle_mute_client = self.create_client(Trigger, "/audio/toggle_mute")
        self.network_disconnect_client = self.create_client(
            Trigger, "/gui/network_disconnect"
        )
        self.remote_control_enabled = False

    def send_network_disconnect(self):
        """/gui/network_disconnect 서비스 호출 (네트워크 차단 테스트)"""
        req = Trigger.Request()
        if not self.network_disconnect_client.wait_for_service(timeout_sec=1.0):
            print(
                "❌ /gui/network_disconnect 서비스를 찾을 수 없습니다. (gui_interface_manager 노드 실행 필요)"
            )
            return
        future = self.network_disconnect_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(
                f'🚨 [네트워크 차단 테스트 응답] success={res.success}, message="{res.message}"'
            )

    def send_toggle_remote_control(self):
        """/gui/set_remote_control 서비스 호출 (원격 제어 ON/OFF 토글)"""
        req = SetRemoteControl.Request()
        req.enable = not self.remote_control_enabled

        if not self.set_remote_control_client.wait_for_service(timeout_sec=1.0):
            print(
                "❌ /gui/set_remote_control 서비스를 찾을 수 없습니다. (gui_interface_manager 노드 실행 필요)"
            )
            return

        future = self.set_remote_control_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            if res.success:
                self.remote_control_enabled = req.enable
            status_str = "활성화 (ON)" if req.enable else "해제 (OFF)"
            print(
                f'🎮 [원격 제어 토글 ({status_str}) 응답] success={res.success}, message="{res.message}"'
            )

    def send_start_visual_docking(self):
        """/start_visual_docking 서비스 호출 (Nav2 생략, 시각 도킹 단독)"""
        req = Trigger.Request()
        if not self.start_visual_docking_client.wait_for_service(timeout_sec=1.0):
            print(
                "❌ /start_visual_docking 서비스를 찾을 수 없습니다. (docking_manager 노드 실행 필요)"
            )
            return
        future = self.start_visual_docking_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(
                f'📷 [ArUco 시각 도킹 단독 응답] success={res.success}, message="{res.message}"'
            )

    def send_reset_standby(self):
        """/reset_to_standby 서비스 호출 (강제 STANDBY 전환)"""
        req = Trigger.Request()
        if not self.reset_standby_client.wait_for_service(timeout_sec=1.0):
            print(
                "❌ /reset_to_standby 서비스를 찾을 수 없습니다. (robot_state_manager 실행 필요)"
            )
            return
        future = self.reset_standby_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(
                f'🔄 [STANDBY 강제 초기화 응답] success={res.success}, message="{res.message}"'
            )

    def send_toggle_mute(self):
        """/audio/toggle_mute 서비스 호출 (사운드 음소거 토글)"""
        req = Trigger.Request()
        if not self.toggle_mute_client.wait_for_service(timeout_sec=1.0):
            print(
                "❌ /audio/toggle_mute 서비스를 찾을 수 없습니다. (sound_player 노드 실행 필요)"
            )
            return
        future = self.toggle_mute_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(
                f'🔇 [사운드 음소거 토글 응답] success={res.success}, message="{res.message}"'
            )

    def send_start_docking(self):
        """/start_docking 서비스 호출"""
        req = Trigger.Request()
        if not self.start_docking_client.wait_for_service(timeout_sec=1.0):
            print(
                "❌ /start_docking 서비스를 찾을 수 없습니다. (docking_manager 노드 실행 필요)"
            )
            return
        future = self.start_docking_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(f'⚓ [도킹 시작 응답] success={res.success}, message="{res.message}"')

    def send_initial_pose(self):
        """/gui/init_amcl_pose 서비스 호출 (AMCL 초기 위치 설정)"""
        req = Trigger.Request()

        if not self.init_amcl_pose_client.wait_for_service(timeout_sec=1.0):
            print(
                "❌ /gui/init_amcl_pose 서비스를 찾을 수 없습니다. (gui_interface_manager 노드 실행 필요)"
            )
            return

        future = self.init_amcl_pose_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(
                f'📍 [초기위치 설정 응답] success={res.success}, message="{res.message}"'
            )

    def send_start_mission(self, mission_type="PATROL", route_id="Corridor"):
        req = StartMission.Request()
        req.mission_type = mission_type
        req.route_id = route_id
        if not self.start_mission_client.wait_for_service(timeout_sec=1.0):
            print(
                "❌ /gui/start_mission 서비스를 찾을 수 없습니다. (gui_interface_manager 노드 실행 필요)"
            )
            return
        future = self.start_mission_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(
                f'✅ [미션 시작 ({mission_type}) 응답] success={res.success}, message="{res.message}"'
            )

    def send_pause_mission(self):
        req = Trigger.Request()
        if not self.pause_mission_client.wait_for_service(timeout_sec=1.0):
            print(
                "❌ /gui/pause_mission 서비스를 찾을 수 없습니다. (gui_interface_manager 노드 실행 필요)"
            )
            return
        future = self.pause_mission_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(
                f'⏹️ [미션 일시정지 응답] success={res.success}, message="{res.message}"'
            )

    def send_resume_mission(self):
        req = Trigger.Request()
        if not self.resume_mission_client.wait_for_service(timeout_sec=1.0):
            print(
                "❌ /gui/resume_mission 서비스를 찾을 수 없습니다. (gui_interface_manager 노드 실행 필요)"
            )
            return
        future = self.resume_mission_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(f'▶️ [미션 재개 응답] success={res.success}, message="{res.message}"')

    def send_cancel_mission(self, mission_type=""):
        req = CancelMission.Request()
        req.mission_type = mission_type
        if not self.cancel_mission_client.wait_for_service(timeout_sec=1.0):
            print(
                "❌ /gui/cancel_mission 서비스를 찾을 수 없습니다. (gui_interface_manager 노드 실행 필요)"
            )
            return
        future = self.cancel_mission_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(
                f'🚫 [미션 취소/초기화 응답] success={res.success}, message="{res.message}"'
            )

    def send_debug_event(self, event_name="START_MISSION", route_id=None):
        req = DispatchEvent.Request()
        req.event_name = event_name
        if route_id:
            param = Parameter(
                name="route_id",
                value=ParameterValue(
                    type=ParameterType.PARAMETER_STRING, string_value=route_id
                ),
            )
            req.parameters = [param]

        if not self.dispatch_event_client.wait_for_service(timeout_sec=1.0):
            print(f"❌ /dispatch_event 서비스를 찾을 수 없습니다. ({event_name})")
            return
        future = self.dispatch_event_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            info_str = f" (route_id: {route_id})" if route_id else ""
            print(
                f'⚡ [FSM 이벤트 발송 ({event_name}{info_str}) 응답] success={res.success}, message="{res.message}"'
            )

    def prompt_start_mission_event(self):
        print("\n----------------------------------------")
        print("▶ 미션 유형 선택: 1) PATROL (기본), 2) DOCKING, 3) RETURN_START")
        choice = input("선택 (엔터: 1): ").strip()
        if choice == "2":
            self.send_start_mission(mission_type="DOCKING", route_id="")
            return
        elif choice == "3":
            self.send_start_mission(mission_type="RETURN_START", route_id="")
            return

        route_input = input(
            "▶ 순찰 경로 ID 입력 (예: ALL, Corridor, Elevator, Lounge, Codelab / 엔터: Corridor): "
        ).strip()
        route_id = route_input if route_input else "Corridor"
        self.send_start_mission(mission_type="PATROL", route_id=route_id)


MENU_OPTIONS = [
    {
        "key": "0",
        "label": "AMCL 초기위치 설정 (/gui/init_amcl_pose)",
        "action": lambda cli: cli.send_initial_pose(),
    },
    {
        "key": "1",
        "label": "미션 시작 (/gui/start_mission - PATROL/DOCKING/RETURN_START)",
        "action": lambda cli: cli.prompt_start_mission_event(),
    },
    {
        "key": "2",
        "label": "미션 일시정지 (/gui/pause_mission)",
        "action": lambda cli: cli.send_pause_mission(),
    },
    {
        "key": "3",
        "label": "미션 재개 (/gui/resume_mission)",
        "action": lambda cli: cli.send_resume_mission(),
    },
    {
        "key": "4",
        "label": "미션 취소 (/gui/cancel_mission)",
        "action": lambda cli: cli.send_cancel_mission(),
    },
    {
        "key": "5",
        "label": "전체 도킹 시나리오 시작 (Nav2 대기점이동 + 시각도킹, /start_docking)",
        "action": lambda cli: cli.send_start_docking(),
    },
    {
        "key": "v",
        "label": "ArUco 시각 도킹 단독 시작 (Nav2/AMCL/지도 생략, /start_visual_docking)",
        "action": lambda cli: cli.send_start_visual_docking(),
    },
    {
        "key": "6",
        "label": "FSM BATTERY_LOW (배터리 부족 이벤트)",
        "action": lambda cli: cli.send_debug_event("BATTERY_LOW"),
    },
    {
        "key": "7",
        "label": "robot_state 강제 STANDBY 리셋 (/reset_to_standby)",
        "action": lambda cli: cli.send_reset_standby(),
    },
    {
        "key": "r",
        "label": "원격 제어 ON/OFF 토글 (/gui/set_remote_control)",
        "action": lambda cli: cli.send_toggle_remote_control(),
    },
    {
        "key": "m",
        "label": "사운드 음소거(Mute) ON/OFF 토글 (/audio/toggle_mute)",
        "action": lambda cli: cli.send_toggle_mute(),
    },
    {
        "key": "n",
        "label": "네트워크 차단 테스트 (/gui/network_disconnect)",
        "action": lambda cli: cli.send_network_disconnect(),
    },
]


def print_menu():
    print("\n========================================")
    print(" 🤖 미션 및 상태 제어 대화형 테스트 CLI")
    print("========================================")
    for item in MENU_OPTIONS:
        print(f" [{item['key']}] {item['label']}")
    print(" [q] 종료")
    print("========================================")


def main(args=None):
    rclpy.init(args=args)
    cli = TestCLI()

    try:
        while rclpy.ok():
            print_menu()
            cmd = input("선택 > ").strip()
            if cmd.lower() in ["q", "quit", "exit"]:
                break

            matched = False
            for item in MENU_OPTIONS:
                if cmd == item["key"]:
                    item["action"](cli)
                    matched = True
                    break

            if not matched:
                print("⚠️ 잘못된 메뉴 선택입니다. 다시 입력해주세요.")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        cli.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
