import os

from gtts import gTTS

# 오프라인에서 사용할 주요 안내 멘트 목록
AUDIO_MAP = {
    # 네트워크 유실 / 귀환
    "network_lost": "네트워크 연결이 유실되었습니다.",
    "return_start": "시작 지점으로 복귀합니다.",
    # 순찰 제어
    "patrol_cancel": "순찰이 취소되었습니다.",
    # RC 조종기 수동 제어
    "rc_mode_start": "조종기 모드를 시작합니다.",
    "rc_mode_end": "조종기 모드를 종료합니다.",
    # GUI 원격 제어
    "remote_start": "원격 제어 모드가 시작되었습니다.",
    "remote_end": "원격 제어가 종료되었습니다.",
    # 오프라인 주행 실패 고착
    "nav_failed": "주행에 실패했습니다. 관리자 제어를 요청합니다.",
    # 시설물 점검 오프라인 안내
    "inspection_arrival": "점검 경유지에 도착했습니다.",
    "inspection_start": "시설물 점검을 시작합니다.",
    "inspection_success": "시설물 점검이 완료되었습니다.",
    "inspection_warning": "시설물 이상이 감지되었습니다.",
}

# 저장 경로 지정
SAVE_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "sounds"))
os.makedirs(SAVE_DIR, exist_ok=True)

print("🔊 음성 파일 사전 생성 시작...")
for filename, text in AUDIO_MAP.items():
    filepath = os.path.join(SAVE_DIR, f"{filename}.mp3")
    try:
        tts = gTTS(text=text, lang="ko")
        tts.save(filepath)
        print(f"  ✅ [성공] {filename}.mp3 <- '{text}'")
    except Exception as e:
        print(f"  ❌ [실패] {filename}.mp3: {e}")

print("✨ 음성 파일 사전 생성 완료!")
