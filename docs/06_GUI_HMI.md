# 06. GUI/HMI 설계서 (GUI / HMI Design)

| 항목            | 내용                                                                                                                                                                                              |
| :-------------- | :------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| **문서 번호**   | GUI-01                                                                                                                                                                                            |
| **프로젝트명**  | LIMO 기반 시설물 점검 및 분실물 탐색 순찰 로봇 서비스                                                                                                                                             |
| **팀명**        | Ros2Run                                                                                                                                                                                           |
| **작성일**      | 2026-09-03                                                                                                                                                                                        |
| **최종 수정일** | 2026-09-18                                                                                                                                                                                        |
| **버전**        | v2.0 (09/18 최종 검증 반영: 2.1절/3절 실제 구동 스크린샷 교체, 소스 미구현 가상 음성 삭제 및 실코드 기반 5.2절 음성 목록 전수 동기화, 게이트웨이 및 시퀀스 Mermaid 흐름도 추가, 정합성 최종 동결) |

---

## 1. 개요 및 역할 분담 원칙

본 문서는 **Ros2Run** 순찰 로봇 서비스의 원격 관제 GUI(`ros2run_gui`)와 로봇 온보드 HMI 오디오(`ros2run_hmi`)의 상세 규격을 정의한다.

- **로봇 온보드 HMI (`ros2run_hmi`)**: 로봇 내장 모니터 스피커 하드웨어를 통해 현장의 보행자 및 작업자에게 음성 안내(사전 생성 오프라인 MP3)와 경고 사운드를 전담 출력한다.
- **로봇 온보드 HMI (`ros2run_hmi`)**: 로봇 내장 모니터 스피커 하드웨어를 통해 현장의 보행자 및 작업자에게 음성 안내(오프라인 전용 사전 생성 MP3 및 gTTS 합성 음성)와 경고 사운드를 전담 출력한다.
- **원격 관제 GUI (`ros2run_gui`)**: 관리자 PC 화면에서 로봇 상태 텔레메트리, 실시간 카메라 스트림, 지도 상 위치를 모니터링하며, **주행 중 분실물 감지 팝업 확인**, **소프트웨어 E-STOP 및 STANDBY 복귀 토글**, **임무 취소**, **10Hz 연속 스트리밍 수동 조작**, **RC 조종 모드 시 위치/사진 저장 기능**을 통제한다.

### 1.1 GUI 및 HMI 시스템 통신 구조 (Gateway Architecture)

```mermaid
graph LR
    subgraph REMOTE_PC ["원격 관제 PC"]
        GUI["ros2run_gui (PyQt5)<br>- 텔레메트리 및 카메라 모니터링<br>- 10Hz 연속 수동제어 (/gui/cmd_vel)<br>- 분실물 팝업 및 순찰 재개"]
    end

    subgraph LIMO_GATEWAY ["LIMO 게이트웨이 (ros2run_hmi)"]
        GW["gui_interface_manager<br>- /gui/* 서비스 수신<br>- FSM 이벤트 변환 및 안전 라우팅"]
    end

    subgraph CORE_SYSTEM ["LIMO 온보드 코어 서브시스템"]
        STATE["ros2run_state_manager<br>(전역 FSM 12대 상태)"]
        MISSION["ros2run_mission<br>(미션 매니저)"]
        PATROL["ros2run_patrol<br>(순찰/WP/분실물 제어)"]
        HMI["ros2run_hmi (sound_player)<br>(12종 오프라인 MP3 / gTTS 음성)"]
    end

    GUI -->|"무선 Wi-Fi (CycloneDDS)"| GW
    GW -->|"/emergency_stop<br>/reset_to_standby"| STATE
    GW -->|"/start_mission<br>/cancel_mission"| MISSION
    GW -->|"/resume_patrol"| PATROL
    STATE -->|"/robot_status"| HMI
    PATROL -->|"/patrol_status"| HMI
    PATROL -->|"/patrol_status"| GUI
    STATE -->|"/robot_status"| GUI
```

---

## 2. 원격 관제 GUI 화면 구성 및 레이아웃

### 2.1 전체 화면 UI 레이아웃 (Desktop PyQt5 GUI)

![자율 순찰 및 시설물 점검 / 분실물 탐색 관제 시스템](images/gui_main_window.png)

#### 주요 화면 영역별 UI 구성 요소

1. **Detection Camera (실시간 감지 영상)**:
   - 구독 토픽: `/yolo_image/compressed` (1순위 YOLO 디버그 영상) / `/camera/color/image_raw/compressed` (Fallback 원본 영상)
   - 실시간 객체(소화기, 쓰레기통, 자물쇠, 분실물) 바운딩 박스 및 ArUco 도킹 마커 시각 피드백 표출
2. **현장 기록 편의 버튼 (`btn_record_inspection_wp`)**:
   - `📍 현재 위치 경유점 기록 (Inspection WP)`: 조종 모드로 주행 중 편리하게 현 위치 좌표 및 사진을 `inspection_logs/waypoint_images/`에 캡처·기록하는 원터치 기능
3. **원격 조종 및 주행 (`Teleop`)**:
   - `원격 조종 모드 on/off`: GUI 수동 제어 모드 진입/해제 토글
   - 방향키(▲앞, ◀좌, ▶우, ▼뒤): 100ms(10Hz) 주기 연속 스트리밍 속도 명령(`/gui/cmd_vel`) 발행
4. **Mission_Status (임무 상태)**:
   - `임무 선택`: 순찰 모드 선택 (시설물 점검 및 분실물 탐색 등)
   - `임무 경로`: 순찰 궤적 선택 (AllTask, Corridor 등 6대 Trajectory)
   - `임무 진행률`: 전체 경유점 대비 주행 완료율 표출 (QProgressBar)
   - `상태 (LED)`: FSM 연동 상태 인디케이터 (회색: 대기, 녹색: 순찰 중, 주황: 조종기 수동 모드, 적색: 비상정지)
5. **Telemetry_Health (헬스케어 텔레메트리)**:
   - `배터리 잔량`: 배터리 전압(V) 기반 실시간 잔여 게이지 표출
   - `통신 상태`: CycloneDDS 통신 연결 상태 실시간 감시 (`통신 정상` / `통신 지연`)
6. **Control (핵심 제어 명령 패널)**:
   - `[Initial Pose 설정]`: 충전 스테이션 기준 AMCL 전역 초기 위치 설정 (`/gui/init_amcl_pose`)
   - `[임무 시작]`: 선택된 Trajectory 순찰 개시 (`/gui/start_mission`)
   - `[비상 정지 (E-STOP)]`: 토글형 소프트웨어 긴급 정지 (`/gui/emergency_stop` $\leftrightarrow$ `/gui/reset_to_standby`)
   - `[임무 취소]`: 진행 중인 미션 즉시 중단 및 시작점/대기 상태 복귀 (`/gui/cancel_mission`)
7. **System Logging (실시간 관제 로그)**:
   - `데이터 기록 : 기록 중 (정상)`: 로깅 활성화 상태 표시
   - 타임스탬프 기반 시스템 시작, FSM 상태 전환(`CHARGING`, `STANDBY` 등), 경로 로드(6개 궤적) 실시간 출력

---

## 3. 분실물 감지 팝업 다이얼로그 (Lost Item Dialog)

주행 중 `LostObjectFilter`(신뢰도 차등(wallet/phone 0.7), 바닥 ROI(상단 20% 배제 `min_y_ratio: 0.20`, ymax 기준), 최소 면적 900px, 10프레임 중 2회 확정)를 통해 분실물 객체가 확정되면, 로봇은 주행을 즉각 취소(`/cancel_navigation`, `/cmd_vel=0`)하고 고화질 현장 사진을 `lost_object/{class_name}_{timestamp}.jpg`로 자동 저장한 뒤 `PAUSED`/`WAIT_ADMIN` 상태로 전이한다. 관제 화면 중앙에는 모달 팝업 다이얼로그가 즉각 표출된다. LIMO 온보드 스크린(800x480) 해상도에서도 팝업이 화면을 벗어나지 않도록 레이아웃을 최적화하였다.

![분실물 감지 팝업 다이얼로그](images/gui_lost_object_dialog.png)

#### 3.1 팝업 다이얼로그 UI 구성 및 상호작용 명세

- **다이얼로그 특성**: `QDialog` 모달(Modal) 창 (`500 x 260` px), 관제 화면 정중앙 오버레이 표출.
- **제목 영역 (`lbl_lost_object_title`)**: `🔎 분실물이 감지되었습니다` (23px 볼드, `#1565C0`).
- **상세 안내 문구 (`lbl_lost_object_info`)**:

  ```text
  분실물 [{object_name}]이 감지되었습니다.

  현장 확인 후 순찰을 재개할 수 있습니다.
  ```

  - 검출된 객체 라벨(bag, wallet, phone 등)이 동적으로 삽입 표출됨.

- **재개 버튼 (`btn_lost_object_confirm`)**: `확인 완료 및 순찰 재개` (원터치 파란색 푸시버튼).
  - 클릭 핸들러: `handle_lost_object_confirmed()`
  - 다이얼로그 즉시 닫힘 $\rightarrow$ 게이트웨이 `/gui/resume_mission` $\rightarrow$ `/resume_patrol` 호출 $\rightarrow$ FSM `MISSION` 복귀 및 자율주행 속행.

#### 3.2 분실물 감지 및 순찰 재개 시퀀스 다이어그램

```mermaid
sequenceDiagram
    autonumber
    participant DET as LostObjectFilter<br>(Perception)
    participant PAT as PatrolManager<br>(Navigation)
    participant FSM as StateManager<br>(FSM Core)
    participant GUI as 관제 GUI<br>(ros2run_gui)
    participant HMI as HmiManager<br>(Speaker)

    DET->>PAT: 분실물 확정 통지 (바닥 ROI 및 10프레임 중 2회)
    PAT->>PAT: 주행 즉각 제동 (/cancel_navigation, /cmd_vel=0)
    PAT->>PAT: 고화질 원본 사진 로컬 자동 저장 (lost_object/)
    PAT->>FSM: PAUSED / WAIT_ADMIN 전이 통지
    PAT->>GUI: /patrol_status 발행 (이벤트 7: EVENT_LOST_OBJECT_DETECTED)
    PAT->>HMI: /patrol_status 통지
    HMI->>HMI: "순찰이 일시정지되었습니다" 음성 방송
    GUI->>GUI: 화면 중앙 모달 팝업 다이얼로그 표출 (스냅샷/정보)
    Note over GUI: 관리자 현장 확인 후 [확인 완료 및 순찰 재개] 클릭
    GUI->>PAT: /gui/resume_mission -> /resume_patrol 호출
    PAT->>FSM: RESUME_PATROL -> MISSION 복귀
    PAT->>PAT: 기존 목표 Waypoint로 자율주행 재개
    HMI->>HMI: "순찰을 재개합니다" 음성 방송
```

---

## 4. 제어 및 조작 기능 (Control Functions)

| 버튼 명칭          | GUI 호출 서비스 / 액션               | 게이트웨이 라우팅 대상                  |         전이 상태          | 설명                                                                                               |
| :----------------- | :----------------------------------- | :-------------------------------------- | :------------------------: | :------------------------------------------------------------------------------------------------- |
| **미션/순찰 시작** | `/gui/start_mission`                 | `/start_mission` (`MISSION_MGR`)        |    `MISSION` (`PATROL`)    | 지정된 순찰 궤적 (6대 Trajectory) 실행 개시                                                        |
| **임무 취소**      | `/gui/cancel_mission`                | `/cancel_mission` (`MISSION_MGR`)       | `RETURN_START` / `STANDBY` | 진행 중인 미션/순찰 즉시 취소 및 정지                                                              |
| **충전소 복귀**    | `/gui/start_mission` (type: DOCKING) | `/start_mission` (`MISSION_MGR`)        |       `RETURN_HOME`        | 즉시 현재 임무 중단 후 충전소 이동 및 도킹                                                         |
| **긴급 비상정지**  | `/gui/emergency_stop`                | `/emergency_stop` (`STATE_MGR`)         |      `EMERGENCY_STOP`      | 소프트웨어 E-STOP(미션 취소, `/cmd_vel` 0 연속 5회 차단), 버튼 토글                                |
| **비상정지 해제**  | `/gui/reset_to_standby`              | `/reset_to_standby` (`STATE_MGR`)       |         `STANDBY`          | E-STOP 해제 후 STANDBY 상태 복귀 (초록색 버튼 토글 상태에서 호출)                                  |
| **수동 조작**      | `/gui/set_remote_control`            | `/dispatch_event` (`ADMIN_REMOTE`)      |      `REMOTE_CONTROL`      | 10Hz 속도 스트리밍 방향키 조작 (`/gui/cmd_vel`, 물리 조종기 개입 시 잠금 및 오렌지 LED)            |
| **위치/사진 저장** | GUI 내부 핸들러 / 로컬 저장          | `inspection_logs/waypoint_images/` 저장 |        현 상태 유지        | 조종기로 리모를 조종하여 리모 내부에 위치값 및 카메라 스냅샷을 편리하게 획득·저장 (버튼 구현 완료) |

> [!IMPORTANT]
> **E-STOP 버튼 토글 및 STANDBY 복귀 메커니즘**:
>
> - 평상시: 빨간색 `긴급 비상정지(E-STOP)` 버튼 표출. 클릭 시 `/gui/emergency_stop` 호출 $\rightarrow$ 하위 미션 취소 및 속도 0 연속 5회 발행으로 소프트웨어 정지 집행.
> - E-STOP 체결 후: 버튼 스타일이 초록색 `비상정지 해제 (STANDBY 복귀)`로 자동 전환. 클릭 시 `/gui/reset_to_standby` $\rightarrow$ `/reset_to_standby` 호출로 FSM을 `STANDBY`로 안전 복귀.

> [!IMPORTANT]
> **방향키 10Hz 연속 스트리밍 제어 (`cmd_timer`)**:
> GUI 방향키를 누르고 있는 동안 단발 발행이 아닌 100ms(10 Hz) 타이머 기반으로 `/cmd_vel_teleop`을 연속 발행하여 네트워크 세이프티 워치독(0.5초 타임아웃) 오작동을 차단한다. 키 릴리스 시 즉각 정지 명령(0)을 1회 발행한다.

> [!IMPORTANT]
> **LIMO 물리 조종기 스위치 개입 시 GUI 보호 동작**:
> 로봇 하드웨어 조종기 스위치 ON(`control_mode == 3`) 감지 시, GUI는 버튼 텍스트를 `"원격 조종 모드 (하드웨어 조종기)"`로 변경하고 상태 LED를 오렌지(`#ff8c00`)로 전환하며, GUI 방향키 버튼 입력을 즉시 비활성화(`set_directional_buttons_enabled(False)`)하여 무선 명령 경합을 원천 차단한다. 조종기 스위치 OFF 시 이전 상태로 안전하게 복귀한다.

---

## 5. HMI 음성 및 사운드 안내 설계 (로봇 온보드 스피커)

LIMO 로봇 온보드 환경에 HDMI/DP 모니터 스피커를 기본 출력 싱크(`pactl` / `asound.conf`)로 자동 고정하고, 런타임 지연 및 네트워크 의존성을 제거하기 위해 **오프라인 사전 생성 캐시 MP3(12종)**와 **동적 상황별 gTTS 실시간 합성**의 하이브리드 오디오 파이프라인을 구축하였다.

### 5.1 HMI 오디오 파이프라인 구조

```mermaid
graph TD
    EVENT_IN["이벤트 수신<br>(RobotStatus, PatrolStatus, 도킹 상태, HMI 직접명령)"] --> HMI_MGR["HmiManager 노드<br>- 전역 상태 및 사유 분석<br>- 음성 멘트 및 효과음 결정"]
    HMI_MGR -->|"/audio/command (AudioCommand)"| SOUND_PLAYER["SoundPlayer 노드 (TTS 전담)"]
    SOUND_PLAYER --> CHECK{"AUDIO_TEXT_MAP<br>12종 오프라인 캐시 여부"}

    CHECK -->|"일치 (네트워크 무관 오프라인)"| OFFLINE_PLAY["로컬 사전 생성 MP3 재생<br>(ros2run_hmi/sounds/*.mp3)<br>- mpg123 즉각 재생"]
    CHECK -->|"불일치 (동적 경로/상태 멘트)"| GTTS_SYNTH["gTTS 실시간 합성<br>- 임시 MP3 생성 후 재생"]

    OFFLINE_PLAY --> SPK["LIMO 모니터 스피커 방송<br>(HDMI / DP 오디오 싱크 고정)"]
    GTTS_SYNTH --> SPK
```

### 5.2 소스 코드 구현 음성 매핑 규격

실제 소스 코드([`sound_player.py`](file:///home/changmin/ros2run_main_project_02/src/ros2run_hmi/ros2run_hmi/sound_player.py#L136-L149) 및 [`hmi_manager.py`](file:///home/changmin/ros2run_main_project_02/src/ros2run_hmi/ros2run_hmi/hmi_manager.py))에 구현된 음성 출력 목록은 다음과 같다.

| 이벤트 / 상황        | 실제 출력 음성 멘트                                                                                           | 재생 방식 (오프라인 MP3 / gTTS)             |  효과음 (SFX)   | 소스 트리거 조건 및 코드 위치                                    |
| :------------------- | :------------------------------------------------------------------------------------------------------------ | :------------------------------------------ | :-------------: | :--------------------------------------------------------------- |
| **통신 이상**        | _"네트워크 연결이 유실되었습니다."_                                                                           | **오프라인 MP3** (`network_lost.mp3`)       |   단속 경고음   | Wi-Fi 단절 판정 시 (`hmi_manager.py:413`)                        |
| **시작점 복귀**      | _"시작 지점으로 복귀합니다."_                                                                                 | **오프라인 MP3** (`return_start.mp3`)       |        -        | FSM `RETURN_START` 전이 시 (`hmi_manager.py:346`)                |
| **순찰 취소**        | _"순찰이 취소되었습니다."_                                                                                    | **오프라인 MP3** (`patrol_cancel.mp3`)      |   일시정지음    | 관리자 임무 취소 (`hmi_manager.py:173`)                          |
| **조종기 모드 시작** | _"조종기 모드를 시작합니다."_                                                                                 | **오프라인 MP3** (`rc_mode_start.mp3`)      |        -        | 물리 조종기 스위치 개입 감지 시 (`hmi_manager.py:313`)           |
| **조종기 모드 종료** | _"조종기 모드를 종료합니다."_                                                                                 | **오프라인 MP3** (`rc_mode_end.mp3`)        |        -        | 물리 조종기 스위치 OFF 시 (`hmi_manager.py:326`)                 |
| **원격 제어 시작**   | _"원격 제어 모드가 시작되었습니다."_                                                                          | **오프라인 MP3** (`remote_start.mp3`)       |        -        | GUI 수동 조작 진입 시 (`hmi_manager.py:315`)                     |
| **원격 제어 종료**   | _"원격 제어가 종료되었습니다."_                                                                               | **오프라인 MP3** (`remote_end.mp3`)         |        -        | GUI 수동 조작 해제 시 (`hmi_manager.py:328`)                     |
| **주행 실패 고착**   | _"주행에 실패했습니다. 관리자 제어를 요청합니다."_                                                            | **오프라인 MP3** (`nav_failed.mp3`)         | 경고 알림음 2회 | 네비게이션 실패 및 경로 고착 (`hmi_manager.py:149`)              |
| **점검 구역 도착**   | _"점검 경유지에 도착했습니다."_                                                                               | **오프라인 MP3** (`inspection_arrival.mp3`) |        -        | 점검 경유지 도착 시 (`sound_player.py:145`)                      |
| **점검 시작**        | _"시설물 점검을 시작합니다."_                                                                                 | **오프라인 MP3** (`inspection_start.mp3`)   |        -        | 시설물 점검 태스크 개시 시 (`sound_player.py:146`)               |
| **점검 완료(정상)**  | _"시설물 점검이 완료되었습니다."_                                                                             | **오프라인 MP3** (`inspection_success.mp3`) |        -        | 점검 정상 완료 시 (`sound_player.py:147`)                        |
| **점검 이상 감지**   | _"시설물 이상이 감지되었습니다."_                                                                             | **오프라인 MP3** (`inspection_warning.mp3`) |        -        | 시설물 이상 감지 시 (`sound_player.py:148`)                      |
| **순찰 대기**        | _"순찰 대기 상태입니다."_                                                                                     | gTTS 실시간 합성                            |   대기 비프음   | FSM `STANDBY` 진입 시 (`hmi_manager.py:188`)                     |
| **순찰 시작**        | _"{route_info} 순찰을 시작합니다."_                                                                           | gTTS 실시간 합성                            |   출발 차임벨   | 순찰 개시 시 (`hmi_manager.py:210`)                              |
| **순찰 일시정지**    | _"순찰이 일시정지되었습니다."_                                                                                | gTTS 실시간 합성                            |   일시정지음    | 주행 일시정지 (분실물 감지 등) 시 (`hmi_manager.py:233`)         |
| **순찰 재개**        | _"순찰을 재개합니다."_                                                                                        | gTTS 실시간 합성                            |   재개 비프음   | 일시정지 후 주행 재개 시 (`hmi_manager.py:199`)                  |
| **순찰 완수**        | _"모든 순찰 구역 탐색을 완수하였습니다."_                                                                     | gTTS 실시간 합성                            |   완주 팡파르   | 순찰 완료 시 (`hmi_manager.py:243`)                              |
| **순찰 이상 발생**   | _"경고! 순찰 중 이상 상태가 발생했습니다."_                                                                   | gTTS 실시간 합성                            | 경고 알림음 2회 | 순찰 실패 발생 시 (`hmi_manager.py:262`)                         |
| **관리자 제어 대기** | _"관리자 제어를 요청합니다."_                                                                                 | gTTS 실시간 합성                            | 경고 알림음 1회 | 관리자 제어 대기 진입 시 (`hmi_manager.py:155`)                  |
| **배터리 부족 경고** | _"배터리가 부족합니다. 충전이 필요합니다."_                                                                   | gTTS 실시간 합성                            | 경고 알림음 1회 | 저전압 감지 시 (`hmi_manager.py:286`)                            |
| **배터리 부족 귀환** | _"배터리가 부족하여 순찰을 취소하고 충전 지점으로 이동합니다."_ (일반 복귀 시: _"충전 지점으로 이동합니다."_) | gTTS 실시간 합성                            |        -        | 저전압 귀환 전이 시 (`hmi_manager.py:354`)                       |
| **도킹 대기 도착**   | _"도킹 대기 지점에 도착했습니다. 도킹을 시작합니다."_                                                         | gTTS 실시간 합성                            |        -        | 충전소 대기점 도착 및 마커 탐색 개시 시 (`hmi_manager.py:380`)   |
| **도킹 완수**        | _"도킹이 완료되었습니다. 충전을 시작합니다."_                                                                 | gTTS 실시간 합성                            |        -        | 접점 밀착 체결 및 `CHARGING` 상태 진입 시 (`hmi_manager.py:385`) |
| **비상 정지 작동**   | _"비상 정지가 작동되었습니다. 모든 임무가 취소됩니다."_                                                       | gTTS 실시간 합성                            |  고주파 사이렌  | E-STOP 체결 시 (`hmi_manager.py:334`)                            |
| **비상 정지 해제**   | _"비상 정지가 해제되었습니다. 대기 모드로 전환합니다."_                                                       | gTTS 실시간 합성                            |   해제 확인음   | E-STOP 해제 시 (`hmi_manager.py:341`)                            |
| **통신 정상 복구**   | _"네트워크 연결이 정상 복구되었습니다."_                                                                      | gTTS 실시간 합성                            |   복구 확인음   | Wi-Fi 통신 복구 명령 수신 시 (`hmi_manager.py:419`)              |

---

## 6. 개정 이력

|    일자    | 버전 | 변경 내용                                                                                                                                                                                                                                                                                                                           | 작성자  |
| :--------: | :--: | :---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | :-----: |
| 2026-09-03 | v0.1 | 문서 틀 생성                                                                                                                                                                                                                                                                                                                        | Ros2Run |
| 2026-09-06 | v1.0 | GUI/HMI 설계서 v1.0 확정: HMI(로봇 자체 스피커 음성) vs GUI(원격 PC 화면) 분담 원칙 확립, 관제 화면 레이아웃 와이어프레임, 주행 중 분실물 감지 팝업 다이얼로그 설계, 9대 음성/효과음 매핑 테이블 명세                                                                                                                               | Ros2Run |
| 2026-09-08 | v1.1 | 09/08 개발사항 반영: 관제 카메라 토픽 `/camera/color/image_raw/compressed` 연동, `/mission_status` 및 미션 제어 서비스(`/start_mission`, `/cancel_mission`) 연동, 배터리 전압(V) 표출 및 RC 조종기 상태 반영                                                                                                                        | Ros2Run |
| 2026-09-09 | v1.2 | 09/09 실차 머지 반영: 물리 조종기 개입 시 GUI 오렌지 LED 점등 및 방향키 잠금 방어 로직 명세화, LIMO 온보드 gTTS 설치 및 모니터 기본스피커 연동 반영                                                                                                                                                                                 | Ros2Run |
| 2026-09-10 | v1.3 | 09/10 실차 머지 및 일일보고 반영: GUI E-STOP 토글 및 STANDBY 복귀, 임무 취소 버튼, 10Hz 연속 속도 스트리밍, RC mode 3 연동, 모니터 스피커 기본 출력 스크립트 및 10대 오프라인 사전생성 MP3 매핑 반영                                                                                                                                | Ros2Run |
| 2026-09-11 | v1.4 | 09/11 실차 개발 반영: 기본 순찰 경로(Route: Corridor) 와이어프레임 최신화, 경유점 위치 및 사진 취득 편의 기능 버튼(개발 중/부분완료) 명세 추가                                                                                                                                                                                      | Ros2Run |
| 2026-09-14 | v1.5 | 09/14 실차 개발 반영: 조종기로 LIMO를 조종하여 위치사진 및 위치값을 저장하는 편의 버튼 추가 완료(`532cefc`), 상태 동기화 및 팝업 버그 수정(`b121fa3`), 분실물 탐지 시 주행 정지 및 확인/재개 연동 진행                                                                                                                              | Ros2Run |
| 2026-09-15 | v1.6 | 09/15 실차 기능 구현 반영: LIMO 온보드 스크린(800x480) 맞춤 팝업 크기/폰트 최적화, 카메라 화면 좌우 여백 최소화 레이아웃 적용, 분실물 감지-정지-팝업-재개 파이프라인 완결, 시설물 점검 4대 전용 MP3 추가                                                                                                                            | Ros2Run |
| 2026-09-16 | v1.7 | 09/16 실차 머지 반영: 조종기 위치/사진저장 기능 버튼 명세 완료, 분실물 사진 로컬저장 및 /resume_patrol 재개 연동, 43 WP/6 Traj 와이어프레임 및 자물쇠 점검 음성 조건 최신화                                                                                                                                                         | Ros2Run |
| 2026-09-17 | v1.8 | 09/17 실차 머지 반영: LostObjectFilter 완화 파라미터(신뢰도 0.7, min_y_ratio 0.20, window 10) 및 팝업 파이프라인 동기화(3.0)                                                                                                                                                                                                        | Ros2Run |
| 2026-09-18 | v1.9 | 09/18 프로젝트 최종 시연 및 완료 반영: 관제 GUI 연동 및 온보드 HMI 전 태스크 검증 완료, 정합성 최종 동결                                                                                                                                                                                                                            | Ros2Run |
| 2026-09-18 | v2.0 | 09/18 최종 검증 반영: 2.1절 메인 GUI 및 3절 분실물 팝업 와이어프레임을 실제 구동 스크린샷(`gui_main_window.png`, `gui_lost_object_dialog.png`) 및 상세 UI 컴포넌트 명세로 전면 교체, 소스 미구현 가상 음성(분실물 발견 멘트 등) 전면 삭제 및 실 소스코드 기반 5.2절 음성 목록 전수 동기화, 게이트웨이 및 시퀀스 Mermaid 흐름도 추가 | Ros2Run |
