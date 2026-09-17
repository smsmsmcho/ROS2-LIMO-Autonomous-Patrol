# LIMO 로봇 시스템: 시설물 점검 및 분실물 탐색 순찰 로봇 서비스

---

## 1. 프로젝트 소개

- **프로젝트명**: LIMO 기반 시설물 점검 및 분실물 탐색 순찰 로봇 서비스
- **서비스 개요**: LIMO PRO 자율주행 로봇을 활용하여 실내(강의실 및 복도) 환경을 순찰하며, 비전 AI를 통한 주요 시설물(소화기, 쓰레기통, 자물쇠) 점검 및  분실물(가방, 지갑, 스마트폰) 실시간 탐색, 원격 관제 GUI 연동, 충전 스테이션 자동 복귀 및 정밀 도킹을 완결하는 통합 순찰 로봇 서비스.
---

## 2. 프로젝트 목적

- **개발 목적**:
  - 프로젝트 예시 시나리오 중에서 실제로 구현 가능한 시나리오를 정하고, 그 안에서 이번에 학습한 카메라 영상처리, YOLO 객체 인식, TensorRT, HMI/GUI 등의 기술을 하나의 로봇 서비스로 직접 연결해 보는 것​을 목표.
- **핵심 인공지능 비전 파이프라인**:
  - **YOLO11n 실시간 객체 인식**: 시설물(소화기, 쓰레기통, 자물쇠) 및 분실물(가방, 지갑, 스마트폰) 실시간 BBox 검출.
  - **TensorFlow / Keras 기반 자물쇠 상태 판단**: YOLO로 1차 검출된 자물쇠 영역(224x224 RGB)을 크롭하여, 텐서플로우(TensorFlow/Keras)로 별도 학습시킨 경량 딥러닝 모델(`lock_classifier_limo_3112.keras`)을 통해 자물쇠의 **'잠김(locks_CLOSED, 정상)'** 및 **'열림(locks_OPEN, 이상/보안위협)'** 상태를 2차 정밀 분류.

---

## 3. 서비스 시나리오

1. **시스템 부팅 및 초기화**:
   - 로봇 전원 인가 시 `pm2 tmux` 세션 기반으로 `ros2run_bringup`이 백그라운드에서 자동 기동.
   - 충전 스테이션 고정 시작 위치에서 사전 정의된 초기 포즈(`x: -2.709, y: 10.789, yaw: -1.583`)를 AMCL에 자동 인가하여 위치 추정을 수렴시키고 `STANDBY` 상태 대기.
2. **자율 순찰 주행**:
   - 원격 관제 GUI 또는 미션 매니저 명령에 따라 순찰 궤적(43개 Waypoint 풀 중 6개 Trajectory) 선택 및 순찰 개시.
   - 로봇 온보드 스피커를 통해 출발 음성 안내 방송 출력.
3. **경유점 시설물 점검 (YOLO 검출 + TensorFlow 자물쇠 개폐 판단)**:
   - 지정된 점검 경유점 도착 시 정지 및 음성 안내 출력.
   - 시설물(소화기, 쓰레기통, 자물쇠)을 감지하고 중심 정렬 P제어($\pm 45^\circ$) 수행.
   - 소화기/쓰레기통 상태 확인 및 YOLO로 1차 검출된 자물쇠 영역에 대해 **TensorFlow/Keras 기반 2차 분류 모델을 적용하여 자물쇠의 '열림(locks_OPEN, 이상)'과 '잠김(locks_CLOSED, 정상)' 상태를 8초간 관측·판정** 후 현장 스냅샷 저장.
4. **주행 중 분실물 탐색 및 확인 재개**:
   - 순찰 주행 중 분실물(가방, 지갑, 휴대폰) 감지 시 `LostObjectFilter`(신뢰도, ROI, 면적, 윈도우) 검증 수행.
   - 분실물 확정 시 즉시 주행 정지(`/cmd_vel=0`), 현장 사진 자동 저장(`lost_object/`), 로봇 스피커 경고 방송, 관제 GUI 팝업 다이얼로그 표출.
   - 관리자가 관제 GUI에서 [확인 / 주행 재개] 클릭 시 순찰 주행 속행.
5. **통신 단절 Fail-Safe 대응**:
   - 주행 중 Wi-Fi 단절 시 온보드 독립적으로 순찰 임무를 중단 없이 지속 완주.
   - 물리 RC 조종기(2.4GHz RF) 개입 시 비상정지 없이 수동 조종 유지, 관제 GUI 원격 조작 시에는 0.5초 타임아웃 즉시 안전 정지.
6. **충전소 복귀 및 정밀 도킹**:
   - 순찰 완료 또는 배터리 저하 시 충전소 대기점으로 자율 이동.
   - ArUco 마커 시각 서보잉 및 화각 이탈 단자 밀착 직행(`CONTACT_PUSH`)으로 오차 $\pm 1.5\text{cm}$ 이내 정밀 도킹 후 자동 충전 진입.

---

## 4. 팀원 및 역할

|    이름    |          역할          | 주요 담당 업무 (Responsibilities)                                                                                                                                                        |
| :--------: | :--------------------: | :--------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **박창민** | **프로젝트 리더 (PL)** | 프로젝트 일정 총괄, 요구사항 관리, 미션 매니저(`ros2run_mission`), FSM 상태 머신(`ros2run_state_manager`), ArUco 정밀 도킹(`ros2run_docking`), GUI/HMI 연동, 안전 감시(`ros2run_safety`) |
| **조성민** |    **Vision / AI**     | 온보드 비전 파이프라인(`ros2run_perception`), YOLO11n 객체 검출 모델 학습, TensorFlow/Keras 자물쇠 열림/잠김 2차 분류기 구현, `LostObjectFilter`, 비전 정렬 P제어기 연동                 |
| **한예훈** |     **Navigation**     | 2D SLAM 지도 작성 및 GIMP 정제, AMCL Localization 및 CycloneDDS 튜닝, Nav2 DWB Local Planner 주행 최적화, 43개 Waypoint 및 6대 Trajectory 구축                                           |
| **박준영** |   **System / Test**    | LIMO PRO 하드웨어 통합 브링업(`ros2run_bringup`), `pm2 tmux` 부팅 자동 실행 구성, 14대 필수 시험(T-001~T-014) 수행 및 분석 보고서 작성, 시연 영상 촬영 및 발표 자료 제작                 |

---

## 5. 하드웨어 구성

| 구분                | 장치 및 모델명                | 주요 사양 및 인터페이스                                           |
| :------------------ | :---------------------------- | :---------------------------------------------------------------- |
| **로봇 베이스**     | AgileX LIMO PRO               | 4륜 스키드 조향 (휠베이스 0.20m, 트레드 0.14m), CAN 통신 제어     |
| **온보드 메인보드** | NVIDIA Jetson Orin Nano (8GB) | 15W MAXN 모드, Ubuntu 22.04 LTS, CUDA / TensorRT 지원             |
| **2D LiDAR**        | YDLidar X4Pro                 | 360도 레이저 스캔 (반경 0.12~10.0m), 10Hz 스캔 레이트, USB Serial |
| **RGB-D 카메라**    | Orbbec DaBai Depth Camera     | RGB 640x480 @ 30fps, 깊이 영상 지원, USB 3.0                      |
| **내장 센서**       | Onboard 6-DOF IMU & 엔코더    | 가속도/자이로 및 휠 마그네틱 엔코더 오도메트리                    |
| **오디오 출력**     | 온보드 모니터 스피커          | 3.5mm 오디오 잭 / HDMI 기본 싱크, 사전 생성 MP3 음성 송출         |
| **수동 조종기**     | FlySky FS-i6X 물리 조종기     | 2.4GHz RF 무선 수신기 (LIMO 제어 모드 3 연동)                     |
| **충전 인프라**     | 접점식 자동 충전 스테이션     | 스프링 접점 충전 단자, ArUco 마커 (ID: 16, 8.0cm x 8.0cm)         |

---

## 6. 소프트웨어 구성

| 소프트웨어 구분      | 적용 버전 및 프레임워크                   | 비고 및 주요 역할                                           |
| :------------------- | :---------------------------------------- | :---------------------------------------------------------- |
| **Operating System** | Ubuntu 22.04 LTS (Jammy Jellyfish)        | Jetson Orin Nano 온보드 OS 및 개발 PC OS                    |
| **Robot Middleware** | ROS 2 Humble Hawksbill                    | 패키지 빌드, 노드 간 통신, 액션/서비스 파이프라인           |
| **DDS Middleware**   | Eclipse CycloneDDS (`rmw_cyclonedds_cpp`) | 장거리 복도 통신 패킷 유실 방어 및 네트워크 재연결 튜닝     |
| **Navigation Stack** | Nav2 (Navigation 2)                       | NavFn Global Planner, DWB Local Controller, AMCL, Costmap   |
| **Vision & AI**      | PyTorch 2.x, Ultralytics YOLO11n          | 다중 객체 실시간 검출                                       |
| **Deep Learning**    | TensorFlow 2.x / Keras                    | 자물쇠 열림/잠김 2차 심층 분류 (`.keras`)                   |
| **Image Processing** | OpenCV 4.5.4                              | ArUco 마커 `solvePnP` 포즈 추정, 이미지 전처리 및 BBox Crop |
| **Control GUI**      | Python 3.10, PyQt5                        | 원격 관제 대시보드, 카메라 스트리밍, 분실물 팝업 표출       |
| **Process Manager**  | `pm2`, `tmux`                             | 시스템 부팅 시 백그라운드 무중단 자동 브링업                |

---

## 7. 시스템 아키텍처

```mermaid
graph TD
    subgraph REMOTE_CONTROL["원격 관제 시스템"]
        GUI["원격 관제 GUI (ros2run_gui)<br>PyQt5 기반 대시보드"]
        RC["물리 RC 조종기 (FS-i6X)<br>2.4GHz RF 무선 수신기"]
    end

    subgraph ONBOARD_JETSON["LIMO 온보드 컴퓨팅 (NVIDIA Jetson Orin Nano)"]
        subgraph MIDDLEWARE["통신 미들웨어"]
            DDS["CycloneDDS (RMW)"]
        end

        subgraph MISSION_LAYER["미션 및 의사결정 계층"]
            STATE["FSM 상태 관리자 (ros2run_state_manager)<br>12대 결정론적 FSM 엔진"]
            MISSION["미션 매니저 (ros2run_mission)<br>미션 라이프사이클 총괄"]
            PATROL["순찰 매니저 (ros2run_patrol)<br>43 WP / 6 Trajectory 순회"]
            SAFETY["안전 감시자 (ros2run_safety)<br>Gateway Ping 감시 & Fail-Safe"]
        end

        subgraph NAVIGATION_LAYER["주행 및 제어 계층"]
            NAV2["자율주행 서브시스템 (ros2run_navigation)<br>AMCL + NavFn + DWB (BaseObstacle 0.5)"]
            DOCK["정밀 도킹 서브시스템 (ros2run_docking)<br>ArUco solvePnP + P제어 (±1.5cm)"]
            SMOOTHER["속도 스무더 (velocity_smoother)<br>max_accel 0.05 m/s²"]
        end

        subgraph PERCEPTION_LAYER["인지 계층"]
            YOLO["YOLO11n 검출기 (ros2run_perception)<br>소화기 / 쓰레기통 / 자물쇠 / 분실물"]
            KERAS["Keras 2차 분류기<br>자물쇠 열림/잠김 8초 판정"]
            FILTER["LostObjectFilter<br>ROI 0.20, window 10, ymax 기준"]
        end

        subgraph HMI_LAYER["HMI 계층"]
            HMI["온보드 사운드 (ros2run_hmi)<br>하드웨어 스피커 전담 음성 안내"]
        end
    end

    subgraph HARDWARE["LIMO PRO 하드웨어"]
        BASE["LIMO 모터 드라이버 (limo_base)"]
        LIDAR["YDLidar 2D LiDAR"]
        CAM["Orbbec DaBai 카메라"]
        IMU["Onboard IMU"]
        SPK["하드웨어 스피커"]
    end

    GUI <-->|무선 Wi-Fi| DDS
    RC -->|2.4GHz RF| BASE
    DDS <--> MISSION_LAYER
    MISSION_LAYER <--> NAVIGATION_LAYER
    PERCEPTION_LAYER -->|검출/필터 정보| PATROL
    NAVIGATION_LAYER -->|/cmd_vel| BASE
    LIDAR --> NAV2
    CAM --> PERCEPTION_LAYER
    CAM --> DOCK
    IMU --> NAV2
    HMI --> SPK
```

---

## 8. ROS 2 패키지 구조

```
src/
├── ros2run_bringup/          # 시스템 전체 및 하드웨어 통합 실행 (launch), 중복 실행 방어
├── ros2run_state_manager/    # 12대 상태 FSM 엔진 (robot_state_manager_node)
├── ros2run_mission/          # 상위 미션(PATROL, DOCKING, RETURN_START) 라이프사이클 관리
├── ros2run_patrol/           # 경유점 순회 스케줄러, LostObjectFilter, 시설물 점검 위임
├── ros2run_navigation/       # Nav2 파라미터(DWB, Costmap, AMCL) 및 SLAM 지도 관리
├── ros2run_perception/       # YOLO11n 객체 검출 및 TensorFlow/Keras 자물쇠 2차 분류
├── ros2run_docking/          # ArUco 마커 solvePnP 상대 포즈 추정 및 정밀 시각 도킹
├── ros2run_safety/           # Gateway Ping 감시 및 Wi-Fi Fail-Safe 분기
├── ros2run_hmi/              # 온보드 모니터 스피커 TTS 및 오프라인 MP3 음원 출력
├── ros2run_gui/              # PyQt5 기반 원격 관제 대시보드 및 분실물 모달 팝업
└── ros2run_interfaces/       # 전용 메시지(msg), 서비스(srv), 액션(action) 정의
```

---

## 9. Topic / Service / Action

### 1) 주요 Topics

| 토픽 명                              | 메시지 타입                                 | 단방향 관계                                    | 설명                            |
| :----------------------------------- | :------------------------------------------ | :--------------------------------------------- | :------------------------------ |
| `/cmd_vel`                           | `geometry_msgs/msg/Twist`                   | Nav2 / Docking / GUI $\rightarrow$ `limo_base` | 모터 구동 속도 제어 명령        |
| `/odom`                              | `nav_msgs/msg/Odometry`                     | `limo_base` $\rightarrow$ Nav2, EKF            | 휠 엔코더 오도메트리 데이터     |
| `/scan`                              | `sensor_msgs/msg/LaserScan`                 | `ydlidar_ros2_driver` $\rightarrow$ Nav2       | 2D LiDAR 360도 스캔 데이터      |
| `/camera/color/image_raw/compressed` | `sensor_msgs/msg/CompressedImage`           | 카메라 $\rightarrow$ Perception, GUI           | 압축 컬러 영상 스트림           |
| `/robot_state`                       | `std_msgs/msg/String`                       | `robot_state_manager` $\rightarrow$ 전 패키지  | 현재 12대 FSM 상태 브로드캐스트 |
| `/mission_status`                    | `ros2run_interfaces/msg/MissionStatus`      | `mission_manager` $\rightarrow$ GUI, Patrol    | 미션 진행 상태 및 모드 통지     |
| `/patrol_status`                     | `ros2run_interfaces/msg/PatrolStatus`       | `patrol_manager` $\rightarrow$ GUI, State      | 현재 순찰 경유점 및 이벤트 통지 |
| `/audio_cmd`                         | `std_msgs/msg/String`                       | Patrol / State $\rightarrow$ `hmi_audio_node`  | MP3 음원 재생 명령              |
| `/yolo/detections`                   | `ros2run_interfaces/msg/YoloDetectionArray` | `yolo_detection_node` $\rightarrow$ Patrol     | 검출 BBox, 클래스, 신뢰도 배열  |
| `/limo_status`                       | `limo_msgs/msg/LimoStatus`                  | `limo_base` $\rightarrow$ State, GUI           | 배터리 전압 및 물리 조종기 모드 |

### 2) 주요 Services

| 서비스 명                | 서비스 타입                                  | 클라이언트 $\rightarrow$ 서버                     | 설명                              |
| :----------------------- | :------------------------------------------- | :------------------------------------------------ | :-------------------------------- |
| `/start_mission`         | `ros2run_interfaces/srv/StartMission`        | GUI $\rightarrow$ `mission_manager`               | 특정 순찰 궤적(Trajectory) 시작   |
| `/cancel_mission`        | `std_srvs/srv/Trigger`                       | GUI $\rightarrow$ `mission_manager`               | 현재 진행 중인 미션 취소          |
| `/resume_patrol`         | `std_srvs/srv/Trigger`                       | GUI $\rightarrow$ `patrol_manager`                | 분실물 감지 일시정지 후 순찰 재개 |
| `/execute_waypoint_task` | `ros2run_interfaces/srv/ExecuteWaypointTask` | `patrol_manager` $\rightarrow$ `patrol_task_node` | 경유점 도착 후 시설물 점검 위임   |
| `/dispatch_event`        | `ros2run_interfaces/srv/DispatchEvent`       | 전 노드 $\rightarrow$ `robot_state_manager`       | FSM 상태 전이 이벤트 발행         |
| `/gui/reset_to_standby`  | `std_srvs/srv/Trigger`                       | GUI $\rightarrow$ `robot_state_manager`           | E-STOP 해제 후 STANDBY 안전 복귀  |

### 3) 주요 Actions

| 액션 명             | 액션 타입                                 | 액션 클라이언트 $\rightarrow$ 서버                   | 설명                           |
| :------------------ | :---------------------------------------- | :--------------------------------------------------- | :----------------------------- |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose`         | `patrol_manager` $\rightarrow$ Nav2 BT Navigator     | 목표 경유점 자율주행 명령      |
| `/dock_to_station`  | `ros2run_interfaces/action/DockToStation` | `mission_manager` $\rightarrow$ `docking_controller` | ArUco 마커 기반 정밀 도킹 수행 |

---

## 10. 설치 방법

### 1) 시스템 패키지 의존성 설치

```bash
sudo apt update && sudo apt install -y \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-robot-localization \
  ros-humble-rmw-cyclonedds-cpp \
  tmux \
  python3-pip
```

### 2) Python 라이브러리 설치

```bash
pip install ultralytics tensorflow opencv-python pyqt5 gtts
```

### 3) DDS 환경 변수 설정 (`~/.bashrc`)

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/changmin/ros2run_main_project_02/src/ros2run_bringup/config/cyclonedds.xml
```

---

## 11. Build 방법

```bash
cd ~/ros2run_main_project_02
colcon build --symlink-install
source install/setup.bash
```

---

## 12. 실행 방법

### 1) LIMO 온보드 전체 시스템 수동 실행 (하드웨어 포함)

```bash
ros2 launch ros2run_bringup bringup.launch.py use_hardware:=true
```

### 2) 원격 관제 PC GUI 실행

```bash
ros2 run ros2run_gui control_gui_node
```

### 3) 개별 서브시스템 실행 (필요 시)

```bash
# 하드웨어 드라이버 단독 기동
ros2 launch ros2run_bringup limo_hardware.launch.py

# Nav2 자율주행 단독 기동
ros2 launch ros2run_navigation navigation.launch.py

# 인지(YOLO + Keras) 노드 단독 기동
ros2 launch ros2run_perception perception.launch.py
```

---

## 13. 자동 실행 방법

LIMO 온보드 PC 부팅 시 `pm2`와 `tmux`를 통해 `ros2run_bringup`이 백그라운드 세션에서 자동 기동되도록 구성되어 있습니다.

```bash
# 1) 현재 자동 실행 프로세스 상태 확인
pm2 status

# 2) 백그라운드 tmux 세션 접속 (로그 및 출력 확인)
tmux attach-session -t ros2run

# 3) tmux 세션에서 빠져나오기 (백그라운드 유지)
Ctrl + B 누른 후 D

# 4) 자동 실행 프로세스 재시작 및 중지
pm2 restart ros2run_bringup
pm2 stop ros2run_bringup
```

---

## 14. 지도

- **지도 파일**: `src/ros2run_navigation/maps/mod_project_map.pgm`, `mod_project_map.yaml`
- **GIMP 편집 내역**:
  - 라이다 투과성 유리벽 및 외곽 노이즈를 흑색(장애물) 또는 백색(자유 영역)으로 정제.
  - 협소 통로 및 코너 부근의 벽면 경계선 마진을 보정하여 Keep-out Zone(주행금지구역) 설정.
  - 복도 양 끝 지점까지 Global Path가 단절 없이 생성되도록 경로 통과 영역 확보 완료.

---

## 15. Waypoint

`src/ros2run_patrol/waypoints/ros_project_waypoints.yaml`에 총 43개 경유점이 정의되어 있습니다.

- **기본 순찰 경유점 (25개)**: `Class 1~3`, `Corridor 1~8`, `Elevator 1~4`, `Lounge 1~3`, `Codelab 1~3`, `Return 1~3`, `Home`
- **시설물 점검 경유점 (14개)**: `Inspection 1~14`
  - `Inspection 13`: 자물쇠 열림(Open, 이상) 점검 위치
  - `Inspection 14`: 자물쇠 잠김(Closed, 정상) 점검 위치
- **회전 완충용 버퍼 경유점 (4개)**: `Waypoint 10_11`, `3_11`, `11_12`, `12_3` (협소 코너 통과 시 급격한 궤적 방지)
- **AMCL 초기 포즈**: `start_x: -2.709, start_y: 10.789, start_yaw: -1.583`

---

## 16. Trajectory

순찰 목적에 맞추어 총 6개 궤적을 선택적으로 운용합니다.

| 궤적 ID | 궤적 명칭       | 경유점 수 | 순찰 및 점검 구역                                                                                                  |
| :-----: | :-------------- | :-------: | :----------------------------------------------------------------------------------------------------------------- |
|  **1**  | `AllTask`       |   43개    | 전체 구역 종합 시설물 점검 및 순찰 (Inspection 1~14 포함)                                                          |
|  **2**  | `ALL`           |   25개    | 전체 기본 순찰 궤적 (강의실 $\rightarrow$ 복도 $\rightarrow$ 엘리베이터 $\rightarrow$ 라운지 $\rightarrow$ 코드랩) |
|  **3**  | `TaskSection 1` |    8개    | 강의실 구역 자물쇠 집중 점검 궤적 (`Inspection 13`, `14` 포함)                                                     |
|  **4**  | `TaskSection 2` |    7개    | 복도 $\rightarrow$ 코드랩 구역 소화기/쓰레기통 점검 궤적                                                           |
|  **5**  | `TaskSection 3` |    6개    | 코드랩 옆 복도 구역 시설물 점검 궤적                                                                               |
|  **6**  | `TaskSection 4` |    8개    | 엘리베이터 $\rightarrow$ 반대편 복도 $\rightarrow$ 휴게실 구역 점검 궤적                                           |

---

## 17. YOLO 및 딥러닝 모델

1. **YOLO11n 객체 검출 모델 (`yolo11n.pt`)**:
   - 입력: DaBai RGB 640x480
   - 검출 대상: 소화기(`fire extinguisher`), 쓰레기통(`trash_bin`), 자물쇠(`locks`), 분실물(`bag`, `wallet`, `phone`)
2. **TensorFlow / Keras 자물쇠 2차 상태 분류기 (`lock_classifier_limo_3112.keras`)**:
   - 입력: YOLO가 검출한 자물쇠 BBox Crop 이미지 (224x224 RGB, 정규화)
   - 분류 클래스: `locks_OPEN` (열림/이상), `locks_CLOSED` (잠김/정상)
   - 판정 알고리즘: 경유점 도착 후 8.0초간 관측 수집 중 동일 라벨 $\ge 2$회 이상 시 상태 확정
---

## 18. Nav2 설정

최신 튜닝 파일: `src/ros2run_navigation/config/navigation_params.yaml`

| 파라미터 분류           | 설정 항목            |       튜닝값       | 적용 목적 및 실차 효과                                         |
| :---------------------- | :------------------- | :----------------: | :------------------------------------------------------------- |
| **로컬 제어기 (DWB)**   | `BaseObstacle.scale` |       `0.5`        | 좁은 복도 코너 회전 시 과잉 회피 궤적 억제 및 경로 추종성 향상 |
| **속도 스무더**         | `max_accel`          | `[0.05, 0.0, 1.6]` | 출발 시 4륜 스키드 휠 슬립(헛돎) 방지 및 오도메트리 오차 억제  |
| **로컬 제어기 (DWB)**   | `max_vel_x`          |     `0.50 m/s`     | 차체 주행 안정성 확보                                          |
| **로컬 제어기 (DWB)**   | `acc_lim_theta`      |    `1.6 rad/s²`    | 부드러운 코너링 감속 제어                                      |
| **전역 계획기 (NavFn)** | `tolerance`          |      `0.40 m`      | 벽면 인접 경유점 생성 시 경로 삭제 방지 (완주율 100%)          |
| **비헤이비어 서버**     | `max_rotational_vel` |    `0.40 rad/s`    | 제자리 회전 복구 시 벽면 긁힘 방지                             |
| **코스트맵 (Costmap)**  | `inflation_radius`   |      `0.40 m`      | LIMO 직사각형 footprint 맞춤 장애물 안전 완충 영역 형성        |
| **위치 추정 (AMCL)**    | `laser_max_range`    |      `8.0 m`       | 장거리 노이즈 차단 및 벽면 정밀 매칭                           |
| **위치 추정 (AMCL)**    | `update_min_d`       |      `0.15 m`      | 미세 주행 시 파티클 갱신 빈도 확보                             |

---

## 19. 시험 결과

14대 필수 시험(`docs/test/01_test_specifications.md`, `02_test_reports.md`) 수행 결과 요약:

|  시험 ID  | 시험명             | 목표 기준                    | 최종 결과 | 상세 검증 내용                                                                                 |
| :-------: | :----------------- | :--------------------------- | :-------: | :--------------------------------------------------------------------------------------------- |
| **T-001** | Localization       | 정상 초기화 및 수렴          | **완료**  | AMCL 초기 포즈 인가 및 복도 주행 중 위치 튐 없이 수렴 완결                                     |
| **T-002** | 단일 목표점 이동   | 반복 성공                    |  미수행   | T-007 다중 경유점 시험으로 통합 검증                                                           |
| **T-003** | 목표점/도킹 정밀도 | 경유점 5cm / 도킹 1.5cm 이내 | **완료**  | LIMO 4륜 스키드 정밀 도킹 성공 및 재출발 진동 방어 검증 완료                                   |
| **T-004** | 협소 통로 통과     | 폭 0.8m 통로 무충돌 통과     |  미수행   | 복도 폭 1.2m 구간 통과 검증                                                                    |
| **T-005** | 이동 장애물        | 자연스러운 회피              |  미수행   | DWB BaseObstacle 0.5 정적 장애물 회피 검증                                                     |
| **T-006** | 두 로봇 교차       | 충돌 없이 통과               |  미수행   | 단일 로봇 시나리오 집중                                                                        |
| **T-007** | 43 Waypoint        | 전체 경로 완료               | **완료**  | 43개 경유점 순찰 주행 테스트 완주 완료                                                         |
| **T-008** | 6 Trajectory       | 정상 완료                    | **완료**  | 6대 궤적별 주행 완주 및 DWB/속도 스무더 보정 주행 성공                                         |
| **T-009** | YOLO/Keras 인식    | 성공률 및 정확도 판정        |  진행중   | Keras 자물쇠 2차 분류기 통합 및 8초 관측 샘플링 판정 검증 완료                                 |
| **T-010** | YOLO+주행/HMI      | 지정 행동 정상 수행          | **완료**  | LostObjectFilter 분실물 감지 $\rightarrow$ 정지 $\rightarrow$ 사진저장 $\rightarrow$ 재개 완결 |
| **T-011** | Wi-Fi OFF          | 온보드 자율 임무 유지        | **완료**  | Wi-Fi 단절 시 온보드 자율 지속 및 RC 조종 유지/GUI 즉시 정지 검증                              |
| **T-012** | 전원 재인가        | 자동 실행 및 초기화          | **완료**  | `pm2 tmux` 기반 부팅 원터치 자동 실행 및 초기화 검증 완료                                      |
| **T-013** | Mission Cancel     | 안전 정지 확인               | **완료**  | 소프트웨어 E-STOP 및 GUI STANDBY 복귀 토글 5회 연속 검증 성공                                  |
| **T-014** | 전체 서비스        | 전체 시나리오 성공률         |  미수행   | 최종 프로젝트 시연 시 평가 예정                                                                |

---

## 20. 알려진 문제

1. **급출발 시 휠 슬립 및 코너 과잉 회피 현상 (해결 완료)**:
   - 원인: 4륜 스키드 마찰로 인한 출발 미끄러짐 및 DWB `BaseObstacle` 가중치 과다.
   - 조치: `BaseObstacle.scale: 0.5` 하향 및 `velocity_smoother.max_accel: [0.05, 0.0, 1.6]` 평활화 적용으로 완주 성공.
2. **분실물 다중 필터 과엄격에 따른 실제 분실물 미검출 (해결 완료)**:
   - 원인: 지갑/휴대폰 신뢰도(0.80) 및 화면 상단 40% 배제 ROI가 실내 환경에 비해 과도하게 엄격함.
   - 조치: 신뢰도 0.70 완화, 상단 20% 배제(`min_y_ratio: 0.20`), 판정 기준을 박스 하단(`bbox.ymax >= min_y_pixel`)으로 보정하여 검출률 확보.
3. **네트워크 유실 시 잦은 경보 및 복구 진동 (해결 완료)**:
   - 원인: Wi-Fi 신호 일시 튐 현상.
   - 조치: Gateway Ping 2초 타임아웃, 3회 연속 복구 디바운스 적용 및 자율 순찰 시 온보드 독립 주행 지속 Fail-Safe 적용.
---

## 21. 시연 영상

- **시연 영상 개요**: LIMO 실차 부팅 자동 실행, 43개 Waypoint 순찰, 경유점 시설물 점검(소화기 및 TensorFlow 자물쇠 열림/잠김 2차 판정), 주행 중 분실물 탐지 및 관제 GUI 팝업 확인/재개, 충전소 자동 복귀 및 ArUco 정밀 도킹 전 과정 시연.
- **영상 촬영 완료 일자**: 2026-09-17
