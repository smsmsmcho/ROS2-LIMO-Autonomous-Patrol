# LIMO 로봇 시스템

---

## 1. 팀 소개

- **팀명**: ros2run
- **팀 구성 및 역할 분담**:
  - **박창민**: 프로젝트 리더 (PL), 미션 매니저, FSM 상태 머신, ArUco 도킹, HMI/GUI 연동, 안전 감시
  - **조성민**: Vision / AI 담당, 객체 검출(YOLO), 시설물 이상 판단 모델, TensorRT 최적화
  - **박준영**: System / Test 담당, LIMO 하드웨어 브링업, 자동 실행, 필수 시험(T-001~T-014) 수행 및 보고서
  - **한예훈**: Navigation 담당, SLAM 지도 작성/편집, AMCL/Nav2 파라미터 튜닝, Waypoint/Trajectory 구축

---

## 2. 프로젝트 주제

---

## 3. 서비스를 선정한 이유

---

## 4. 실제 사용 시나리오

---

## 5. 사용자 요구사항

---

## 6. 시스템 요구사항

---

## 7. 시스템 구성도

---

## 8. ROS 2 Node 구성

---

## 9. Topic / Service / Action

---

## 10. SLAM 지도

- LIMO 실차 환경을 반영한 2D SLAM 지도(`mod_project_map.pgm`, `mod_project_map.yaml`) 수정 및 프로젝트 전역 적용 완료 (2026-09-10/11).
- 실제 복도 및 강의실 구조 형상과의 일치도를 보정하여 AMCL 위치 추정 안정성 확보.

---

## 11. 지도 편집 내용

- **노이즈 제거 및 주행금지구역(Keep-out Zone) 설정**: GIMP를 활용하여 라이다 투과 재질 및 벽면 외곽 노이즈를 백색(자유 영역) 또는 흑색(장애물)으로 정제.
- **실차 주행 피드백 반영**: 복도 진입로 및 코너 부근의 좁은 통로가 Costmap 인플레이션에 의해 막히지 않도록 벽면 경계선 및 장애물 마진을 실제 현장 형태에 맞추어 추가 보정 진행 중.

---

## 12. Nav2 튜닝

### 1) 2026-09-07 LIMO 실차 주행 시험에 따른 파라미터 튜닝 내역:

```yaml
# AMCL 위치 갱신 주기 단축 (직선 복도 파티클 발산 방지)
amcl:
  ros__parameters:
    update_min_d: 0.15 # 0.25m -> 0.15m (15cm 이동 시마다 위치 갱신)

# Waypoint 도착 판정 허용 오차 개선
general_goal_checker:
  ros__parameters:
    xy_goal_tolerance: 0.20 # 0.25m -> 0.20m (경유점 정차 정밀도 향상)

# 로봇 반경(0.2m) 반영 Costmap 팽창 반경 조정
global_costmap:
  ros__parameters:
    inflation_layer:
      inflation_radius: 0.25 # 0.05m -> 0.25m 로 상향

local_costmap:
  ros__parameters:
    inflation_layer:
      inflation_radius: 0.25 # 0.13m -> 0.25m 로 상향
```

- **튜닝 피드백**: `inflation_radius: 0.25` 적용 후 Costmap 상 장애물 판정이 지나치게 커져 복도 경로 계획이 위축되는 현상 확인. 향후 0.18~0.22m 수준으로 미세 하향 예정.

### 2) 2026-09-08 Nav2 파라미터 파일 독립 분리 및 최적화:

- `src/ros2run_navigation/config/diff_navigation_params.yaml`을 패키지 내부 전용 설정으로 분리 구축 완료.
- 외부 의존성 없이 `map_server` 파라미터 누락 문제를 해결하고, `xy_goal_tolerance: 0.20` 등 튜닝 수치를 표준 패키지 설정에 기본 내장.
- 주행 중 LIMO 위치 급변(튐) 현상 대응을 위해 회전 각속도 한계 및 AMCL 파티클 필터 파라미터 추가 수정 작업 진행 중.

### 3) 2026-09-11 주행 파라미터 수정 및 Waypoint 주행 테스트 완료:

- 실차 주행 환경 피드백을 반영하여 주행 파라미터 수정 작업 완료 (한예훈).
- 수정된 주행 파라미터를 적용하여 Waypoint 주행 테스트를 성공적으로 완료하였으며, 프로젝트 코드베이스 적용 예정.

### 4) 2026-09-14 주행 파라미터 DWB 전환 및 프로젝트 전역 적용 완료 (`fdc1388`):

- **DWB 로컬 플래너 도입 (`dwb_core::DWBLocalPlanner`)**:
  - `max_vel_x`: 0.70 m/s (주행 범위 확장에 따라 0.6에서 0.7 m/s로 상향)
  - `max_vel_theta`: 1.0 rad/s
  - `acc_lim_x`: 1.0 m/s² (바닥 슬립 방지를 위해 2.5에서 1.0으로 대폭 하향)
  - `acc_lim_theta`: 1.0 rad/s² (제자리 회전 슬립 방지 위해 3.2에서 1.0으로 대폭 하향)
  - `decel_lim_x`: -1.0 m/s², `decel_lim_theta`: -1.0 rad/s² (급제동 완화)
  - `sim_time`: 1.5 s, `xy_goal_tolerance`: 0.30 m, `yaw_goal_tolerance`: 0.25 rad
  - DWB Critics: `RotateToGoal`(32.0), `Oscillation`, `BaseObstacle`(0.02), `GoalAlign`(24.0), `PathAlign`(32.0), `PathDist`(32.0), `GoalDist`(24.0)
- **Costmap 및 센서 파라미터 최적화**:
  - Global / Local Costmap `inflation_radius`: 0.40 m로 확대 (차체 안전 마진 확보)
  - AMCL `laser_max_range`: 8.0 m (12.0m에서 축소하여 먼 거리 노이즈 차단), `update_min_d`: 0.15 m, `update_min_a`: 0.18 rad
  - Behavior Server: `rotational_acc_lim: 1.0 rad/s²`, Velocity Smoother: `smoothing_frequency: 5.0 Hz`, `max_velocity: [0.7, 0.0, 1.0]`
- **상태**: `develop` 브랜치에 정식 반영 완료 (`fdc1388`).

### 5) 2026-09-16 Nav2 5차 튜닝 (벽면 인접 Waypoint 경로 유지 및 제어 파라미터 보정):

- **글로벌 플래너 허용 오차 보정 (`GridBased`)**:
  - `tolerance`: 0.1 m -> 0.4 m 상향 (벽면 및 시설물에 근접한 점검 경유점 생성 시 Costmap 충돌로 인한 경로 삭제 방지).
- **DWB 로컬 플래너 파라미터 안정화 (`controller_server`)**:
  - `max_vel_x`: 0.50 m/s (주행 안정성 확보를 위해 0.70에서 하향 조정)
  - `acc_lim_theta`: 1.6 rad/s², `decel_lim_theta`: -1.6 rad/s²
  - `BaseObstacle.scale`: 1.5 (기존 0.02에서 대폭 상향하여 장애물 회피 가중치 강화)
- **복구 동작 및 속도 스무더 보정**:
  - Behavior Server: `max_rotational_vel`: 0.40 rad/s (제자리 회전 복구 시 벽면 긁힘 방지), `rotational_acc_lim`: 1.6 rad/s²
  - Velocity Smoother: `max_velocity: [0.5, 0.0, 1.0]`, `max_accel: [0.35, 0.0, 1.6]`, `max_decel: [-1.0, 0.0, -1.6]`
- **상태**: `develop` 브랜치 반영 완료.

---

## 13. Waypoint 43개 (기본 25개 + 점검용 14개 + 완충 4개)

- `src/ros2run_patrol/waypoints/ros_project_waypoints.yaml`에 총 43개 Waypoint 정의:
  - **기본 순찰 25개**: `Class 1~3`, `Corridor 1~8`, `Elevator 1~4`, `Lounge 1~3`, `Codelab 1~3`, `Return 1~3`, `Home`
  - **시설물 점검용 14개**: `Inspection 1~14` (특히 `Inspection 13`: 자물쇠 열림/이상, `Inspection 14`: 자물쇠 잠김/정상)
  - **회전 완충용 4개**: `Waypoint 10_11`, `Waypoint 3_11`, `Waypoint 11_12`, `Waypoint 12_3` (협소 코너 통과 완충)
- 수정된 지도에 맞추어 초기 포즈(`initial_pose`: x: -2.709, y: 10.789, yaw: -1.583) 및 각 구역별 정밀 좌표 연동.

---

## 14. Trajectory 6개 (전체 점검, 전체 순찰, 구역별 점검 4개)

- 최신 `ros_project_waypoints.yaml` 기준 총 6개 궤적 운용:
  - **`AllTask`**: 43개 전체 Waypoint 기반 전체 시설물 점검 및 순찰
  - **`ALL`**: 기본 전체 순찰 궤적
  - **`TaskSection 1`**: 강의실 구역 자물쇠 집중 점검
  - **`TaskSection 2`**: 복도 -> 코드랩 구역 점검
  - **`TaskSection 3`**: 코드랩 옆 복도 구역 점검
  - **`TaskSection 4`**: 엘리베이터 -> 건너편 복도 -> 휴게실 구역 점검
- 순찰 및 점검 목적에 따라 선택적 운용 지원.

---

## 15. YOLO Dataset

- **시설물 및 분실물 클래스 구성**:
  - 분실물: 지갑(Wallet), 스마트폰, 무선 이어폰 등
  - 시설물: 소화기(Fire Extinguisher), 쓰레기통(Trash Bin), 도어/창문, 자물쇠(Lock)
- **2026-09-08 데이터셋 업데이트**:
  - 자물쇠 클래스 현장 데이터 추가 수집 및 라벨링 완료.
  - TensorFlow 이상 판단(시설물 점검) 모델용 자물쇠 Open/Close 및 창문 Open/Close 상태 데이터셋 수집 착수 (현재 Open 상태 데이터셋 수량 부족으로 집중 추가 확보 진행 중).
- **2026-09-15 점검 타깃 최적화 업데이트**:
  - 실차 주행 환경에서 조도 및 거리 영향으로 현장 인식률이 불안정한 창문/자물쇠 대신, 고신뢰 인식이 검증된 소화기(`fire extinguisher`) 및 쓰레기통(`trash_bin`)을 경유점 주요 점검 타깃으로 집중 적용 완료.
- **2026-09-16 자물쇠 2차 분류 모델 데이터셋 구축 및 검증**:
  - 자물쇠 Open/Close 상태 판별 정확도 극복을 위해 Keras 2차 분류 모델(`lock_classifier_limo_3112.keras`) 전용 224x224 RGB 학습 데이터셋 구축 및 검증 완료.

---

## 16. YOLO 학습 결과

- **신규 데이터셋 모델 2종 성능 비교 (2026-09-07)**:
  - **Model v2 (Epoch 100)**: 객체 발견률(Recall) 우수 (미탐지 적음)
  - **Model v2 (Epoch 200)**: 오인식 억제(Precision) 우수 (오탐지 적음)
  - **분석**: mAP50-95 기준 두 모델 간 종합 성능 차이는 미미하나, 두 모델 공통으로 '지갑(Wallet)' 객체의 탐지율이 현저히 저조함.
- **2026-09-08 모델 생성 및 평가 결과**:
  - **YOLO Detection 모델**: 자물쇠 클래스를 추가한 최종 YOLO 가중치(`best.pt`) 생성 완료. 객체 인식률이 대폭 개선되었으며, 자물쇠 현장 인식률 검증 및 Jetson Orin Nano TensorRT 최적화 대기 중.
  - **TensorFlow 이상 상태 판단 모델**: 시설물 점검(자물쇠/창문 상태 판정)용 TensorFlow 분류 모델 생성 완료. 그러나 train/valid 데이터셋 내 자물쇠/창문 Open 사진 부족으로 모델 추론 정확도가 낮아, 추가 데이터 확보 후 재학습 예정.
- **2026-09-11 모델 버전 최적화 및 평가 결과**:
  - **상태이상 판단 모델 최적화**: 모델 버전 최적화 작업을 완료하여 런타임 호환성 충돌 오류 해결 완료 (조성민).
  - **현장 테스트 피드백**: 자물쇠 인식 및 상태 판단(Open/Close)이 정상 구동됨을 확인하였으나 현장 인식률이 아직 저조하여 추가 데이터 보강 및 모델 수정 작업 예정.
- **2026-09-16 Keras 자물쇠 2차 분류 모델 도입 및 판정 검증**:
  - **2단계 비전 파이프라인 완성**: YOLO로 `locks` 영역 1차 검출 -> 224x224 RGB 크롭 -> Keras 분류기(`lock_classifier_limo_3112.keras`)로 2차 추론하여 `locks_OPEN` / `locks_CLOSED` 최종 상태 확정.
  - 8초 시설물 관측 시간 동안 Open/Closed 판정 누적 2회 이상 시 확정하는 로직을 통해 조도/거리 노이즈 극복 및 현장 판정 신뢰도 확보.

---

## 17. ROS 2 비전 및 분류 연동

- **실시간 비전 스트림 연동**: 관제 GUI(`ros2run_gui`) 메인 노드의 카메라 토픽을 `/camera/color/image_raw/compressed`로 연동 최적화.
- **Keras 2차 분류기 런타임 통합**: `detector.py`에 Keras 2차 분류 파이프라인을 내장하여 `locks` 바운딩 박스를 실시간 크롭 및 전처리(224x224, /255.0) 후 추론.
- **분실물 오탐지 방지 필터링 (`LostObjectFilter`)**:
  - 신뢰도 임계값: bag 0.6, wallet 0.8, phone 0.8.
  - 상단 40% 제외 바닥 ROI 필터링 (`min_y_ratio: 0.4`), 최소 면적 900 px.
  - 8프레임 이동창 중 2회 검출 시 확정 디바운스 적용.
- **TensorRT 변환 파이프라인 준비**: Jetson Orin Nano 환경 최적화를 위한 ONNX 변환 및 TensorRT 엔진 대기 중.

---

## 18. Mission Manager

- **패키지 머지 완료**: `ros2run_mission` 패키지가 `develop` 브랜치에 머지 완료 (`feature/changmin/mission-manager` -> `develop`).
- **인터페이스 연동**:
  - 미션 상태 발행: `/mission_status` (`ros2run_interfaces/msg/MissionStatus`)
  - 미션 제어 서비스: `/start_mission`, `/cancel_mission`
  - 원격 관제 GUI(`ros2run_gui`), `robot_state_manager`, `test_cli`와의 상호 연동 완료.
- **RC 조종기 동기화 머지 완료**: `feature/changmin/rc-controller-sync` -> `develop` 머지 완료. LIMO `/limo_status`의 `control_mode`(1: ROS 명령, 2: 물리 조종기)를 감지하여 조종기 스위치 ON 시 즉시 전역 `RC_REMOTE` 이벤트(우선순위 1)를 발생시켜 `REMOTE_CONTROL` 상태로 강제 전환하고, 해제 시 이전 상태(`MISSION`, `RETURN_HOME`, `STANDBY`)로 안전하게 복귀. 관제 GUI에 오렌지 LED 표시 및 방향키 잠금 연동.
- **LIMO 정밀 도킹 변환 머지 완료**: `feature/changmin/improve-docking` -> `develop` 머지 완료. 터틀봇 도킹 코드를 LIMO 4륜 스키드 및 Orbbec 카메라 환경에 맞추어 변환 완료.
- **네트워크 유실 대응 머지 완료**: `feature/changmin/improve-network-disconnect` -> `develop` 머지 완료. 네트워크 유실 시 자율 주행 모드(`MISSION`)에서는 오프라인으로 임무를 중단 없이 계속 속행하며, 원격 제어 모드 중 물리 RC 조종기(2.4GHz RF) 개입 상태에서는 비상 정지 없이 조종을 유지하고, GUI 원격 조작 시에만 `EMERGENCY_STOP`으로 전이하도록 분기 처리 완료.
- **GUI 비상정지 및 임무취소 기능 머지 완료**: `feature/changmin/improve-gui-e-stop` -> `develop` 머지 완료. 비상정지 버튼 토글화(정지 시 모터 속도 0 및 미션 취소 후 버튼이 초록색 '비상정지 해제(STANDBY 복귀)'로 전환, 클릭 시 `/gui/reset_to_standby` 호출로 STANDBY 복귀), 기존 '네트워크 40초 차단' 버튼을 '임무 취소' 버튼으로 변경, 방향키 지속 누름 동안 10Hz 속도 명령 지속 스트리밍 구현.
- **수정된 맵 및 경유점 데이터 프로젝트 전역 적용 완료 (2026-09-11)**: 수정된 지도(`mod_project_map.pgm`)와 25개 Waypoint / 5개 Trajectory(route_id: Corridor) 데이터를 launch 파일 및 관리 노드 전반에 동기화 완료 (`63f5044`).
- **LIMO 경유점 작업 로직 개선 및 편의 버튼 추가 진행 중 (2026-09-11)**: `feature/changmin/improve-waypoint-task` 브랜치에서 기존 터틀봇용 경유점 작업 로직을 LIMO에 맞추어 수정하는 작업 진행 중이며, 경유점 위치와 사진을 편리하게 취득하기 위한 기능 버튼을 관제 GUI에 추가하는 작업 부분 완료.
- **경유점 작업 좌표 획득 및 실차 주행 완주를 위한 보강 진행 (2026-09-14)**: 시설물 점검용 경유점 좌표 획득 완료 후 Trajectory 구성하여 실차 4회 주행 테스트 수행. 완주 실패 원인 분석 후 주행 실패 지점에 완충 버퍼 경유점을 추가(`a182d4c`)하고 작업 대기 시간을 8초로 조정.
- **LIMO 경유점 작업(시설물 체크) 프로세스 및 비전 정렬 구현 (2026-09-14)**: 시설물 점검 시 바운딩 박스 중심을 맞추는 비전 기반 P제어기 추가(`9782b61`) 및 점검 판정 로직 단순화(`6d9fe0c`) 부분완료 (`feature/changmin/improve-waypoint-task`).
- **비전 분실물 탐지 시 주행 정지 구현 (2026-09-14)**: YOLO 분실물 탐지 시 네비게이션 일시 정지 및 FSM 상태 정지 구현 부분완료 (`2dd111a`, `feature/csm/lost-item-detection`), 관제 GUI 확인 후 재개 연동 진행 중.
- **관제 GUI 시설물 이상 다이얼로그 LIMO 스크린 최적화 및 카메라 여백 최소화 완료 (2026-09-15)**: `feature/changmin/improve-waypoint-task` 브랜치에서 LIMO 온보드 소형 디스플레이(800x480) 환경에 맞추어 시설물 이상 다이얼로그의 geometry, 폰트 크기 및 최소 크기를 최적화(`26067c9`)하고, 관제 GUI 카메라 스트리밍 뷰어의 좌우 검은 여백을 최소화하여 영역 내부에 꽉 차게 렌더링되도록 레이아웃 개선 완료(`7c11d97`).
- **주행 중 분실물 탐지 시 주행 정지 및 관제 GUI 팝업 확인/재개 연동 완료 (2026-09-15)**: `feature/csm/lost-item-detection` 브랜치에서 순찰 주행 중 YOLO 분실물 탐지 시 즉각 로봇을 일시 정지(`WAIT_ADMIN`)시키고, 관제 GUI 화면에 실시간 감지 스냅샷 팝업 다이얼로그를 표출한 후 관리자 확인 시 순찰 주행을 재개하는 기능 연동 완료.
- **경유점 작업 프로세스 LIMO 맞춤형 수정 및 점검 타깃 최적화 진행 (2026-09-15)**: 현장 인식률이 확실한 소화기(`fire extinguisher`), 쓰레기통(`trash_bin`)을 경유점 작업 주 점검 타깃으로 집중 적용하고, 시설물 중앙 정렬 P제어기 스캔 범위를 좌우 45도로 확장(`7ec7475`) 및 지역별 세부 Trajectory(TaskSection 1~3, AllTask) 분할 적용.
- **네트워크 회복 직후 경로 생성 실패 방지를 위한 CycloneDDS 설정 수정 및 실차 완주 검증 (2026-09-15)**: 임무 주행 중 네트워크 회복 직후 다음 경유지 경로를 생성하지 못해 주행 실패되는 이슈와 관련하여 LIMO CycloneDDS 설정을 수정하고, 엘리베이터 반대편 복도 코스 대상 3회 중 2회 완주를 확인.
- **경유점 작업 프로세스 고도화 및 develop 머지 완료 (2026-09-16)**: `feature/changmin/improve-waypoint-task` 브랜치가 `develop`에 머지 완료. Keras 자물쇠 2차 분류 파이프라인 연동, 8초 관측 시간 중 Open/Close 누적 2회 이상 판정 로직, 비전 기반 중앙 정렬 P제어기 실차 검증 완료.
- **분실물 감지 필터링 및 로컬 사진 저장 머지 완료 (2026-09-16)**: `feature/csm/lost-item-detection` 브랜치가 `develop`에 머지 완료. 바닥 ROI/면적/신뢰도/디바운스 필터링(`LostObjectFilter`) 및 분실물 확정 시 `lost_object/{class}_{timestamp}.jpg` 로컬 자동 저장, `/cancel_navigation` 제동, `PAUSED` 전이 및 `/mission_status`/`/patrol_status` 통지(`EVENT_LOST_OBJECT_DETECTED=7`), 관제 GUI `/resume_patrol` 연동 완료.
- **관제 GUI 조종기 위치/사진 저장 기능 버튼 추가 완료 (2026-09-16)**: RC 수동 조종 모드 시 로봇 현재 위치와 카메라 사진을 원터치로 획득·저장하는 버튼 구현 완료.
- **프로젝트 문서 및 발표 자료 완성 (2026-09-16)**: 기술 명세서(markdown) 검토 완료 및 발표 PPT 제작 완료 (박준영).

---

## 19. Wi-Fi 단절 대응

- **모니터링 메커니즘**:
  1. 리눅스 라우팅 테이블(`/proc/net/route`)에서 Default Gateway IP 자동 추출 후 1초 주기로 PING 체크 (`ping -c 1 -W 2 <target>`).
  2. 전체 단절 판정 소요 시간을 3~4초로 단축하여 신속한 상태 전이 지원.
  3. 일시적 네트워크 튐에 따른 알림 진동을 방지하기 위해 3회 연속 성공 확인(디바운스) 후 정상 복구 판정 및 음성 피드백.
- **Fail-Safe 시퀀스**:
  - **자율 임무 주행 중 (`MISSION`)**: 통신이 단절되어도 FSM 전이 없이 온보드 Jetson 단독으로 순찰 및 점검 임무를 중단 없이 정상 속행.
  - **물리 RC 조종기 제어 중 (`RC_REMOTE`)**: 2.4GHz RF 무선 제어이므로 비상 정지 없이 조종 지속.
  - **원격 수동 조작 중 (`ADMIN_REMOTE`)**: 관리자 PC 명령 수신 타임아웃(0.5초) 즉시 모터 구동 0 m/s 정지 및 `EMERGENCY_STOP` 전이.
  - Wi-Fi 재연결 및 디바운스 완료 시 자동으로 네트워크 정상 복구 알림.

---

## 20. 자동 실행

- **LIMO PRO 하드웨어 통합 브링업 Launch 구축 완료**:
  - `src/ros2run_bringup/launch/limo_hardware.launch.py`: LIMO Base(모터/오돔/배터리), LIMO Description(URDF/TF), YDLiDAR(`/scan`), Robot Localization(EKF), Orbbec Camera 통합 실행.
  - **중복 실행 방어 코드 추가**: `pgrep` 기반 프로세스 검사(`get_running_pids`)로 이미 백그라운드(`pm2`, `tmux` 등)에서 기동 중인 하드웨어 노드가 있을 경우 중복 실행을 자동으로 건너뛰어(SKIP) 시리얼 포트 점유 충돌 및 중복 노드 생성 방지.
  - `src/ros2run_bringup/launch/bringup.launch.py`에 `use_hardware:=true` 옵션을 추가하여 단일 명령어 원터치 시스템 기동 완성.
- **시각화 뷰어 런치 추가**: `src/ros2run_bringup/launch/rviz.launch.py`를 통해 지도, 스캔, Costmap, AMCL 포즈 시각화 지원.
- **프로세스 무중단 관리**: `pm2` 및 `tmux` 기반 자동 브링업 구성 완료.

---

## 21. 실제 서비스 시연

- LIMO 실차 상에 프로젝트 소스 설치 및 브링업 완료.
- 경유점 주행 테스트 및 RC 조종기 강제 제어 상태 전환 테스트 완료.
- 충전 스테이션 ArUco 마커 기반 정밀 도킹 실차 주행 검증 완료.
- LIMO 모니터 스피커 기본 오디오 장치 설정 스크립트 작성 및 온보드 HMI 상황별 음성 출력 연동 완료.
- 임무 주행 중 네트워크 유실 시 자율 순찰 임무 지속 실차 검증 완료.
- CycloneDDS 추가 세팅 및 주행용 지도/경유점 재지정을 통해 반대편 복도 끝까지 Nav2 자율주행 완주 테스트 완료.
- 관제 GUI 비상정지 토글, STANDBY 복귀, 임무 취소, 10Hz 속도 연속 스트리밍 실차 검증 완료.
- 수정된 맵 및 경유점 데이터 적용 후 주행 파라미터 수정 및 Waypoint 주행 테스트 완료 (2026-09-11).
- 상태이상 판단 모델 버전 최적화 및 자물쇠 인식/판단 현장 테스트 완료 (2026-09-11).
- 수정된 주행 파라미터(DWB 전환, 속도 0.7m/s, 가감속도 1.0m/s², 코스트맵 인플레이션 0.4m) develop 머지 및 프로젝트 전역 적용 완료 (2026-09-14).
- 경유점 작업 좌표 획득 및 Trajectory 구성 후 실차 주행 테스트 수행 (2026-09-14).
- 비전 기반 시설물 중앙 정렬 P제어기 추가 및 분실물 탐지 시 정지 기능 구현 (2026-09-14).
- 분실물 탐지 시 즉시 일시 정지 및 관제 GUI 확인 팝업 후 순찰 재개 실차 검증 완료 (2026-09-15).
- 소형 LIMO 디스플레이 환경 맞춤 GUI 다이얼로그 최적화 및 카메라 스트리밍 여백 최소화 레이아웃 검증 완료 (2026-09-15).
- CycloneDDS 설정 수정 후 엘리베이터 건너편 복도 주행 3회 중 2회 완주 확인 (2026-09-15).
- 43개 Waypoint 및 6대 Trajectory 기반 시설물 점검 순찰 실차 주행 검증 완료 (2026-09-16).
- YOLO 1차 검출 + Keras 2차 분류기(`lock_classifier_limo_3112.keras`) 기반 자물쇠(열림/잠김) 8초 관측 판정 시연 검증 완료 (2026-09-16).
- 분실물 감지 필터링(ROI/면적/신뢰도/디바운스), 현장 스냅샷 로컬 자동 저장(`lost_object/`) 및 관제 GUI 확인 후 `/resume_patrol` 순찰 재개 실차 검증 완료 (2026-09-16).
- 관제 GUI RC 수동 조종 모드 시 경유점 위치/사진 저장 기능 버튼 실차 검증 완료 (2026-09-16).

---

## 22. 시험 결과

- 상세 시험 보고서: [`docs/test/02_test_reports.md`](./docs/test/02_test_reports.md) 참조.
- **2026-09-07 1차 주행 (T-007, T-011)**: corridor A 직후 회전 불가 발생, EV A $\rightarrow$ corridor C 이동 중 Wi-Fi 끊김으로 로봇 정지.
- **2026-09-07 2차 주행 (T-007, T-001)**: corridor A $\rightarrow$ corridor B 이동 중 AMCL 추정 위치가 강의실 내부로 점프(수동 조작 복귀로 재수렴 확인).
- **2026-09-08 실차 브링업 및 모델 시험 (T-012, T-009)**: 하드웨어 통합 브링업 원터치 기동 확인, 자물쇠 추가 최종 YOLO 모델 및 TensorFlow 모델 생성 평가 완료. 주행 중 위치 급변 튐 현상 지속 모니터링.
- **2026-09-09 임무 주행 시작 및 도킹 변환 실차 검증 (T-001, T-003, T-010)**: 출발지(home) 중복 지정 문제 제거로 초기 주행 불가 문제 해결, 터틀봇 도킹 로직 LIMO 변환 및 스키드 마찰 보정/OpenCV solvePnP 적용으로 정밀 도킹 성공, 온보드 gTTS 설치 및 음성 출력 확인 완료. YOLO-TensorFlow 상호 충돌 분석.
- **2026-09-10 실차 주행 고도화 및 안전/제어 기능 통합 검증 (T-001, T-007, T-010, T-011, T-013)**: CycloneDDS 세팅 및 지도/경유점 재지정 후 반대편 복도 끝까지 안정적 이동 완주 확인(T-001, T-007), 네트워크 유실 시 자율 임무 지속 실주행 검증 완료(T-011), GUI 비상정지 토글 및 STANDBY 복귀/임무 취소 실차 검증(T-013), 모니터 스피커 기본 출력 스크립트 작성 및 상황별 음성 송출 확인(T-010). 신규 상태이상 판단 모델 충돌 분석(T-009).
- **2026-09-11 맵/경유점 교체 및 주행/모델 통합 테스트 (T-001, T-007, T-008, T-009)**: 수정된 맵 및 25개 Waypoint/5개 Trajectory(route_id: Corridor) 데이터 전역 적용 완료. 주행 파라미터 수정 및 적용 후 Waypoint 주행 테스트 성공(T-001, T-007). 상태이상 판단 모델 버전 최적화로 충돌 오류 해결 및 자물쇠 인식/판단 검증 완료(인식률 저조 이슈 도출, T-009).
- **2026-09-14 주행 파라미터(DWB) 적용 및 경유점 작업 실차 주행 시험 (T-001, T-007, T-008, T-010)**: DWB 로컬 플래너 적용 완료(`fdc1388`). 오늘 작업용 경유점 추가 후 Trajectory 구성하여 실차 4회 주행 테스트를 실시하였으나 급격한 회전 반경 형성 및 협소 구간 이슈로 전량 완주 실패. 실패 위치 버퍼 경유점 추가(`a182d4c`), 작업 대기시간 8초 조정, 비전 중앙 정렬 P제어기(`9782b61`) 및 분실물 탐지 시 주행 정지(`2dd111a`) 구현.
- **2026-09-15 CycloneDDS 통신 보완 및 미션/비전 통합 기능 검증 (T-007, T-008, T-010, T-013)**: CycloneDDS 통신 회복 후 Nav2 경로 재계획 지연 설정 보완으로 엘리베이터 반대편 복도 3회 시도 중 2회 완주 확인(T-007, T-008). 분실물 탐지 즉시 정지 및 관제 GUI 팝업 확인/순찰 재개 연동 완료(T-010, T-013). 현장 인식률이 우수한 소화기·쓰레기통 중심의 경유점 점검 및 비전 중앙 정렬 P제어기 스캔 범위 확장 적용(T-010). LIMO 스크린 대응 이상 다이얼로그 및 카메라 여백 최소화 GUI 레이아웃 최적화 완료.
- **2026-09-16 최종 통합 및 기능 검증 (T-007, T-008, T-009, T-010)**:
  - **T-007, T-008**: 43개 Waypoint 및 6개 Trajectory 기반 Nav2 5차 튜닝(tolerance 0.4m, max_vel_x 0.5m/s, BaseObstacle 1.5) 주행 완료. 벽면 인접 Waypoint 경로 유지 확인.
  - **T-009**: 자물쇠 2차 분류(Keras) 기반 8초 관측 판정 검증 완료. `Inspection 13`(열림/이상) 및 `Inspection 14`(잠김/정상) 상태 확정.
  - **T-010**: 분실물 오탐지 방지 필터링(상단 40% 제외 바닥 ROI, 900 px, 8프레임 중 2회) 및 로컬 스냅샷 자동 저장(`lost_object/`), 관제 GUI 팝업 확인 후 `/resume_patrol` 재개 시연 완료.

---

## 23. 개발 과정에서 발생한 문제

1. **[Vision - YOLO 지갑 객체 탐지율 저조]**: 새 데이터셋으로 epoch 100/200 학습을 진행했으나, 두 모델 모두 '지갑' 객체 검출률이 현저하게 낮음.
2. **[Nav2 - 1차 주행 중 회전 불가]**: corridor A 통과 직후 로봇이 다음 Waypoint 추종을 위한 급격한 헤딩 회전(뒤돌아보기)을 수행하지 못하고 정체됨.
3. **[Safety - Wi-Fi 단절 시 자율주행 정지]**: EV A $\rightarrow$ corridor C 구간 음영 지역에서 Wi-Fi 단절 시 온보드 자율주행을 지속하지 못하고 로봇이 정지함 (`SR-011` 기준 위배 현상).
4. **[Localization - AMCL 위치 튐]**: 2차 주행 중 corridor A $\rightarrow$ B 복도 이동 시 LIMO의 AMCL 추정 위치가 벽 너머 강의실 내부로 급격히 튀는(점프) 현상 발생.
5. **[Costmap - 인플레이션 반경 과대]**: `inflation_radius`를 0.25m로 조정한 후 Costmap 상 장애물 판정이 너무 비대해져 협소 통로 주행 경로 생성이 저해됨.
6. **[Vision - TensorFlow 이상 판단 모델 데이터셋 부족 (09/08 추가)]**: TensorFlow 모델 생성은 완료하였으나, train과 valid에 필요한 자물쇠 Open 및 창문 Open 사진 데이터셋 부족으로 모델 추론 정확도가 현저히 낮음.
7. **[Vision - YOLO TensorRT 최적화 및 자물쇠 인식 확인 필요 (09/08 추가)]**: 자물쇠를 추가한 최종 YOLO 가중치(`best.pt`)는 생성되었으나, LIMO(Jetson Orin Nano)상 TensorRT 최적화 진행 전이며 현장 자물쇠 인식률 검증이 필요함.
8. **[Localization - Waypoint 주행 중 LIMO 위치 급변 (09/08 추가)]**: Waypoint 주행 중 LIMO의 AMCL 추정 위치가 크게 변동하는 문제가 지속 발생하여 원활한 주행을 위한 지도 및 파라미터 지속 보정이 요구됨.
9. **[Nav2/Patrol - 임무 주행 시작 시 초기 기동 실패 (09/09 추가)]**: AMCL 초기 위치(`initial_pose`, home)와 Trajectory 첫 번째 경유점이 동일 좌표로 중복 지정되어 Nav2 목표 도달 판정 혼선 및 시작부터 주행 불가 현상 발생.
10. **[Docking - LIMO 4륜 스키드 정지마찰 및 마커 탐지/화각 오류 (09/09 추가)]**: 터틀봇용 도킹 알고리즘을 LIMO에 적용 시 바닥 정지마찰력으로 회전 불량, OpenCV 4.7+ 포즈 추정 API 호환 문제, 마커 근접 시 화각 이탈로 인한 후진 루프 발생.
11. **[Vision - YOLO 모델과 TensorFlow 모델 간 상호 충돌 (09/09 추가)]**: 객체 검출용 YOLO(PyTorch)와 시설물 상태(개폐/잠금) 판단용 TensorFlow 모델 동시 실행 시 GPU 메모리 및 런타임 간 상호 충돌 문제 발생.
12. **[Vision - 신규 상태이상 판단 모델 호환성 문제 및 충돌 오류 (09/10 추가)]**: 새로 수정한 상태이상 판단 모델 적용 시 기존 검출 파이프라인과의 호환성 문제로 런타임 충돌 오류 발생.
13. **[HMI/Audio - 기본 오디오 출력 장치 불일치 (09/10 추가)]**: LIMO 부팅 시 모니터 내장 스피커가 기본 오디오 출력 장치로 자동 지정되지 않아 TTS 음성 출력이 누락되는 문제 발생.
14. **[Safety/Network - 네트워크 상태 알림 빈발 및 복구 진동 (09/10 추가)]**: Wi-Fi 신호 일시 변동으로 인해 네트워크 단절/복구 음성 및 상태 전환이 과도하게 빈발하는 현상 발생.
15. **[GUI/Control - E-STOP 후 하드웨어 재부팅 불가피 및 원격 조종 단발성 (09/10 추가)]**: 기존 E-STOP 실행 시 OS 셧다운(`shutdown -h now`)을 시도하여 실차 재부팅이 필요했고, GUI 원격 조종 방향키를 눌러도 1회성 명령만 전달되어 부드러운 연속 이동이 불가했음.
16. **[Vision - 상태이상 판단 모델 자물쇠 인식률 저조 (09/11 추가)]**: 상태이상 판단 모델 버전 최적화로 충돌 오류는 해결되었고 자물쇠 인식과 상태 판단(Open/Close)은 가능해졌으나, 현장 인식률이 아직 저조함.
17. **[Patrol/GUI - LIMO 경유점 작업 로직 수정 및 좌표/사진 취득 편의 필요 (09/11 추가)]**: 기존 터틀봇용 경유점 작업 로직이 LIMO 실차 환경에 완전 최적화되지 않아 수정이 필요하며, 효율적인 경유점 설정을 위한 GUI 위치/사진 취득 기능이 요구됨.
18. **[Patrol/Nav2 - 작업용 경유점 추가 후 실차 주행 완주 실패 (09/14 추가)]**: 오늘 경유점 작업을 진행할 신규 좌표를 획득하여 Trajectory를 구성하고 경유점 작업을 수행하며 4회 주행 테스트를 실시하였으나, 급격한 선회 및 협소 구간에서의 제어 문제로 인해 전량 주행 완주에 실패함.
19. **[Network/DDS - 임무 주행 중 네트워크 회복 직후 다음 경유지 경로 생성 실패 (09/15 추가)]**: 순찰 주행 중 Wi-Fi 음영지대를 통과하여 네트워크가 회복되는 시점에 Nav2가 다음 경유지 경로(Global Path)를 제때 생성하지 못해 주행이 실패하는 이슈 발생.
20. **[Perception/Vision - 현장 객체인식률 편차에 따른 경유점 작업 불안정 (09/15 추가)]**: 실차 주행 환경에서 조도 및 거리 영향으로 창문 및 자물쇠의 현장 인식률이 불안정하여 경유점 점검 작업 수행 시 오류 및 지연이 발생하는 문제 확인.
21. **[Nav2/Path - 벽면 인접 Waypoint 글로벌 경로 생성 실패 (09/16 추가)]**: `GridBased` 글로벌 플래너 tolerance가 0.1m로 좁아 벽면에 인접한 시설물 점검 Waypoint 접근 시 경로가 삭제되거나 생성이 실패하는 현상 발생.
22. **[Vision - 자물쇠 개폐 단일 검출 모델의 현장 오인식 (09/16 추가)]**: 현장 조도 및 거리 차이로 인해 YOLO 단독 검출 시 자물쇠 Open/Close 상태 오인식이 지속 발생.
23. **[Perception/Safety - 분실물 오탐지에 따른 잦은 주행 중단 (09/16 추가)]**: 순찰 주행 중 바닥이 아닌 벽면/원거리 노이즈나 일시적 오검출로 인해 불필요한 일시정지가 빈발하고 현장 증적 사진 보존이 요구됨.

---

## 24. 해결 방법

1. **[Vision 조치]**: 발견률과 오인식 억제의 균형점을 확보하기 위해 현재 데이터셋 기반으로 **epoch 150** 재학습 진행 중. 지갑 클래스 이미지 보강 및 데이터 증강(Augmentation) 병행.
2. **[Nav2 회전 조치]**: Local Planner 회전 파라미터(각속도 한계, 회전 반경 제약) 및 Local Costmap 허용 영역 재조정 예정.
3. **[Safety 단절 조치]**: `ros2run_safety` 노드의 Fail-Safe 정책 점검: 원격 수동 조작(`REMOTE_CONTROL`) 시에만 즉시 정지하고, 자율 순찰(`PATROL`) 중에는 온보드 독립적으로 주행을 유지하도록 통신 단절 처리 로직 검토 및 수정.
4. **[AMCL 위치 안정화 조치]**: 수동 조작(Teleop)으로 로봇을 복도 중심부로 복귀시켜 LiDAR 매칭 재수렴 확인. AMCL 이동 갱신 파라미터(`update_min_d`)를 기존 0.25m에서 **0.15m**로 단축하여 누적 오차 억제.
5. **[Costmap 반경 재조정]**: `inflation_radius`를 0.18m ~ 0.22m 수준으로 미세 하향 조정하여 좁은 복도 통과 마진 확보 계획 수립.
6. **[Vision 이상판단 데이터 보강 조치 (09/08 추가)]**: 자물쇠 Open 및 창문 Open 상태의 추가 사진 데이터셋을 긴급 수집/보강하여 재학습을 수행하고, LIMO 온보드 환경에 맞추어 변환 진행 예정.
7. **[Vision TensorRT 최적화 조치 (09/08 추가)]**: Jetson Orin Nano GPU 가속을 위해 YOLO `best.pt`를 TensorRT 엔진으로 변환하고, 현장에서 자물쇠 인식 정밀도 및 FPS 측정 실시 예정.
8. **[지도 및 Waypoint 실차 보정 조치 (09/08 추가)]**: SLAM 지도를 실제 복도/강의실 형태와 더욱 일치하도록 일부 수정하고, Waypoint 좌표를 의도에 맞게 미세 조정. AMCL/Nav2 파라미터 지속 튜닝.
9. **[RC 조종기 연동 조치 (09/08 추가, 09/09 머지 완료)]**: `feature/changmin/rc-controller-sync` 작업을 통해 수동 조종기 강제 제어 모드 구독, 전역 이벤트(`RC_REMOTE`, 우선순위 1) 및 복귀 로직을 완성하고 develop 머지 완료.
10. **[임무 시작 주행 오류 해결 조치 (09/09 추가)]**: `ros_project_waypoints.yaml`의 `class` Trajectory에서 시작점과 중복되는 첫 번째 `home` 경유점을 제거하여 `in`으로 직행하도록 수정하고, AMCL 초기 포즈 각도(`start_yaw: -1.4959`)를 보정하여 초기 기동 실패 문제 완전 해결.
11. **[LIMO 도킹 변환 및 제어/비전 보완 조치 (09/09 추가, 머지 완료)]**: 스키드 마찰 극복을 위해 최소 회전 각속도(`min_active_angular_speed_rps: 0.18 rad/s`) 보장, OpenCV 버전 호환 `solvePnP` 기반 3D 포즈 추정 및 Orbbec 카메라 토픽 연동, 근접 화각 이탈 시 단자 밀착 직행(`CONTACT_PUSH`, 0.25m 임계치) 보완 완료 (`develop` 머지 완료).
12. **[YOLO 및 TF 모델 상호 호환 조치 (09/09 추가)]**: 객체 검출(YOLO)과 상태 판정(TF) 모델 간 파이프라인 충돌을 해소하기 위해 프로세스 분리 또는 순차 추론(Sequential Inference) 구조로 상호 호환 작업 진행 중.
13. **[HMI 오디오 및 네트워크 유실 조치 (09/09 추가)]**: LIMO에 gTTS 설치 및 음성 출력 확인 완료, 모니터 스피커를 기본 오디오 장치로 구성 중. 네트워크 단절 시 GUI 원격제어와 조종기 원격제어 분기 처리 개발 진행 중.
14. **[HMI 모니터 스피커 기본 설정 스크립트 작성 (09/10 추가, 완료)]**: LIMO 부팅 시 모니터 내장 스피커가 기본 오디오 출력 싱크로 자동 설정되도록 스크립트 작업 완료.
15. **[네트워크 감시 기준 완화 및 복구 디바운스 적용 (09/10 추가, 머지 완료)]**: `network_safety_monitor`의 ping 옵션을 `ping -c 1 -W 2`로 조정하여 3~4초 내 판정하도록 최적화하고, 복구 시 연속 3회 확인(디바운스) 후에만 복구 판정 및 음성을 발생시키도록 개선. 또한 임무 주행(`MISSION`) 중 네트워크 유실 시 정지하지 않고 계속 자율 주행을 속행하도록 FSM 전이 규칙 수정 완료 (`feature/changmin/improve-network-disconnect` 머지 완료).
16. **[GUI 비상정지 토글 및 원격 조종 10Hz 스트리밍 구현 (09/10 추가, 머지 완료)]**: E-STOP 동작을 소프트웨어 모터 정지(속도 0 연속 5회 발행 및 미션 취소)로 전환하고 GUI 버튼을 '비상정지 해제(STANDBY 복귀)'로 토글되도록 구현. 방향 버튼 누름 시 10Hz 타이머를 통해 연속 `/cmd_vel`을 발행하도록 개선 (`feature/changmin/improve-gui-e-stop` 머지 완료).
17. **[CycloneDDS 세팅 및 맵/경유점 재지정 복도 완주 (09/10 추가, 완료)]**: DDS 통신 품질 개선을 위해 CycloneDDS 추가 세팅 완료, 주행용 map 및 waypoint 재지정을 통해 반대편 복도 끝까지 안정적인 이동 검증 완료.
18. **[상태이상 판단모델 오류 수정 진행 (09/10 추가, 완료)]**: 새로 만든 모델의 입력 텐서/종속성 호환성 문제를 분석하여 수정 작업 진행.
19. **[상태이상 모델 버전 최적화 및 추가 보강 계획 (09/11 추가, 진행중)]**: 모델 버전 최적화 작업을 완료하여 런타임 충돌 오류를 해결함. 자물쇠 인식률 향상을 위해 추가 데이터셋 수집 및 모델 수정 작업 진행 예정.
20. **[주행 파라미터 수정 및 Waypoint 주행 테스트 완료 (09/11 추가, 완료)]**: 실차 주행 환경에 맞추어 주행 파라미터를 수정하고 Waypoint 주행 테스트를 완료하였으며, 프로젝트 메인 브랜치에 최종 적용 예정.
21. **[LIMO 경유점 작업 로직 수정 및 GUI 편의 버튼 추가 (09/11 추가, 진행중)]**: `feature/changmin/improve-waypoint-task` 브랜치에서 LIMO 맞춤형 경유점 작업 로직 수정 진행 중이며, GUI에 경유점 위치와 사진을 편리하게 취득하는 버튼 추가(부분 완료) 후 실차 테스트 예정.
22. **[수정 주행 파라미터 develop 머지 및 적용 (09/14 추가, 완료)]**: DWB Local Planner 전환, 속도 상향(0.7 m/s) 및 가감속도(1.0 m/s²) 슬립 방지 하향, Costmap inflation 0.4m, AMCL laser_max_range 8.0m 등을 담은 최신 `navigation_params.yaml`을 develop 브랜치에 정식 반영 완료 (`fdc1388`).
23. **[주행 실패 지점 버퍼 경유점 추가 및 작업 안정화 (09/14 추가, 진행중)]**: 주행 실패가 발생한 위치에 로봇 이동 궤적을 부드럽게 유도하는 완충용 버퍼(Buffer) 경유점을 추가하고, 시설물 체크 작업 대기 시간을 8초로 조정(`a182d4c`)하여 실차 주행 완주율을 높이는 작업 진행 중. 또한 비전 기반 시설물 중앙 정렬 제어기(`9782b61`)와 분실물 탐지 정지(`2dd111a`)를 연동하여 안정화 지속.
24. **[CycloneDDS 설정 튜닝 및 경로 재계획 안정화 (09/15 추가, 진행중)]**: 임무 주행 중 네트워크 회복 직후 경로 생성 실패 방지를 위해 LIMO의 CycloneDDS DDS 설정을 수정 보완하였으며, 수정 후 엘리베이터 반대쪽 복도 코스 3회 중 2회 완주를 확인하고 추가 검증 진행 중.
25. **[경유점 점검 대상 최적화(소화기·쓰레기통 집중) 및 비전 정렬 스캔 범위 확장 (09/15 추가, 완료)]**: 현장 인식률이 확실한 소화기와 쓰레기통을 중심으로 경유점 점검 타깃을 집중 최적화하고, 비전 기반 시설물 중앙 정렬 P제어기의 좌우 스캔 범위를 확장(`7ec7475`)하여 작업 안정성 확보.
26. **[분실물 탐지 즉시 정지 및 관제 GUI 팝업 확인/순찰 재개 연동 완성 (09/15 추가, 완료)]**: 순찰 주행 중 YOLO 분실물 탐지 시 즉각 속도 0 제동 및 `WAIT_ADMIN` 상태 전이 후, 관제 GUI 화면에 스냅샷 팝업을 표출하고 관리자 확인 시 주행을 재개하는 파이프라인 연동 완료.
27. **[소형 LIMO 디스플레이 대응 GUI 다이얼로그 최적화 및 카메라 레이아웃 개선 (09/15 추가, 완료)]**: 800x480 해상도의 LIMO 온보드 스크린에서도 시설물 이상 다이얼로그가 잘 보이도록 크기와 폰트를 최적화(`26067c9`)하고, 카메라 스트리밍 위젯의 좌우 검은 여백을 최소화(`7c11d97`)하여 현장 시인성 개선 완료.
28. **[Nav2 5차 파라미터 튜닝 및 경로 생성 안정화 (09/16 추가, 완료)]**: `planner_server.GridBased.tolerance`를 0.4m로 상향하여 경로 삭제를 방지하고, DWB `max_vel_x`를 0.50m/s로 안정화, `acc_lim_theta` 1.6 rad/s², `BaseObstacle.scale` 1.5, behavior server `max_rotational_vel` 0.40 rad/s를 적용하여 실차 회전 긁힘 방지 및 주행 안정성 확보 완료.
29. **[Keras 2차 분류 모델 연동 및 8초 관측 판정 구현 (09/16 추가, 머지 완료)]**: YOLO로 자물쇠 바운딩 박스를 검출 후 224x224 RGB로 크롭하여 Keras 2차 분류 모델(`lock_classifier_limo_3112.keras`)로 Open/Close를 판정하는 2단계 파이프라인 구축. 8초 관측 시간 동안 Open/Closed $\ge 2$회 누적 판정 로직 적용 완료 (`feature/changmin/improve-waypoint-task` 머지 완료).
30. **[분실물 다중 필터링 및 로컬 사진 자동 저장 연동 (09/16 추가, 머지 완료)]**: `LostObjectFilter`에 클래스별 신뢰도 임계치, 상단 40% 제외 바닥 ROI(`min_y_ratio: 0.4`), 최소 면적(900 px), 8프레임 중 2회 확정 로직을 도입하여 오탐지를 원천 차단하고, 확정 시 `lost_object/{class}_{timestamp}.jpg`로 자동 저장 및 GUI `/resume_patrol` 연동 완료 (`feature/csm/lost-item-detection` 머지 완료).
31. **[관제 GUI 조종기 위치 및 사진 저장 기능 버튼 추가 (09/16 추가, 완료)]**: 관제 GUI RC 수동 조종 모드 시 로봇의 현재 위치 좌표 및 카메라 사진을 즉시 획득·저장할 수 있는 편의 버튼 구현 완료.

---

## 25. 향후 개선 방향

- 복도 환경 전용 AMCL 센서 모델 파라미터 튜닝 및 특징점 보강.
- 비전-미션 파이프라인의 엔드투엔드(End-to-End) 연동 시험 및 TensorRT 최적화 가속.
- 6개 Trajectory(`AllTask`, `ALL`, `TaskSection 1~4`) 기반 시연 및 최종 기술 명세서/발표 자료 기반 프로젝트 완료 보고.
