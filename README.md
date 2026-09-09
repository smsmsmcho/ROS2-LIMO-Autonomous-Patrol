# LIMO 로봇 시스템

---

## 1. 팀 소개

- **팀명**: ros2run
- **팀 구성 및 역할 분담**:
  - **박창민**:
  - **조성민**:
  - **박준영**:
  - **한예훈**:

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

- LIMO 실차 환경을 반영한 2D SLAM 지도(`mod_project_map.pgm`, `mod_project_map.yaml`) 작성 및 적용 완료.
- 실제 복도 및 강의실 구조와의 형상 일치도를 높이고 AMCL 위치 추정 안정성을 개선하기 위해 실측 기반 지도 미세 수정 작업 진행 중.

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

---

## 13. Waypoint 20개

- `src/ros2run_patrol/waypoints/ros_project_waypoints.yaml`에 최소 20개 이상의 Waypoint 좌표 및 헤딩(Yaw) 정의 완료.
- 09/08 주행 테스트 결과를 바탕으로, 로봇의 자연스러운 선회와 복도 통과를 위해 일부 Waypoint의 목표 좌표 및 접근 각도 미세 보정 작업 진행 중.

---

## 14. Trajectory 4개

- `Traj1` (기본 순찰), `Traj2` (시설물 점검 순찰), `Traj3` (분실물 탐색 순찰), `Traj4` (복귀/도킹 연계 순찰) 4대 궤적 구성 완료.

---

## 15. YOLO Dataset

- **시설물 및 분실물 클래스 구성**:
  - 분실물: 지갑(Wallet), 스마트폰, 무선 이어폰 등
  - 시설물: 도어/창문, 자물쇠(Lock)
- **2026-09-08 데이터셋 업데이트**:
  - 자물쇠 클래스 현장 데이터 추가 수집 및 라벨링 완료.
  - TensorFlow 이상 판단(시설물 점검) 모델용 자물쇠 Open/Close 및 창문 Open/Close 상태 데이터셋 수집 착수 (현재 Open 상태 데이터셋 수량 부족으로 집중 추가 확보 진행 중).

---

## 16. YOLO 학습 결과

- **신규 데이터셋 모델 2종 성능 비교 (2026-09-07)**:
  - **Model v2 (Epoch 100)**: 객체 발견률(Recall) 우수 (미탐지 적음)
  - **Model v2 (Epoch 200)**: 오인식 억제(Precision) 우수 (오탐지 적음)
  - **분석**: mAP50-95 기준 두 모델 간 종합 성능 차이는 미미하나, 두 모델 공통으로 '지갑(Wallet)' 객체의 탐지율이 현저히 저조함.
- **2026-09-08 모델 생성 및 평가 결과**:
  - **YOLO Detection 모델**: 자물쇠 클래스를 추가한 최종 YOLO 가중치(`best.pt`) 생성 완료. 객체 인식률이 대폭 개선되었으며, 자물쇠 현장 인식률 검증 및 Jetson Orin Nano TensorRT 최적화 대기 중.
  - **TensorFlow 이상 상태 판단 모델**: 시설물 점검(자물쇠/창문 상태 판정)용 TensorFlow 분류 모델 생성 완료. 그러나 train/valid 데이터셋 내 자물쇠/창문 Open 사진 부족으로 모델 추론 정확도가 낮아, 추가 데이터 확보 후 재학습 예정.

---

## 17. ROS 2 YOLO 연동

- **실시간 비전 스트림 연동**: 관제 GUI(`ros2run_gui`) 메인 노드의 카메라 토픽을 `/camera/color/image_raw/compressed`로 연동 최적화.
- **TensorRT 변환 파이프라인 준비**: Jetson Orin Nano 환경에서 실시간 15 FPS 이상 유지를 위해 YOLO `best.pt` 가중치의 ONNX 변환 및 TensorRT 엔진 최적화 대기 중.

---

## 18. Mission Manager

- **패키지 머지 완료**: `ros2run_mission` 패키지가 `develop` 브랜치에 머지 완료 (`feature/changmin/mission-manager` -> `develop`).
- **인터페이스 연동**:
  - 미션 상태 발행: `/mission_status` (`ros2run_interfaces/msg/MissionStatus`)
  - 미션 제어 서비스: `/start_mission`, `/cancel_mission`
  - 원격 관제 GUI(`ros2run_gui`), `robot_state_manager`, `test_cli`와의 상호 연동 완료.
- **RC 조종기 동기화 진행**: `feature/changmin/rc-controller-sync` 브랜치에서 RC 조종기 제어 모드 구독, 강제 원격 제어 전역 이벤트 및 복귀 로직 연동 작업 진행 중.

---

## 19. Wi-Fi 단절 대응

- **모니터링 메커니즘**:
  1. 리눅스 라우팅 테이블(`/proc/net/route`)에서 Default Gateway IP 자동 추출 후 1초 주기로 PING 체크.
- **Fail-Safe 시퀀스**:
  - 연속 3회 실패 감지 시 즉시 `/cmd_vel` (선속도 0, 각속도 0) 발행하여 로봇 안전 정지.
  - FSM에 `CONNECTION_LOST` 이벤트 디스패치 및 경고 LED 활성화.
  - Wi-Fi 재연결 감지 시 자동으로 통신 상태를 복구하고 순찰 재개 대기.

---

## 20. 자동 실행

- **LIMO PRO 하드웨어 통합 브링업 Launch 구축 완료**:
  - `src/ros2run_bringup/launch/limo_hardware.launch.py` 추가: LIMO Base(모터/오돔/배터리), LIMO Description(URDF/TF), YDLiDAR(`/scan`), Robot Localization(EKF), Orbbec Camera 통합 실행.
  - `src/ros2run_bringup/launch/bringup.launch.py`에 `use_hardware:=true` 옵션을 추가하여 단일 명령어 원터치 시스템 기동 완성.
- **시각화 뷰어 런치 추가**: `src/ros2run_bringup/launch/rviz.launch.py`를 통해 지도, 스캔, Costmap, AMCL 포즈 시각화 지원.
- **프로세스 무중단 관리**: `pm2` 및 `tmux` 기반 자동 브링업 구성 완료.

---

## 21. 실제 서비스 시연

- LIMO 실차 상에 프로젝트 소스 설치 및 브링업 완료.
- 경유점 주행 테스트 및 RC 조종기 강제 제어 상태 전환 테스트 착수.

---

## 22. 시험 결과

- 상세 시험 보고서: [`docs/test/02_test_reports.md`](./docs/test/02_test_reports.md) 참조.
- **2026-09-07 1차 주행 (T-007, T-011)**: corridor A 직후 회전 불가 발생, EV A $\rightarrow$ corridor C 이동 중 Wi-Fi 끊김으로 로봇 정지.
- **2026-09-07 2차 주행 (T-007, T-001)**: corridor A $\rightarrow$ corridor B 이동 중 AMCL 추정 위치가 강의실 내부로 점프(수동 조작 복귀로 재수렴 확인).
- **2026-09-08 실차 브링업 및 모델 시험 (T-012, T-009)**: 하드웨어 통합 브링업 원터치 기동 확인, 자물쇠 추가 최종 YOLO 모델 및 TensorFlow 모델 생성 평가 완료. 주행 중 위치 급변 튐 현상 지속 모니터링.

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
9. **[RC 조종기 연동 조치 (09/08 추가)]**: `feature/changmin/rc-controller-sync` 작업을 통해 수동 조종기 강제 제어 모드 구독, 전역 이벤트 및 복귀 로직을 완성하고 LIMO 실차에서 테스트 진행.

---

## 25. 향후 개선 방향

- 복도 환경 전용 AMCL 센서 모델 파라미터 튜닝 및 특징점 보강.
- 비전-미션 파이프라인의 엔드투엔드(End-to-End) 연동 시험 및 TensorRT 최적화 가속.
- 다중 궤적(4 Trajectory) 자동 순환 및 배터리 저하 시 실시간 도킹 시퀀스 완성.
