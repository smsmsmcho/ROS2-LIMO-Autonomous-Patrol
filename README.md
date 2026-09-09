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

---

## 11. 지도 편집 내용

---

## 12. Nav2 튜닝

2026-09-07 LIMO 실차 주행 시험에 따른 파라미터 튜닝 내역:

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

---

## 13. Waypoint 20개

---

## 14. Trajectory 4개

---

## 15. YOLO Dataset

---

## 16. YOLO 학습 결과

- **신규 데이터셋 모델 2종 성능 비교 (2026-09-07)**:
  - **Model v2 (Epoch 100)**: 객체 발견률(Recall) 우수 (미탐지 적음)
  - **Model v2 (Epoch 200)**: 오인식 억제(Precision) 우수 (오탐지 적음)
  - **분석**: mAP50-95 기준 두 모델 간 종합 성능 차이는 미미하나, 두 모델 공통으로 '지갑(Wallet)' 객체의 탐지율이 현저히 저조함.
  - **향후 조치**: 발견률과 오인식 억제의 최적 균형을 위해 **epoch 150**으로 재학습 진행 후 최종 모델 선정 및 TensorRT 최적화 예정.

---

## 17. ROS 2 YOLO 연동

---

## 18. Mission Manager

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

- 로봇 전원 인가 시 자동 Bringup 및 프로세스 무중단 관리를 위해 **`tmux`** 및 **`pm2`** 초기 환경 구축 완료.
- Bringup 관련 추가 노드 구동 쉘 스크립트에 프로세스 자동 실행 설정 통합 완료.

---

## 21. 실제 서비스 시연

---

## 22. 시험 결과

- 상세 시험 보고서: [`docs/test/02_test_reports.md`](./docs/test/02_test_reports.md) 참조.
- **2026-09-07 1차 주행 (T-007, T-011)**: corridor A 직후 회전 불가 발생, EV A $\rightarrow$ corridor C 이동 중 Wi-Fi 끊김으로 로봇 정지.
- **2026-09-07 2차 주행 (T-007, T-001)**: corridor A $\rightarrow$ corridor B 이동 중 AMCL 추정 위치가 강의실 내부로 점프(수동 조작 복귀로 재수렴 확인).

---

## 23. 개발 과정에서 발생한 문제

1. **[Vision - YOLO 지갑 객체 탐지율 저조]**: 새 데이터셋으로 epoch 100/200 학습을 진행했으나, 두 모델 모두 '지갑' 객체 검출률이 현저하게 낮음.
2. **[Nav2 - 1차 주행 중 회전 불가]**: corridor A 통과 직후 로봇이 다음 Waypoint 추종을 위한 급격한 헤딩 회전(뒤돌아보기)을 수행하지 못하고 정체됨.
3. **[Safety - Wi-Fi 단절 시 자율주행 정지]**: EV A $\rightarrow$ corridor C 구간 음영 지역에서 Wi-Fi 단절 시 온보드 자율주행을 지속하지 못하고 로봇이 정지함 (`SR-011` 기준 위배 현상).
4. **[Localization - AMCL 위치 튐]**: 2차 주행 중 corridor A $\rightarrow$ B 복도 이동 시 LIMO의 AMCL 추정 위치가 벽 너머 강의실 내부로 급격히 튀는(점프) 현상 발생.
5. **[Costmap - 인플레이션 반경 과대]**: `inflation_radius`를 0.25m로 조정한 후 Costmap 상 장애물 판정이 너무 비대해져 협소 통로 주행 경로 생성이 저해됨.

---

## 24. 해결 방법

1. **[Vision 조치]**: 발견률과 오인식 억제의 균형점을 확보하기 위해 현재 데이터셋 기반으로 **epoch 150** 재학습 진행 중. 지갑 클래스 이미지 보강 및 데이터 증강(Augmentation) 병행.
2. **[Nav2 회전 조치]**: Local Planner 회전 파라미터(각속도 한계, 회전 반경 제약) 및 Local Costmap 허용 영역 재조정 예정.
3. **[Safety 단절 조치]**: `ros2run_safety` 노드의 Fail-Safe 정책 점검: 원격 수동 조작(`REMOTE_CONTROL`) 시에만 즉시 정지하고, 자율 순찰(`PATROL`) 중에는 온보드 독립적으로 주행을 유지하도록 통신 단절 처리 로직 검토 및 수정.
4. **[AMCL 위치 안정화 조치]**: 수동 조작(Teleop)으로 로봇을 복도 중심부로 복귀시켜 LiDAR 매칭 재수렴 확인. AMCL 이동 갱신 파라미터(`update_min_d`)를 기존 0.25m에서 **0.15m**로 단축하여 누적 오차 억제.
5. **[Costmap 반경 재조정]**: `inflation_radius`를 0.18m ~ 0.22m 수준으로 미세 하향 조정하여 좁은 복도 통과 마진 확보 계획 수립.

---

## 25. 향후 개선 방향
