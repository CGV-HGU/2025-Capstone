# 2026-11-28~29 구름다리(`c_bridge_01~20`, 세트 A) 현장 판정 및 실패 원인 정정 기록

- **정리 일자**: 2026-11-30
- **대상 데이터**: 2026-11-28~29 촬영 구름다리 세션 (`c_bridge_01 ~ c_bridge_20`, 총 20회, 장애물: 파란색 원통형 청소통, 목표 거리: 전방 10.0m, 타임아웃: 120s)
- **연동 근거 CSV**:
  - 모델/프로세스 로그 감사: [`navigation_2026-11-28_29_model_log_audit.csv`](../../analysis/evidence/navigation_2026-11-28_29_model_log_audit.csv)
  - 현장 판정 정정 CSV: [`c_bridge_2026-11-28_29_field_adjudication.csv`](../../analysis/evidence/c_bridge_2026-11-28_29_field_adjudication.csv)

---

## 1. 핵심 판정 요약 (장애물 통과 vs 최종 목표 도달)

소프트웨어 로그(`nav2_status`) 상으로는 20회 중 **15회 `SUCCEEDED` / 5회 `CANCELED`(`02, 04, 07, 16, 19`)**로 기록되었으나, 현장 실험자 확인 결과 `CANCELED` 5회의 실제 물리적 원인은 아래 두 카테고리로 명확히 구분됩니다:

1. **장애물 통과 성공 후 Goal 위치 불가로 인한 종료 (`2건`: `c_bridge_02`, `c_bridge_07`)**
   - 로봇이 구름다리 중앙의 파란색 통 장애물은 **충돌 없이 정상적으로 회피·통과(Obstacle Clearance = PASSED)**함.
   - 그러나 출발 시점의 미세한 헤딩(yaw) 각도 또는 오도메트리 누적 오차로 인해 전방 10m 상대 목표(`goal_pose`) 자체가 구름다리 벽면/기둥 등 **물리적으로 로봇이 도달할 수 없는 위치에 찍혀**, 장애물 통과 이후 최종 목표점 진입 단계에서 도달 불가로 중단(`CANCELED`)됨.
2. **실제 주행/회피 실패 (`3건`: `c_bridge_04`, `c_bridge_16`, `c_bridge_19`)**
   - **장애물 충돌 (`2건`: `c_bridge_04`, `c_bridge_19`)**: 주행 중 장애물(파란 통)과 물리적으로 부딪혀(접촉) 각각 40.0초, 25.7초 시점에 중단됨 (`OBSTACLE_COLLISION`).
   - **경로 탐색 실패로 인한 유턴 (`1건`: `c_bridge_16`)**: 장애물 전방에서 전진 우회 경로 탐색(재계획)에 실패하여 로봇이 반대 방향으로 유턴(U-turn)하는 바람에 47.7초 시점에 중단됨 (`PATH_PLANNING_UTURN`).

---

## 2. 평가 지표별 집계표 (논문 서술용)

모델 구간(기존 모델 `best_openvino_model` vs 햇빛 모델 `best_sunlight_openvino_model`) 및 평가 기준에 따른 정확한 집계는 다음과 같습니다:

| 구분 | 총 시도 | ① 장애물 회피·통과 성공 (Obstacle Clearance) | ② Nav2 10m 최종 Goal 완료 (`SUCCEEDED`) | 통과 후 Goal 위치 불량 (`02, 07`) | 장애물 충돌 (`04, 19`) | 경로 탐색 실패 유턴 (`16`) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **전체 20회 (`c_bridge_01~20`)** | 20회 | **17 / 20 (85.0%)** | **15 / 20 (75.0%)** | 2회 (`02, 07`) | 2회 (`04, 19`) | 1회 (`16`) |
| **기존 모델 단독 (`01~04, 06~16`)** | 15회 | **13 / 15 (86.7%)** | **11 / 15 (73.3%)** | 2회 (`02, 07`) | 1회 (`04`) | 1회 (`16`) |
| **햇빛 모델 v2 (`05, 17~20`)** *(참고)* | 5회 | **4 / 5 (80.0%)** | **4 / 5 (80.0%)** | 0회 | 1회 (`19`) | 0회 |

> **논문 반영 포인트**:
> - **장애물 회피 성공률(Obstacle Clearance Rate)**과 **최종 10m Goal 도달 성공률(End-to-End Goal Completion Rate)**을 구분하여 보고할 수 있음.
> - 기존 모델(`best_openvino_model`) 기준 15회 중 **13회(86.7%)가 장애물을 성공적으로 통과**했으며, 그중 2회(`c_bridge_02`, `c_bridge_07`)는 단안 V-LiDAR의 장애물 미검출이 아니라 **SLAM 없는 상대 오도메트리 기반 10m 목표 투영(dead-reckoning goal projection)으로 인해 목표점이 벽면/도달 불가 구역에 놓인 시스템 한계**임을 Discussion에서 명확히 설명할 수 있음.

---

## 3. 회차별 상세 정정 내역 (`c_bridge_01 ~ 20`)

| 회차 ID | 촬영 일자 | 소요 시간 | 로드된 모델 | Nav2 로그 | 장애물 통과 여부 | 최종 현장 판정 및 실패 원인 |
| :--- | :---: | :---: | :--- | :---: | :---: | :--- |
| **`c_bridge_01`** | 11/28 | `51.5s` | `best_openvino_model` | `SUCCEEDED` | ✅ **통과** | 정상 회피 및 목표 도달 성공 |
| **`c_bridge_02`** | 11/28 | `57.6s` | `best_openvino_model` | `CANCELED` | ✅ **통과** | ⚠️ **장애물 통과 성공 / Goal 위치 도달 불가**: 장애물은 피해서 지나갔으나 goal이 도달 불가능한 위치에 찍혀 중단 |
| **`c_bridge_03`** | 11/28 | `49.5s` | `best_openvino_model` | `SUCCEEDED` | ✅ **통과** | 정상 회피 및 목표 도달 성공 |
| **`c_bridge_04`** | 11/28 | `40.0s` | `best_openvino_model` | `CANCELED` | ❌ **실패** | ❌ **장애물 충돌**: 장애물(파란 통)에 부딪혀 40.0초 시점 중단 |
| **`c_bridge_05`** | 11/29 | `88.7s` | `best_sunlight_openvino_model` | `SUCCEEDED` | ✅ **통과** | 정상 회피 및 목표 도달 성공 (11/29 재촬영) |
| **`c_bridge_06`** | 11/28 | `43.9s` | `best_openvino_model` | `SUCCEEDED` | ✅ **통과** | 정상 회피 및 목표 도달 성공 |
| **`c_bridge_07`** | 11/28 | `64.6s` | `best_openvino_model` | `CANCELED` | ✅ **통과** | ⚠️ **장애물 통과 성공 / Goal 위치 도달 불가**: 장애물은 피해서 지나갔으나 goal이 도달 불가능한 위치에 찍혀 중단 |
| **`c_bridge_08`** | 11/28 | `112.1s` | `best_openvino_model` | `SUCCEEDED` | ✅ **통과** | 정상 회피 및 목표 도달 성공 |
| **`c_bridge_09`** | 11/28 | `36.0s` | `best_openvino_model` | `SUCCEEDED` | ✅ **통과** | 정상 회피 및 목표 도달 성공 |
| **`c_bridge_10`** | 11/28 | `50.6s` | `best_openvino_model` | `SUCCEEDED` | ✅ **통과** | 정상 회피 및 목표 도달 성공 |
| **`c_bridge_11`** | 11/28 | `64.3s` | `best_openvino_model` | `SUCCEEDED` | ✅ **통과** | 정상 회피 및 목표 도달 성공 |
| **`c_bridge_12`** | 11/29 | `103.3s` | `best_openvino_model` | `SUCCEEDED` | ✅ **통과** | 정상 회피 및 목표 도달 성공 |
| **`c_bridge_13`** | 11/29 | `105.9s` | `best_openvino_model` | `SUCCEEDED` | ✅ **통과** | 정상 회피 및 목표 도달 성공 |
| **`c_bridge_14`** | 11/29 | `35.0s` | `best_openvino_model` | `SUCCEEDED` | ✅ **통과** | 정상 회피 및 목표 도달 성공 |
| **`c_bridge_15`** | 11/29 | `43.3s` | `best_openvino_model` | `SUCCEEDED` | ✅ **통과** | 정상 회피 및 목표 도달 성공 |
| **`c_bridge_16`** | 11/29 | `47.7s` | `best_openvino_model` | `CANCELED` | ❌ **실패** | ❌ **경로 탐색 실패 유턴**: 전방 우회 경로 탐색 실패로 로봇이 유턴(U-turn)하여 47.7초 시점 중단 |
| **`c_bridge_17`** | 11/29 | `34.6s` | `best_sunlight_openvino_model` | `SUCCEEDED` | ✅ **통과** | 정상 회피 및 목표 도달 성공 |
| **`c_bridge_18`** | 11/29 | `34.9s` | `best_sunlight_openvino_model` | `SUCCEEDED` | ✅ **통과** | 정상 회피 및 목표 도달 성공 (`sun2_` 학습셋 중복) |
| **`c_bridge_19`** | 11/29 | `25.7s` | `best_sunlight_openvino_model` | `CANCELED` | ❌ **실패** | ❌ **장애물 충돌**: 장애물(파란 통)에 부딪혀 25.7초 시점 중단 (`sun2_` 학습셋 중복) |
| **`c_bridge_20`** | 11/29 | `96.9s` | `best_sunlight_openvino_model` | `SUCCEEDED` | ✅ **통과** | 정상 회피 및 목표 도달 성공 (`sun2_` 학습셋 중복) |
