# 2026-12-02 · PC 내 미활용 데이터(RGB-D/LiDAR/파일럿 원 bag) 및 §2.4 필터 재생 확인

- **점검 목적**: 추가 실차 없이 PC(`/home/cgv`)에 남아 있는 bag·백업에서 미활용 정지 GT / RGB-D / 물리 2D LiDAR 데이터 유무와 GPT §2.4(탈락·지연 관측값의 실장애물 vs 반사광 노이즈 시각 판독) 가능 여부를 확인.

---

## 1. PC 전체 bag 토픽 및 백업 스캔 결과 (`161+ metadata.yaml`, `rosbags_22_trials.tar.gz`)

- **스캔 경로**: `/home/cgv/data`, `/home/cgv/backups`, `/home/cgv/bs_ws/data`, `/home/cgv/ros2_ws`, `/home/cgv/ICCAS-IJCAS-2026`, `/home/cgv/.local/share/Trash/files`, `/home/cgv/data/rosbags_22_trials.tar.gz` (`minimal_A_scen1_run01..20`, `vlidar_run01..02`).
- **관측된 전체 고유 ROS 토픽**:
  `/camera/image_raw`, `/camera_info`, `/cmd_vel`, `/floor_detector`, `/follow_path/_action/status`, `/global_costmap/costmap`, `/image_raw`, `/image_raw/compressed`, `/initialpose`, `/joint_states`, `/lidar_channel_distances`, `/local_costmap/costmap`, `/local_costmap/costmap_updates`, `/local_plan`, `/navigate_to_pose/_action/status`, `/odom`, `/plan`, `/rosout`, `/scan`, `/tf`, `/tf_static`, `/ugv/detection_target`, `/ugv/gimbal_cmd`, `/ugv/joint_states`, `/ugv/latency_stamps`, `/voltage`.
- **RGB-D(`depth`/`pointcloud`) · 물리 2D LiDAR(`scan` 외) · 초음파(`sonar`/`ultra`) 토픽**: **0건**.
- **미사용 bag 확인**: `vlidar_hall_oblique_check_20261130_165108` (`503` RGB, `139` `/scan`, 11/30 팔각정 사선 사전체크; 본문 미수록) 외에 새로운 GT/RGB-D/LiDAR 원자료는 없음. (`data_fsd_cam_20261123.tar.gz`에는 모델·LUT·캘리브레이션 YAML만 포함)

---

## 2. GPT §2.4 (필터 탈락·지연 관측값 시각 판독) 확인

1. **11/26 이동 파일럿 1–2 (`nav_bridge_01`, `nav_bridge_02`) 원 bag 유무**:
   - 이동 주행 원 bag은 PC 및 백업에 남아 있지 않음 (`ESM_2.zip` 내 `bridge_pilot_1.npz`, `bridge_pilot_2.npz` 파생 배열과 `ESM_1.pdf` S4/S6/S9 · `bridge_pilot_odom.pdf`만 잔존; `.local/share/Trash/files/nav_bridge_01` 및 `data/jint_sources/bridge_static_20261126`은 `cmd_vel=0` 정지 사전체크 bag임).
   - 따라서 파일럿 1–2의 탈락 프레임(`109`, `107`건) 자체의 원 RGB 판독은 불가.
2. **보존된 60개 bag(RGB+`/scan` 완비)을 통한 대체 §2.4 시각 분류 가능성 검증 (`replay_scan_filter.py` 시험 실행)**:
   - `nav_c_bridge_14` (초기 `25 s`, `122` 프레임): `withheld_onsets=22` 중 확정 `16`(중앙 `233.96 ms`, p95 `536.11 ms`), 미확정 종료 `6`(전부 1프레임). 평균 인접 거리 변화 `0.3115 → 0.2590 m`.
   - `nav_class5_20` (초기 `25 s`, `204` 프레임): `withheld_onsets=48` 중 확정 `31`(중앙 `101.72 ms`, p95 `234.27 ms`), 미확정 종료 `17`(1프레임 `16`, 다중프레임 `1`). 평균 인접 거리 변화 `0.1925 → 0.1548 m`.
   - 결론: 보존된 60개 bag에는 원 RGB와 스캔이 모두 남아 있으므로, 원고에서 탈락·지연 에피소드를 **해당 프레임 RGB로 역투영해 실장애물 vs 바닥 반사/노이즈로 시각 분류**하는 무실차 보강은 기술적으로 즉시 가능.

---

## 3. §2.4 전수 재추출 및 추가 검증 (2026-12-02 후속 확인)

실행 스크립트: [audit_withheld_channel_rgb.py](../analysis/audit_withheld_channel_rgb.py)

1. **`class5_20` 17건(초기 25초 클립) → 13건(전체 활성 목표 구간) 차이 원인 규명**
   - `replay_scan_filter.py` (`--start 0 --seconds 25`, 204프레임)와 `audit_withheld_channel_rgb.py` (전체 활성 목표 구간, 1,240프레임)에서 `onset_timing`(`scan_filter_metrics.py`)과 `find_unconfirmed_withheld_episodes`를 교차 검증한 결과, 판정 로직/프레임 샘플링 버그 없이 두 함수가 **동일 구간에서 완전히 같은 건수**(25초 클립 `17`, 전체 목표 `13`)를 반환함을 확인.
   - `class5_20`은 `goal_accepted_time_ns`가 `bag_t = 4.424 s`이므로, 활성 목표 워밍업(1.0 s) 종료 시각이 `bag_t = 5.424 s` (`goal_t = +1.000 s`)입니다. 초기 25초 테스트의 `17`건 중 **4건(`ch=82/83/84`, `bag_t = 4.797–5.297 s`, `goal_t = +0.373~+0.873 s`, 모두 1프레임·9.624–9.984 m)** 이 목표 수락 후 1초 워밍업 구간 안에 들어가 제외되었고, 나머지 `#01–#13`은 1:1 동일하며 `bag_t = 22.865 s` 이후 목표 종료(`152.054 s`)까지는 추가 미확정 탈락이 `0`건이었습니다.

2. **`0.1–5.0 m` Nav2 마킹 대역 단독 집계 (`find_marking_band_missed_episodes`, 전체 활성 목표 구간·초기 1 s 제외)**
   - **정의**: 원시 거리가 `0.1–5.0 m`에 진입한 뒤 빠져나갈 때까지(`start > 0`, 우측 중도절단 제외) 필터 출력이 끝내 `<= 5.0 m`에 도달하지 못한 에피소드 ([marking_band_missed_draft.csv](../analysis/evidence/marking_band_missed_draft.csv)).
   - **`c_bridge_14` (171프레임, 총 원시 `<=5.0 m` 에피소드 786건)**:
     - 미출력 `102`건 (`1`프레임 `92`, `2+`프레임 `10`, `3+`프레임 **`0`**; 별도 `start=0` 1프레임 `3`건).
     - 원인 분류: **트랙 미등록/완전 억제(`track_withheld`) `0`건**, **전부(`102/102`) 기존 `>5.0 m` 추적 트랙의 EMA 관성 지연(`ema_lag_above_5m`)**.
     - `2+`프레임 `10`건(모두 `2`프레임): `raw_min = 4.021–4.989 m`, `filt_min = 5.031–5.623 m`. ([marking_band_2plus_contact_sheet.png](../analysis/evidence/marking_band_2plus_contact_sheet.png) 육안 확인: 반사광/햇빛 홀 `6`건, 벽면/코너 경계 `2`건, 바퀴 달린 파란 쓰레기통(`blue bin`) 하단/바퀴 `2`건 `4.399/4.633 m` → `filt 5.251/5.039 m`). (`1`프레임 최대 근접 `2.179 m` @ `t=33.21 s`).
   - **`class5_20` (1,240프레임, 총 원시 `<=5.0 m` 에피소드 745건)**:
     - 미출력 `24`건 (`1`프레임 `21`, `2+`프레임 `3`, `3+`프레임 **`0`**).
     - 원인 분류: **`track_withheld` `0`건**, **전부(`24/24`) `ema_lag_above_5m`**.
     - `2+`프레임 `3`건(모두 `2`프레임): `raw_min = 4.805–4.982 m`, `filt_min = 5.000–5.069 m` (3건 모두 사물함/벽 모서리·문틀 경계).

3. **패키징 보호 확인**: [ESM_2.zip](../analysis/evidence/ESM_2.zip) (57개 항목) 및 [JINT_draft_source.zip](../manuscript/JINT_draft_source.zip) (18개 항목)에 `withheld_lost_*`·`marking_band_*`·`conversation/` 파일이 혼입되지 않음을 재확인.
