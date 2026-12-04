# JINT 초안 9 (`V-lidar초안_9.pdf`) 통합 수정 계획서 · 2026-12-04 (20회 통일 확정판)

- **기준 판본**: `V-lidar초안_8.pdf` (19쪽, 커밋 `892c2fa`) + 팀원 정제안(`24f1656` Option B) 통합
- **문서 목적**: **주행 코호트 5종(`DS-H1`, `DS-B1`, `DS-C1`, `DS-B2`, `DS-H2`)을 100% 실제 존재하는 독립 rosbag 기준 `20`회씩 완벽히 통일**하고, 탐색적/단발성 항목(`DS-P0`, `DS-H3` 주행 2회)을 정리하기 위한 `V-lidar초안_9.pdf` 수정 계획이다. *(현재 `main.tex`와 PDF는 아직 수정하지 않은 상태.)*

---

## 0. 이미 완료된 항목 (`V-lidar초안_8.pdf`, `892c2fa` 기반영)

- 방안 A (`nc=2`, `names={0:'floor', 1:'unused'}`, 가중치 해시 불변, `0.0 mm` / `300/300` 일치 검증) 및 `channel 0/1` 디버깅 표현 전면 제거
- 초음파·근접 센서 5곳 삭제 및 단안 기하 한계 정리
- `Table 2` `Dates` 열 삭제 및 Tables 1·2·3·5·6·7·8·9 가독성 전면 개편 (`Table 5` `CPU 4T (s)` 포함)
- 본문 약어 4종 풀이 (`DA-V2`, `IR`, `RSS; VmHWM`, `IQR`) 및 `ESM_1.pdf` `S3–S11` ID 병기·`Fig. S11(a)` 인물 크롭

---

## 1. 사전 검증 완료 — 휴지통 백업 복구로 `DS-C1` 실제 녹화 `20`개(10 + 10) 완결

11월 27일 당일 `~/.local/share/Trash/files/` 백업을 전수 조사하고 [`audit_class5.py`](../analysis/audit_class5.py) 무결성 검사를 실행한 결과, **허위·가공 없이 실제 존재하는 서로 다른 독립 녹화 rosbag 20개(`90 s` 10회 + 제한 해제 `10`회)** 로 `DS-C1`을 완결할 수 있음을 확인했다.

* **왜 `run 05`가 없었는가**: `04` 종료(`16:04:35`)~`06` 출발(`16:05:13`) 사이 초기화 중단으로 `class5_05` 녹화 자체가 생성되지 않았다.
* **휴지통에서 확인된 실제 완전 주행 rosbag 3건 (`audit_class5.py` 통과 완료)**:
  1. **`nav_class5_04` (`16:04:04`, `timeout = 90.0 s`)**: `60.70 s` `operator_interrupt` (`1,099` RGB, `396` scans, `1,287` TF).
  2. **`nav_class5_11` 구버전 (`16:21:10`, `timeout = 90.0 s`)**: `11`번 시작 시 **`90 s` 제한 설정을 끄지 않고 그대로 실행**해 실제 `90.00 s` `TIMEOUT` 완주까지 온전히 기록된 **10번째 `90 s` 독립 주행** (`1,636` RGB, `562` scans, `1,888` TF; `16:27` 무제한 `11`번과 별개 주행).
  3. **`nav_class5_12` (`16:29:42`, `timeout = None`)**: `64.58 s` `operator_interrupt` (`1,071` RGB, `447` scans, `1,325` TF; 종료 직전 `59.13–62.09 s` 통행인 통과 포함).
* **결론 (`DS-C1` 20회 완결, `run 05` 변명 불필요)**:
  * **`90 s` 제한 (`10` bags)**: `01, 02, 03, 04 (Trash), 06, 07, 08, 09, 10, 11_90s (Trash 16:21)` → **Completed `1`, Timeout `8`, Interrupted `1`**
  * **제한 해제 (`10` bags)**: `11 (16:27), 12 (Trash), 13, 14, 15, 16, 17, 18, 19, 20` → **Completed `8`, Interrupted `2`**
  * 총 **`20`회(전부 실측 rosbag 보유)** 로 `Table 2`·`Table 8`·`Table 9` 분모가 모두 `20`으로 딱 맞아떨어진다.

### `DS-H3` 사전 검증 결과 (GT 재샘플링 여부)
* [`floor_segmentation_gt_frames.csv`](../analysis/evidence/floor_segmentation_gt_frames.csv)의 `DS-H3` 6장 및 [`floor_class_cohort_check.csv`](../analysis/evidence/floor_class_cohort_check.csv)의 40장 모두 정지 강대상 배치(`vlidar_hall_range_01/04_check`)에서 추출되어 `hallcheck_01/02` 혼입은 **0장**임을 확인했다.
* **단, 팀원 Option B(`DS-H2 21 → 20`, `nav_day_light_21` 제외)를 함께 적용할 경우**에는 `DS-H2`의 GT 2장(`nav_day_light_21` → `nav_day_light_20`) 및 300프레임 감사 재실행이 필요하다.

---

## 2. `V-lidar초안_9.pdf` 실제 수정 항목 (`20` 통일 통합안)

### 2-1. 코호트 전체 `20`회 통일 및 단발성 코호트 정리
| 코호트 | `초안 8` | `초안 9` 확정 목표 | 변경 내용 |
| :--- | :---: | :---: | :--- |
| **`DS-H1` (Hall)** | `20` | **`20`** | 유지 (`18/20` 완료) |
| **`DS-B1` (Bridge)** | `20` | **`20`** | 유지 (`7/20` 완료) |
| **`DS-C1` (Corridor)** | `17` | **`20` (`10 + 10`)** | 휴지통 `04`, `11(90s, 16:21)`, `12` 복원 재집계 (`90 s`: `1/10`, `None`: `8/10`) |
| **`DS-B2` (Bridge)** | `20` | **`20`** | 유지 (`17/20` 통과, `15/20` 완료) |
| **`DS-H2` (Hall)** | `21` | **`20`** | **팀원 Option B 적용** (`nav_day_light_21` 제외 → `20/20` 완료, **100% baseline 모델 단일화**) |
| **`DS-H3` (Hall, lectern)** | `2+4` | **`4`** (정지 전용) | **팀원 Part A 적용** (`hallcheck_01/02` 제거, 정지 정밀도 4배치 전용, `Fig. S11` 2패널화) |
| **`DS-P1` / `DS-M1`** | `7` / `2` | **`7` / `2`** | 유지 (진단용 클립 코호트) |
| **`DS-P0`** | `1` | **삭제** (`9 → 8`코호트) | **팀원 Part A 적용** (`Table 6` 1행 삭제, `L317` `41%` 삭제 → `DS-M1` `43%` 단일화) |

### 2-2. NUC 재실행 및 스크립트 갱신 목록
1. **`DS-C1` 복원 및 `class5` 재계산 (`17 → 20`)**:
   - 휴지통 `nav_class5_04`, `nav_class5_11 (16:21, 90s → class5_11_90s 등으로 구분 보존)`, `nav_class5_12`를 분석 대상에 포함해 `audit_class5.py`, `audit_class5_progress.py` 재실행 → [`class5_session_2026-11-27.csv`](../analysis/evidence/class5_session_2026-11-27.csv) 20행 갱신.
2. **`DS-H2` (`21 → 20`) 300프레임 감사 및 36장 GT 2장 교체 (팀원 Option B)**:
   - [`audit_floor_class_cohorts.py`](../analysis/audit_floor_class_cohorts.py) `nav_day_light_21` → `nav_day_light_20` 교체 재실행 (`floor_class_cohort_check.csv`).
   - [`extract_floor_gt_frames.py`](../analysis/extract_floor_gt_frames.py) `nav_day_light_21` → `nav_day_light_20` 2장 추출 → `prefill_floor_gt_mask2former.py` → 저자 2프레임 육안 검수 → `eval_floor_segmentation_gt.py` 재실행 (`Table 3`, Abstract, §1, §4.2, §5.1, §7, `cover_letter_draft.md` IoU/IQR/Prec/Rec 갱신).
3. **`Table 8` 60-bag 재계산 (`20 DS-C1 + 20 DS-B2 + 20 DS-H2 = 60 bags`)**:
   - [`audit_retained_field_scans.py`](../analysis/audit_retained_field_scans.py)에서 `hall_2026_11_30` + `nav_day_light_21` 제외, 복원 `DS-C1` 3개 백(`04`, `11_90s`, `12`) 포함 총 **60 bags** 재실행 → `Table 8` 전 수치 및 `L381` drift 최댓값 검증.
4. **보충자료 재생성 (`ESM_1.pdf`, `ESM_2.zip`)**:
   - [`report_lectern_session.py`](../analysis/report_lectern_session.py) & [`render_evidence_figures.py`](../analysis/render_evidence_figures.py): `Fig. S11` 2패널(`(a) Tape setup`, `(b) Camera view`) 재생성 (`ESM_1.pdf`).
   - [`build_numeric_supplement.py`](../analysis/build_numeric_supplement.py) & [`recompute_numeric_supplement.py`](../analysis/recompute_numeric_supplement.py): `ESM_2.zip` 동기화 및 무결성 검증.

### 2-3. 원고(`main.tex`) 및 주변 문서 반영
- **Table 2**: `DS-P0` 행 삭제 (`8`코호트), `DS-H1..DS-H2` 전부 `Runs: 20` 통일, `DS-H3` `Runs: 4` (정지 전용), `Table 2` 캡션·`§4.1`·`§4.2` 정리 (`60-run formal evaluation`: `DS-H1 20 + DS-B1 20 + DS-C1 20`; `60-bag range audit`: `DS-C1 20 + DS-B2 20 + DS-H2 20`).
- **Table 9**: `DS-C1 (90 s)` `10` (`Completed 1, Timeout 8, Interrupted 1`), `DS-C1 (None)` `10` (`Completed 8, Interrupted 2`) → 총 **`60` formal runs (`20 + 20 + 20`)**. *(캡션에 90 s 10번째 주행이 `16:21` 별도 90 s 기록이며 `run 04/12`에 통행 방해/접촉 중단이 포함됨을 1줄로 투명 기재.)*
- **§5.4 (`L424`)**: `DS-H2`를 `all 20/20 DS-H2 daylight hall runs completed in a median of 33.8 s with the baseline model`으로 단일화 (`sunlight-fine-tuned model` 분기 삭제).
- **§5.3 (`L317`), `Table 6`, `§5.5 (`L466`)`, `§6 (`L479`)`, `§5.1 (`L264`)**: `DS-P0` `41%`/행 삭제, `DS-H3` `hall run 02` 사례·한계 문구 삭제 및 `Fig. S11` 인용을 `§5.1` 정지 강대상으로 이동.
- **Abstract (`L48`)**: `$2.7\times$--$67\times$` 굵게 출력되는 조판 현상 교정 (`2.7\texttimes--67\texttimes` 등 일반체 확인).
- **`cover_letter_draft.md` · `JINT/README.md`**: `8`코호트 · 주행 5종 전부 `20`회 · `60-run`/`60-bag` · `Table 3`/`Table 8`/`Table 9` 수치 전면 동기화.

---

## 3. 행정 마감 항목 (교수님·공저자 회신 확정 시 최종 처리)

- `\pending{R3}`–`\pending{R7}` 해소 및 제거
- `Author contributions` (`main.tex` L501) → CRediT 역할 분담 반영
- `Fig. 1(c)` 우하단 `OMO-R1` 인셋 사진 교체 여부 결정
- `cover_letter_draft.md` 최종 승인 및 `prepare_upload.py --approved-for-submission YYYY-MM-DD` 실행
