# JINT 초안 9 (`V-lidar초안_9.pdf`) 통합 수정 계획서 · 2026-12-04

- **기준 판본**: `V-lidar초안_8.pdf` (19쪽, 커밋 `892c2fa`, `origin/paper/jint-2026-12` `24f1656` 반영 전 대기 상태)
- **문서 목적**: `초안 8` 이후 제기된 **`DS-C1` 17회 vs `run 19·20` 결번 문제**와 **팀원 코호트 정제 제안(`2026-12-04_v9_cohort_pruning_plan.md`)** 에 대한 사전 검증 결과를 기록하고, `V-lidar초안_9.pdf`에서 실제로 수정할 항목만 정리한다. *(현재 `main.tex`와 PDF는 아직 수정하지 않은 상태.)*

---

## 0. 이미 완료된 항목 (`V-lidar초안_8.pdf`, `892c2fa` 기반영)

아래 항목은 이전 패스(`ab63170`, `b095385`, `892c2fa`)에서 **이미 완료 및 Google Drive 동기화까지 끝난 사항**이므로 `초안 9` 작업에서 제외한다.
- 방안 A 적용 (`nc=2`, `names={0:'floor', 1:'unused'}`, 가중치 해시 불변, `0.0 mm` / `300/300` 일치 검증 완료) 및 `channel 0/1` 디버깅 표현 전면 제거 (`main.tex` §3.1·§5.1·Table 3·`R3`, `cover_letter_draft.md`)
- 초음파·근접 센서 5곳 삭제 및 단안 기하 한계 정리 (`L48`, `L177`, `L458`, `L464`, `L469`)
- `Table 2` `Dates` 열 삭제 및 Tables 1·2·3·5·6·7·8·9 가독성 전면 개편 (`Table 5` `CPU 4T (s)` 배치 포함)
- 본문 약어 4종 첫 풀이 보강 (`DA-V2`, `IR`, `RSS; VmHWM`, `IQR`) 및 `ESM_1.pdf` `S3–S11` ID 병기·`Fig. S11(a)` 인물 크롭

---

## 1. 사전 확인 결과 (2건 — 원자료 직접 검증 완료)

### 확인 1. `DS-H3` 36장 GT(6장) 및 300프레임 감사(40장) 샘플 출처
- **검증 대상**: [`floor_segmentation_gt_frames.csv`](../analysis/evidence/floor_segmentation_gt_frames.csv), [`audit_floor_class_cohorts.py`](../analysis/audit_floor_class_cohorts.py), [`floor_class_cohort_check.csv`](../analysis/evidence/floor_class_cohort_check.csv)
- **결과**: **`hallcheck_20261128_01` 및 `hallcheck_02` 프레임은 0장(전혀 섞여 있지 않음)**
  - `Table 3` GT 6장: `vlidar_hall_range_01_check_20261130_164635` (3장: `f0076, f0230, f0384`) + `vlidar_hall_range_04_check_20261130_165344` (3장: `f0083, f0251, f0419`) — 100% 정지 강대상 배치.
  - 300프레임 감사 `DS-H3` 40장(`2 bags × 20 frames`): 동일하게 `vlidar_hall_range_01_check_20261130_164635` (20장) + `vlidar_hall_range_04_check_20261130_165344` (20장) — 100% 정지 강대상 배치.
- **결론**: `DS-H3` 주행 2회(`hallcheck_01/02`)를 제거해도 **`Table 3` 36장 GT 및 300프레임 바닥 분할 감사는 재샘플링·재검수 불필요** (수치 100% 유지).

---

### 확인 2. `DS-C1` `04`·`12`번 중단 원문 및 영상 확인 → **방법 ② 권장**
- **[`2026-11-27_class5_review.md`](archive/2026-11-27_class5_review.md) L5 원문 발췌**:
  > `04·12번은 현장에서 통행 방해와 장애물 접촉을 보고해 중단했고, 해당 저장본을 휴지통으로 옮겼다. 05번은 초기화 단계에서 끝나 녹화가 없다. 표의 11·14·18번은 동일 번호로 재시도한 뒤 남긴 파일이다. 리모컨이 켜져 있던 이전 14번과 통행인이 경로를 막았던 이전 18번 등 교체본의 사건은 현재 기록과 구분한다.`
- **휴지통 rosbag/JSON (`~/.local/share/Trash/files/`) 직접 확인**:
  - **`class5_04`** (`90 s` 제한 그룹): `60.70 s` `operator_interrupt` (`total_duration_s=62.732`, `travel_x_m=5.927`, `max_lat_y_m=3.65`). RGB 상 `0.08 s`, `24.57 s`, `44–49 s`에 통행인이 복도를 지나가고, `11.75 s` 사물함/문 방향 근접 회피 및 `57.58–60.66 s` 의자 옆 회전 후 종료.
  - **`class5_12`** (제한 해제 그룹): `64.58 s` `operator_interrupt` (`total_duration_s=65.859`, `travel_x_m=14.088`, `max_lat_y_m=1.692`). RGB 상 `0.13 s`, `24.26 s`, `48.70 s`에 이어 중단 직전인 **`59.13–62.09 s`에 통행인이 의자 옆 로봇 전방을 근접 통과**하며 `64.58 s` 중단 (`11.64 s`에는 사물함 방향 근접 회피 기록).
  - **`class5_05`**: 초기화 단계에서 종료되어 rosbag·결과 JSON 모두 디스크에 없음 (`16:04` `04`번 → `16:06` `06`번 사이).
- **자동 판정 결과 — 방법 ② 권장**:
  - 로컬 아카이브 원문(`"통행 방해와 장애물 접촉을 보고해 중단"`) 자체가 두 회차를 **통행 방해와 장애물 접촉이 혼재된 중단**으로 기록하고 있고, `04`번 종료 직전(`57.58–60.66 s`)에도 통행인 없이 의자·벽 근처 회전 종료가 나타나므로 *"외부 통행인 난입만으로 100% 무효화되어 접촉이 전혀 없었다"*고 단정해 제외하기 어렵다.
  - 반면 `"접촉해서 뺐다"`고 적으면 체리피킹 의심을 받으므로, **`nav_class5_04`와 `nav_class5_12`를 복원해 `audit_class5.py`·`audit_retained_field_scans.py`로 실제 재집계하는 방법 ②**가 연구 윤리·심사 방어상 가장 안전하다.
  - **방법 ② 적용 시 `DS-C1` 구성 (`20`회 시도)**:
    - **`90 s` 제한 (`9`회 녹화 + `run 05` 초기화 미녹화 `1`회)**: 완료 `1/9` (`run 08`), 타임아웃 `7` (`01–03, 06–07, 09–10`), 운영자 중단 `1` (`run 04`: 통행 방해/접촉 보고 중단) + `run 05` (초기화 미녹화).
    - **제한 해제 (`10`회 녹화)**: 완료 `8/10` (`11, 13–18, 20`), 운영자 중단 `2` (`run 12`: 통행 방해/접촉 보고 중단; `run 19`: 오도메트리 정체·안전 중단).
    - 핵심 결론(`90 s` 제한 `1/9` vs 제한 해제 `8/10`)은 기존(`1/8` vs `8/9`)과 동일하게 유지되며, `DS-H3` 주행 2회 제거와 결합 시 `Table 8`이 **`19 (DS-C1) + 20 (DS-B2) + 21 (DS-H2) = 60 bags`** 로 깔끔하게 떨어진다.
  - *(※ 대안 비교: 만약 `DS-H2`도 `21 → 20`으로 줄이려는 팀원 Option B를 동시에 원할 경우에만 `Table 3` GT 2장 교체 + `Table 8` `19+20+20=59 bags` 분기가 추가로 발생함.)*

---

## 2. `V-lidar초안_9.pdf` 실제 수정 항목 목록

### 2-1. 팀원 제안 통합 (`DS-P0` 삭제 + `DS-H3` 정지 4배치 단일화 + Abstract 수식 조판)
- **`DS-P0` 완전 제거 (`9 → 8`코호트)**:
  - `Table 2`에서 `DS-P0` 행 삭제 (`§4.1`·`§4.2`의 `DS-P0` 및 `"excluding DS-P0"` 단서 모두 삭제).
  - `Table 6`에서 `Bridge static clip (DS-P0)` 행 삭제 및 캡션에서 `DS-P0` 제거.
  - `§5.3` `L317` `"by 41% and 43% in stationary clips"` → `by 43% in the stationary reflective hall clip`으로 수정 (`41%`가 `DS-P0` 단독 수치임 확인 완료).
- **`DS-H3` 정지 4배치 전용화 (`2+4 → 4`)**:
  - `Table 2` `DS-H3` 행: `Runs: 4`, `Signals: RGB, \texttt{/scan}, tape` (`\texttt{/odom}` 삭제 여부 스크립트 확인), `Evaluation role: 4 static lectern precision`, `Table 2` 캡션에서 `DS-H3 comprises 2 active obstacle runs...` 문구 삭제.
  - `§4.1`·`§4.2`(`Operator labels`)·`§5.5` (`L466` `hallcheck_02` 사례 문장 삭제)·`§6 Limitations` (`L479` `and hall run 02 contact status unknown` 삭제).
  - `ESM_1.pdf` `Fig. S11` (`report_lectern_session.py`, `render_evidence_figures.py`): `(c) Two 10 m goals` 패널 제거 → `(a) Tape setup` + `(b) Camera view` 2패널 정지 셋업 그림(`S11. Hall stationary lectern setup (DS-H3)`)으로 재생성하고, 본문 `Fig. S11` 인용을 `§5.5`에서 `§5.1` (`Table~\ref{tab:lectern-ranges}`)로 이동.
- **Abstract 조판 (`L48`)**:
  - `sn-jnl` 1페이지 초록에서 `$2.7\times$--$67\times$`가 볼드처럼 출력되는 현상 교정 (`$2.7{\times}\text{--}67{\times}$` 또는 `2.7 to 67 times` 등 일반 굵기 확인).

### 2-2. `DS-C1` 방법 ② 적용 (`04`·`12`번 복원 재집계 + `05`번 초기화 실패 명시)
- **데이터 스크립트 재실행 (로컬)**:
  - `~/.local/share/Trash/files/`의 `nav_class5_04`·`class5_04.json`, `nav_class5_12`·`class5_12.json`을 대상으로 `audit_class5.py` 및 `audit_class5_progress.py` 기준 통과 여부 확인 및 `class5_session_2026-11-27.csv` (17 → **19**행) 재계산.
  - `audit_retained_field_scans.py`를 **`19 (DS-C1) + 20 (DS-B2) + 21 (DS-H2) = 60 bags`** (`DS-H3` 주행 2회 제외) 기준으로 재실행 → `Table 8` 전 수치·`>5 m` 비율·`L381` drift 최댓값(`<= 0.0018 m, <= 0.84 deg`) 갱신.
  - `build_numeric_supplement.py` & `recompute_numeric_supplement.py` 재실행 → `ESM_2.zip` (`bridge_precheck` 및 `hallcheck_01/02` 제거, `class5_04/12` 포함) 갱신.
- **원고·커버레터·README 반영**:
  - `Table 2` & `Table 9` & `§4.1` & `§5.4`: `DS-C1`을 **`19`회 기록(시도 `01–20` 중 `run 05` 초기화 실패 미녹화 `1`회 제외; `90 s` `9`회 중 `1` 완료/`7` 타임아웃/`1` 중단 `run 04`, 제한 해제 `10`회 중 `8` 완료/`2` 중단 `runs 12, 19`)** 로 명확히 표기해 `run 19·20` 번호·분모 완전 정합화.
  - `Table 8` 캡션·행 (`DS-C1` `19` bags + `All retained` `60` bags) 및 `§4.1`/`§4.2`/`§5.3` `60-bag` 서술 동기화.
  - `cover_letter_draft.md` (`L5`, `L9`: `59/57`→`60-bag`, `57 formal runs`→`59 formal recorded runs (60 attempted)` 등) 및 `JINT/README.md` (`V-lidar초안_9.pdf` 기준 전면 동기화).

---

## 3. 행정 마감 항목 (교수님·공저자 회신 확정 시 최종 처리)

*(아래 항목은 공저자·교수님 회신을 받은 뒤 최종 투고본 마감 때 함께 처리하거나, 교수님 승인 여부에 따라 `초안 9`에 포함)*
- `\pending{R3}`–`\pending{R7}` 해소 및 제거 (`R3` 학습 분할, `R4` 분모/종점, `R5` 이해충돌, `R6` 자료 공개 조건, `R7` ICCAS `[8]` 서지)
- `Author contributions` (`main.tex` L487) → CRediT 역할 분담 반영
- `Fig. 1(c)` 우하단 `OMO-R1` 인셋 사진 교체 여부 결정 (`v7_audit` §4-4)
- `cover_letter_draft.md` 최종 승인 및 `prepare_upload.py --approved-for-submission YYYY-MM-DD` 실행
