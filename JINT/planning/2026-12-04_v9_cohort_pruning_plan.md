# JINT 초안 9 (`V-lidar초안_9.pdf`) 데이터셋 코호트 정제 계획 · 2026-12-04

- **기준 판본**: `V-lidar초안_8.pdf` (`ab63170`, 19쪽)
- **목적**: 탐색적·단발성 성격을 띠는 `DS-P0`(정지 1클립)와 `DS-H3` 주행 2회를 제거하기 전, **모든 연쇄 수치·표·그림·스크립트·부록 영향 범위를 사전에 교차검증**하기 위한 수정 계획이다.
- **확정 범위**: **`DS-H2`의 21번째 주행(`nav_day_light_21`)은 유지한다.** 따라서 `Table 3`(36장 바닥 분할 GT), 300프레임 채널-0 감사, `Abstract`/`§1`/`§5.1`/`§7` IoU 수치, `DS-H2` (`21/21`, 중앙값 `33.8 s`)는 **전혀 건드리지 않는다**.

---

## 1. 2대 정제 원칙 및 기대 효과

| 번호 | 대상 코호트 | 변경 내용 | 제거 대상 정확한 ID | 기대 효과 |
| :---: | :--- | :--- | :--- | :--- |
| **1** | **`DS-P0`** | **코호트 완전 제거** (9 → **8코호트**) | `bridge_precheck` (11/26 정지 1클립, 110프레임) | 본문·캡션의 *"단일 정지 클립 `DS-P0` 제외"* 예외 설명 완전 삭제, `Table 6` 중복 정지 행 정리 |
| **2** | **`DS-H3`** | **`2+4` → `4` (정지 강대상 4배치 전용)** | `nav_hallcheck_20261128_01`, `nav_hallcheck_20261128_02` (11/30 주행 2회) | *"hall run 02 접촉 여부 미상"* 한계 문구 삭제, `DS-H3` 역할을 정지 정밀도(`Table 4`)로 명확히 단일화 |

- **유지 확인**: `DS-H2` (`21/21`, `nav_day_light_01..21`), `Table 3` (36장 GT — `DS-H3`도 이미 정지 2배치만 샘플링해 영향 0건), 300프레임 채널-0 감사, `Table 5` (CPU/MDE), `Table 9` (57 formal runs), `Table 10` (`DS-B2` 20 runs) **모두 100% 그대로 유지**.

---

## 2. ⚠️ 교차검증 필수 연쇄 영향 3건

### 연쇄 1. 🔴 [`main.tex` L310](../manuscript/main.tex#L310)의 `"41% and 43%"` 중 `41%`가 `DS-P0` 수치임
- **현재 문장 (`L310`)**:
  > `deployed filtering with $\alpha=0.6$ and a two-frame gate reduced frame-to-frame range steps by $41\%$ and $43\%$ in stationary clips and by $26\%$ and $23\%$ in moving runs. It also cut validity transitions by $43\%$ and $41\%$, ...`
- **검증 결과**:
  - 첫 문장 `41%` = `DS-P0` (`(1.29 - 0.76)/1.29 = 41.1%`), `43%` = `DS-M1` (`(6.13 - 3.52)/6.13 = 42.6%`).
  - 둘째 문장 `43%`·`41%` = `DS-P1` Bridge pilot 1 (`(1,624 - 930)/1,624 = 42.7%`) 및 pilot 2 (`(980 - 576)/980 = 41.2%`) → **유지!**
- **수정 방향**: 첫 문장을 `by $43\%$ in the stationary reflective hall clip and by $26\%$ and $23\%$ in moving runs`로 변경하고, `Table 6` 첫 행(`Bridge static clip (DS-P0)`) 삭제.

---

### 연쇄 2. 🟠 `Table 8` `60 bags` → `58 bags` 전 수치 재계산 완료 ([`retained_field_scan_ranges.csv`](../analysis/evidence/retained_field_scan_ranges.csv) 원자료 검증)
- `nav_hallcheck_20261128_01/02` (2개) 제거 시 `Table 8`은 **`DS-C1`(17) + `DS-B2`(20) + `DS-H2`(21) = 총 58 bags**로 변경된다. (상위 3개 코호트 행 수치는 그대로이고, `DS-H3` 행 삭제 + `All retained` 합계 행만 변경!)

| 행 | 변경 전 (60 bags) | 변경 후 (**58 bags**) |
| :--- | :--- | :--- |
| **`DS-C1` (17)** | `36.70%` \| `68.40%` \| `27.15%` \| `4.45%` | *(동일)* |
| **`DS-B2` (20)** | `63.18%` \| `63.68%` \| `27.97%` \| `8.35%` | *(동일)* |
| **`DS-H2` (21)** | `44.96%` \| `30.04%` \| `57.21%` \| `12.75%` | *(동일)* |
| **`DS-H3` (2)** | `50.69%` \| `36.43%` \| `56.75%` \| `6.82%` | *(행 삭제)* |
| **All retained** | **60 bags**, 27,155 scans, **3.44M** finite<br>`48.39%` \| `56.50%` \| `35.72%` \| `7.78%` (`>5 m`: `43.50%`) | **58 bags**, **25,715** scans, **3.25M** finite (`3,254,501`)<br>**`48.26%`** \| **`57.63%`** \| **`34.54%`** \| **`7.83%`** (`>5 m`: **`42.37%`**) |

- *(※ `L367`의 `zero-command drift (<= 0.0018 m and <= 0.84 deg)`도 NUC에서 `audit_retained_field_scans.py` 58-bag 기준으로 재실행해 최댓값 변동 여부 확인 필요.)*

---

### 연쇄 3. 🟠 `ESM_1.pdf` `Fig. S11` (`lectern_field.pdf`) 패널 `(c)` 제거
- 현재 `Fig. S11`은 `(a) Tape setup`, `(b) Camera view`, `(c) Two 10 m goals` 3패널로 구성되어 있는데, 패널 `(c)`가 이번에 삭제하는 `DS-H3` 주행 2회(`01 Completed`, `02 Canceled`)다.
- **조치**:
  - [`report_lectern_session.py`](../analysis/report_lectern_session.py)에서 패널 `(c)`를 제거하고 `(a) Tape setup` + `(b) Camera view` 2패널 정지 셋업 그림으로 재생성.
  - [`render_evidence_figures.py` L330–334](../analysis/render_evidence_figures.py#L330-L334) 제목·캡션을 `S11. Hall stationary lectern setup (DS-H3)`로 수정 후 `ESM_1.pdf` 재생성.
  - [`main.tex`](../manuscript/main.tex)에서 `Fig. S11` 인용을 `§5.5 L451`(주행 02 삭제)에서 `§5.1 L260`(정지 강대상 실험)으로 이동.

---

## 3. 파일별 상세 수정 맵

### 3.1. [`JINT/manuscript/main.tex`](../manuscript/main.tex)

| 행 | 섹션 / 위치 | 현재 내용 (`ab63170`) | 수정 내용 |
| :---: | :--- | :--- | :--- |
| `L48` *(선택)* | Abstract 조판 | `$2.7\times$--$67\times$` (p.1 볼드체로 출력됨) | `2.7\texttimes--67\texttimes` 또는 `2.7 to 67 times`로 일반체 통일 |
| `L183` | §4.1 | `60-run scan range analysis combines DS-C1, DS-B2, DS-H2, and the two active starts in DS-H3. Short clips in DS-P0 and DS-P1...` | **`58-run` scan range analysis combines `DS-C1`, `DS-B2`, and `DS-H2`**. `Short clips in DS-P1, object-approach clips in DS-M1, and four static lectern placements in DS-H3...` (`DS-P0` 삭제) |
| `L186` | Table 2 캡션 | `DS-H3 comprises 2 active obstacle starts and 4 static lectern placements...` | `DS-H3` 문구 삭제(`4`로 단일화), `DS-P1` 설명만 유지 |
| `L198` | Table 2 `DS-H3` | `Runs: 2+4`, `Role: Runs (2), static (4)` | `Runs: 4`, `Role: Static precision (4)` |
| `L201` | Table 2 `DS-P0` | `\texttt{DS-P0} & Nov.~26 & Bridge & 1 ...` | **행 전체 삭제** (Table 2: 9행 → **8행**) |
| `L221` | §4.2 GT 설명 | `the single static clip DS-P0 and DS-B1, where most original rosbags are absent, were excluded.` | `DS-B1, where most original rosbags are absent, was excluded.` (`DS-P0` 언급 삭제) |
| `L223–224` | §4.2 Filter/Audit | `60-bag field analysis` / `across the DS-P0 bridge static clip, a DS-M1...` / `Across all 60 follow-up field bags` | **`58-bag` field analysis** / `across a DS-M1 reflective hall clip and two DS-P1 moving bridge clips` / `Across all 58 follow-up field bags` |
| `L227` | §4.2 Operator | `and field observations for the DS-H3 hall obstacle trials` | `DS-H3` 주행 관찰 문구 삭제 (`DS-B2` 통과 라벨만 유지) |
| `L260` | §5.1 정지 강대상 | `(Table~\ref{tab:lectern-ranges})` | `(Table~\ref{tab:lectern-ranges}; Online Resource~1, Fig.~S11)`로 `Fig. S11` 참조 이동 |
| `L310` | §5.3 필터 본문 | `by 41% and 43% in stationary clips` | `by 43% in the stationary reflective hall clip` |
| `L313, L321` | `Table 6` | 캡션 `DS-P0` + `L321` `Bridge static clip (DS-P0)` 행 | 캡션에서 `DS-P0` 제거 + **`L321` 행 전체 삭제** |
| `L367–385` | §5.3 & `Table 8` | `60-bag`, `27,155 scans`, `3.44M`, `48.39%`, `43.50%`, `DS-H3(2)` | **`58-bag`**, **`25,715 scans`**, **`3.25M`**, **`48.26%`**, **`42.37%`**, **`DS-H3` 행 삭제** + `All retained` 갱신 (`57.63% / 34.54% / 7.83%`) + drift 최댓값 재확인 |
| `L451` | §5.5 Bottom-row | `Similarly, in DS-H3 hall obstacle run 02 lasting 129.6 s (Online Resource 1, Fig. S11)...` | **해당 문장 삭제** (`DS-B2` run 19만 깔끔하게 유지) |
| `L464` | §6 Limitations | `elevated casters left lectern floor-contact alignment unverified and hall run 02 contact status unknown.` | **`elevated casters left lectern floor-contact alignment unverified.`** (`hall run 02` 삭제) |

### 3.2. 분석 스크립트 · 보충자료 · 주변 문서

| 파일 | 수정 내용 |
| :--- | :--- |
| [`JINT/analysis/audit_retained_field_scans.py`](../analysis/audit_retained_field_scans.py) | `hall_2026_11_30` 코호트 제외(58 bags), NUC 재실행 → `retained_field_scan_ranges.csv` 및 drift 최댓값 검증 |
| [`JINT/analysis/report_lectern_session.py`](../analysis/report_lectern_session.py) & [`render_evidence_figures.py`](../analysis/render_evidence_figures.py) | `lectern_field.pdf` 및 `ESM_1.pdf` `S11`에서 `(c) Two 10 m goals` 제거, 정지 셋업 2패널로 재생성 |
| [`JINT/analysis/build_numeric_supplement.py`](../analysis/build_numeric_supplement.py) & [`recompute_numeric_supplement.py`](../analysis/recompute_numeric_supplement.py) | `bridge_precheck` (`DS-P0`) 및 `hallcheck_20261128_01/02` 제거, `58-bag` 기준으로 `ESM_2.zip` 재생성 및 무결성 검증 |
| [`JINT/manuscript/build_manuscript.sh`](../manuscript/build_manuscript.sh) | `L33`의 `lectern_field.csv` / `lectern_goals.csv` 동기화 확인 (`lectern_goals.csv`에서 `hallcheck_01/02` 정리 여부 확인) |
| [`JINT/planning/submission/cover_letter_draft.md`](submission/cover_letter_draft.md) | `L5`: `48.39%`·`60 retained bags` → **`48.26%`·`58 retained bags`**; `L9`: `60-bag` → **`58-bag`**, `23 hall/lectern runs` → **`21 hall runs and 4 static lectern placements`** |
| [`JINT/README.md`](../README.md) | `V-lidar초안_9.pdf`, 8코호트(`DS-P0` 제거), `DS-H3` 정지 4배치 전용, `58-bag`으로 동기화 |

---

## 4. 교차검증 및 실행 순서 체크리스트

- [ ] **1단계 (교차검증)**: 위 2대 정제(`DS-P0` 제거, `DS-H3` 정지 4배치 전용) 및 연쇄 영향 3건(`L310` `41%` 제거, `Table 8` 58 bags, `Fig. S11` 2패널화) 최종 승인
- [ ] **2단계 (NUC 데이터 재계산 — GT 재샘플링 불필요!)**:
  - [ ] `audit_retained_field_scans.py` (58 bags) 재실행 → `Table 8` 수치 및 drift 최댓값 확인
  - [ ] `report_lectern_session.py` + `render_evidence_figures.py` → `ESM_1.pdf` `S11` 2패널 재생성
  - [ ] `build_numeric_supplement.py` + `recompute_numeric_supplement.py` → `ESM_2.zip` 재생성·검증
- [ ] **3단계 (원고·커버레터·README 반영)**: §3.1~3.2 전 항목 수정 (Abstract `2.7×–67×` 볼드체 교정 포함)
- [ ] **4단계 (빌드 및 최종 확인)**: NUC에서 `bash JINT/manuscript/build_manuscript.sh` 실행 → `V-lidar초안_9.pdf` (19쪽 유지, `Overfull \hbox = 0`), `JINT_draft_source.zip`, `JINT_author_review.pdf` 동기화 및 전수 대조
