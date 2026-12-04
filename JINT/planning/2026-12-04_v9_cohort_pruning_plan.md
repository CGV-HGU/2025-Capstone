# JINT 초안 9 (`V-lidar초안_9.pdf`) 데이터셋 코호트 정제 계획 · 2026-12-04

- **기준 판본**: `V-lidar초안_8.pdf` (`892c2fa`, 19쪽, [`main.tex`](../manuscript/main.tex) 505행)
- **목적**: 탐색적·단발성 성격을 띠는 코호트를 정리하기 전, **모든 연쇄 수치·표·그림·스크립트·부록 영향 범위**를 사전에 교차검증하기 위한 계획이다.
- **옵션 구조**:
  - **공통 정제 (Part A)**: `DS-P0` 완전 제거 + `DS-H3` `2+4` → 정지 `4` 전용 (`Table 8` **58 bags**)
  - **추가 정제 옵션 (Part B)**: 위 Part A에 더해 **`DS-H2` 21번째 주행(`nav_day_light_21`)까지 제거해 20회 통일** (`Table 8` **57 bags**)

---

## 0. Option A vs Option B 한눈에 비교

| 비교 항목 | Option A (Part A만 적용) | Option B (Part A + Part B 모두 적용) |
| :--- | :--- | :--- |
| **코호트 구성** | 8코호트 (`DS-H2` **21회** 유지) | 8코호트 (`DS-H1`/`B1`/`B2`/`H2` 전부 **20회 통일**) |
| **`DS-H2` 모델 구성** | baseline 20 + sunlight-finetuned 1 (`21/21`, `33.8 s`) | **100% baseline 모델 단일화** (`20/20`, `33.78 s → 33.8 s`) |
| **`Table 8` 대상** | **58 bags** (`17+20+21`) | **57 bags** (`17+20+20`) |
| **`Table 3` (36장 GT) & 300프레임 감사** | **재계산 불필요 (영향 0건)** | **NUC 재실행 필요** (`nav_day_light_21` → `20` 2장 교체·검수 + IoU 수치 갱신) |
| **예상 추가 소요** | NUC 스크립트 3종 재실행 (~5분) | + GT 2장 추출·저자 검수·재평가 (~10분) |

---

## 1. [Part A — 공통] `DS-P0` 제거 + `DS-H3` 정지 4배치 전용

### 1.1. 핵심 연쇄 영향 3건
1. **🔴 [`main.tex` L317](../manuscript/main.tex#L317) `"41% and 43%"` 중 `41%`가 `DS-P0` 수치**:
   - `41%` = `DS-P0` (`(1.29-0.76)/1.29`), `43%` = `DS-M1` (`(6.13-3.52)/6.13`).
   - 뒤 문장의 `validity transitions by 43% and 41%`는 `DS-P1` pilot 1·2 수치이므로 유지.
   - → `by 43% in the stationary reflective hall clip`으로 수정 + `Table 6` `L330` 행 삭제.
2. **🟠 `Table 8` `60 bags` → `58 bags`** (`17 DS-C1 + 20 DS-B2 + 21 DS-H2`, [`retained_field_scan_ranges.csv`](../analysis/evidence/retained_field_scan_ranges.csv) 원자료 검증):
   - 상위 3개 행(`DS-C1`, `DS-B2`, `DS-H2`) 수치는 그대로, `DS-H3 (2)` 행 삭제, `All retained`만 갱신:
   - **58 bags**: **25,715 scans**, **3.25 million** (`3,254,501`) finite returns, `>10 m` frames **`48.26%`**, `≤5.0 m` **`57.63%`**, `(5,10] m` **`34.54%`**, `>10 m` **`7.83%`** (`>5 m` 합계 **`42.37%`**).
   - *(※ `L381` drift 최댓값 `<= 0.0018 m and <= 0.84 deg`은 `audit_retained_field_scans.py` 재실행 시 재확인.)*
3. **🟠 `ESM_1.pdf` `Fig. S11` (`lectern_field.pdf`) 패널 `(c) Two 10 m goals` 제거**:
   - [`report_lectern_session.py`](../analysis/report_lectern_session.py)에서 `(a) Tape setup` + `(b) Camera view` 2패널 정지 셋업 그림으로 재생성.
   - [`render_evidence_figures.py` L330–334](../analysis/render_evidence_figures.py#L330-L334) 제목·캡션을 `S11. Hall stationary lectern setup (DS-H3)`로 변경 후 `ESM_1.pdf` 재생성.
   - [`main.tex`](../manuscript/main.tex) `Fig. S11` 인용을 `§5.5 L466` → `§5.1 L264`로 이동.

### 1.2. Part A 파일별 수정 맵 (`892c2fa` 행 번호 기준)

| 파일 / 행 | 현재 내용 | 수정 내용 (Option A 기준) |
| :--- | :--- | :--- |
| `main.tex` `L48` *(선택)* | `$2.7\times$--$67\times$` (p.1 볼드체 출력) | `2.7\texttimes--67\texttimes` 또는 `2.7 to 67 times` |
| `main.tex` `L186` | `60-run scan range analysis combines DS-C1, DS-B2, DS-H2, and the two active starts in DS-H3. Short clips in DS-P0 and DS-P1...` | **`58-run`** (`DS-C1`, `DS-B2`, `DS-H2`), `Short clips in DS-P1...` (`DS-P0`·`DS-H3` 주행 제거) |
| `main.tex` `L189` | `DS-H3 comprises 2 active obstacle starts and 4 static lectern placements...` | `DS-H3` 문구 삭제 (`DS-P1` 설명만 유지) |
| `main.tex` `L201` (`Table 2`) | `DS-H3 & Hall, lectern & 2+4 & ... & 2 obstacle runs, 4 static lectern` | `Runs: 4`, `Role: 4 static lectern precision` |
| `main.tex` `L205` (`Table 2`) | `DS-P0 & Bridge & 1 & ...` | **행 전체 삭제** (Table 2: 9행 → **8행**) |
| `main.tex` `L225` | `the single static clip DS-P0 and DS-B1, where most original rosbags are absent, were excluded.` | `DS-B1, where most original rosbags are absent, was excluded.` |
| `main.tex` `L227–228` | `60-bag field analysis` / `across the DS-P0 bridge static clip, a DS-M1...` / `Across all 60 follow-up field bags` | **`58-bag`** / `across a DS-M1 reflective hall clip and two DS-P1 moving bridge clips` / `Across all 58 follow-up field bags` |
| `main.tex` `L231` | `and field observations for the DS-H3 hall obstacle trials` | 삭제 (`DS-B2` 통과 라벨만 유지) |
| `main.tex` `L264` | `(Table~\ref{tab:lectern-ranges})` | `(Table~\ref{tab:lectern-ranges}; Online Resource~1, Fig.~S11)` |
| `main.tex` `L317, L320, L330` | `41% and 43%` / 캡션 `DS-P0` / `Bridge static clip (DS-P0)` 행 | `43%` 단일화 / 캡션 `DS-P0` 제거 / **`L330` 행 삭제** |
| `main.tex` `L381, L384, L396–398` | `60-bag`, `27,155`, `3.44M`, `48.39%`, `43.50%`, `DS-H3(2)` 행 | **`58-bag`**, **`25,715`**, **`3.25M`**, **`48.26%`**, **`42.37%`**, **`DS-H3` 행 삭제**, `All` **`57.63 / 34.54 / 7.83`** |
| `main.tex` `L466` | `Similarly, in DS-H3 hall obstacle run 02 lasting 129.6 s (Online Resource 1, Fig. S11)...` | **문장 삭제** |
| `main.tex` `L479` | `elevated casters left lectern floor-contact alignment unverified and hall run 02 contact status unknown.` | `elevated casters left lectern floor-contact alignment unverified.` |
| `audit_retained_field_scans.py` | `hall_2026_11_30` 포함 60 bags | `hall_2026_11_30` 제외 (58 bags) 재실행 |
| `report_lectern_session.py` & `render_evidence_figures.py` | `S11` 3패널 (`Two 10 m goals` 포함) | `(a),(b)` 2패널 정지 셋업으로 재생성 (`ESM_1.pdf`) |
| `build_numeric_supplement.py` & `recompute_numeric_supplement.py` | `bridge_precheck`, `hallcheck_01/02` 포함 | 제외 후 `58-bag` 기준 `ESM_2.zip` 재생성 |
| `cover_letter_draft.md` | `L5`: `48.39%` / `60 retained bags`; `L9`: `60-bag`, `23 hall/lectern runs` | **`48.26%` / `58 retained bags`**; **`58-bag`**, **`21 hall runs and 4 static lectern placements`** |
| `JINT/README.md` | `V-lidar초안_8.pdf`, 9코호트, `DS-H3` 01·02번, 60-bag | `V-lidar초안_9.pdf`, 8코호트, `DS-H3` 정지 4배치, 58-bag |

---

## 2. [Part B — 추가 옵션] `DS-H2` 21 → 20회 (`nav_day_light_21` 제거) 시 추가 수정 전수 맵

> **Part A에 더해 `nav_day_light_21` (`day_light_21`, 유일한 `best_sunlight_openvino_model` 주행)까지 제거할 경우** 추가로 필요한 모든 수정 사항이다.

### 2.1. NUC에서 반드시 재실행할 데이터·GT 교체 절차 (4단계)
1. **300프레임 채널-0 감사 교체**:
   - [`JINT/analysis/audit_floor_class_cohorts.py` L24](../analysis/audit_floor_class_cohorts.py#L24):
     - `("DS-H2", ("nav_day_light_01", "nav_day_light_10", "nav_day_light_21"))` → `("DS-H2", ("nav_day_light_01", "nav_day_light_10", "nav_day_light_20"))`
   - NUC 재실행 → [`floor_class_cohort_check.csv`](../analysis/evidence/floor_class_cohort_check.csv) 갱신 (`DS-H2` `60/60`, 전체 `300/300` 및 평균 바닥 커버리지 % 확인).
2. **36프레임 바닥 분할 GT (`Table 3`) 2장 교체 및 재검수**:
   - 현재 [`floor_segmentation_gt_frames.csv` L18–19](../analysis/evidence/floor_segmentation_gt_frames.csv#L18-L19)에 `nav_day_light_21`의 2장(`sample 17` f0288 `band_iou=0.6302`, `sample 18` f0864 `band_iou=0.9815`)이 포함돼 있음.
   - [`JINT/analysis/extract_floor_gt_frames.py` L27](../analysis/extract_floor_gt_frames.py#L27):
     - `("nav_day_light_21", 2)` → **`("nav_day_light_20", 2)`**로 교체 후 해당 2프레임 추출.
   - `prefill_floor_gt_mask2former.py`로 Mask2Former 초안 생성 → **저자 2프레임 육안 검수**(필요 시 폴리곤 보정; 36장 중 수정 프레임 수·`+0.0004` IoU 이동량 재기록).
   - `eval_floor_segmentation_gt.py` 재실행 → [`floor_segmentation_gt_frames.csv`](../analysis/evidence/floor_segmentation_gt_frames.csv), [`floor_segmentation_gt_summary.csv`](../analysis/evidence/floor_segmentation_gt_summary.csv) 갱신.
   - 동시에 `DS-H2` 6프레임 중 최대 포화 픽셀 비율(`L225` 현재 `13.5%`)이 `nav_day_light_21`에서 나왔다면 새 6프레임 기준 값으로 갱신.
3. **`Table 8` 57-bag 재실행**:
   - [`JINT/analysis/audit_retained_field_scans.py`](../analysis/audit_retained_field_scans.py)에서 `hall_2026_11_30` + `nav_day_light_21` 제외(총 **57 bags**) → [`retained_field_scan_ranges.csv`](../analysis/evidence/retained_field_scan_ranges.csv) 및 `zero-command drift` 최댓값 검증.
4. **`lectern_goals.csv` 및 `ESM_2.zip` 동기화**:
   - [`lectern_goals.csv`](../analysis/evidence/lectern_goals.csv)에서 `day_light_21` 및 `hallcheck_20261128_01/02` 제거 → `day_light_01..20` 20행 확인 (**20/20 완료, 100% `best_openvino_model`, 중앙값 `33.7800 s → 33.8 s` 유지**).
   - `build_numeric_supplement.py` & `recompute_numeric_supplement.py` 재실행 → `ESM_2.zip` 갱신.

### 2.2. Part B 적용 시 `Table 8` 확정 수치 (`57 bags` = `17 DS-C1 + 20 DS-B2 + 20 DS-H2`)

| 행 | Option A (58 bags) | Option B (**57 bags**) |
| :--- | :--- | :--- |
| **`DS-C1` (17)** | `36.70%` \| `68.40%` \| `27.15%` \| `4.45%` | *(동일)* |
| **`DS-B2` (20)** | `63.18%` \| `63.68%` \| `27.97%` \| `8.35%` | *(동일)* |
| **`DS-H2`** | (21 bags) `44.96%` \| `30.04%` \| `57.21%` \| `12.75%` | (**20 bags**) **`44.79%`** \| **`30.08%`** \| **`57.11%`** \| **`12.82%`** |
| **All retained** | **58 bags**, 25,715 scans, **3.25M** finite<br>`48.26%` \| `57.63%` \| `34.54%` \| `7.83%` (`>5 m`: `42.37%`) | **57 bags**, **25,384** scans, **3.21M** finite (`3,212,464`)<br>**`48.27%`** \| **`58.00%`** \| **`34.22%`** \| **`7.78%`** (`>5 m`: **`42.00%`**) |

### 2.3. Part B 추가 수정 위치 (`main.tex` `892c2fa` 행 번호 + 주변 문서)

| 파일 / 행 | 현재 내용 (Option A 대비 추가 변경점) | Option B 수정 내용 |
| :--- | :--- | :--- |
| `main.tex` `L48` (Abstract) | `0.881 mean intersection-over-union` | `nav_day_light_20` 2장 재계산 IoU로 갱신 |
| `main.tex` `L96` (§1 Contrib. 1) | `0.881 mean and 0.959 median IoU` | 재계산 Mean / Median IoU로 갱신 |
| `main.tex` `L186, L227–228` | `58-run` / `58-bag` / `58 follow-up` | **`57-run` / `57-bag` / `57 follow-up`** |
| `main.tex` `L200` (`Table 2`) | `DS-H2 & Hall & 21 & ...` | `Runs:` **`20`** |
| `main.tex` `L225` (§4.2 GT) | `13.5% in the DS-H2 hall` / `30 unchanged, 6 vertex-edited; +0.0004` | `nav_day_light_20` 2장 반영 후 포화 픽셀 %·수정 프레임 수·IoU 이동량 갱신 |
| `main.tex` `L240` & `L254, L259` (`Table 3`) | `DS-H2` 행 & `All verified` 행 & 본문 IoU/IQR/Prec/Rec | `eval_floor_segmentation_gt.py` 재계산 수치로 일괄 갱신 |
| `main.tex` `L381, L384, L395, L398` (`Table 8`) | `58-bag`, `25,715`, `3.25M`, `DS-H2(21)` | **`57-bag`**, **`25,384`**, **`3.21M`**, **`DS-H2(20)`** 및 §2.2 표 수치로 갱신 |
| `main.tex` `L424` (§5.4 `DS-H2`) | `all 21/21 DS-H2 daylight hall runs completed in a median of 33.8 s, comprising 20 runs with the baseline model and 1 with the sunlight-fine-tuned model.` | **`all 20/20 \texttt{DS-H2} daylight hall runs completed in a median of $33.8\text{ s}$ with the baseline model.`** |
| `main.tex` `L484` (§7 Conclusion) | `0.881 mean and 0.959 median IoU` | 재계산 Mean / Median IoU로 갱신 |
| `cover_letter_draft.md` | `L5`: `58 retained bags` (`48.26%`); `L7`: IoU/Prec/Rec; `L9`: `58-bag`, `21 hall runs` | **`57 retained bags` (`48.27%`)**, 재계산 IoU/Prec/Rec, **`57-bag`**, **`20 hall runs and 4 static lectern placements`** |
| `JINT/README.md` | `DS-H2` `21/21`, `58-bag`, IoU | **`DS-H2` `20/20` (baseline 단일)**, **`57-bag`**, 재계산 IoU |

---

## 3. 실행 결정 및 검증 체크리스트

- [ ] **옵션 결정**: **Option A** (`DS-H2` 21 유지 / 58 bags / GT 재검수 없음) vs **Option B** (`DS-H2` 20 통일 / 57 bags / `nav_day_light_20` GT 2장 교체) 선택
- [ ] **Part A 실행 (공통)**: `audit_retained_field_scans.py` + `report_lectern_session.py` (`S11` 2패널) + `render_evidence_figures.py` (`ESM_1.pdf`) + `build_numeric_supplement.py` (`ESM_2.zip`)
- [ ] *(Option B 선택 시)* **Part B 추가 실행**: `audit_floor_class_cohorts.py` (`nav_day_light_20`) + `extract_floor_gt_frames.py` (2장 교체) + 저자 검수 + `eval_floor_segmentation_gt.py` + `lectern_goals.csv` 정리
- [ ] **원고·주변 문서 반영**: `main.tex`, `cover_letter_draft.md`, `JINT/README.md` 동기화
- [ ] **NUC 최종 빌드**: `bash JINT/manuscript/build_manuscript.sh` → `V-lidar초안_9.pdf` (19쪽 유지, `Overfull \hbox = 0`), `JINT_draft_source.zip`, `JINT_author_review.pdf` 무결성 대조
