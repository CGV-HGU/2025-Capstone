# JINT 초안 9 (`V-lidar초안_9.pdf`) 통합 수정 계획서 · 2026-12-04 (최종 확정판)

- **기준 판본**: `V-lidar초안_8.pdf` (`892c2fa`, 19쪽) + Figure 1 새 `OMO-R1` 사진 교체(`6390564`, [`pipeline.pdf`](../manuscript/figures/pipeline.pdf) 및 [`main.tex` L123](../manuscript/main.tex#L123) 반영 완료)
- **확정 원칙**:
  1. **`DS-C1` (17회) 그대로 유지** — 휴지통 백업(`04`, `11_90s`, `12`)을 억지로 복구하지 않고 기존 `Table 9` (**57 formal runs** = `20 + 20 + 17`) 및 `class5` 본문 수치(`0.50 m` 접근, `8/9` 복구, 오도메트리 스톨)를 무손실 유지한다.
  2. **`DS-P0` 완전 제거** — 단일 정지 사전점검 클립을 삭제해 전체 코호트를 9 → **8코호트**로 정리한다.
  3. **`DS-H2` 21 → 20회** — 유일한 sunlight 미세튜닝 회차인 마지막 `nav_day_light_21`을 제외해 `DS-H1`/`DS-B1`/`DS-B2`/`DS-H2` 주행 수를 **20회로 통일**하고, **`DS-H2`를 100% baseline 모델 단일 코호트**(`20/20` 완료, 중앙값 `33.78 s → 33.8 s`)로 정돈한다.
  4. **`DS-H3` `2+4` → 정지 `4`배치 전용** — 단발성 주행 2회(`hallcheck_20261128_01/02`)를 제외해 `DS-H3` 역할을 정지 정밀도(`Table 4`)로 단일화하고, *"hall run 02 접촉 여부 미상"* 한계 문구를 정리한다.

---

## 0. 이미 완료된 항목 (`V-lidar초안_8.pdf` `892c2fa` + `6390564` 기반영)

- ✅ 방안 A (`nc=2`, `names={0:'floor', 1:'unused'}`, 가중치 불변, `0.0 mm` / `300/300` 일치) 및 `channel 0/1` 디버그 문구 전면 제거
- ✅ 미검증 초음파·근접 센서 처방 5곳 삭제 및 단안 기하 한계 정리
- ✅ `§3.1 max_y` 구멍 동작 교정, `Table 3 DS-B2` IoU `0.893` 정정, `§6 [21]` 주어 정리, `z=0.20 m` vs `h_0=1.05 m` 구분 보충
- ✅ Tables 1–3·5–9 가독성 개편 (`Table 5` `CPU 4T (s)` 추가), 약어 4종 풀이, 본문 괄호 대폭 축소
- ✅ `ESM_1.pdf` `S3–S11` 코호트 ID 병기 및 `Fig. S11(a)` 인물 크롭
- ✅ **`Fig. 1(c)` 우하단 `OMO-R1` 인셋 사진 교체 완료 (`6390564`)**: 전체 차체·카메라 마운트 정방향 사진([`omo_r1_platform.jpg`](field/photos/omo_r1_platform.jpg)) → [`pipeline.pdf`](../manuscript/figures/pipeline.pdf)·[`render_pipeline_figure.py`](../analysis/render_pipeline_figure.py)·[`main.tex` L123](../manuscript/main.tex#L123) 캡션 반영 완료 *(다음 NUC 빌드 시 PDF에 자동 포함)*

---

## 1. 최종 코호트 구성 (9 → 8코호트, `Table 8` 57 bags / `Table 9` 57 runs 대칭)

| 코호트 | `초안 8` | `초안 9` 확정 | 변경 내용 및 역할 |
| :--- | :---: | :---: | :--- |
| **`DS-H1` (Hall)** | `20` | **`20`** | 유지 (`18/20` 완료, `Table 9`) |
| **`DS-B1` (Bridge)** | `20` | **`20`** | 유지 (`7/20` 완료, `Table 9`, `Fig. 7`, 오도메트리 스톨) |
| **`DS-C1` (Corridor)** | `17` | **`17`** | **그대로 유지** (`90 s` `1/8`, `None` `8/9`, `Table 8·9`, `Fig. 8–9`, `Table 3`) |
| **`DS-B2` (Bridge)** | `20` | **`20`** | 유지 (`17/20` 통과, `15/20` 완료, `Table 8·10`, 접촉 2건, `Table 3`) |
| **`DS-H2` (Hall)** | `21` | **`20`** | `nav_day_light_21` 제거 → **`20/20` 완료, 100% baseline 모델 단일화** (`33.8 s`), `Table 8`, `Table 3` |
| **`DS-H3` (Hall, lectern)** | `2+4` | **`4`** | `hallcheck_01/02` 주행 2회 제거 → **정지 강대상 4배치 전용** (`Table 4`, `Table 3`, `Fig. S11` 2패널) |
| **`DS-P1` / `DS-M1`** | `7` / `2` | **`7` / `2`** | 유지 (필터 재생·CPU 벤치마크·접근 순위·반사광, `Table 3·5·6·7`) |
| **`DS-P0`** | `1` | **삭제** | 완전 제거 (`Table 6` 1행·`L317` `41%`·`DS-P0 제외` 예외 문구 삭제) |

---

## 2. NUC 재실행 및 스크립트·부록 갱신 목록

1. **`DS-H2` 300프레임 채널-0 감사 교체**:
   - [`JINT/analysis/audit_floor_class_cohorts.py` L24](../analysis/audit_floor_class_cohorts.py#L24): `nav_day_light_21` → **`nav_day_light_20`** 교체 후 재실행 → [`floor_class_cohort_check.csv`](../analysis/evidence/floor_class_cohort_check.csv) 갱신 (`300/300` 및 평균 바닥 커버리지 % 확인).
2. **`DS-H2` 36프레임 바닥 분할 GT (`Table 3`) 2장 교체 및 검수**:
   - [`JINT/analysis/extract_floor_gt_frames.py` L27](../analysis/extract_floor_gt_frames.py#L27): `("nav_day_light_21", 2)` → **`("nav_day_light_20", 2)`** 교체 후 2장 추출 (`sample 17–18` 대체).
   - `prefill_floor_gt_mask2former.py` 실행 → **저자 2프레임 육안 검수**(필요 시 폴리곤 보정; 36장 중 수정 프레임 수·IoU 이동량 및 `DS-H2` 최대 포화 픽셀 비율 재기록).
   - `eval_floor_segmentation_gt.py` 재실행 → [`floor_segmentation_gt_frames.csv`](../analysis/evidence/floor_segmentation_gt_frames.csv), [`floor_segmentation_gt_summary.csv`](../analysis/evidence/floor_segmentation_gt_summary.csv) 갱신.
   - *(※ `DS-H3`는 이미 정지 배치 `vlidar_hall_range_01/04`만 샘플링해 GT/300프레임 영향 0건.)*
3. **`Table 8` 57-bag 재실행 (`17 DS-C1 + 20 DS-B2 + 20 DS-H2 = 57 bags`)**:
   - [`JINT/analysis/audit_retained_field_scans.py`](../analysis/audit_retained_field_scans.py)에서 `hall_2026_11_30` 및 `nav_day_light_21` 제외 후 재실행 → [`retained_field_scan_ranges.csv`](../analysis/evidence/retained_field_scan_ranges.csv) 및 `L381` `zero-command drift` 최댓값 검증.
   - **원자료 사전 검증 확정 수치 (`57 bags`)**:

     | 행 | 변경 전 (60 bags) | 변경 후 (**57 bags**) |
     | :--- | :--- | :--- |
     | **`DS-C1` (17)** | `36.70%` \| `68.40%` \| `27.15%` \| `4.45%` | *(동일)* |
     | **`DS-B2` (20)** | `63.18%` \| `63.68%` \| `27.97%` \| `8.35%` | *(동일)* |
     | **`DS-H2`** | (21) `44.96%` \| `30.04%` \| `57.21%` \| `12.75%` | (**20**) **`44.79%`** \| **`30.08%`** \| **`57.11%`** \| **`12.82%`** |
     | **`DS-H3` (2)** | `50.69%` \| `36.43%` \| `56.75%` \| `6.82%` | *(행 삭제)* |
     | **All retained** | **60 bags**, 27,155 scans, 3.44M finite<br>`48.39%` \| `56.50%` \| `35.72%` \| `7.78%` (`>5 m`: `43.50%`) | **57 bags**, **25,384** scans, **3.21M** finite (`3,212,464`)<br>**`48.27%`** \| **`58.00%`** \| **`34.22%`** \| **`7.78%`** (`>5 m`: **`42.00%`**) |

4. **보충자료 재생성 (`ESM_1.pdf`, `ESM_2.zip`)**:
   - [`report_lectern_session.py`](../analysis/report_lectern_session.py) & [`render_evidence_figures.py` L330–334](../analysis/render_evidence_figures.py#L330-L334): `lectern_field.pdf` 및 `ESM_1.pdf` `Fig. S11`에서 `(c) Two 10 m goals` 제거 → `(a) Tape setup` + `(b) Camera view` **2패널 정지 셋업 그림**으로 재생성 (`S11. Hall stationary lectern setup (DS-H3)`).
   - [`lectern_goals.csv`](../analysis/evidence/lectern_goals.csv): `day_light_21` 및 `hallcheck_20261128_01/02` 제거 → `day_light_01..20` 20행 유지 (`20/20` 완료, `100%` baseline, 중앙값 `33.78 s → 33.8 s`).
   - [`build_numeric_supplement.py`](../analysis/build_numeric_supplement.py) & [`recompute_numeric_supplement.py`](../analysis/recompute_numeric_supplement.py): `bridge_precheck` (`DS-P0`), `day_light_21`, `hallcheck_01/02` 제외 후 `57-bag` 기준으로 `ESM_2.zip` 재생성 및 CRC·수치 무결성 검증.

---

## 3. 원고([`main.tex`](../manuscript/main.tex)) 및 주변 문서 수정 맵 (`892c2fa` 행 번호 기준)

| 파일 / 행 | 현재 내용 | `초안 9` 수정 내용 |
| :--- | :--- | :--- |
| `main.tex` `L48` | `0.881 mean intersection-over-union` / `$2.7\times$--$67\times$`(p.1 볼드체) | `DS-H2` 2장 교체 후 IoU 갱신 + `2.7\texttimes--67\texttimes` 등 일반체 통일 |
| `main.tex` `L96` | `0.881 mean and 0.959 median IoU` | 재계산 Mean / Median IoU 갱신 |
| `main.tex` `L186` | `60-run scan range analysis combines DS-C1, DS-B2, DS-H2, and the two active starts in DS-H3. Short clips in DS-P0 and DS-P1...` | **`57-run`** (`DS-C1`, `DS-B2`, `DS-H2`), `Short clips in DS-P1...` (`DS-P0`·`DS-H3` 주행 제거) |
| `main.tex` `L189` | `DS-H3 comprises 2 active obstacle starts and 4 static lectern placements...` | `DS-H3` 문구 삭제 (`DS-P1` 설명만 유지) |
| `main.tex` `L200–201, L205` (`Table 2`) | `DS-H2: 21`, `DS-H3: 2+4`, `DS-P0: 1` | **`DS-H2: 20`**, **`DS-H3: 4` (`4 static lectern precision`)**, **`DS-P0` 행 삭제** (8코호트) |
| `main.tex` `L225` | `excluding the single static clip DS-P0 and DS-B1...` / `13.5%` / `30 unchanged, 6 vertex-edited; +0.0004` | `DS-P0` 삭제 (`DS-B1`만 제외 명시) + `nav_day_light_20` 2장 반영 후 포화 %·수정 수·IoU 이동량 갱신 |
| `main.tex` `L227–228` | `60-bag field analysis` / `DS-P0 bridge static clip` / `Across all 60 follow-up field bags` | **`57-bag`** / `DS-P0` 삭제 / `Across all 57 follow-up field bags` |
| `main.tex` `L231` | `and field observations for the DS-H3 hall obstacle trials` | 삭제 (`DS-B2` 통과 라벨만 유지) |
| `main.tex` `L240, L254, L259` (`Table 3`) | `DS-H2` 행 & `All verified` 행 & 본문 IoU/IQR/Prec/Rec | `eval_floor_segmentation_gt.py` 재계산 수치로 갱신 |
| `main.tex` `L264` | `(Table~\ref{tab:lectern-ranges})` | `(Table~\ref{tab:lectern-ranges}; Online Resource~1, Fig.~S11)`로 `Fig. S11` 인용 이동 |
| `main.tex` `L317, L320, L330` (`Table 6`) | `41% and 43% in stationary clips` / 캡션 `DS-P0` / `Bridge static clip (DS-P0)` 행 | **`by 43% in the stationary reflective hall clip`** (`41%` 삭제; 뒤 문장 `43% and 41%`는 `DS-P1`이므로 유지) / 캡션 `DS-P0` 삭제 / **`L330` 행 삭제** |
| `main.tex` `L381, L384, L395–398` (`Table 8`) | `60-bag`, `27,155`, `3.44M`, `48.39%`, `43.50%`, `DS-H2(21)`, `DS-H3(2)` | **`57-bag`**, **`25,384`**, **`3.21M`**, **`48.27%`**, **`42.00%`**, **`DS-H2(20)`** 갱신, **`DS-H3` 행 삭제**, `All` **`58.00 / 34.22 / 7.78`** + drift 최댓값 재확인 |
| `main.tex` `L424` | `all 21/21 DS-H2 daylight hall runs ... comprising 20 runs with the baseline model and 1 with the sunlight-fine-tuned model.` | **`all 20/20 \texttt{DS-H2} daylight hall runs completed in a median of $33.8\text{ s}$ with the baseline model.`** |
| `main.tex` `L466` | `Similarly, in DS-H3 hall obstacle run 02 lasting 129.6 s (Online Resource 1, Fig. S11)...` | **문장 삭제** (`DS-B2` run 19만 유지) |
| `main.tex` `L479` | `elevated casters left lectern floor-contact alignment unverified and hall run 02 contact status unknown.` | **`elevated casters left lectern floor-contact alignment unverified.`** |
| `main.tex` `L484` | `0.881 mean and 0.959 median IoU` | 재계산 Mean / Median IoU 갱신 |
| [`cover_letter_draft.md`](submission/cover_letter_draft.md) | `L5`: `48.39%`·`60 retained bags`; `L7`: IoU/Prec/Rec; `L9`: `60-bag`, `23 hall/lectern runs` | **`48.27%`·`57 retained bags`**, 재계산 IoU/Prec/Rec, **`57-bag`**, **`20 hall runs and 4 static lectern placements`** |
| [`JINT/README.md`](../README.md) | `V-lidar초안_8.pdf`, 9코호트, `DS-H2 21/21`, `DS-H3` 01·02번, 60-bag | `V-lidar초안_9.pdf`, 8코호트, `DS-H2 20/20` baseline, `DS-H3` 정지 4배치, 57-bag, IoU 동기화 |

---

## 4. 최종 실행 및 행정 마감 체크리스트

- [x] **NUC 데이터 재계산**:
  - [x] `audit_floor_class_cohorts.py` (`nav_day_light_20`) 재실행 → `300/300` 확인
  - [x] `extract_floor_gt_frames.py` (`nav_day_light_20` 2장) + Mask2Former + 저자 검수 + `eval_floor_segmentation_gt.py` → `Table 3` 확정
  - [x] `audit_retained_field_scans.py` (57 bags) → `Table 8` 및 drift 최댓값 검증
  - [x] `report_lectern_session.py` + `render_evidence_figures.py` → `ESM_1.pdf` `S11` 2패널 재생성
  - [x] `lectern_goals.csv` 정리 + `build_numeric_supplement.py` / `recompute_numeric_supplement.py` → `ESM_2.zip` 재생성
- [x] **원고·주변 문서 반영**: §3 전 항목 (`main.tex`, `cover_letter_draft.md`, `JINT/README.md`) 동기화
- [x] **NUC 빌드 및 무결성 검증**: `bash JINT/manuscript/build_manuscript.sh` → `V-lidar초안_9.pdf` (19쪽 유지, `Overfull \hbox = 0`, 새 `Fig. 1` 로봇 사진 및 Abstract `2.7×–67×` 일반체 시각 확인), `JINT_draft_source.zip`, `JINT_author_review.pdf` 동기화
- [ ] **교수님·공저자 최종 행정 승인**:
  - [ ] 새 논문 제목, `Table 2` `Dates` 열 생략 유지 여부, 초음파 처방 제거 방향 최종 확인
  - [ ] `\pending{R3}`–`\pending{R7}` 해소 및 `Author contributions` ([`main.tex` L501](../manuscript/main.tex#L501)) CRediT 역할 구체화
  - [ ] [`cover_letter_draft.md`](submission/cover_letter_draft.md) 단독 투고 선언·제어로봇시스템학회지 비중복 최종 승인 후 `prepare_upload.py --approved-for-submission YYYY-MM-DD` 실행


## 초안 9 실행 결과

- 저자는 `nav_day_light_20`의 281·845번 프레임에서 표시된 두 바닥 경계를 수정 없이 승인했다. 나머지 34개 행의 채점 결과와 주석은 이전 판본과 일치한다. 36장의 scan-band IoU 평균은 0.887848, 중앙값은 0.958935이다. 표본 교체 결과이며 모델 가중치는 동일하다. [경계 비교](../analysis/floor_gt_labeling/day_light_20_review.jpg) · [Table 3 집계](../analysis/evidence/floor_segmentation_gt_summary.csv)
- 300프레임 모두 배포 모델에서 바닥을 검출했다. DS-H2의 60프레임 평균 스캔 대역 바닥 점유율은 55.35%였다. DS-H2 GT 6장의 최대 밝은 픽셀 비율은 13.52%(8비트 RGB 중 한 채널 이상 245 이상)였다.
- Table 8은 57개 원 bag, 25,384스캔, 유한 반환 3,212,464개다. 57개 bag 모두 10 m 초과 반환이 있었으며 해당 프레임 비율은 48.27%였다. 정지 명령 1초 이상 및 odom 샘플 2개 이상을 충족한 것은 17개 bag의 24구간이었다. 구간 시작점 대비 최대 변위는 1.84963 mm, 최대 yaw 폭은 0.83786703°였다. Table 9의 57회와는 복도 17회만 겹친다.
- S11은 혼합 조명 아래 정지 배치 사진과 해당 카메라 영상으로 재생성했다. 분석에서 제외한 11월 30일 두 주행의 실패·개입 기록과 11월 29일 미세튜닝 회차의 모델 로그는 이력으로 보존했다. [주행 기록](../analysis/evidence/lectern_field.csv)
- 본문 19쪽, 공저자 검토본 21쪽, Online Resource 1 11쪽. 제출용 소스 ZIP 독립 컴파일과 Online Resource 2 독립 재계산(13개 표)을 확인했다. 교신저자·공저자 승인 및 외부 배포는 별도다.
