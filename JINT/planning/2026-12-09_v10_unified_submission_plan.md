# JINT 최종 투고 확정 통합 계획서 (`12/11` 금요일 초회 투고 기준) · 2026-12-09

- **기준 커밋 / 원고**: `paper/jint-2026-12` @ `98f0121` ([`main.tex`](../manuscript/main.tex) 503행, [`V-lidar초안_9.pdf`](../V-lidar%EC%B4%88%EC%95%88_9.pdf) 19쪽 보존, [`ESM_1.pdf`](../analysis/evidence/ESM_1.pdf) 11쪽, [`ESM_2.zip`](../analysis/evidence/ESM_2.zip) 64개 파일)
- **통합 대상**: [`2026-12-08_professor_feedback_final_submission_plan.md`](2026-12-08_professor_feedback_final_submission_plan.md), [`2026-12-08_de_reporting_and_consistency_audit.md`](2026-12-08_de_reporting_and_consistency_audit.md), 및 12/7 심층 감사 결과를 **단일 모순 없는 최종 실행 기준**으로 통합한다.

---

## 1. 최종 확정 의사결정 5건 (Team & Professor Scope Locked)

| 항목 | 최종 확정 내용 | 근거 · 반영 범위 |
| :--- | :--- | :--- |
| **① 추가 실험 (1·2·3)** | **이번 투고에서는 전부 제외 (Major Revision 이관)** | 실험 1(정적 `MAE/RMSE`)·실험 2(LiDAR/DA-V2 동일 Nav2 주행)·실험 3(`2°/12°`·게이팅 실주행) 모두 12/11 이후 Revision 대비 과제로 이관하고 원고·보충자료 완성에 집중. |
| **② 논문 제목 (Title)** | **안 2 (절충안 확정):**<br>`V-LiDAR: Task-Oriented Monocular Virtual Scanning for Efficient Indoor Robot Navigation` | `Task-Oriented` 차별성과 `Virtual Scanning` 방법론을 모두 살린 10단어 제목. 러닝타이틀·메타데이터·`ESM_1`·`ESM_2`·커버레터까지 5곳 일괄 동기화. |
| **③ 초록 (Abstract)** | **다듬은 안 B (231단어 확정):**<br>GPT 서사 구조 + 사실 보정 4건 + **`0.888 mean IoU` (`active scan band`, `36 human-verified indoor frames`)** + 동사 중복 제거 | 추가 실험 없이 투고하는 조건에서 **연산 효율(`14.22 ms`, `2.7–67×`) · 인식 정확도(`0.888 IoU`) · 실주행 회피(`85% (17/20)`)** 3축을 1쪽에서 완결 방어. |
| **④ 근거리 초음파/근접 센서** | **Title · Abstract · §§1–5 제외 / `§6`·`§7` 향후 과제 끝 1구절만 포함** | 단안(`monocular`) 핵심 초점과 비처방 원칙을 지키면서, 12/2 교수님 의견 및 `<2.18 m` 사각지대 심사 방어를 위해 **`(not tested here)`** 한정의 미실험 향후 과제로 1구절만 명시. |
| **⑤ 윤리 · 중복 투고** | **블로커 없음 (`ICROS 무관 / IJCAS 리젝 종결`)** | 제어로봇시스템학회지(ICROS) = V-LiDAR와 무관한 별도 논문, IJCAS(`JCAS-D-26-00860`) = 리젝 종결. |

---

## 2. 확정 Title · Abstract · Conclusion 전문 (LaTeX 적용용)

### 2-1. Title 동기화 5곳
1. [`JINT/manuscript/main.tex` L31](../manuscript/main.tex#L31): `\hypersetup{pdftitle={V-LiDAR: Task-Oriented Monocular Virtual Scanning for Efficient Indoor Robot Navigation}, ...}`
2. [`JINT/manuscript/main.tex` L37](../manuscript/main.tex#L37): `\title[\vlidar{} for indoor robot navigation]{V-LiDAR: Task-Oriented Monocular Virtual Scanning for Efficient Indoor Robot Navigation}` *(러닝타이틀에서도 `mobile` 정리)*
3. [`JINT/analysis/render_evidence_figures.py` L34–35](../analysis/render_evidence_figures.py#L34-L35):
   ```python
   SUPPLEMENT_TITLE = ("V-LiDAR: Task-Oriented Monocular Virtual Scanning\n"
                       "for Efficient Indoor Robot Navigation")
   ```
   *(※ [`build_numeric_supplement.py`](../analysis/build_numeric_supplement.py) `L224`의 `README.txt` 제목도 `SUPPLEMENT_TITLE`을 import하므로 자동 동기화; `ESM_1.pdf`는 p.1 제목 + PDF `Title` 메타데이터까지 갱신 확인 필요)*
4. [`JINT/planning/submission/cover_letter_draft.md` L3](submission/cover_letter_draft.md#L3): 새 제목으로 교체.

### 2-2. 확정 Abstract ([`main.tex` L48](../manuscript/main.tex#L48) · 실측 231단어)
```latex
\abstract{Reliable obstacle perception is essential for autonomous mobile robot navigation. While monocular depth estimation provides an alternative to dedicated range sensors, dense depth prediction imposes substantial computational overhead that may be unnecessary for obstacle avoidance in structured indoor environments. This paper presents V-LiDAR, a lightweight, task-oriented perception framework that generates virtual 2D laser scans directly from traversable floor boundaries using a single RGB camera. Rather than estimating dense scene depth, V-LiDAR exploits calibrated ground-plane geometry to extract navigation-relevant obstacle distances and combines temporal filtering with offline-validated pre-filter range screening to improve scan stability and responsiveness. The generated scans are directly integrated into ROS~2 Navigation2 without modifying its planning and control architecture. Experimental results show that V-LiDAR achieves an average offline processing time of 14.22~ms per frame on an onboard CPU, cutting 4-thread CPU computation by \textnormal{2.7\texttimes--67\texttimes} compared with representative monocular depth estimation methods while maintaining 0.888 mean intersection-over-union within the active scan band across 36 human-verified indoor frames. Field deployments across multiple indoor environments confirm the feasibility of virtual-scan-based navigation, reaching an 85\% (17/20) obstacle passage rate in bridge obstacle trials. Furthermore, quantitative analyses of camera mounting geometry, sensing coverage, and temporal filtering characterize the operational limits of monocular virtual scans and provide practical deployment guidelines. These findings highlight the potential of task-oriented geometric perception as a computationally efficient alternative to dense depth estimation for indoor mobile robot navigation.\JINTPairedAbstract}
```
- **내장된 사실 방어 6건**: ① `offline-validated pre-filter range screening`, ② `average offline processing time of 14.22~ms per frame`, ③ `4-thread CPU computation` + `\textnormal{...}` 볼드 깨짐 방지, ④ `within the active scan band across 36 human-verified indoor frames`, ⑤ `85\% (17/20) in bridge obstacle trials` (`controlled` 삭제 및 `DS-B1` `7/20`과 혼동 차단), ⑥ `demonstrate`/`achieving` 동사 중복 제거.

### 2-3. 확정 Conclusion ([`main.tex` L481](../manuscript/main.tex#L481))
```latex
V-LiDAR demonstrates that task-oriented floor-boundary projection offers a computationally efficient alternative to dense monocular depth estimation for indoor ROS~2 Navigation2, running in $14.22\text{ ms}$ offline ($7.86\text{ ms}$ at 4 threads) and reducing 4-thread CPU compute by $2.7\times$--$67\times$ while achieving $0.888$ mean and $0.959$ median IoU within the active scan band across 36 human-verified frames from six indoor datasets. Offline paired replay confirms that pre-filter $0.1$--$10\m$ range gating removes far-field EMA carryover lag without delaying common multi-frame $5\m$ detections (trading one-frame admission shifts following $>10\m$ resets), whereas bridge obstacle trials ($17/20$ passages) delineate the practical limits imposed by lateral FOV exit and the $2.18\m$ near-field blind zone. Together, these findings establish actionable geometric and filtering guidelines for monocular virtual scanning; static metric range benchmarking, closed-loop comparison against physical LiDAR and dense-depth virtual scans, camera pitch-angle validation, and pairing near-field proximity sensing (e.g., short-range ultrasonic sensors, not tested here) for dynamic blind-zone coverage remain future work.
```

---

## 3. 본문(`main.tex`) 일괄 수정 맵 — 모순 제거 · 정합성 · 탈보고서투 통합

### 3-1. 필수 정합성 · 논리 오기 교정 (Tier 1)
1. **초록·제목 키워드 본문 연결 (`L90`, `L92`, `L473`)**: 서론([`L90–92`](../manuscript/main.tex#L90-L92))과 논의([`L473`](../manuscript/main.tex#L473))에 `task-oriented` 프레이밍을 1–2회 자연스럽게 반영한다.
2. **Table 2 캡션 ↔ `ESM_2.zip` 정합 & `DS-P1` `costmap` 추가 ([`L189`](../manuscript/main.tex#L189), [`L203`](../manuscript/main.tex#L203))**:
   - `L189`: `"archived separately in Online Resource~2"` (현재 `day_light_21` 0건으로 허위) 및 `"57-bag baseline audit"` (`DS-B2` 5회 `sunlight` 혼용과 모순) 표현 제거 →
     `"Two additional DS-H3 driving starts (archived in Online Resource~2) and one extra DS-H2 check run using a fine-tuned model beyond the 20-run baseline sequence were excluded from the 57-bag range audit."`
   - `L203`: `DS-P1` 행 `Signals`에 `costmap` 추가 (`RGB, \texttt{/scan}, \texttt{/odom}, costmap`).
3. **`DS-C1` 17회 vs `runs 19, 20` 번호 공백 1문장 투명화 ([`L186`](../manuscript/main.tex#L186))**:
   - `Only the 17 corridor runs contribute to both sets.` 뒤에 추가:
     `"For \texttt{DS-C1}, three attempts in the original 20-trial corridor sequence (runs~04 and~12, discarded after operator interruption during pedestrian interference or contact, and run~05, which aborted at initialization without a saved recording) are excluded from the 17 retained logs while preserving original run indices (runs~01--20)."` *(※ `04`·`12`번은 `60–65 s` 주행 후 중단이므로 `"interrupted starts"`로 오기하지 말 것)*
4. **`§5.2` `L273` 오표현 교정 ([`L273`](../manuscript/main.tex#L273))**:
   - `"1.8x--34x faster natively"` → **`"1.8x--34x faster under default OpenVINO execution"`** (`1.8×–34×`는 OpenVINO FP16 수치).
5. **`Table 5` (`L287`) 4스레드 제한 서브프로세스 구분 명시 ([`L287`](../manuscript/main.tex#L287))**:
   - 캡션에 `default OpenVINO threading`과 별도 `isolated 4-thread subprocess (VmHWM and CPU 4T; 7.86--454.43 ms E2E under 4-thread capping)` 구분을 명시해 `14.22 ms × 198 × 3.35 ≠ 5.25 s` 오해를 원천 차단.
6. **`§5.3` 필터 지연 투명 병기 & `multi-frame` 유지 ([`L314`](../manuscript/main.tex#L314), [`L352`](../manuscript/main.tex#L352), [`L470`](../manuscript/main.tex#L470))**:
   - `L314`·`L470`: 반복 방어구 축약하되 **`common multi-frame 5 m detections`** 한정은 반드시 유지 (`1-frame`에는 `bridge_pilot_1` `deployed_only=2` 존재). `L314`에 `following >10 m resets` 1프레임 전환 단서 연결.
   - `L352`: `recomputed_screening_duration.csv`의 `0.1–10 m` 1프레임 전환(**`190/387 (49.1%)`, `84/192 (43.8%)`**)과 `recomputed_active_goal_filter_audit.csv`의 **배포 필터(deployed filtering)** `>5.0 m` EMA 관성 제외(**`102`건 / `24`건**, `2프레임` `10`건[`wheeled_blue_bin_base` `2`건] / `3`건)를 2문장으로 명확히 분리 병기.
7. **`Table 9` (`L405`) `Median time` 완료 주행 한정 명시 ([`L405`](../manuscript/main.tex#L405))**:
   - 캡션 끝 추가: **`"Median completion time is computed over completed runs only."`**
8. **`§5.4` `L421` (`DS-B2` `sunlight` 5회 + `runs 18–20` 중복) & `Data availability` (`L494`)**:
   - `L421`: `runs 05, 17–20` `sunlight` 모델 사용 및 **`47 frames from runs~18--20 were later exported into a subsequent fine-tuning split`** 명시 (시간 오해 방지용 `from runs~18--20`).
   - `L494`: `floor_detector.py` 평가 후 기본값 변경(`model_variant:=default`, `enable_mask_stabilizer:=false` 필요) 1문장 추가.
9. **`§5.5` `L464` 오도메트리 최악 사례 한정 ([`L464`](../manuscript/main.tex#L464))**:
   - `"In the worst case, odometry logged +2.49 m over 9.99 s"` (`DS-C1 run 19`의 `5.59 m / 18.98 s`와 불일치) → **`"In the worst optical-flow-checked case (\texttt{DS-B1} run~01), odometry logged +2.49 m over 9.99 s"`**.
10. **`§6` 초음파 향후 과제 1구절 · 오타 · 구두점 · 잔여 표현**:
    - **`L141` `2.56 m`는 절대 수정하지 않고 유지** (`distance_lut_2d.npy` 모서리 `2.5584 m`, `L180` `2.44 m = 5.00 - 2.56`).
    - `L263`: `In \texttt{DS-H3} stationary lectern tests over $2\le t < 12\text{ s}$`.
    - `L470`·`L476`: `L470` 말미에 미실험 향후 근접 센서 보완 1구절 추가(초음파 `not tested here` 수준), `L473` `$2.7\times$--$67\times$` 통일, `L476` 쉼표 오타 `base motivate` 제거.
    - `L484`: `Online Resource~1 (\texttt{ESM\_1.pdf}) gives scenes (Fig.~S1), CPU CDFs (Fig.~S2), and field diagnostics (Figs.~S3--S11).`
    - `Fig. 1–9` 캡션 끝 마침표 통일 (`L123, L146, L212, L282, L348, L375, L440, L447, L454`).
    - `multi-clip` (`L48, L224, L239, L242`) → `retained RGB cohorts`.

### 3-2. 탈보고서투(`De-reporting`) 정비 및 표현 사실 일치 (Tier 2)
- [`2026-12-08_de_reporting_and_consistency_audit.md`](2026-12-08_de_reporting_and_consistency_audit.md) §2–4에 따라, 본문 **19쪽 골격과 핵심 검증 분모는 손상 없이 유지**하면서 보고서 인상을 주는 과잉 감사 세부를 덜어낸다:
  - `L127`: `Setup 1`/`Bridge 02` `1,055/1,057`, `390/423`, `0.1 mm` 배포 체크섬 상세는 Online Resource 2로 위임.
  - `L224`: `>=245` 포화율(`16.6%`, `13.5%`), `+0.0004` 정점 수정 델타 등 QA 미세 수치는 1–2구절로 압축; `L229–230` (`independent human operator`)은 `c_bridge_2026-11-28_29_field_adjudication.csv`·`README.txt`(`retrospective Korean notes`)와 모순되지 않게 `"operator field notes recorded during trial adjudication"` 등으로 사실과 일치시킴.
  - `L239`: `§5.1` 서두는 `36-frame GT IoU (0.888/0.959)`를 먼저 제시하고 `300/300` 체크는 1구절로 축소.
  - `L275`: `Table 5`에 열도 없는 `0/198`·`198/198 frames exceeded 100 ms` 삭제; `L379`: `17 bags / 24 intervals / 1.85 mm` TF 점검은 1구절로 축소; `L460–465`: 셀 수(`1,456`, `1,811 cells`)·콜백 밀리초 나열을 메커니즘 중심으로 압축.
  - 본문 산문에서 과도하게 반복되는 `cohort(s)`(23회)와 `(Online Resource~2)`(15회) 꼬리표는 핵심 위치(`§4.1`, `§5.2`, `Supplementary information`, `Data availability`) 중심으로 정리하고 일반 산문에서는 `datasets` / `recording sessions` / `environments`(물리 공간 3종 문맥 한정) 사용.
  - `Table 10` (`L423–435`): `DS-B2` 부분집합 수치는 3행 독립 표 대신 `L421` 1문장으로 통합할지, 아니면 리뷰어 투명성(3-way subset)을 위해 표를 유지할지 편집 시 19쪽 분량 밸런스(`§3-3`)를 보고 최종 결정.

---

## 4. 보충자료(`ESM_1.pdf`, `ESM_2.zip`), 커버레터, 빌드 스크립트 동기화

| 대상 | 파일 · 줄 번호 | 수정 내용 | 비고 |
| :--- | :--- | :--- | :--- |
| **`Fig. 3(a)`** | [`site_views_archive.json` L6](../analysis/evidence/site_views_archive.json#L6) | `"Palgakjeong Hall"` → `"Daylight hall"` | `render_archive_figures.py` NUC 재실행 필요 |
| **`ESM_1` `S3`, `S8`, `S9`, `S10`, `S11`** | [`render_evidence_figures.py` L34–35, L283–285, L318, L322–333](../analysis/render_evidence_figures.py)<br>[`analyze_navigation_bags.py` L91–116](../analysis/analyze_navigation_bags.py#L91-L116) | `SUPPLEMENT_TITLE` 새 제목 반영, `S3`/`S10` `September → DS-H1` (`S3`은 `twenty_runs.json` 기반 `refresh_s3_page()` 권장), `S8` `DS-C1 → DS-P1`, `S9` 제목 `Bridge pilot 2 (DS-P1)`/`Bridge pilot 5 (DS-P1)` + `axes[0, 1].legend(frameon=False, fontsize=8, loc="upper right")` (`--output-dir /tmp/nav_plot_tmp` 사용; 원 bag 없을 시 PyMuPDF 벡터 직접 편집), `S11` `"Daylight hall under mixed daylight and indoor lighting (DS-H3). ..."` (**백틱 금지**). `ESM_1` p.1 제목 + PDF `Title` 메타데이터 동기화 확인. |
| **`ESM_2/README.txt` & 스크립트** | [`build_numeric_supplement.py` L224, L249, L290, L299, L326, L339, L347, L416–419, L427, L430, L480–482](../analysis/build_numeric_supplement.py)<br>[`audit_filter_settings.py` L134](../analysis/audit_filter_settings.py#L134) | `L249`: `Section 5.3 cadence summary (DS-P1)` *(※ `Table 6` 아님 — `Table 6`은 `tab:filter`)*; `L290` & `audit_filter_settings.py L134`: `Fig. 5(a)`; `L299/L326`: `Table 7`; `L339/L347`: `DS-C1 corridor`; `L417`: `(excluded from ESM_2)`; `L419`: `v9` 삭제; `L427`: `Table 4`; `L430`: `Section 3.2 and Table 1`; `L480–482`: `Table 5` 연결 문구 추가. | `--from-archive` 실행 후 `recompute_numeric_supplement.py` 13개 표 검증 |
| **`build_manuscript.sh`** | [`build_manuscript.sh` L33, L42, L50](../manuscript/build_manuscript.sh#L33-L50) | `L33` 미사용 `lectern_{ranges,field,goals}.csv` 복사 제외 + `L42`·`L50` `cmp -s` 비교 대상을 `../analysis/evidence/lectern_*.csv`로 함께 수정. | L33만 지우면 `--palgakjeong`/`--chair-log` 파손됨 |
| **`cover_letter_draft.md`** | [`cover_letter_draft.md`](submission/cover_letter_draft.md) + Drive 사본 | 새 제목 + 서사 톤 개편 + 최신 수치(`14.22 ms offline (7.86 ms at 4 threads)`, `48.27% of scan frames`, `57-bag`, `0.888 IoU / 0.929 precision / 0.929 recall`, `20 baseline hall runs + 4 stationary lectern placements`) 반영, 선행 확장은 `ICCAS 2026 Ref. [8]`만 유지. | 현재 Drive 사본은 `v8` 구수치 상태이므로 동시 동기화 필수 |
| **문서 위생** | [`JINT_draft_checklist.md`](submission/JINT_draft_checklist.md), [`JINT/README.md`](../README.md) | 구버전 `"24쪽 · 그림 1–11 · 표 1–7"` 갱신, `ICROS: 무관(별도 논문) / IJCAS: 리젝 종결` 마감 반영. | |

---

## 5. 12/9(수) ~ 12/11(금) 최종 실행 및 행정 마감 일정

1. **원고 · 스크립트 일괄 패치 및 빌드 (`12/9` ~ `12/10`)**:
   - NUC(`source /opt/ros/humble/setup.bash`)에서 `~/data/bags/` 보존 여부 확인 후 §4 그림/보충자료 스크립트 및 §2–3 `main.tex` 반영.
   - `recompute_numeric_supplement.py` 검증 → `bash JINT/manuscript/build_manuscript.sh` 실행 → **`Overfull \hbox = 0`**, `Undefined = 0`, **`<=19`쪽 유지**, `Ref. [8]` = ICCAS 2026 확인.
   - PNG(`pdftoppm` 130–150 dpi) 시각 검수: 본문 `p.1`(제목·초록 볼드 깨짐 없음), `p.6`(Table 2), `p.7`(Fig. 3a `Daylight hall`), `p.11`(Table 5·§5.3), `p.13`(Table 9), `p.16–19`(§6–§7·References) 및 `ESM_1.pdf` `S1, S3, S8–S11`.
   - `V-lidar초안_9.pdf` 보존 및 구버전 `V-lidar초안_7/8.pdf` 아카이브 정리.
2. **행정 마감 및 업로드 (`12/10` ~ `12/11`)**:
   - `\pending{R3..R7}` 5건 해소 및 `Author contributions` (`L499`: 동등 기여 유지 vs 6인 CRediT 역할 분담) 확정.
   - 교수님께 새 제목(안 2)·초록(안 B, 231단어)·추가 실험 Revision 이관·`§6/§7` 초음파 1구절 포함 여부 최종 확인.
   - `python3 JINT/planning/submission/prepare_upload.py <OUTPUT_DIR> --approved-for-submission 2026-12-11` 실행 후 JINT Editorial Manager 투고.
