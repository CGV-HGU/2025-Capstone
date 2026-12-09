# JINT 최종 투고 확정 통합 계획서 (`12/11` 금요일 초회 투고 기준) · 2026-12-09 (최종 보완본)

- **기준 커밋 / 원고**: `paper/jint-2026-12` @ `71874a8` ([`main.tex`](../manuscript/main.tex) 503행, [`V-lidar초안_9.pdf`](../V-lidar%EC%B4%88%EC%95%88_9.pdf) @ `d2af87a` 19쪽 보존, [`ESM_1.pdf`](../analysis/evidence/ESM_1.pdf) 11쪽, [`ESM_2.zip`](../analysis/evidence/ESM_2.zip) 64개 파일)
- **통합 대상**: [`2026-12-08_professor_feedback_final_submission_plan.md`](2026-12-08_professor_feedback_final_submission_plan.md), [`2026-12-08_de_reporting_and_consistency_audit.md`](2026-12-08_de_reporting_and_consistency_audit.md), 및 12/7–12/9 2차 교차 감사에서 적발된 잔여 모순·실행 함정을 **단일 실행 기준**으로 완결 통합한다.

---

## 1. 최종 확정 의사결정 5건 (Team & Professor Scope Locked)

| 항목 | 최종 확정 내용 | 근거 · 반영 범위 |
| :--- | :--- | :--- |
| **① 추가 실험 (1·2·3)** | **이번 투고에서는 전부 제외 (Major Revision 이관)** | 실험 1(정적 `MAE/RMSE`)·실험 2(LiDAR/DA-V2 동일 Nav2 주행)·실험 3(`2°/12°`·게이팅 실주행) 모두 12/11 이후 Revision 대비 과제로 이관하고 원고·보충자료 완성에 집중. |
| **② 논문 제목 (Title)** | **안 2 (절충안 확정):**<br>`V-LiDAR: Task-Oriented Monocular Virtual Scanning for Efficient Indoor Robot Navigation` | `Task-Oriented` 차별성과 `Virtual Scanning` 방법론을 모두 살린 10단어 제목. 러닝타이틀·메타데이터·`ESM_1`·`ESM_2`·커버레터까지 일괄 동기화. |
| **③ 초록 (Abstract)** | **다듬은 안 B (233단어 확정):**<br>GPT 서사 구조 + 사실 보정 4건 + **`for floor segmentation within the active scan band across 36 human-verified indoor frames`** + `obstacle` 중복 제거 | 추가 실험 없이 투고하는 조건에서 **연산 효율(`14.22 ms`, `2.7–67×`) · 인식 정확도(`0.888 IoU`) · 실주행 회피(`85% (17/20)`)** 3축을 1쪽에서 완결 방어. |
| **④ 근거리 초음파/근접 센서** | **Title · Abstract · §§1–5 제외 / `§6`·`§7` 향후 과제 끝 1구절만 포함** | 단안(`monocular`) 핵심 초점과 비처방 원칙을 지키면서, 12/2 교수님 의견 및 `<2.18 m` 사각지대 심사 방어를 위해 **`(not tested here)`** 한정의 미실험 향후 과제로 `§6`·`§7`에 대칭 명시. |
| **⑤ 윤리 · 중복 투고** | **블로커 없음 (`ICROS 무관 / IJCAS 리젝 종결`)** | 제어로봇시스템학회지(ICROS) = V-LiDAR와 무관한 별도 논문, IJCAS(`JCAS-D-26-00860`) = 리젝 종결. |

---

## 2. 확정 Title · Abstract · Discussion(Limitations) · Conclusion 전문

### 2-1. Title 동기화 (`main.tex` · `ESM_1` · `ESM_2` · `cover_letter_draft.md`)
1. [`JINT/manuscript/main.tex` L31](../manuscript/main.tex#L31): `\hypersetup{pdftitle={V-LiDAR: Task-Oriented Monocular Virtual Scanning for Efficient Indoor Robot Navigation}, ...}`
2. [`JINT/manuscript/main.tex` L37](../manuscript/main.tex#L37): `\title[\vlidar{} for indoor robot navigation]{V-LiDAR: Task-Oriented Monocular Virtual Scanning for Efficient Indoor Robot Navigation}`
3. [`JINT/analysis/render_evidence_figures.py` L34–35](../analysis/render_evidence_figures.py#L34-L35):
   ```python
   SUPPLEMENT_TITLE = ("V-LiDAR: Task-Oriented Monocular Virtual Scanning\n"
                       "for Efficient Indoor Robot Navigation")
   ```
   *(※ [`build_numeric_supplement.py`](../analysis/build_numeric_supplement.py) `L224`의 `README.txt` 제목도 `SUPPLEMENT_TITLE`을 import하므로 자동 동기화; `ESM_1.pdf`는 p.1 제목 + PDF `Title` 메타데이터까지 별도 패치 확인)*
4. [`JINT/planning/submission/cover_letter_draft.md` L3](submission/cover_letter_draft.md#L3): 새 제목으로 교체.

### 2-2. 확정 Abstract ([`main.tex` L48](../manuscript/main.tex#L48) · 실측 233단어)
```latex
\abstract{Reliable obstacle perception is essential for autonomous mobile robot navigation. While monocular depth estimation provides an alternative to dedicated range sensors, dense depth prediction imposes substantial computational overhead that may be unnecessary for obstacle avoidance in structured indoor environments. This paper presents V-LiDAR, a lightweight, task-oriented perception framework that generates virtual 2D laser scans directly from traversable floor boundaries using a single RGB camera. Rather than estimating dense scene depth, V-LiDAR exploits calibrated ground-plane geometry to extract navigation-relevant obstacle distances and combines temporal filtering with offline-validated pre-filter range screening to improve scan stability and responsiveness. The generated scans are directly integrated into ROS~2 Navigation2 without modifying its planning and control architecture. Experimental results show that V-LiDAR achieves an average offline processing time of 14.22~ms per frame on an onboard CPU, cutting 4-thread CPU computation by \textnormal{2.7\texttimes--67\texttimes} compared with representative monocular depth estimation methods while maintaining 0.888 mean intersection-over-union for floor segmentation within the active scan band across 36 human-verified indoor frames. Field deployments across multiple indoor environments confirm the feasibility of virtual-scan-based navigation, reaching an 85\% (17/20) passage rate in bridge obstacle trials. Furthermore, quantitative analyses of camera mounting geometry, sensing coverage, and temporal filtering characterize the operational limits of monocular virtual scans and provide practical deployment guidelines. These findings highlight the potential of task-oriented geometric perception as a computationally efficient alternative to dense depth estimation for indoor mobile robot navigation.\JINTPairedAbstract}
```

### 2-3. `§6 Limitations and future work` (`L476`) ↔ `§7 Conclusion` (`L481`) 대칭 문안
- **`§6` [`main.tex` L470](../manuscript/main.tex#L470) 말미** *(기존 `tilting the camera downward...` 유지 후 1문장 연결)*:
  `Pairing camera projection with near-field proximity sensing (e.g., short-range ultrasonic sensors, not tested here) could address dynamic blind-zone intrusions below $2.18\m$.`
- **`§6` [`main.tex` L476](../manuscript/main.tex#L476)** *(쉼표 오타 `base, motivate` 제거 + `§7` 4대 향후 과제 + `L216` `unassessable` 연결)*:
```latex
Three limitations bound the current findings. First, nominal CAD offsets of $0.50\m$ for the camera and $0.55\m$ for the virtual scan relative to the base motivate surveying the lens position and validating camera pitch-angle calibration under dynamic motion; the five odometry stalls motivate wheel-joint logging. Second, while we separate obstacle passage, Nav2 completion, and surveyed physical arrival \cite{anderson2018evaluation} alongside the 36-frame segmentation audit, physical arrival remained \emph{unassessable} without surveyed field endpoints and elevated casters left lectern floor-contact alignment unverified. Third, static metric range benchmarks against physical LiDAR, closed-loop A/B trials comparing physical LiDAR and dense MDE scans, and pairing near-field proximity sensing (e.g., ultrasonic fallback, untested here) remain future work.
```
- **`§7` [`main.tex` L481](../manuscript/main.tex#L481)**:
```latex
V-LiDAR demonstrates that task-oriented floor-boundary projection offers a computationally efficient alternative to dense monocular depth estimation for indoor ROS~2 Navigation2, running in $14.22\text{ ms}$ offline ($7.86\text{ ms}$ at 4 threads) and reducing 4-thread CPU compute by $2.7\times$--$67\times$ while achieving $0.888$ mean and $0.959$ median IoU within the active scan band across 36 human-verified frames from six indoor datasets. Offline paired replay confirms that pre-filter $0.1$--$10\m$ range gating removes far-field EMA carryover lag without delaying common multi-frame $5\m$ detections (trading one-frame admission shifts following $>10\m$ resets), whereas bridge obstacle trials ($17/20$ passages) delineate the practical limits imposed by lateral FOV exit and the $2.18\m$ near-field blind zone. Together, these findings establish actionable geometric and filtering guidelines for monocular virtual scanning; static metric range benchmarking, closed-loop comparison against physical LiDAR and dense-depth virtual scans, camera pitch-angle validation, and pairing near-field proximity sensing (e.g., short-range ultrasonic sensors, not tested here) for dynamic blind-zone coverage remain future work.
```

---

## 3. 본문(`main.tex`) 일괄 수정 맵 — 모순 제거 · 정합성 · 탈보고서투 통합

### 3-1. 필수 정합성 · 논리 오기 교정 (Tier 1)
1. **`Task-Oriented` 본문 연결 ([`L90–92`](../manuscript/main.tex#L90-L92), [`L473`](../manuscript/main.tex#L473))**: 서론과 논의에 `task-oriented` 프레이밍을 1–2회 반영(`§1` 첫 문단/연구 질문 및 `§6` 효율 대비 트레이드오프 문단).
2. **`R3` 참고문헌 번호(`[19]`) 및 채널 0 검증 명확화 ([`L127–128`](../manuscript/main.tex#L127-L128))**:
   - `V-lidar초안_9.pdf` p.19에서 `[18]`은 `Ultralytics (v8.3.4)`이고 **`[19]`(`\cite{floorproject}`)가 Roboflow 데이터셋**임. 또한 `yolo11n_seg_checkpoint_meta.json` 원본 라벨은 `{"0": "person", "1": "floor"}`였으나 배포 노드(`floor_detector.py` L52–55)와 300프레임 감사에서는 출력 채널 `0`이 바닥으로 작동함을 검증 완료 → `R3` 마감 시 원 학습셋 분할 미보존과 채널 `0` 검증 출처(`[19]`)를 일관되게 정리.
3. **Table 2 캡션 · 신호 정비 ([`L189`](../manuscript/main.tex#L189), [`L203–204`](../manuscript/main.tex#L203-L204))**:
   - `L189`: `"archived separately in Online Resource~2"`(현재 `day_light_21` 0건) 및 `"57-bag baseline audit"` 표현 제거 →
     `"Two additional DS-H3 driving starts (archived in Online Resource~2) and one extra DS-H2 check run using a fine-tuned model beyond the 20-run baseline sequence were excluded from the 57-bag range audit."`
   - `L203`: `DS-P1` `Signals`에 `costmap` 추가 (`RGB, \texttt{/scan}, \texttt{/odom}, costmap`).
   - `L204` (`DS-M1`): 원 bag(`rosbag_inventory.csv` L35–36)에는 `/scan`(652·515건)이 존재하나 본 연구의 CPU/접근/반사광 평가(`Table 5`, `Fig. 4`)에서는 `RGB, \texttt{/odom}`만 사용하므로 캡션 또는 각주로 `Table 2`의 `Signals`가 평가에 사용된 주요 스트림 기준(`L197` `DS-B1`은 부분 잔존 RGB만 포함)임을 명확히 맞춰 둔다.
4. **`DS-C1` 17회 vs `runs 19, 20` 번호 공백 1문장 투명화 ([`L186`](../manuscript/main.tex#L186))**:
   - `Only the 17 corridor runs contribute to both sets.` 뒤에 삽입:
     `"For \texttt{DS-C1}, three attempts in the original 20-trial corridor sequence (runs~04 and~12, discarded after operator interruption during pedestrian interference or contact, and run~05, which aborted at initialization without a saved recording) are excluded from the 17 retained logs while preserving original run indices (runs~01--20)."`
5. **`§5.2` `L273` 오표현 교정 ([`L273`](../manuscript/main.tex#L273))**:
   - `"1.8x--34x faster natively"` → **`"1.8x--34x faster under default OpenVINO execution"`**.
6. **`Table 5` (`L287`) 캡션 직접 LaTeX 확정 (백틱 완전 제거)**:
```latex
\caption{Matched offline CPU latency (198 \texttt{DS-M1} frames, Intel Core Ultra~7 155H; default OpenVINO threading, PyTorch 4 threads, interop 1; OpenCV 4 threads), OpenVINO IR size, and isolated 4-thread subprocess Peak RSS (\texttt{VmHWM}) and cumulative CPU time (\texttt{CPU 4T}; $7.86$--$454.43\text{ ms}$ E2E under 4-thread capping). PT = PyTorch; OV = OpenVINO FP16; Met.\ = Metric Indoor; OV-vs.-PT mean error is $0.008\%$--$0.259\%$ (Online Resource~2).}\label{tab:timing}
```
7. **`§5.3` 필터 지연 투명 병기 & `multi-frame` 유지 ([`L314`](../manuscript/main.tex#L314), [`L352`](../manuscript/main.tex#L352), [`L470`](../manuscript/main.tex#L470))**:
   - `L314`·`L470`: 반복 방어구 축약하되 **`common multi-frame 5 m detections`** 한정 유지 (`L314`에 `following >10 m resets` 1프레임 전환 단서 추가).
   - `L352`: `recomputed_screening_duration.csv`의 `0.1–10 m` 1프레임 전환(**`190/387 (49.1%)`, `84/192 (43.8%)`**)과 `recomputed_active_goal_filter_audit.csv`의 **배포 필터(deployed filtering)** `>5.0 m` EMA 관성 제외(**`102`건 / `24`건**, `2프레임` `10`건[`wheeled_blue_bin_base` `2`건] / `3`건)를 2문장으로 분리 병기.
8. **`Table 9` (`L405`) `Median time` 완료 주행 한정 명시 ([`L405`](../manuscript/main.tex#L405))**:
   - 캡션 끝 추가: **`"Median completion time is computed over completed runs only."`**
9. **`§5.4` `L421` · `Table 10` (`L423–435`) 확정 규칙 & `Data availability` (`L494`)**:
   - **Table 10 확정 규칙 (Undefined Ref 원천 차단)**:
     - **기본 원칙**: **`Table 10` (`\label{tab:bridge-subsets}`)은 유지**하고 `L421`에 아래 2문장을 반영한다:
       `"Fifteen \texttt{DS-B2} runs used the baseline checkpoint, whereas five runs (runs~05 and~17--20) deployed a sunlight-fine-tuned checkpoint; 47 frames from runs~18--20 were later exported into a subsequent fine-tuning split, so Table~\ref{tab:bridge-subsets} reports both the full 20-run cohort and subsets excluding the overlap (17 runs) or all sunlight-model runs (15 runs), across which passage ($85.0\%$--$88.2\%$) and completion ($73.3\%$--$76.5\%$) remained consistent."`
     - **페이지 초과(`>19쪽`) 시 폴백 규칙**: 만약 `build_manuscript.sh` 결과 20쪽으로 넘어가고 `Fig. 6`/`Fig. 8` 미세 축소로도 19쪽이 안 되면 `Table 10`(`L423–435`)을 삭제하되, **동시에 `L421`의 `Table~\ref{tab:bridge-subsets}` 참조도 함께 제거**해 inline 수치(`85.0%--88.2%` passage, `73.3%--76.5%` completion)만 남긴다.
   - `L494`: `floor_detector.py` 평가 후 기본값 변경(`model_variant:=default`, `enable_mask_stabilizer:=false` 필요) 1문장 추가.
10. **`§5.5` `L464` 오도메트리 최악 사례 한정 ([`L464`](../manuscript/main.tex#L464))**:
    - `"In the worst case"` → **`"In the worst optical-flow-checked case (\texttt{DS-B1} run~01)"`**.
11. **기타 미세 교정**:
    - **`L141` `2.56 m` 유지** (`2.5584 m` LUT 모서리, `L180` `2.44 m = 5.00 - 2.56`).
    - `L263`: `In \texttt{DS-H3} stationary lectern tests over $2\le t < 12\text{ s}$`.
    - `L473`: `$2.7\times$--$67\times$` 통일.
    - `L484`: `Online Resource~1 (\texttt{ESM\_1.pdf}) gives scenes (Fig.~S1), CPU CDFs (Fig.~S2), and field diagnostics (Figs.~S3--S11).`
    - `Fig. 1–9` 캡션 끝 마침표 통일 (`L123, L146, L212, L282, L348, L375, L440, L447, L454`).
    - `multi-clip` (`L48, L224, L239, L242`) → `retained RGB cohorts`.

### 3-2. 탈보고서투(`De-reporting`) 정비 및 표현 사실 일치 (Tier 2)
- [`2026-12-08_de_reporting_and_consistency_audit.md`](2026-12-08_de_reporting_and_consistency_audit.md) §2–4에 따라 본문 핵심 검증 분모는 유지하되 보고서 어조를 덜어낸다:
  - `L127`: `Setup 1`/`Bridge 02` `1,055/1,057`, `390/423`, `0.1 mm` 체크섬 상세는 Online Resource 2로 위임.
  - `L224`: `>=245` 포화율(`16.6%`, `13.5%`), `+0.0004` 정점 수정 델타 압축; `L229–230` (`independent human operator`)은 `README.txt`(`retrospective Korean notes`)와 모순되지 않게 `"operator field notes recorded for trial adjudication"` 수준으로 정렬.
  - `L239`: `§5.1` 서두는 `36-frame GT IoU (0.888/0.959)`를 전면 배치하고 `300/300` 체크는 1구절로 축소.
  - `L275` `0/198`·`198/198 frames exceeded 100 ms` 삭제, `L379` `17 bags / 24 intervals / 1.85 mm` 1구절 축소, `L460–465` 셀 수 나열을 메커니즘 중심으로 압축.
  - 반복 어휘 `cohort(s)`(23회) 및 `(Online Resource~2)`(15회) 꼬리표를 핵심 위치 외 일반 산문에서 `datasets` / `recording sessions` / `environments`(물리 공간 3종 맥락 한정)로 풀어 쓴다.

---

## 4. 보충자료(`ESM_1.pdf`, `ESM_2.zip`), 커버레터, 빌드·동기화 스크립트 정비

| 대상 | 파일 · 줄 번호 | 수정 및 실행 내용 |
| :--- | :--- | :--- |
| **`Fig. 3(a)`** | [`site_views_archive.json` L6](../analysis/evidence/site_views_archive.json#L6) | `"Palgakjeong Hall"` → `"Daylight hall"` (`render_archive_figures.py` NUC 재실행 필요; 원 bag 부재 시 `pymupdf` 라벨 패치). |
| **`ESM_1` 전면 동기화** (`S1` + 메타데이터 + `S3` + `S8`–`S11`) | [`render_evidence_figures.py` L34–35, L283–285, L318, L322–333](../analysis/render_evidence_figures.py)<br>[`analyze_navigation_bags.py` L91–116](../analysis/analyze_navigation_bags.py#L91-L116) | `--refresh-navigation-pages`는 `S8–S11`만 교체하므로 **`S1` p.1 제목 + PDF `Title` 메타데이터(`SUPPLEMENT_TITLE`)와 `S3`를 반드시 별도 갱신**해야 함:<br>• `S3` (`L284`): 저장소 내 [`twenty_runs.json`](../../paper/review/verification/robot_20261118/twenty_runs.json) 기반 `refresh_s3_page()`로 `"Archived DS-H1 hall runs..."` 재렌더.<br>• `S1` & PDF 메타데이터: `pymupdf`로 새 제목 직접 패치 및 `doc.set_metadata({"title": ...})` 갱신 확인.<br>• `S8` (`L318`): `DS-C1 → DS-P1`.<br>• `S9` (`analyze_navigation_bags.py` `L91–116`): `Bridge pilot 2 (DS-P1)` / `Bridge pilot 5 (DS-P1)` + `axes[0, 1].legend(frameon=False, fontsize=8, loc="upper right")` (`--output-dir /tmp/nav_plot_tmp`; 원 bag 부재 시 `pymupdf`로 `pilot_command_odometry.pdf` 벡터/텍스트 직접 패치). 캡션 `"fifth recording"` → `"Bridge pilot 5 (DS-P1)"`.<br>• `S10` (`L326–328`): `September → DS-H1`.<br>• `S11` (`L331`): `"Daylight hall under mixed daylight and indoor lighting (DS-H3). ..."` (**백틱 금지**). |
| **`ESM_2/README.txt` & 스크립트** | [`build_numeric_supplement.py` L224, L238, L249, L290, L299, L326, L339, L347, L416–419, L427, L430, L480–482](../analysis/build_numeric_supplement.py)<br>[`audit_filter_settings.py` L134](../analysis/audit_filter_settings.py#L134) | `L224`: `SUPPLEMENT_TITLE` 자동 반영; `L249`: `Section 5.3 cadence summary (DS-P1)` *(※ `Table 6` 아님)*; `L290` & `audit_filter_settings.py L134`: `Fig. 5(a)`; `L299/L326`: `Table 7`; `L339/L347`: `DS-C1 corridor`; `L417`: `(excluded from ESM_2)`; `L419`: `v9` 삭제; `L427`: `Table 4`; `L430`: `Section 3.2 and Table 1`; `L238`·`L480–482`: `Table 5`와 `recomputed_cpu_openvino_e2e.csv` 연결 정리.<br>*(※ `replay_scan_filter.py` L24–25가 `sys.path`를 직접 추가하므로 `install/setup.bash`는 필수 아님; 단 `build_numeric_supplement.py` 실행 인터프리터에 `rclpy`, `cv_bridge`, `nav_msgs`, `sensor_msgs`, `ultralytics`, `numpy` 필요.)* |
| **`build_manuscript.sh`** | [`build_manuscript.sh` L33, L42, L50, L123–125](../manuscript/build_manuscript.sh#L33-L125) | `L33` 미사용 CSV 복사 제외 + `L42`·`L50` `cmp -s` 비교 대상을 `../analysis/evidence/lectern_*.csv`로 동시 수정. 빌드 후 `L123–125`가 `V-lidar초안_9.pdf`를 아카이브로 이동하므로 `git checkout -- JINT/V-lidar초안_9.pdf`로 루트에 복원 보존. |
| **`cover_letter_draft.md`** | [`cover_letter_draft.md`](submission/cover_letter_draft.md) + Drive 사본 | 새 제목 + 서사 톤 + 최신 수치(`14.22 ms offline (7.86 ms at 4 threads)`, `48.27% of scan frames`, `57-bag`, `0.888 IoU / 0.929 precision / 0.929 recall`, `20 baseline hall runs + 4 stationary lectern placements`) 반영, **`L7` `multi-clip` 제거**, 선행 확장은 `ICCAS 2026 Ref. [8]`만 유지, `prepare_upload.py` 파서용 **`"pending coauthor review"`**·**`"Sincerely,"`** 앵커 유지. |
| **체크리스트 · Drive 동기화** | [`JINT_draft_checklist.md`](submission/JINT_draft_checklist.md#L16-L24), [`JINT/README.md`](../README.md), [`sync_drive.sh`](../manuscript/sync_drive.sh) | `JINT_draft_checklist.md` 구버전 `"24쪽 · 약 210단어 · 그림 1–11 · 표 1–7"` 및 구 인용 번호(`[3], [7], [13]`) 갱신, `ICROS 무관 / IJCAS 리젝 종결` 반영. [`sync_drive.sh`](../manuscript/sync_drive.sh)는 `ESM_1.pdf`와 `cover_letter_draft.md`를 올리지 않으므로 최종 마감 시 별도 업로드 필수. |

---

## 5. 12/9(수) ~ 12/11(금) 최종 실행 및 행정 마감 일정

1. **원고 · 보충자료 일괄 패치 및 빌드 (`12/9` ~ `12/10`)**:
   - NUC에서 `~/data/bags/` 보존 여부 및 단일 Python 환경(`rclpy`, `cv_bridge`, `ultralytics`, `pymupdf`, `matplotlib`) 확인 후 §2–4 수정 반영 (`main.tex` `L92` 앞에는 새 인용을 넣지 않아 `Ref. [8]` = ICCAS 고정).
   - `recompute_numeric_supplement.py` 13개 CSV 재계산 통과 → `bash JINT/manuscript/build_manuscript.sh` → `git checkout -- JINT/V-lidar초안_9.pdf` → **`Overfull \hbox = 0`**, `Undefined = 0`, **`<=19`쪽 유지**(`>19`쪽 시 §3-1 #9 폴백 순서대로 `Fig. 6`/`8` 축소 후 필요 시 `Table 10` 통합).
   - PNG(`pdftoppm` 130–150 dpi) 시각 검수: 본문 `p.1`(제목·초록 볼드 깨짐 없음), `p.6`(Table 2), `p.7`(Fig. 3a `Daylight hall`), `p.11`(Table 5·§5.3), `p.13`(Table 9), `p.16–19`(§6–§7·References) 및 `ESM_1.pdf` `S1`+메타데이터, `S3`, `S8–S11`.
2. **행정 마감 및 업로드 (`12/10` ~ `12/11`)**:
   - `\pending{R3..R7}` 5건 해소(`R3`: `[19]` 출처 및 `0:person/1:floor` → `cls=0` 검증 고정) 및 `Author contributions` (`L499`: 동등 기여 유지 vs 6인 CRediT 역할 분담) 확정.
   - 교수님께 최종안(제목 안 2, 초록 안 B 233단어, 추가 실험 Revision 이관, `§6/§7` 근접 센서 향후 과제 1구절, `R3–R7`) 최종 승인 확인.
   - `python3 JINT/planning/submission/prepare_upload.py <OUTPUT_DIR> --approved-for-submission 2026-12-11` 실행 + `ESM_1.pdf`·`cover_letter_draft.md` Drive 수동 동기화 후 JINT Editorial Manager 투고.
