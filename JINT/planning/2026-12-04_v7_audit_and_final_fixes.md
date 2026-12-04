# JINT 초안 7 (`1b9cad5`) 통합 잔여 수정 및 가독성 개선안 · 2026-12-04

- **기준 커밋**: `1b9cad5` ([`main.tex`](../manuscript/main.tex) 491행, [`V-lidar초안_7.pdf`](../V-lidar%EC%B4%88%EC%95%88_7.pdf) 19쪽)
- **문서 목적**: 기존 초안 4·초안 6 감사 문서의 미반영 잔여 항목과 초안 7(`1b9cad5`) 신규 발견 항목을 **단일 교차검증 목록**으로 통합 정리한다. 이미 반영 완료된 항목은 제외했다.

---

## 1. 🔴 필수 수정 — 내용·사실관계·신뢰성·문맥 오류 (3건)

### 1-1. [`main.tex` L127](../manuscript/main.tex#L127) (p.3 `§3.1`) — `max_y` 구멍(gap) 동작 설명 정반대 오류
- **현재 문장**:
  > `Column-wise selection of the lowest non-floor pixel skips gaps wider than the $7\times7$ closing kernel and saturates at the $2.18\m$ blind limit when close obstacles fill an entire column; pixel-level accuracy is evaluated below against human-verified ground truth.`
- **문제 원인**: 실제 코드(`obs_rows = np.where(sub_mask == 0, row_indices, -1); max_y = obs_rows.max(axis=0)`)와 **180도 정반대**다.
  - `7×7` morphological closing이 메워(무시해) 주는 것은 커널보다 **작은** 구멍이다.
  - 커널보다 **큰(`wider`)** 반사·그림자 구멍(`mask == 0`)은 closing을 통과해 살아남으므로, `max_y`가 건너뛰는(`skips`) 것이 아니라 **오히려 근거리 유령 장애물로 잘못 선택**한다.
- **수정안**:
  ```latex
  Morphological closing bridges small mask gaps within the $7\times7$ kernel, whereas wider glare or shadow gaps survive and create spurious near-field returns. Close obstacles filling an entire column saturate at the $2.18\m$ blind limit, and pixel-level accuracy is evaluated below against human-verified ground truth.
  ```

---

### 1-2. [`main.tex` L464](../manuscript/main.tex#L464) (p.16 `§6 Limitations`) — `[21]` 문맥 주어 엉킴
- **현재 문장**:
  > `Second, although the 36-frame audit measures segmentation accuracy and separates Nav2 outcomes \cite{anderson2018evaluation}, elevated casters left lectern floor-contact alignment unverified and hall run~02 contact status unknown.`
- **문제 원인**: `the 36-frame audit`이 `separates Nav2 outcomes \cite{anderson2018evaluation}`의 주어로 걸려 있다. 36프레임 바닥 분할 감사가 Nav2 결과를 분리하는 것이 아니라, 현장 주행 평가 기준(`§4.1`)이 obstacle passage / Nav2 completion / surveyed arrival을 분리하는 것이다(`[21]`).
- **수정안**:
  ```latex
  Second, while we separate obstacle passage, Nav2 completion, and surveyed arrival \cite{anderson2018evaluation} alongside the 36-frame segmentation audit, elevated casters left lectern floor-contact alignment unverified and hall run~02 contact status unknown.
  ```

---

### 1-3. [`main.tex` L127](../manuscript/main.tex#L127) & [`metadata.yaml`](../../src/freespace_detection/scripts/best_openvino_model/metadata.yaml) — Segmentation Class 오표기(`{0: person, 1: floor}`) 아티팩트 교정 및 본문 노출 여부 (교수님 12/3 직접 지적)
- **현재 상태**:
  - 저장소 배포 아티팩트 [`src/freespace_detection/scripts/best.pt`](../../src/freespace_detection/scripts/best.pt) 및 [`best_openvino_model/metadata.yaml`](../../src/freespace_detection/scripts/best_openvino_model/metadata.yaml#L14-L16)에 여전히 `names: {0: person, 1: floor}`가 남아 있다.
  - 본문 [`main.tex` L127](../manuscript/main.tex#L127)에도 `Because legacy checkpoint metadata carried swapped class names (\{\texttt{0:\,person, 1:\,floor}\}) and raw splits were unarchived, we verified output channel~0...`처럼 내부 디버깅 고백이 그대로 노출되어 있다.
- **교차검증 및 조치안**:
  - **방안 A (교수님 피드백 정면 해결 권장)**: NUC에서 신경망 가중치는 유지한 채 `best.pt`/`metadata.yaml`의 오기입 `names` 딕셔너리만 `0: floor`로 교정(재내보내기 후 기존 `/scan` `0.0 mm` 재현 재확인)하고, `main.tex` L127에서는 `{0: person, 1: floor}` 언급을 제거한 뒤 *"output channel 0 detects traversable floor in 300/300 sampled frames and reproduces archived `/scan` within 0.1 mm"* 형태로 깔끔하게 서술한다.
  - **방안 B (기존 아티팩트 유지 시)**: 아티팩트를 그대로 두고 현재 `L127`의 투명 공개 서술을 유지할지 교수님께 최종 확인받는다.

---

## 2. 🟠 수치 정합성 수정 (1건)

### 2-1. [`main.tex` L249](../manuscript/main.tex#L249) (`Table 3`, p.9) — `DS-B2` Scan-band Mean IoU 이중 반올림 오차 (`0.892` → `0.893`)
- **현재 표기**: `DS-B2 (Bridge)` Deployed scan band IoU Mean = **`0.892`**
- **원자료 재계산**: [`floor_segmentation_gt_frames.csv`](../analysis/evidence/floor_segmentation_gt_frames.csv)의 원시 픽셀 합(`TP/(TP+FP+FN)`) 기준 6프레임 평균은 **`0.892508`** (`> 0.8925`이므로 사사오입·짝수반올림 모두 **`0.893`**).
- **원인**: [`floor_segmentation_gt_summary.csv`](../analysis/evidence/floor_segmentation_gt_summary.csv)에 소수 넷째 자리 `0.8925`로 1차 반올림 저장된 값을 다시 `:.3f`(round-half-to-even)로 2차 반올림하며 `0.892`가 출력됨. (참고: `DS-P1` Median은 원시 픽셀 기준 `0.956494`이므로 `0.956`이 정확함.)
- **수정안**: `L249` `0.892` → **`0.893`**.

---

## 3. 🟡 가독성 개선 — 초록 간결화 및 과밀 장문 분할 (검증 후 채택, 8건)

> 아래 8건은 의미와 핵심 수치를 100% 유지하면서, 지나치게 긴 장문(39~55단어)·과도한 초록 스펙 나열·축약 표현을 읽기 편하게 다듬는 제안이다.

### 3-1. [`main.tex` L48](../manuscript/main.tex#L48) (`Abstract`) — 구현 스펙·소수 둘째 자리·내부 코호트 용어 간결화
- **검토 사유**:
  - `On an Intel Core Ultra 7 155H CPU under OpenVINO FP16 and 141-channel projection`까지 한 문장(44단어)에 몰려 있어 초록이 무겁다(정확한 모델명·FP16·141채널은 `§4.2`/`§5.2` 본문에 충분함).
  - 소수 둘째 자리(`14.22 ms`, `25.51 ms`) 및 초록 독자가 아직 모르는 내부 용어(`six retained multi-clip RGB cohorts`)를 덜어내면 ~198단어 → ~168단어로 훨씬 깔끔해진다.
- **수정안**:
  ```latex
  \abstract{A forward-facing monocular camera can supply ROS~2 Navigation2 (Nav2) with virtual 2D obstacle scans from floor segmentation. However, indoor deployments face practical limits from camera tilt sensitivity, filter lag, wheel-odometry faults, and a near-field blind zone. We evaluate V-LiDAR---combining YOLO11n-seg floor masks, a ground-plane lookup table, and exponential moving average (EMA) filtering---as a lightweight alternative to dense monocular depth estimation (MDE). On the robot's onboard CPU, V-LiDAR runs in 14.2~ms per frame ($1.8\times$--$34\times$ faster than MiDaS and Depth Anything V2 baselines) and cuts 4-thread CPU compute by $2.7\times$--$67\times$. Across 36 human-verified frames from six indoor environments, it achieves 0.881 mean intersection-over-union (IoU) inside the active scan band. In moving-robot replays, gating raw ranges before EMA eliminates far-field carryover lag (368 to 100~ms) without delaying local obstacle marking. Across 20 bridge trials, V-LiDAR cleared obstacles in 17 runs (15 Nav2 completions), whereas both contact runs involved lateral field-of-view exit or clipping inside the 2.18~m blind zone. These findings support pairing pre-filter range gating with a short-range proximity sensor fallback.\JINTPairedAbstract}
  ```

### 3-2. [`main.tex` L127](../manuscript/main.tex#L127) (`§3.1`, 45단어) — 채널 0 검증 문장 간결화
- **현재**: `...we verified output channel~0 directly on field recordings across all six retained multi-clip RGB cohorts (\S\ref{sec:lectern}, reporting 300/300 sampled floor detections and 0/300 on channel~1).`
- **수정안** *(항목 1-3 결정과 함께 통합 수정)*: `...we verified output channel~0 directly across all six retained multi-clip RGB cohorts (\S\ref{sec:lectern}: 300/300 floor detections on channel~0, 0/300 on channel~1).`

### 3-3. [`main.tex` L218](../manuscript/main.tex#L218) (`§4.2`, 39단어) — 4스레드 격리 프로세스 2문장 분리 + `peak RSS` 풀어쓰기
- **현재**: `To ensure fair storage, memory, and compute comparison, each OpenVINO FP16 pipeline also ran in an isolated subprocess capped at 4 threads, one stream, and passive OpenMP waiting, logging IR size (\texttt{.xml+.bin}), peak RSS (\texttt{VmHWM}), and 198-frame CPU time.`
- **수정안**:
  ```latex
  For fair resource comparison, each OpenVINO FP16 pipeline also ran in an isolated subprocess capped at 4 threads, one stream, and passive OpenMP waiting. From each subprocess we logged IR size (\texttt{.xml+.bin}), peak resident memory (\texttt{VmHWM}), and 198-frame CPU time.
  ```

### 3-4. [`main.tex` L221](../manuscript/main.tex#L221) (`§4.2`, 41단어) — 바닥 GT 검수 규칙과 결과 2문장 분리
- **현재**: `Initial ADE20K Mask2Former drafts (\texttt{floor} class) \cite{cheng2022masked,zhou2017scene} were inspected frame-by-frame by one author under three rules: cover all traversable floor with glare/shadows, trim obstacle floor-contact boundaries, and keep review independent of deployed outputs (30 unchanged, 6 vertex-edited; $+0.0004$ mean IoU shift).`
- **수정안**:
  ```latex
  One author reviewed initial ADE20K Mask2Former floor drafts \cite{cheng2022masked,zhou2017scene} frame by frame under three rules: cover all traversable floor including glare and shadows, trim obstacle floor-contact edges, and stay blind to deployed outputs. Thirty drafts remained unchanged and six received minor vertex edits, shifting mean IoU by $+0.0004$.
  ```

### 3-5. [`main.tex` L236](../manuscript/main.tex#L236) (`§5.1`, 41단어 & 본문 최장 55단어) — 300프레임 검출·코호트별 실패 원인 분리
- **현재 1 (41단어)**: `Deployed channel~0 detected traversable floor inside $y \ge 120$ in all 300/300 strided frames across the six retained multi-clip RGB cohorts, with mean floor coverage spanning $30.04\%$ in corridors (\texttt{DS-C1}) to $57.06\%$ in reflective halls (\texttt{DS-M1}) and 0/300 detections on channel~1.`
- **수정안 1 (2문장)**:
  ```latex
  Across the six retained multi-clip RGB cohorts, deployed channel~0 detected floor inside $y \ge 120$ in all 300/300 strided frames (0/300 on channel~1). Mean floor coverage ranged from $30.04\%$ in corridors (\texttt{DS-C1}) to $57.06\%$ in reflective halls (\texttt{DS-M1}).
  ```
- **현재 2 (55단어)**: `Mean IoU dropped below the median in two cohorts for specific reasons: one reflective-tile frame in \texttt{DS-M1} suffered a confidence dropout missed by the 300-frame grid ($\text{conf}=0.12 < 0.15$; $0.000$ IoU despite $0.980$ cohort median), and one sharp corridor turn in \texttt{DS-C1} misclassified bright locker and wall panels ($0.348$ IoU despite $0.995$ recall and $0.945$ cohort median).`
- **수정안 2 (3문장)**:
  ```latex
  Mean IoU fell below the median in two cohorts because of isolated frame failures. In \texttt{DS-M1}, one reflective-tile frame dropped below the confidence threshold ($\text{conf}=0.12 < 0.15$), yielding $0.000$ IoU despite a $0.980$ cohort median. In \texttt{DS-C1}, one sharp corridor turn misclassified bright lockers and walls ($0.348$ IoU despite $0.995$ recall and a $0.945$ median).
  ```

### 3-6. [`main.tex` L310](../manuscript/main.tex#L310) (`§5.3`, 39단어) — `Fig. 5(a)` EMA carryover 설명 2문장 분리
- **현재**: `However, Fig.~\ref{fig:filter-examples}(a) reveals a carryover failure caused by unclipped inputs: a $327.74\m$ raw detection seeded the EMA state at $199.78\m$, delaying subsequent $2.33\m$ obstacle returns by $368\text{ ms}$ to cross $10\m$ and $468\text{ ms}$ to enter the $5\m$ Nav2 band.`
- **수정안**:
  ```latex
  However, Fig.~\ref{fig:filter-examples}(a) reveals a carryover failure from unclipped inputs. A single $327.74\m$ raw reading seeded the EMA state at $199.78\m$, delaying subsequent $2.33\m$ obstacle returns by $368\text{ ms}$ to fall below $10\m$ and $468\text{ ms}$ to enter the $5\m$ Nav2 band.
  ```

### 3-7. [`main.tex` L450–L451](../manuscript/main.tex#L450-L451) (`§5.5`) — 축약 표현 `pre-cancel` 풀어쓰기
- **현재**: `($18\text{ ms}$ pre-cancel)`, `($39\text{ ms}$ pre-cancel)`
- **수정안**: `($18\text{ ms}$ before cancellation)`, `($39\text{ ms}$ before cancellation)`

### 3-8. [`main.tex` L461](../manuscript/main.tex#L461) (`§6 Discussion`, 40단어) — 연산 배수와 메모리·저장공간 절감 2문장 분리
- **현재**: `V-LiDAR outperforms dense MDE baselines by $1.8\times$--$34\times$ in latency under default OpenVINO execution, and by $2.8\times$--$58\times$ in latency ($2.7\times$--$67\times$ in cumulative CPU compute) under the strict 4-thread cap, while using $5.5\times$--$8.2\times$ less model storage and up to $300\text{ MB}$ less RAM.`
- **수정안**:
  ```latex
  V-LiDAR cuts latency by $1.8\times$--$34\times$ under default OpenVINO execution and by $2.8\times$--$58\times$ under the 4-thread cap ($2.7\times$--$67\times$ lower cumulative CPU compute). It also requires $5.5\times$--$8.2\times$ less model storage and up to $300\text{ MB}$ less RAM.
  ```

---

## 4. 🟡 보강 · 조판 · 시각 자료 선택 항목 (검증 후 채택, 4건)

1. **TF `z = 0.20 m` vs LUT `h_0 = 1.05 m` 보충 1구절 ([`main.tex` L173](../manuscript/main.tex#L173))**:
   - 현재 `nominal CAD mounting offsets` 뒤에 `; the ground-plane lookup table independently uses the floor-referenced lens height $h_0=1.05\m$.`를 덧붙여 URDF/TF 마운트 높이(`0.20 m`)와 LUT 바닥 기준 높이(`1.05 m`)의 85 cm 차이에 대한 심사 질문을 사전 차단.
2. **`Table 2` 열 간격 미세 여백 ([`main.tex` L188](../manuscript/main.tex#L188), p.6)**:
   - `\setlength{\tabcolsep}{1.8pt}` → `2.0pt`로 소폭 완화해 `Runs`–`Signals`–`Evaluation role` 사이 조밀함 해소(재빌드 시 `Overfull \hbox = 0` 확인).
3. **`ESM_1.pdf` 캡션 및 `Fig. S11(a)` 정비 (선택)**:
   - `S3`·`S4–S9`·`S10`·`S11` 캡션에 `DS-H1`/`DS-P1`/`DS-H3` ID 괄호 병기.
   - `Fig. S11(a)` (p.11) 좌상단 팀원 노출 스냅샷을 깔끔하게 크롭하거나 현장 구도 사진으로 교체.
4. **시각·문헌 보강 (시간 여유 시 선택)**:
   - `Fig. 1(c)` (p.4) 우하단 `OMO-R1` 인셋 사진을 전체 차체·카메라 마운트가 보이는 사진으로 교체.
   - 초음파 근거리 안전 보완(`short-range ultrasonic safety fallback`) 관련 검증 문헌 1–2편 추가.

*(※ 현장 추가 실험 항목인 Phase B 정지 15배치 + `Lite-Mono` 실측 + 빈 바닥 10초 FPR 및 폐루프 A/B 주행은 12/3 교수님 지침에 따라 1차 투고 범위에서 보류하며, 심사 Major Revision 요청 시 수행한다.)*

---

## 5. 📋 최종 실행 체크리스트 (검증 → 적용 → 재빌드 → 제출)

- [ ] **교차검증**: §1(필수 3건), §2(수치 1건), §3(초록·과밀 문장 8건), §4(선택 4건) 채택 여부 확정
- [ ] **필수 1**: [`main.tex` L127](../manuscript/main.tex#L127) `max_y` 구멍 설명 정반대 오류 교정
- [ ] **필수 2**: [`main.tex` L464](../manuscript/main.tex#L464) `[21]` 문맥 주어 분리
- [ ] **필수 3**: [`best.pt`](../../src/freespace_detection/scripts/best.pt) / [`metadata.yaml`](../../src/freespace_detection/scripts/best_openvino_model/metadata.yaml) `names: {0: person, 1: floor}` 교정 및 `L127` 본문 노출 정리 여부 확정
- [ ] **수치 4**: [`main.tex` L249](../manuscript/main.tex#L249) `Table 3` `DS-B2` Scan-band Mean IoU `0.892` → `0.893`
- [ ] **가독성·선택 반영**: 교차검증 통과한 §3·§4 항목 [`main.tex`](../manuscript/main.tex)에 적용
- [ ] **재빌드 (NUC)**: `bash JINT/manuscript/build_manuscript.sh` 실행 → PDF(19쪽 유지, `Overfull \hbox = 0` 확인) + `JINT_draft_source.zip` · `JINT_author_review.pdf` 동기화
- [ ] **최종 행정 승인**: `\pending{R3..R7}` 확정, `Author contributions` ([`main.tex` L487](../manuscript/main.tex#L487)) CRediT 구체화, [`cover_letter_draft.md`](submission/cover_letter_draft.md) 교수님·공저자 최종 승인(새 논문 제목·단독 투고 선언·제어로봇시스템학회지 비중복 확인) 후 `prepare_upload.py --approved-for-submission YYYY-MM-DD` 실행
