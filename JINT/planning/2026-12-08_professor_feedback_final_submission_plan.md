# JINT 교수님 피드백 반영 및 12/11(금) 최종 투고 계획서 · 2026-12-08

- **기준 상태**: 브랜치 `paper/jint-2026-12`, 커밋 `d2af87a` ([`main.tex`](../manuscript/main.tex) 503행, [`V-lidar초안_9.pdf`](../V-lidar%EC%B4%88%EC%95%88_9.pdf) 19쪽, `Overfull \hbox = 0`)
- **목표 일정**: **2026-12-11 (금) JINT 초회 투고** *(이후 Major Revision 단계에서 추가 실기 실험 대응)*
- **문서 목적**: 12월 8일 교수님 피드백(초록 톤 전환, 추가 실험 3종 vs. 금요일 우선 투고 전략, 제목 검토)을 정리하고, **팀원 협의 후 바로 수정에 착수할 수 있도록 의사결정 항목과 수정안을 확정**한다. *(기존 [`2026-12-04_v10_readability_and_abstract_polish_plan.md`](2026-12-04_v10_readability_and_abstract_polish_plan.md)의 본문 정비 항목을 본 계획서에 통합.)*
- **현재 상태**: 아직 `main.tex` 및 투고 파일은 수정 전이며, 아래 **팀 결정 사항 4건** 합의 후 일괄 반영한다.

---

## 0. 팀원 협의 후 결정할 4가지 (TL;DR)

1. **초록 선택**: **안 A (권장 · GPT 원안 충실 + 사실 3건 보정)** vs **안 B (안 A + 36프레임 GT `0.888 mean IoU` 1구절 추가)**
2. **제목 선택**: **안 2 (권장 절충안 · `Task-Oriented Monocular Virtual Scanning...`)** vs **안 1 (GPT 원안)** vs **안 3 (현행 유지)**
3. **실험 1 (정적 거리 정확도 MAE/RMSE) 수행 여부**: **12/9(수) 현장 40분 촬영 후 초회 투고 반영** vs **실험 1·2·3 모두 Revision 이관하고 원고 완성도·행정 체크에 집중**
4. **행정 확인 (`R3–R7`)**: CRediT 저자 기여도, 커버레터(ICCAS/JICROS 비겹침 확인), `R3–R7` 최종 확인

---

## 1. 교수님 피드백 요약 (2026-12-08)

| 항목 | 교수님 의견 핵심 |
| :--- | :--- |
| **1. 초록(Abstract) 톤** | 현재 초록은 보고서 느낌이 강함. GPT가 제안한 **연구 논문형 서사 초록** 형태로 전환 필요. |
| **2. 추가 실험 3종 vs. 일정** | GPT 제안 추가 실험 3종(정적 거리 정확도 / 동일 Nav2 조건 LiDAR·V-LiDAR·DA-V2 주행 비교 / 카메라 각도 2° vs 12°·게이팅 ON/OFF)이 고민됨. **이번 주 금요일(12/11)까지 할 수 있는 범위까지만 반영해 우선 투고**하고, Revision을 염두에 두고 실험하는 방향에 대한 의견 요청. |
| **3. 제목(Title) 검토** | 현행 제목 vs GPT 추천 제목 비교 검토 제안. |

---

## 2. Part 1 — 초록(Abstract) 전면 개편안 및 사실 검증

### 2-1. GPT 제안 원문 (교수님 공유본)
> Reliable obstacle perception is essential for autonomous mobile robot navigation. While monocular depth estimation provides an alternative to dedicated range sensors, dense depth prediction imposes substantial computational overhead that may be unnecessary for obstacle avoidance in structured indoor environments. This paper presents V-LiDAR, a lightweight, task-oriented perception framework that generates virtual 2D laser scans directly from traversable floor boundaries using a single RGB camera. Rather than estimating dense scene depth, V-LiDAR exploits calibrated ground-plane geometry to extract navigation-relevant obstacle distances and incorporates temporal filtering with range screening to improve scan stability and responsiveness. The generated scans are directly integrated into ROS 2 Navigation2 without modifying its planning and control architecture. Experimental results demonstrate that V-LiDAR achieves an average processing time of 14.22 ms on an onboard CPU, reducing CPU computation by 2.7–67 times compared with representative monocular depth estimation methods. Real-world experiments across multiple indoor environments demonstrate the feasibility of virtual-scan-based navigation, achieving an obstacle passage rate of 85% in controlled bridge trials. Furthermore, quantitative analyses of camera mounting geometry, sensing coverage, and temporal filtering characterize the operational limits of monocular virtual scans and provide practical guidelines for their deployment. These findings highlight the potential of task-oriented geometric perception as a computationally efficient alternative to dense depth estimation for indoor mobile robot navigation.

### 2-2. 원고 근거 대비 반드시 바로잡아야 할 3가지 사실·표기 포인트
GPT 초안의 구조와 어조는 매우 우수하지만, 우리 실제 데이터·코드와 어긋나 심사위원에게 과장(overclaim) 지적을 받을 수 있는 3곳은 **반드시 보정**해야 한다.

| # | GPT 초안 문구 | 문제점 (우리 실제 근거와 불일치) | 보정 방향 |
| :-: | :--- | :--- | :--- |
| **1** | `incorporates temporal filtering with range screening` | 실제 로봇에 배포된 노드는 EMA temporal filtering만 적용되었고, **pre-filter range screening(`0.1–10 m`)은 오프라인 paired replay에서 검증**된 개선안임. 현재형 `incorporates`는 실주행 적용으로 오해 소지. | `combines temporal filtering with offline-validated pre-filter range screening` *(또는 `evaluates temporal filtering and pre-filter range screening`)* |
| **2** | `reducing CPU computation by 2.7–67 times` | Table 5 기준 `2.7×–67×`는 **4-thread CPU 누적 연산 시간**(`5.25 s` vs `14.25 s` / `349.58 s`) 기준임. 또한 `sn-jnl.cls`에서 `\abstract{...}` 내부에 `$...$` 수식을 쓰면 **볼드체로 깨지는 버그**가 있음. | `reducing 4-thread CPU computation by 2.7 to 67 times` *(또는 `\textnormal{2.7\texttimes--67\texttimes}`)* |
| **3** | `in controlled bridge trials` | `DS-B2` 20회 주행은 폐쇄형 실험실이 아니라 실제 캠퍼스 복도/브릿지 장애물 환경임. | `in bridge obstacle trials` |

### 2-3. 팀 선택용 최종 초록 후보 (LaTeX 적용 가능본)

#### ✅ 안 A (권장 · GPT 원안 충실 + 사실 3건 보정, ~176단어)
교수님이 선호하신 GPT 서사 흐름과 핵심 수치 3축(`14.22 ms`, `2.7–67×`, `85%`)을 그대로 살리면서 과장 여지만 제거한 버전.

```latex
\abstract{Reliable obstacle perception is essential for autonomous mobile robot navigation. While monocular depth estimation provides an alternative to dedicated range sensors, dense depth prediction imposes substantial computational overhead that may be unnecessary for obstacle avoidance in structured indoor environments. This paper presents V-LiDAR, a lightweight, task-oriented perception framework that generates virtual 2D laser scans directly from traversable floor boundaries using a single RGB camera. Rather than estimating dense scene depth, V-LiDAR exploits calibrated ground-plane geometry to extract navigation-relevant obstacle distances and combines temporal filtering with offline-validated pre-filter range screening to improve scan stability and responsiveness. The generated scans are directly integrated into ROS~2 Navigation2 without modifying its planning and control architecture. Experimental results demonstrate that V-LiDAR achieves an average processing time of 14.22~ms on an onboard CPU, reducing 4-thread CPU computation by \textnormal{2.7\texttimes--67\texttimes} compared with representative monocular depth estimation methods. Real-world experiments across multiple indoor environments demonstrate the feasibility of virtual-scan-based navigation, achieving an obstacle passage rate of 85\% in bridge obstacle trials. Furthermore, quantitative analyses of camera mounting geometry, sensing coverage, and temporal filtering characterize the operational limits of monocular virtual scans and provide practical guidelines for their deployment. These findings highlight the potential of task-oriented geometric perception as a computationally efficient alternative to dense depth estimation for indoor mobile robot navigation.\JINTPairedAbstract}
```

#### 안 B (36프레임 사람 검증 바닥 분할 GT 1구절 추가안, ~189단어)
"속도·주행 외에 인식 정확도 근거도 초록에 하나 넣자"는 의견이 나오면, 안 A의 실험 문장에 `0.888 mean IoU` 한 구절만 덧붙이는 대안.

```latex
...Experimental results demonstrate that V-LiDAR achieves an average processing time of 14.22~ms on an onboard CPU, reducing 4-thread CPU computation by \textnormal{2.7\texttimes--67\texttimes} compared with representative monocular depth estimation methods while maintaining 0.888 mean intersection-over-union on human-verified indoor floor masks. Real-world experiments across multiple indoor environments...
```

---

## 3. Part 2 — 제목(Title) 검토

### 3-1. 후보 3안 비교

| 후보 | 제목 | 장점 | 주의점 |
| :--- | :--- | :--- | :--- |
| **안 1 (GPT 추천)** | `V-LiDAR: Task-Oriented Monocular Perception for Computationally Efficient Indoor Robot Navigation` | 새 초록의 `task-oriented perception`·`computationally efficient` 키워드와 1:1 정렬. 연구 포지셔닝이 가장 강함. | `Virtual Scan`이라는 구체적 출력 형식이 제목에서 빠짐. |
| **✅ 안 2 (권장 절충안, 10단어)** | `V-LiDAR: Task-Oriented Monocular Virtual Scanning for Efficient Indoor Robot Navigation` | **`Task-Oriented`**의 학술적 차별성과 **`Virtual Scanning`**의 방법론 직관성을 모두 살림. 길이도 가장 간결. | 교수님 확인 필요. |
| **안 3 (현행 유지)** | `V-LiDAR: Lightweight Monocular Virtual Scan Generation for Indoor Mobile Robot Navigation` | 방법론과 대상을 명확히 서술. 기존 문서 수정 불필요. | `Lightweight ... Generation`이 다소 시스템 구현 보고서 뉘앙스. |

### 3-2. 제목 변경 시 반드시 함께 동기화할 파일 4곳
- [`JINT/manuscript/main.tex`](../manuscript/main.tex#L31) (`\hypersetup{pdftitle=...}`) 및 [`L37`](../manuscript/main.tex#L37) (`\title[...]{...}`)
- [`JINT/analysis/render_evidence_figures.py`](../analysis/render_evidence_figures.py#L34) (`SUPPLEMENT_TITLE`) → 실행해 [`JINT/analysis/evidence/ESM_1.pdf`](../analysis/evidence/ESM_1.pdf) 재생성
- [`JINT/planning/submission/cover_letter_draft.md`](submission/cover_letter_draft.md#L3)

---

## 4. Part 3 — 추가 실험 1·2·3 전략 (12/11 우선 투고 vs. Major Revision)

### 4-1. 실험별 현실성 진단 및 권장 결정

| 실험 | 내용 | 현재 코드·장비 준비도 | 12/11(금) 전 가능 여부 | 권장 전략 |
| :--- | :--- | :--- | :---: | :--- |
| **실험 1**<br>(필수·난이도 낮음) | 실제 거리 측정 정확도 비교 (거리·방위각·장애물별 MAE, RMSE, 최대 오차) | **분석 파이프라인 기구축 완료**: [`eval_static_gt_baselines.py`](../analysis/eval_static_gt_baselines.py) (V-LiDAR vs DA-V2 Metric vs affine MiDaS, MAE/RMSE/Max/IQR, 빈 바닥 10초 FPR, LaTeX 표 자동 생성) 및 [`static_log.csv`](field/screening_ab/static_log.csv) 프로토콜 준비됨. | **조건부 가능**<br>(12/9 현장 40분 + NUC 10분) | **선택 적용**: 12/9(수) 현장 촬영·실측 여력이 되면 초회 투고에 1개 표로 추가. 일정 빠듯하면 무리하지 않고 Revision으로 이관. |
| **실험 2**<br>(필수·난이도 중간) | 동일 Nav2 조건 자율주행 비교 (실제 LiDAR vs V-LiDAR vs DA-V2 virtual scan) | OMO-R1에 **실물 2D LiDAR 미장착/TF 미캘리브레이션**. [`scripts/baseline_depth_scan_node.py`](../../scripts/baseline_depth_scan_node.py)는 프레임별 min-max 정규화 방식이라 metric 투영 리팩터링 + 안전 검증 필요. CPU상 DA-V2는 ~478 ms(~2 Hz)라 Nav2 동적 안전성 튜닝 기간 소요. | **불가** | **Major Revision 이관** (초회 투고에서는 Discussion/Conclusion에 명시적 향후 과제로 유지). |
| **실험 3**<br>(권장·난이도 중간) | 카메라 각도 2° vs 12° 및 range gating 실주행 ON/OFF 비교 | 브라켓 각도 변경 → 카메라 내부/외부 재캘리브레이션 → LUT 재생성 → Nav2 반복 실주행 필요. 초회 투고는 이미 **기하 분석(`2.18→1.46 m`)과 페어드 리플레이(`368→100 ms`)**로 정량 근거 확보 상태. | **불가** | **Major Revision 이관** (투고 직후 착수해 1차 리비전 핵심 반박 자료로 활용). |

### 4-2. 실험 1 Go / No-Go 판단 기준 (12/9 수요일 기준)
- **Go 조건**: 12/9(수) 오전 중 OMO-R1 + 줄자/레이저거리계 + 장애물 2~3종(박스/의자/쓰레기통 등)으로 거리(예: `2.5, 3.0, 4.0, 5.0 m`) × 방위각(`0°, ±15°`) 정적 rosbag 촬영 및 [`static_log.csv`](field/screening_ab/static_log.csv) 기입 완료 → 당일 오후 NUC에서 [`eval_static_gt_baselines.py`](../analysis/eval_static_gt_baselines.py) 실행 및 표 1개 반영.
- **No-Go 조건**: 12/9(수) 오후까지 정적 촬영이 어려우면 **실험 1도 깔끔하게 Revision으로 넘기고**, 목요일(12/10)을 원고 문장/제목/초록/행정 체크(`R3–R7`, 커버레터, 최종 PDF·ZIP 검증)에 집중해 **12/11(금) 투고 일정 사수**.

### 4-3. 교수님께 드릴 의견 회신 초안 (팀 합의 후 발송용)
> 교수님, 피드백 감사합니다. 말씀하신 대로 이번 주 금요일(12/11) 초회 투고를 목표로 진행하고, 실기 추가 실험은 Major Revision을 대비해 투고 직후 착수하는 방향이 가장 합리적이라고 생각합니다.
>
> 1. **초록**: 제안해주신 논문형 서사 구조를 그대로 반영하되, 실제 검증 범위와 100% 일치하도록 3곳만 소폭 다듬어 적용하겠습니다(`range screening`은 오프라인 리플레이 검증임을 명시, `4-thread CPU computation`, `bridge obstacle trials`).
> 2. **제목**: 제안해주신 방향을 살리면서 방법론 직관성도 유지한 절충안(`V-LiDAR: Task-Oriented Monocular Virtual Scanning for Efficient Indoor Robot Navigation`)과 GPT 원안 중 최종 확인 부탁드립니다.
> 3. **추가 실험**: 실험 2(실제 LiDAR·DA-V2 동일 조건 자율주행)와 실험 3(카메라 2°/12°·게이팅 실주행)은 하드웨어 장착·재캘리브레이션·안전 주행 검증이 필요해 Revision 단계로 계획하겠습니다. 실험 1(정적 거리 정확도 MAE/RMSE)은 분석 스크립트가 이미 준비되어 있어, 내일(수) 현장 실측이 가능하면 초회 투고에 포함하고 일정이 빠듯하면 실험 2·3과 함께 Revision에 포함하겠습니다.

---

## 5. Part 4 — 초록과 톤을 맞추는 본문 미세 정비 (`main.tex`)

초록만 논문형으로 바뀌고 본문 요약 문장이 보고서식으로 남지 않도록, 기존 v10 polish 계획의 5곳을 함께 정리한다.

| 위치 (`main.tex`) | 현재 문장 / 문제점 | 수정안 |
| :--- | :--- | :--- |
| **`§5.3` [`L314`](../manuscript/main.tex#L314)** | `...observed in moving replays with no later first scan output in jointly reported multi-frame episodes inside the $5\m$ band.` *(13단어 방어 구절 반복)* | `Pre-filter range gating eliminates far-field EMA carryover lag in moving replays without delaying common multi-frame detections inside the $5\m$ band.` *(정확한 분모 `74/1,168`, `13/613`, `0 delayed`는 `§5.3 L353`에 이미 명시)* |
| **`§6` [`L470`](../manuscript/main.tex#L470)** | `...removes far-field lag with no later first $5\m$ output on jointly reported multi-frame episodes.` | `Pre-filter $0.1$--$10\m$ gating is a simple bounds fix that removes far-field lag without delaying common $5\m$ obstacle detections.` |
| **`§6` [`L473`](../manuscript/main.tex#L473)** | `reducing cumulative CPU compute by 2.7\texttimes--67\texttimes{}.` *(같은 문장의 `$1.8\times$`와 기호 불일치)* | `reducing cumulative CPU compute by $2.7\times$--$67\times$.` |
| **`§6` [`L476`](../manuscript/main.tex#L476)** | `...for the virtual scan relative to the base, motivate surveying...` *(주어-동사 사이 오타 쉼표)* | `...for the virtual scan relative to the base motivate surveying...` |
| **`§7` [`L481`](../manuscript/main.tex#L481)** | 2문장 세미콜론 압축, 건조하고 방어적인 마무리 | **3문장 학술 결론** *(아래 초안)* |

### `§7 Conclusion` ([`main.tex` L481](../manuscript/main.tex#L481)) 수정안
```latex
V-LiDAR demonstrates that task-oriented floor-boundary projection offers a computationally efficient alternative to dense monocular depth estimation for indoor ROS~2 Navigation2, running in $14.22\text{ ms}$ offline ($7.86\text{ ms}$ at 4 threads) and reducing 4-thread CPU compute by $2.7\times$--$67\times$ while achieving $0.888$ mean and $0.959$ median IoU across six indoor cohorts. Offline paired replay shows that pre-filter $0.1$--$10\m$ range gating removes far-field EMA carryover lag without delaying common $5\m$ detections, whereas bridge obstacle trials ($17/20$ obstacle passages) delineate the practical limits imposed by lateral FOV exit and the $2.18\m$ near-field blind zone. Together, these findings establish actionable geometric and filtering guidelines for monocular virtual scanning; static metric range benchmarking, closed-loop comparison against physical LiDAR and dense-depth virtual scans, and hardware pitch-angle validation remain future work.
```
*(※ 마지막 문장이 교수님이 제시한 추가 실험 1·2·3과 자연스럽게 호응하도록 연결)*

---

## 6. Part 5 — 12/8(화) ~ 12/11(금) 실행 일정 및 투고 체크리스트

| 날짜 | 작업 | 산출물 |
| :--- | :--- | :--- |
| **12/8 (화)** | 팀원 공유 및 4가지 의사결정 확정 + 교수님께 회신 발송 | 초록안·제목안·실험 1 Go/No-Go 확정 |
| **12/9 (수)** | *(Go 시)* 실험 1 정적 거리 실측 및 [`eval_static_gt_baselines.py`](../analysis/eval_static_gt_baselines.py) 실행<br>`main.tex` 초록·제목·본문 5곳 반영 + `ESM_1.pdf`·커버레터 제목 동기화 | 수정된 `main.tex`, `cover_letter_draft.md`, `ESM_1.pdf` |
| **12/10 (목)** | Docker TeX Live 또는 NUC에서 [`build_manuscript.sh`](../manuscript/build_manuscript.sh) 재빌드<br>`R3–R7`·CRediT·단독 투고/ICCAS/JICROS 비겹침 최종 확인<br>구버전 `V-lidar초안_7.pdf`, `V-lidar초안_8.pdf` 정리 | 최종 투고본 PDF (`Overfull \hbox = 0`), `JINT_author_review.pdf`, `JINT_draft_source.zip` |
| **12/11 (금)** | [`prepare_upload.py`](submission/prepare_upload.py) (`--approved-for-submission 2026-12-11`) 패키징 → JINT Editorial Manager 투고 | JINT 제출 패키지 & 투고 완료 |
| **투고 직후 (Revision 대비)** | 실험 1(미포함 시) + 실험 2(실물 2D LiDAR 장착·DA-V2 metric 노드 개조·동일 Nav2 비교) + 실험 3(2° vs 12°·게이팅 실주행) 순차 착수 | Major Revision 대응 데이터셋 |

### 최종 투고 직전 체크리스트
- [ ] **Abstract**: `sn-jnl.cls`에서 `2.7×–67×` 일반체 유지 확인 (볼드 깨짐 없음), 사실 보정 3건 반영
- [ ] **Title 동기화**: `main.tex` (`\title`, `pdftitle`) = `ESM_1.pdf` (`render_evidence_figures.py`) = `cover_letter_draft.md`
- [ ] **본문 미세 수정**: `L314`, `L470`, `L473`, `L476`(쉼표), `L481`(3문장 결론)
- [ ] **행정 항목 (`R3–R7`)**:
  - [ ] `R3`: 배포 바닥 분할 체크포인트 학습 데이터 출처·분할 확인 (`L128`)
  - [ ] `R4`: 실험 분모·미계측 엔드포인트 최종 검토 (`L477`)
  - [ ] `R5`: 이해충돌 문구 및 `Author contributions` (CRediT 역할 분담) 전원 확인 (`L492`, `L499`)
  - [ ] `R6`: 교신저자 rosbag 제공 조건 확인 (`L495`)
  - [ ] `R7`: ICCAS 최종 서지 정보 및 커버레터(단독 투고·JICROS 비겹침) 확인 (`L101`)
- [ ] **최종 빌드 검증**: `Overfull \hbox = 0`, undefined refs/citations = 0, 모든 그림/표 번호·캡션 일치, `V-lidar초안_7/8.pdf` 아카이브 이동
- [ ] **업로드 패키지 생성**: `python3 JINT/planning/submission/prepare_upload.py --approved-for-submission 2026-12-11`
