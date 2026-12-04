# JINT 초안 9 → 최종 Polish 계획서 (`Abstract` · `§5.3` · `§6` · `§7` 가독성 및 톤 정비) · 2026-12-04

- **기준 커밋**: `1911473` ([`main.tex`](../manuscript/main.tex) 503행, [`V-lidar초안_9.pdf`](../V-lidar%EC%B4%88%EC%95%88_9.pdf) 19쪽)
- **목적**: 초안 9에서 구조·수치·신뢰성은 완료되었으나, 교수님이 다시 지적할 가능성이 높은 **① 초록의 숫자 과밀 및 내부 용어, ② 본문 4곳에 반복되는 딱딱한 방어 문구(`with no later first in-band output among jointly reported multi-frame episodes`), ③ 건조한 결론 마무리, ④ p.16 쉼표 오타 1건**을 깔끔하게 다듬기 위한 사전 검토 계획서다. *(현재 `main.tex`는 수정 전 상태.)*

---

## 1. 핵심 진단 — 무엇이 딱딱하고 무겁게 읽히는가?

| 위치 (`main.tex`) | 현재 문제점 | 개선 원칙 |
| :--- | :--- | :--- |
| **`Abstract` (`L48`)** | 179단어 안에 숫자가 **17개**(`2D, 14.22, 25.51, 474–478, 4-thread, 2.7×–67×, 36, six, 0.888, 0.1–10, 368, 100, 5, 20, 17, 15, 2.18`) 몰려 있음. 내부 용어(`six retained multi-clip cohorts`)와 13단어짜리 경직된 방어구(`with no later first in-band output among jointly reported multi-frame episodes at 5 m`)가 흐름을 끊음. | 세부 비교 수치(`25.51`, `474–478`, `36`, `0.1–10`, `FP16`)는 본문·표에 양보하고 **핵심 대표 수치만 유지**. 내부 코호트 용어는 `six indoor environments`로 일반화. |
| **`§5.3` (`L314`), `§6` (`L470`), `§7` (`L481`)** | `with no later first ... output on jointly reported multi-frame episodes`라는 12~13단어 방어 구절이 **초록 포함 4곳에 똑같이 반복**됨. | 정확한 분모(`74/1,168`, `13/613` common multi-frame episodes, 0 delayed)는 `§5.3 L353`에 이미 명시되어 있으므로, 요약 문장에서는 **`without delaying common 5 m detections`**(또는 `without delaying 5 m obstacle detection`)으로 정확성과 가독성을 동시에 확보. |
| **`§7 Conclusion` (`L481`)** | 단 2문장에 모든 수치와 한계를 세미콜론(`;`)으로 압축해 보고서 요약처럼 건조하고 방어적으로 끝남. | **3문장 구조**(① 핵심 효율·정확도 성과 → ② 필터 게이팅·기하 한계의 실무적 시사점 → ③ 간결한 향후 과제)로 호흡을 열고 자신감 있는 학술 톤으로 마무리. |
| **`§6` (`L473`, `L476`)** | ① `L476` 주어-동사 사이 불필요한 쉼표 1개(`...relative to the base, motivate surveying`). ② `L473`/`L481` 본문에서 `$1.8\times$`(수식)와 `2.7\texttimes`(텍스트) 기호 혼용. | `L476` 쉼표 제거 + 본문은 `$2.7\times$--$67\times$`로 통일(`Abstract`만 `sn-jnl` 볼드 방지용 `\textnormal{...}` 유지). |

---

## 2. 수정안 상세 (검토 후 선택·적용)

### 2-1. `Abstract` ([`main.tex` L48](../manuscript/main.tex#L48)) — 2가지 안 비교

#### 현재 원문 (`1911473`, 179단어, 숫자 17개)
> A forward-facing monocular camera can supply ROS 2 Navigation2 with virtual 2D obstacle scans from floor segmentation, yet indoor deployments face camera tilt sensitivity, filter lag, wheel-odometry faults, and a near-field blind zone. We evaluate V-LiDAR—combining YOLO11n-seg floor masks, a ground-plane lookup table, and exponential moving average filtering—against dense monocular depth estimation baselines. On the onboard CPU under OpenVINO FP16, V-LiDAR runs in 14.22 ms per frame versus 25.51 ms for MiDaS v2.1 Small and 474–478 ms for Depth Anything V2 Small, cutting 4-thread CPU compute by 2.7×–67×. Across 36 human-verified frames from six retained multi-clip cohorts, V-LiDAR reached 0.888 mean intersection-over-union inside the active scan band. In moving-robot replays, gating raw ranges to 0.1–10 m before filtering removes far-field carryover lag from 368 to 100 ms with no later first in-band output among jointly reported multi-frame episodes at 5 m. Across 20 bridge trials, V-LiDAR passed obstacles in 17 runs with 15 planner completions, whereas both contact runs involved lateral field-of-view exit or clipping inside the 2.18 m blind zone before cancellation. These findings define single-camera scan limits from pre-filter range gating and geometric field-of-view bounds.

#### ✅ 안 A (권장 · 균형안: 핵심 대표 수치만 유지, ~160단어, 숫자 10개)
- `25.51`, `474–478`, `36`, `0.1–10`, `FP16`, `before cancellation` 등 세부 스펙을 덜어내고, 심사위원이 초록에서 꼭 보고 싶어하는 **대표 수치 6축(`14.2 ms`, `2.7×–67×`, `0.888`, `368→100 ms`, `17/20·15`, `2.18 m`)**만 깔끔하게 남긴 버전:
```latex
\abstract{A forward-facing monocular camera can supply ROS~2 Navigation2 with virtual 2D obstacle scans from floor segmentation, yet indoor deployments face camera tilt sensitivity, filter lag, wheel-odometry faults, and a near-field blind zone. We evaluate V-LiDAR---combining YOLO11n-seg floor masks, a ground-plane lookup table, and exponential moving average filtering---against dense monocular depth estimation baselines on an onboard CPU. Under OpenVINO execution, V-LiDAR runs in 14.2~ms per frame, cutting 4-thread CPU compute by \textnormal{2.7\texttimes--67\texttimes} over MiDaS and Depth Anything V2. Across human-verified field frames from six indoor environments, it achieves 0.888 mean intersection-over-union inside the active scan band. In moving-robot replays, gating raw ranges before filtering eliminates far-field carryover lag from 368 to 100~ms without delaying 5~m obstacle detection. Across 20 bridge trials, V-LiDAR passed obstacles in 17 runs with 15 planner completions, whereas both contact runs followed lateral field-of-view exit or clipping inside the 2.18~m blind zone. These findings define the practical operating envelope of single-camera floor-boundary scanning for indoor navigation.\JINTPairedAbstract}
```

#### 안 B (초경량 서사안: 교수님의 "숫자 최소화" 극대화, ~148단어, 숫자 6개)
- 초록을 더 스토리 중심으로 가볍게 읽히게 하고, `14.2 ms`·`368→100 ms` 등도 배수·핵심 지표 중심으로 압축한 버전:
```latex
\abstract{A forward-facing monocular camera can supply ROS~2 Navigation2 with virtual 2D obstacle scans from floor segmentation, yet indoor deployments face camera tilt sensitivity, filter lag, wheel-odometry faults, and a near-field blind zone. We evaluate V-LiDAR---combining YOLO11n-seg floor masks, a ground-plane lookup table, and exponential moving average filtering---as a lightweight alternative to dense monocular depth estimation on an onboard CPU. V-LiDAR runs in 14.2~ms per frame under OpenVINO, reducing 4-thread CPU compute by \textnormal{2.7\texttimes--67\texttimes} over MiDaS and Depth Anything V2 while achieving 0.888 mean intersection-over-union across six indoor environments. In moving-robot replays, gating raw ranges before filtering eliminates far-field carryover lag without delaying local obstacle detection. In 20 bridge trials, V-LiDAR cleared obstacles in 17 runs, whereas both contact runs stemmed from lateral field-of-view exit or clipping inside the 2.18~m blind zone. These findings establish the practical operating envelope of single-camera floor-boundary scanning for indoor navigation.\JINTPairedAbstract}
```

---

### 2-2. `§5.3` 첫 문장 ([`main.tex` L314](../manuscript/main.tex#L314))
- **현재**:
  > `Pre-filter range gating eliminates far-field EMA carryover lag observed in moving replays with no later first scan output in jointly reported multi-frame episodes inside the $5\m$ band.`
- **수정안** *(정확성 100% 유지 + 자연스러운 문장)*:
  ```latex
  Pre-filter range gating eliminates far-field EMA carryover lag in moving replays without delaying common multi-frame detections inside the $5\m$ band.
  ```

---

### 2-3. `§6 Discussion` ([`main.tex` L470, L473, L476](../manuscript/main.tex#L470-L476))
- **`L470` 현재**:
  > `Pre-filter $0.1$--$10\m$ gating is a simple bounds fix that removes far-field lag with no later first $5\m$ output on jointly reported multi-frame episodes.`
- **`L470` 수정안**:
  ```latex
  Pre-filter $0.1$--$10\m$ gating is a simple bounds fix that removes far-field lag without delaying common $5\m$ obstacle detections.
  ```
- **`L473` 현재**: `reducing cumulative CPU compute by 2.7\texttimes--67\texttimes{}.`
- **`L473` 수정안**: `reducing cumulative CPU compute by $2.7\times$--$67\times$.` *(같은 문장의 `$1.8\times$--$34\times$`, `$2.8\times$--$58\times$`와 수식 기호 통일)*
- **`L476` 현재**: `First, nominal CAD offsets of $0.50\m$ for the camera and $0.55\m$ for the virtual scan relative to the base, motivate surveying the lens position;`
- **`L476` 수정안**: `First, nominal CAD offsets of $0.50\m$ for the camera and $0.55\m$ for the virtual scan relative to the base motivate surveying the lens position;` *(불필요한 쉼표 `,` 제거)*

---

### 2-4. `§7 Conclusion` ([`main.tex` L481](../manuscript/main.tex#L481))
- **현재** *(2문장, 세미콜론 과밀, 방어적 마무리)*:
  > `V-LiDAR converts monocular floor segmentation into planar Nav2 scans in $14.22\text{ ms}$ offline and $7.86\text{ ms}$ at 4 threads, cutting 4-thread compute by 2.7\texttimes--67\texttimes{} over dense MDE at $0.888$ mean and $0.959$ median IoU across 36 frames. Pre-filter $0.1$--$10\m$ gating removes EMA lag with no later first $5\m$ output on jointly reported multi-frame episodes, while stops followed FOV exit or clipping inside $2.18\m$; metric accuracy against physical LiDAR and closed-loop A/B trials remain future work.`
- **수정안** *(3문장: 핵심 성과 → 실무 설계 시사점 → 간결한 향후 과제)*:
  ```latex
  V-LiDAR converts monocular floor segmentation into planar Nav2 scans in $14.22\text{ ms}$ offline ($7.86\text{ ms}$ at 4 threads), reducing 4-thread CPU compute by $2.7\times$--$67\times$ over dense MDE while achieving $0.888$ mean and $0.959$ median IoU across six indoor cohorts. Pre-filter $0.1$--$10\m$ range gating removes far-field EMA carryover lag without delaying common $5\m$ detections, whereas field contact runs highlight the geometric bounds imposed by lateral FOV exit and the $2.18\m$ near-field blind zone. Together, these results define the practical operating envelope of single-camera floor-boundary navigation; surveyed metric range comparisons against physical LiDAR and closed-loop A/B trials remain future work.
  ```

---

## 3. 실행 체크리스트

- [ ] **초록 버전 선택**: **안 A (권장, ~160단어)** vs **안 B (초경량, ~148단어)** 확정
- [ ] **`main.tex` 5곳 반영**: `L48` (Abstract), `L314` (§5.3), `L470`/`L473`/`L476` (§6), `L481` (§7)
- [ ] **NUC 재빌드**: `bash JINT/manuscript/build_manuscript.sh` 실행 → PDF(19쪽 유지, Abstract `2.7×–67×` 일반체 유지, `Overfull \hbox = 0`) + `JINT_draft_source.zip` + `JINT_author_review.pdf` 동기화
- [ ] **교수님 회람 발송**: 최신 PDF + 확인 포인트(새 제목, `Table 2` `Dates` 생략, 초음파 제외 여부, 커버레터·CRediT·`R3–R7`) 전달
