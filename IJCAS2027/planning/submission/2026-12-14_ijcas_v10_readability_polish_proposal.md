# IJCAS `초안_10` 오탈자 검독 및 영문 가독성 개선 제안 (`2026-12-14`)

- **대상 브랜치 / 커밋**: `paper/ijcas-2026-12` (`afe31dc`)
- **검토 대상**: [`IJCAS2027/manuscript/main.tex`](../../manuscript/main.tex), [`IJCAS2027/V-lidar_IJCAS_초안_10.pdf`](../../V-lidar_IJCAS_%EC%B4%88%EC%95%88_10.pdf), [`cover_letter_draft.md`](cover_letter_draft.md)
- **전수 검독 결과**:
  - 순수 철자 오타, 중복 단어, 미정의 `\ref`/`\cite`, 미인용 참고문헌, 잔여 `JINT` 표기: **모두 0건**
  - 본 문서는 문법 오류는 아니지만 **읽기 흐름·자연스러운 학술 영어 표현·논리 일관성**을 높일 수 있는 개선 후보 14건을 정리한 제안서(원고 미수정 상태)

---

## 0. 사전 확인: `§3.2` `conform` vs `convert` (`main.tex` L113)

- **원문**: `To conform to the ROS~2 \texttt{LaserScan} convention, angular bins are ordered so that positive bearings point left.`
- **판정**:
  - `conform to [convention]`("규약을 따르다·준수하다")는 문법적으로 **정확한 표현**이며, `convert to`("변환하다")로 바꾸면 의미상 오용이 됨.
  - 다만 `To conform to`에서 `to`가 두 번 겹치고 다소 딱딱하게 읽히므로, 아래 **1-1번(`Following the ROS~2 \texttt{LaserScan} convention, ...`)**으로 다듬는 것을 권장.

---

## 1. 우선 추천 — 가독성·정확성 개선 체감이 큰 항목 (6건)

### 1-1. `§3.2` (L113) — `To conform to` 딱딱함·`to` 중복 해소
- **현재**: `To conform to the ROS~2 \texttt{LaserScan} convention, angular bins are ordered so that positive bearings point left.`
- **제안**: `Following the ROS~2 \texttt{LaserScan} convention, angular bins are ordered so that positive bearings point left.`
- **사유**: 훨씬 자연스럽고 글자 수가 거의 동일해 `p. 3–4` 줄바꿈 영향 없음.

### 1-2. `§5.3` (L351) — 괄호 5연타 전보식 압축 문장 해소 (최우선 권장)
- **현재**:
  > `Across the 57 recordings ($25{,}384$ scans; Online Resource~1, Table~S1), all contained $>10.0\m$ returns ($48.27\%$ of frames; $42.00\%$ of returns $>5.0\m$), shifting from corridor \texttt{DS-C1} ($68.40\%$ $\le 5.0\m$) toward open hall \texttt{DS-H2} ($30.08\%$ $\le 5.0\m$, $57.11\%$ $(5,10]\m$, $12.82\%$ $>10\m$). All 57 kept identity \texttt{map}-to-\texttt{odom} transforms (stationary drift $\le 1.85\text{ mm}$, $0.84^\circ$).`
- **제안**:
  > `Across all 57 recordings ($25{,}384$ scans; Online Resource~1, Table~S1), every run contained returns beyond $10.0\m$ ($48.27\%$ of frames), and $42.00\%$ of finite returns exceeded $5.0\m$. Short-range returns ($\le 5.0\m$) dropped from $68.40\%$ in the corridor (\texttt{DS-C1}) to $30.08\%$ in the open hall (\texttt{DS-H2}), where mid- and far-range returns reached $57.11\%$ and $12.82\%$. All 57 runs maintained an identity \texttt{map}-to-\texttt{odom} transform with stationary drift within $1.85\text{ mm}$ and $0.84^\circ$.`
- **사유**: 기존 `Table 8`을 `ESM_1 Table S1`로 이관하며 수치를 한 문장에 압축해 괄호가 5번 연속 등장하고 `shifting`의 주어가 모호해진 상태. 수치 손실 없이 2–3문장으로 풀어쓰면 가독성이 크게 개선됨.

### 1-3. `§3.1` (L102) — 70단어 초장문 분리
- **현재**: `...trained for traversable-floor segmentation \cite{floorproject} (epoch-100 validation ... not preserved in the training archive) and extracts traversable-floor masks from output channel~0, ...`
- **제안**: `...not preserved in the training archive). It extracts traversable-floor masks from output channel~0, ...`
- **사유**: 긴 괄호 절 뒤에 `and extracts`가 매달려 주어가 멀어지는 현상 해소.

### 1-4. `§5.1` (L210) — 어색한 주어(`turn misclassified`) 정정
- **현재**: `and one sharp corridor turn in \texttt{DS-C1} misclassified bright lockers and walls ($0.348$ IoU despite $0.995$ recall and a $0.945$ median).`
- **제안**: `and the detector misclassified bright lockers and walls during one sharp corridor turn in \texttt{DS-C1} ($0.348$ IoU despite $0.995$ recall and a $0.945$ median).`
- **사유**: `turn`이 아니라 `detector`가 오분류 주체임을 명확화.

### 1-5. `§6` (L419) & `§7` (L427) — `"must precede"` 재발 완화 및 직역 표현 정리
- **현재 (`§6` L419)**: `First, range gating ($0.1$--$10\m$) must precede EMA smoothing: ... motivating an untested short-range proximity sensor below $2.2\m$.`
- **제안 (`§6` L419)**: `First, range gating ($0.1$--$10\m$) should precede EMA smoothing: ... motivating a short-range proximity sensor (not evaluated here) below $2.2\m$.`
- **현재 (`§7` L427)**: `...motivating an untested short-range sensor.`
- **제안 (`§7` L427)**: `...motivating short-range proximity sensing for future work.`
- **사유**: `§5.3` (L328)에서 pre-filter screening이 일부 에피소드에서 첫 유효 출력을 1프레임 지연시키는 트레이드오프를 명시했으므로, 기존 완화 취지에 맞춰 `must precede`를 `should precede`로 일치시키고 `untested sensor` 직역 느낌을 정리.

### 1-6. `§3.3` (L154) — 세미콜론 + `meanwhile` 장문 분리
- **현재**: `...under immediate braking; meanwhile, the $2.18\m$ clearing minimum allows a previously marked cell to persist inside the blind zone, whereas a newly arriving obstacle there can lack a visible floor boundary.`
- **제안**: `...under immediate braking. Separately, the $2.18\m$ clearing minimum lets previously marked cells persist inside the blind zone, whereas an obstacle newly entering this zone may lack a visible floor boundary.`
- **사유**: 제동거리 한계와 코스트맵 clearing 설명을 분리하고 `obstacle there`의 어색함 해소.

---

## 2. 중간 추천 — 글 흐름·학술 문체 다듬기 (6건)

| 번호 | 위치 | 현재 표현 | 개선 제안 | 사유 |
| --- | --- | --- | --- | --- |
| **2-1** | `§3.2` L124 | `whereas pitch errors grow fast with distance` | `whereas pitch errors grow rapidly with distance` | `fast` 구어체 해소 |
| **2-2** | `§4.1` L160 | 57회 구성 문장 중간의 긴 괄호 제외 사유(`; eight with ..., after excluding ...`) | `17 corridor runs (\texttt{DS-C1}: eight with a 90~s deadline and nine unconstrained). Three aborted or pedestrian-interrupted attempts were excluded from the 20-trial corridor sequence while preserving original run indices.` | `20 + 20 + 17` 구조 가독성 확보 |
| **2-3** | `§5.3` L328 | `corridor run~20 (1,240)` / `no excursion lasted three frames` | `corridor run~20 (1,240 frames)` / `no such discrepancy persisted for three consecutive frames` | 누락 단위 보완 및 의미 명확화 |
| **2-4** | `§5.4` L378 | `as operators stopped two runs after passage upon judging the goal unreachable; physical arrival...` | `because operators stopped two runs after obstacle passage when the goal appeared unreachable. Physical arrival...` | 딱딱한 `upon judging` 해소 및 호흡 분리 |
| **2-5** | `§5.4` L382 | `show where high-cost cells lay relative to the projected boundaries` | `show how high-cost cells aligned with the projected boundaries` | `lay`(과거형) 오독 가능성 제거 |
| **2-6** | `§6` L415, L423 | L415 단문 3연타 / L423 `ground truth plus raw wheel-joint telemetry` | L415: `However, this computational saving relies on a geometric assumption: valid ranges require a visible floor boundary on a locally planar surface, so overhangs that leave the floor visible can escape detection entirely.` / L423: `ground truth, along with raw wheel-joint telemetry,` | 문장 리듬 개선 및 구어체 `plus` 제거 |

---

## 3. 행정·약력 확인 항목 (2건)

- **3-1. `Funding` (L441)**: `funded by the Ministry of Education (MOE) and the Gyeongsangbuk-do, Republic of Korea` — 영어 관사상 `the`가 어색하나, ANCHOR 사업단 공식 지정 영문 사사 문구인지 확인 후 처리.
- **3-2. `Biography` (L501, L503 — Hyunwoo Gu, Gunmin Yoo)**: `has been with ... under Prof. Sung Soo Hwang and a part-time research intern at ...` → `...and has served as a part-time research intern at ...`로 동사 병렬 명확화 권장.

---

## 4. 반영 시 레이아웃·빌드 주의 사항

1. **`§1–§3.2` 동결 민감성 주의 (항목 1-1, 1-3, 2-1)**: `Table 1` 선언(L126)이 `p. 3`/`p. 4` 경계에 걸려 있으므로 `§1–§3.2`의 순 줄 수가 줄어들지 않도록 확인 필요.
2. **전체 빌드 통과 기준 재확인**: 수정 반영 시 `11쪽` 유지, `Overfull \hbox = 0`, `UNDEF = 0`, `p. 6–8` 도표 균형(`2 / 3 / 3`), `p. 10 R` 여유 확보, `p. 11` 3:3 약력 정렬, `cm-super` 적용(`Type 3 = 0`) 유지 여부를 함께 검증할 것.
