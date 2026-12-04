# JINT 초안 7 (`V-lidar초안_7.pdf`) 전수 검수 및 최종 수정 계획 · 2026-12-04

- **작성·최종 검증일**: 2026-12-04 (커밋 `1b9cad5` 반영 후 재검증 완료)
- **검수 대상**:
  - [`V-lidar초안_7.pdf`](../V-lidar%EC%B4%88%EC%95%88_7.pdf) (`1b9cad5`, 19쪽 전체 텍스트·주요 페이지 시각 검수)
  - [`main.tex`](../manuscript/main.tex) (491행), [`references.bib`](../manuscript/references.bib) (24편), [`JINT_draft_source.zip`](../manuscript/JINT_draft_source.zip)
  - [`ESM_1.pdf`](../analysis/evidence/ESM_1.pdf) (11쪽), [`ESM_2.zip`](../analysis/evidence/ESM_2.zip) (65파일 무결성·원자료 CSV 재계산 대조)
  - [`cover_letter_draft.md`](submission/cover_letter_draft.md), [`JINT/README.md`](../README.md)
- **이전 계획과의 관계**: [12월 3일 초안 6 개편 계획](2026-12-03_v6_professor_feedback_revision_plan.md)의 핵심 항목과 이후 초안 7 추가 보완(`b7f34ab`, `1b9cad5`)까지 반영된 상태를 기준으로, **해결 확인 항목**과 **커밋 `1b9cad5`에도 아직 남아 있거나 새로 발견된 수정 사항**을 분리 정리한다.

---

## 1. `V-lidar초안_7.pdf` (`0e0467d` → `1b9cad5`) 검수 통과 · 해결 확인 항목

- ✅ **신규 실증 데이터 2종 및 원자료 무결성**:
  - 36프레임 인간 검수 바닥 분할 GT (`Table 3`, scan-band Mean IoU `0.881`, Median `0.959`, Precision `0.929`, Recall `0.921`) — `floor_segmentation_gt_frames.csv` 원시 픽셀(`TP/(TP+FP+FN)`) 재계산 대조 완료 (`DS-P1` Median `0.956494` → `0.956` 정확; 단 `DS-B2` Mean `0.892508` 이중 반올림 0.001건은 §2.3에 별도 기재).
  - 4스레드 OpenVINO 리소스·메모리 벤치마크 (`Table 5`, `5.86 MB` IR, `639.01 MB` RSS, 기본 OpenVINO `1.8×–34×` 및 4스레드 `2.8×–58×` 지연·`2.7×–67×` CPU 연산 절감) — `bench_jint_cpu_openvino_resources.csv`·`e2e.csv` 전수 일치.
  - `ESM_2.zip` 65파일 CRC 오류 `0`건, `JINT_draft_source.zip`은 `main.tex`에서 내부 `%<*authorreview>`·`\pending`만 정확히 제거되고 `references.bib` 바이트 일치.
- ✅ **`b7f34ab`..`1b9cad5`에서 추가 해결된 항목**:
  - **`Ref [1]` (`macenski_2022_robot`) 잘림 해소**: [`references.bib` L6](../manuscript/references.bib#L6)을 `number = {66, eabm6074}`로 수정하여 `V-lidar초안_7.pdf` p.17에 `Sci. Robot. 7(66, eabm6074) (2022)`로 정상 출력됨(시각 검수 확인).
  - **`Table 2` `Dates` 열 복원**: `ID | Dates | Env. | Runs | Signals | Evaluation role` 6열로 복원(`Sep. 21`–`Nov. 30`), p.6 마진 내 수납 확인.
  - **해상도 표기 `$W\times H$` 전면 통일**: `main.tex` 전역(`L127`, `L218`, `Table 3`, `Table 5`)을 `$320\times256$`, `$256\times192$`, `$686\times518$`으로 통일(잔존 `H×W` 표기 `0`건).
  - **`DS-P0` 및 6개 다중 클립 RGB 코호트 표현 일치**: Abstract, `§3.1`, `§4.2`, `§5.1`, `Table 3`, [`cover_letter_draft.md`](submission/cover_letter_draft.md) 전반에서 `six retained multi-clip RGB cohorts`로 통일(`DS-P0` 단일 정지 클립·`DS-B1` 원본 bag 누락과 명확히 구분).
  - **세부 수치·인용 정비**: `§5.2`(`L270`)·`§6`(`L461`)에 4스레드 속도·연산 배수 병기, `§5.4`(`L409`)에 `DS-B2` 비통과 3건 내역(`runs 04, 19` 접촉 + `run 16` 비접촉 유턴 `47.7 s`) 명시, `§5.5`(`L451`) `Online Resource 1, Fig. S11` 명시, `§6`(`L464`) CAD 오프셋(`0.50 m camera, 0.55 m virtual scan`)을 `L173`과 일치시킴.
- ✅ **양식·구조·참조 무결성**:
  - 표지 `\subtitle` 제거 (p.1), `§6 Discussion` 3소주제 분리 (p.15–16), `Statements and Declarations` (`Use of AI-assisted tools` 포함)를 `References` 앞으로 배치 (p.17).
  - LaTeX 라벨 40개·참조 21건 중 미해결 `0`건, 참고문헌 24편 전수 인용(미사용·누락 `0`건, `Ref [8]`=`lee2026iccas` 커버레터 일치), `ESM_1.pdf`(11쪽) 제목·저자·`S1`–`S11` 본문 일치, PDF 내 `??` `0`건, `this article` `0`건.

---

## 2. 🔴 `1b9cad5` 기준 아직 남아 있거나 새로 발견된 수정 항목 (3건)

### 수정 1. 🔴 [미해결 · 사실관계 정반대] `main.tex` L127 (p.3) — `max_y` 구멍(gap) 동작 설명 오류
- **발견 위치**: [`main.tex` L127](../manuscript/main.tex#L127) (`V-lidar초안_7.pdf` p.3 하단)
- **현재 상태 (`1b9cad5`)**: `b7f34ab`에서 L127 앞부분의 해상도(`$320\times256$, $W\times H$`)와 코호트 문구는 수정됐으나, 마지막 문장은 그대로 남아 있다.
  > `Column-wise selection of the lowest non-floor pixel skips gaps wider than the $7\times7$ closing kernel and saturates at the $2.18\m$ blind limit when close obstacles fill an entire column; pixel-level accuracy is evaluated below against human-verified ground truth.`
- **문제 원인**: 실제 코드(`obs_rows = np.where(sub_mask == 0, row_indices, -1); max_y = obs_rows.max(axis=0)`)와 **180도 정반대**이다.
  - `7×7` morphological closing이 메워(무시해) 주는 것은 커널보다 **작은** 구멍이다.
  - 커널보다 **큰(`wider`)** 반사·그림자 구멍(`mask == 0`)은 closing을 통과해 살아남으므로, `max_y`가 건너뛰는(`skips`) 것이 아니라 **오히려 근거리 유령 장애물로 잘못 선택**한다.
- **권장 수정안**:
  ```latex
  Morphological closing bridges small mask gaps within the $7\times7$ kernel, whereas wider glare or shadow gaps survive and produce spurious near-field returns; close obstacles filling an entire column saturate at the $2.18\m$ blind limit. Pixel-level accuracy is evaluated below against human-verified ground truth.
  ```

---

### 수정 2. 🟠 [부분 잔존 · 문장 주어 엉킴] `main.tex` L464 (p.16 §6 `Limitations and future work`)
- **발견 위치**: [`main.tex` L464](../manuscript/main.tex#L464) (`V-lidar초안_7.pdf` p.16)
- **현재 상태 (`1b9cad5`)**: `b7f34ab`에서 문구를 압축했으나 주어가 여전히 엉켜 있다.
  > `Second, although the 36-frame audit measures segmentation accuracy and separates Nav2 outcomes \cite{anderson2018evaluation}, elevated casters left lectern floor-contact alignment unverified and hall run~02 contact status unknown.`
- **문제 원인**: `the 36-frame audit`이 여전히 `separates Nav2 outcomes \cite{anderson2018evaluation}`의 주어로 걸려 있다. 36프레임 바닥 분할 감사가 Nav2 결과를 분리하는 것이 아니라, 현장 주행 평가 기준(`§4.1`)이 obstacle passage / Nav2 completion / surveyed arrival을 분리하는 것이다(`[21]`).
- **권장 수정안**:
  ```latex
  Second, while we separate obstacle passage, Nav2 completion, and surveyed arrival \cite{anderson2018evaluation} alongside the 36-frame segmentation audit, elevated casters left lectern floor-contact alignment unverified and hall run~02 contact status unknown.
  ```

---

### 수정 3. 🟡 [신규 발견 · 0.001 이중 반올림 오차] `main.tex` L249 (`Table 3`, p.9) — `DS-B2` Scan-band Mean IoU
- **발견 위치**: [`main.tex` L249](../manuscript/main.tex#L249) (`Table 3`, `DS-B2 (Bridge)` 행 `Deployed scan band IoU Mean`)
- **현재 표기 vs 원자료 재계산**:
  - 현재 `Table 3`: **`0.892`**
  - [`floor_segmentation_gt_frames.csv`](../analysis/evidence/floor_segmentation_gt_frames.csv) 원시 픽셀 합(`TP/(TP+FP+FN)`) 기준 6프레임 평균: **`0.892508`** (`> 0.8925`이므로 사사오입·짝수반올림 모두 **`0.893`**)
- **원인**: [`floor_segmentation_gt_summary.csv`](../analysis/evidence/floor_segmentation_gt_summary.csv)에 소수 넷째 자리 `0.8925`로 1차 반올림 저장된 값을 다시 `:.3f`(round-half-to-even)로 2차 반올림해 `0.892`가 출력된 미세 오차다. (반면 `DS-P1` Median은 원시 픽셀 기준 `0.956494`이므로 `0.956`이 정확하다.)
- **권장 수정안**: `L249` `DS-B2` Deployed scan band IoU Mean을 `0.892` → **`0.893`**으로 수정(필수 수정 1·2 반영 시 함께 교정).

---

## 3. 🟡 제출 직전 확인 · 선택 보강 항목 (4건)

1. **Table 2 (p.6) 열 간격 미세 여백 (선택)**: `Dates` 열 복원 과정에서 `\setlength{\tabcolsep}{1.8pt}`로 줄어 `2+4`–`RGB` 및 `tape`–`Runs (2)` 사이 간격이 다소 좁다(`Overfull \hbox = 0`으로 판독엔 지장 없음). 최종 재빌드 시 `2.0pt` 조정 또는 `Evaluation role` 약어 소폭 축약으로 여백을 조금 늘리면 더 깔끔하다.
2. **TF `z = 0.20 m` vs LUT `1.05 m` 보충 1구절 (`main.tex` L173, 선택)**: `nominal CAD mounting offsets`로 많이 자연스러워졌으나, LUT가 물리 바닥 기준 렌즈 높이 `1.05 m`를 독립 사용한다는 짧은 구절을 덧붙이면 심사위원의 85 cm 차이 질문을 사전에 차단할 수 있다.
3. **`ESM_1.pdf` 캡션 코호트 ID 병기 (선택)**: `Table 2`에 `Dates`가 복원되어 날짜 매칭은 가능하나, `ESM_1.pdf`의 `S3`·`S4–S9`·`S10`·`S11` 캡션은 `DS-H1`/`DS-P1`/`DS-H3` ID 대신 날짜·환경명만 표기하고 있다. 추후 `ESM_1.pdf` 재빌드 시 코호트 ID를 괄호 병기하면 일관성이 높아진다.
4. **최종 제출 직전 행정 항목 (필수 절차)**:
   - `\pending{R3..R7}` 5건 최종 확정 (`R3`는 36프레임 GT로 실질 해소, `R7` ICCAS 서지·`R5`/`R6` 공저자 확인)
   - `Author contributions` ([`main.tex` L487](../manuscript/main.tex#L487)) CRediT 역할 구체화
   - [`cover_letter_draft.md`](submission/cover_letter_draft.md) 공저자·교수님 최종 승인(새 논문 제목, 단독 투고 선언, 제어로봇시스템학회지 비중복 확인) 후 `prepare_upload.py --approved-for-submission YYYY-MM-DD` 실행
   - (시간 여유 시) `Fig. 1(c)` (p.4) 우하단 `OMO-R1` 인셋 사진 교체 및 초음파 근거리 안전 보완 검증 문헌 1편 추가

---

## 4. 최종 실행 체크리스트

- [x] ~~**해결됨 (`b7f34ab`)**: `references.bib` L6 `macenski_2022_robot` `number = {66, eabm6074}` 수정 및 p.17 `[1]` 출력 확인~~
- [x] ~~**해결됨 (`b7f34ab`..`1b9cad5`)**: `Table 2` `Dates` 열 복원, `$W\times H$` 표기 통일, `DS-P0` / 6개 다중 클립 RGB 코호트 문구 통일~~
- [ ] **필수 1**: [`main.tex` L127](../manuscript/main.tex#L127) `max_y` 구멍 설명 수정 (`skips gaps wider than` 정반대 오류 교정)
- [ ] **필수 2**: [`main.tex` L464](../manuscript/main.tex#L464) `[21]` 문맥 주어 분리 (`the 36-frame audit ... separates Nav2 outcomes` 해소)
- [ ] **권장 3**: [`main.tex` L249](../manuscript/main.tex#L249) `Table 3` `DS-B2` Scan-band Mean IoU `0.892` → `0.893` (이중 반올림 교정)
- [ ] **재빌드**: NUC에서 `V-lidar초안_7.pdf` 재빌드 + `JINT_draft_source.zip` · `JINT_author_review.pdf` 동기화
- [ ] **최종 승인**: 교수님께 새 제목·커버레터 단독 투고 선언·`R3–R7`·CRediT 최종 확인 후 `prepare_upload.py --approved-for-submission` 패키징
