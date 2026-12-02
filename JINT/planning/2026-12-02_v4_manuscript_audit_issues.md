# JINT 초안 4(`V-lidar초안_4.pdf`) 전수 검증 · 신규 발견 문제점 및 수정 계획

- **작성일**: 2026-12-02
- **검증 대상**: [V-lidar초안_4.pdf](../V-lidar초안_4.pdf) (21쪽), [ESM_1.pdf](../analysis/evidence/ESM_1.pdf) (11쪽), [main.tex](../manuscript/main.tex) (469행), [references.bib](../manuscript/references.bib) (19편), [cover_letter_draft.md](submission/cover_letter_draft.md), [authors.md](submission/authors.md), 본문 그림 PDF 7종
- **목적**: 기존 계획 문서([수정 계획](2026-12-02_revision_plan.md), [베이스라인 선정·비교 계획](2026-12-02_baseline_selection_and_comparison_plan.md))에 반영되지 않았던 **신규 발견 7개 항목**을 우선순위·근거 위치·조치 방안별로 정리한다.
- **참고 (기존 계획에 이미 포함된 핵심 과제)**:
  1. Phase B 정지 15배치 실측 + Metric Depth 베이스라인(`Depth Anything V2 Metric Indoor Small` + `Lite-Mono` 2종 + 빈 반사 바닥 10초 FPR) 비교
  2. `main.tex` 내 `\pending{R3..R7}` 5건 해소 및 최종 투고본 컴파일 시 `\JINTAuthorReview` 제거
  3. 교수님 12/11 목표 투고용 회신 요약·소스 ZIP·보충자료 재현 검수

---

## 요약 매트릭스

| 번호 | 심각도 | 분류 | 핵심 내용 | 수정 주체 / 시점 |
| --- | --- | --- | --- | --- |
| 1 | 🔴 긴급 | 투고 윤리·사실관계 | 커버레터 "IJCAS 거절" 기재 vs 교수님 메일 "제어로봇시스템학회지 이미 투고·대기" 충돌 | 주저자·교수님 확인 즉시 |
| 2 | 🔴 높음 | 실제 인쇄 오류 | `main.tex` L223 마크다운 백틱 오타 → PDF p.9 `(‘140 - lut_channel‘)` 깨짐 | 즉시 수정 (데스크) |
| 3 | 🔴 높음 | 실제 조판 오류 | 수학 모드 천단위 쉼표 공백 깨짐(9개 행) & p.19 `Supplementary information` 자간 붕괴 | 즉시 수정 (데스크) |
| 4 | 🟠 중간 | 학술 완성도 | 참고문헌 19편(피어리뷰 15편)으로 부족 + `[13]` 저널 약어 오타(`J Braz.`) | 데스크 보강 (12/3–4) |
| 5 | 🟠 중간 | 시각 자료 결함 | Fig. 1 로봇 인셋 과도한 잘림, Fig. 8·9 미편집 방치, `ESM_1` Fig. S11(a) 구도 | 그림 재생성 (12/3–8) |
| 6 | 🟠 중간 | 가독성·톤 | Table 8 열 헤더 모호성(`Frames >10m` vs `>10m`), Conclusion 부정적 마무리 톤 | 즉시(Table 8) / Phase B 후(Conclusion) |
| 7 | 🟡 낮음 | 제출 포털 행정 | `Author contributions` CRediT 역할 구체화, p.1 MSC 쉼표 앞 공백(`68T40 , 68T45`) 점검 | 제출 직전 확인 (12/9–10) |

---

## 1. 🔴 [긴급 · 투고 윤리/사실관계] 커버레터 IJCAS 거절 기재 vs 교수님 메일 충돌

### 발견 위치 및 근거
- [cover_letter_draft.md](submission/cover_letter_draft.md) L9:
  > `The related IJCAS manuscript also received a rejection.`
- [2026-12-02_professor_feedback.md](submission/2026-12-02_professor_feedback.md) L13 (교수님 코멘트 원문):
  > `제어로봇시스템학회지는 이미 내었다고 하니 그냥 기다려야할 것 같고, JINT관련해서는 GPT에게 이러한 지적을 받았습니다.`

### 문제점
- 국내 **제어로봇시스템학회(ICROS)** 학술지는 국문지 **JICROS(제어로봇시스템학회 논문지)**와 영문 SCIE **IJCAS(International Journal of Control, Automation and Systems)**로 나뉜다.
- 만약 현재 심사 대기 중인 원고가 IJCAS라면 커버레터의 `"received a rejection"` 문구는 명백한 사실 오류가 되며, JICROS(국문지) 심사 중이고 IJCAS가 실제 거절된 것이라면 JINT 편집장에게 중복 투고 오해가 없도록 **국문지/영문지 여부와 본 JINT 원고와의 내용·데이터 차별성**을 정확히 소명해야 한다.
- JINT 투고 직전 사실관계 불일치가 남을 경우 연구 윤리·이중 투고 이슈로 즉시 Desk Reject 또는 철회 사유가 된다.

### 조치 방안
1. 주저자 및 교신저자(황성수 교수님)에게 아래 3가지를 서면 확인한다.
   - 제어로봇시스템학회지(JICROS 국문지) vs IJCAS(영문지) 각각의 정확한 투고·심사·거절 상태
   - 심사 중인 원고가 있다면 해당 원고의 범위(예: 50회 단일 복도 + 모노큘러 SLAM)와 본 JINT 원고의 중복 여부
   - 커버레터 L9의 최종 공개 문구 및 ICCAS 2026 최종 서지 정보(`\pending{R7}` 연동)
2. 확인된 사실에 따라 [cover_letter_draft.md](submission/cover_letter_draft.md)를 수정하고, `main.tex` L73 (`R7`)을 종결한다.

---

## 2. 🔴 [실제 인쇄 오류] `main.tex` L223 마크다운 백틱(`` ` ``) 오타

### 발견 위치 및 근거
- [main.tex](../manuscript/main.tex) L223:
  ```latex
  ...at identical acquisition timestamps and ROS channels (`140 - lut\_channel`), and authors visually inspected...
  ```
- [V-lidar초안_4.pdf](../V-lidar초안_4.pdf) p.9 본문 17번째 줄:
  실제 PDF에 `(‘140 - lut_channel‘)`로 여는 홑따옴표가 두 번 찍혀 인쇄됨.

### 조치 방안
- [main.tex](../manuscript/main.tex) L223의 `` (`140 - lut\_channel`) ``를 `\texttt{140 - lut\_channel}` 또는 `($140 - \texttt{lut\_channel}$)`로 즉시 교체한다.

---

## 3. 🔴 [실제 조판 오류] 수학 모드 천단위 쉼표 공백 깨짐 & p.19 자간 붕괴

### 3-A. 수학 모드(`$...$`) 안의 천단위 숫자 쉼표 공백
- **발견 위치**: [main.tex](../manuscript/main.tex) 총 9개 행 (PDF p.4, 5, 11, 12, 14, 18에 노출)
  - L123: `$50,111$`, `$3,661$`, `$59,643$` (같은 문장의 일반 텍스트 `1,055`는 정상 간격이라 시각적 불일치가 뚜렷함)
  - L139: `$22,330$`
  - L223: `$1,176$`
  - L273: `$4,832/5,048$`
  - L296: `$13,835$`, `$8,945$`, `$60,604$`, `$40,291$`
  - L326: `$1,176$`, `$1,168$`
  - L352: `$27,155$`, `$3,437,381$`, `$13,140/27,155$`
  - L355: `$3,437,381$`, `$27,155$`
  - L438: `$74/1,168$`
- **부가 일관성**: Table 5([main.tex](../manuscript/main.tex) L282) `1066 / 1066`에는 천단위 쉼표가 없으나, Table 6(L306) `1,624`와 본문 `1,055`, `1,240`에는 쉼표가 있음.
- **원인**: LaTeX 수학 모드에서 `,`는 구두점으로 취급되어 뒤에 `\thinmuskip`이 삽입되므로 `22, 330`, `50, 111`, `4, 832/5, 048`처럼 벌어진다.
- **조치 방안**:
  - 단순 정수·비율 표기는 `$...$`를 제거하고 일반 텍스트(`22,330`, `50,111`, `4,832/5,048`, `27,155`, `3,437,381` 등)로 통일하거나, 수학식 내부가 꼭 필요한 경우 `{,}`를 사용한다.
  - Table 5 L282도 `1,066 / 1,066`으로 천단위 표기 규칙을 통일한다.

### 3-B. p.19 `Supplementary information` 문단 자간 붕괴
- **발견 위치**: [main.tex](../manuscript/main.tex) L452 → [V-lidar초안_4.pdf](../V-lidar초안_4.pdf) p.19
- **원인**: `\texttt{active\_goal\_withheld\_episodes.csv}`, `\texttt{active\_goal\_marking\_band\_missed.csv}`, `\texttt{projection\_pose\_sensitivity.csv}`, `\texttt{kinematic\_braking\_margins.csv}`, `\texttt{recompute\_numeric\_supplement.py}` 등 줄바꿈 불가능한 긴 파일명이 연속 나열되어 양쪽 정렬 시 단어 사이 공백이 비정상적으로 벌어짐(`contact    forensics    (...),    pose    sensitiv-`).
- **조치 방안**:
  - `Supplementary information` 본문에서는 개별 파일명을 모두 나열하지 않고 역할별로 묶어 설명한 뒤 상세 목록은 `ESM_2.zip` 내 `README.md`를 참조하도록 간결화하거나, 파일명을 남길 경우 `\texttt{...}` 내부 밑줄 뒤에 `\allowbreak`를 삽입(또는 `\seqsplit` / `\path`)하여 깔끔하게 줄바꿈되도록 수정한다.

---

## 4. 🟠 [학술 완성도] 참고문헌 수 부족(총 19편) 및 `[13]` 약어 오타

### 발견 위치 및 근거
- [references.bib](../manuscript/references.bib) 전체 19편:
  - 이 중 4편(`lee2026iccas`, `floorproject`, `ultralytics834`, `anderson2018evaluation`)이 `@misc` / 비-저널 엔트리 → **동료심사(peer-reviewed) 논문은 15편**에 불과함 (21쪽 SCIE 저널 논문 평균 30~50편 대비 현저히 적음).
- 본문에서 직접 사용하거나 논의하지만 참고문헌 인용이 빠져 있는 핵심 기법들:
  1. **YOLO11 / 실시간 세그멘테이션 아키텍처**: 현재 소프트웨어 저장소(`ultralytics834`)만 인용.
  2. **OpenVINO / 엣지 CPU 추론 최적화**: 본문 핵심 강점(13.49 ms)이나 레퍼런스 없음.
  3. **경량 단안 깊이 추정(Lightweight MDE)**: IEEE 리뷰어 R1이 직접 거론한 `Lite-Mono` (Zhang et al., CVPR 2023), `FastDepth` (Wofk et al., ICRA 2019) 등 — [베이스라인 계획](2026-12-02_baseline_selection_and_comparison_plan.md)의 신규 베이스라인과도 직접 연동됨.
  4. **Bidirectional Lucas–Kanade optical flow**: [main.tex](../manuscript/main.tex) L226(§4.2)에서 오도메트리 교차 검증에 사용했으나 인용 누락(Lucas & Kanade 1981 / Bouguet 2001).
  5. **DWA / DWB 지역 경로 계획**: 본문에서 `max_vel_x`, `decel_lim_x` 등 DWB 설정을 분석(§3.3, §6)하나 Fox et al. (1997) 등 DWA/Nav2 로컬 플래너 인용 누락.
  6. **근거리 보완용 초음파/저가 근접 센서 융합**: 교수님 요청으로 §6에 초음파 병용을 제안했으나 관련 실내 이동로봇 안전 보완 문헌 인용 없음.
- **서지 오타**: [references.bib](../manuscript/references.bib) L127 (`jalalnezhad2025avoidance`, 본문 `[13]`):
  - `journal = {J Braz. Soc. Mech. Sci. Eng.}` → `J` 뒤 마침표 누락 (`J. Braz. Soc. Mech. Sci. Eng.`).

### 조치 방안
1. `[13]` `journal` 필드 마침표 오타를 즉시 수정한다.
2. 위 6개 영역에서 **DOI·서지가 검증된 학술 논문 8~12편**을 추가하여 총 참고문헌을 **27~31편(피어리뷰 23~27편)** 수준으로 보강하고, §2 Related Work 및 §3·§4·§6 해당 문장에 자연스럽게 인용한다.
   - 특히 Phase B에 포함될 `Lite-Mono` 및 `Depth Anything V2 Metric` 인용을 일관되게 반영한다.

---

## 5. 🟠 [시각 자료 결함] Fig. 1 로봇 사진 잘림 · Fig. 8/9 미편집 · `ESM_1` Fig. S11(a) 구도

### 발견 위치 및 근거
1. **Fig. 1 (`pipeline.pdf`) — [V-lidar초안_4.pdf](../V-lidar초안_4.pdf) p.4**:
   - 우하단 `OMO-R1` 인셋 사진이 11/30 촬영본에서 너무 타이트하게 잘려 바퀴 한 쪽과 어두운 차체 하부만 보임. 독자가 로봇 전체 형상이나 `h = 1.05 m` 카메라 장착 높이를 전혀 파악할 수 없음.
2. **Fig. 8 (`class5_chair_scan.pdf`) — p.17**:
   - 기존 `2026-11-30_plan.md`에서도 최우선 수정 항목으로 지정되었으나 아직 미반영. 의자 좌판 아래 선택된 주황색 점들이 인쇄 크기에서 지나치게 작아 확대 인셋(zoom-in crop) 없이는 육안 식별이 어려움.
3. **Fig. 9 (`class5_pilot_recovery.pdf`) — p.17**:
   - 패널 (c)에서 `90 s` 텍스트가 보라색 점선(local costmap clear)과 겹쳐 있으며, 정체(stall)와 복구(recovery) 시점을 가리키는 명시적 주석이 없어 본문 설명과 즉각 연결되지 않음.
4. **`ESM_1` Fig. S11(a) — [ESM_1.pdf](../analysis/evidence/ESM_1.pdf) p.11**:
   - 좌상단에 줄자를 잡고 쪼그려 앉은 팀원, 우하단에 반쯤 잘린 로봇이 함께 찍힌 스냅샷 구도.

### 조치 방안
- **Fig. 1**: 전체 로봇 차체와 1.05 m 카메라 마운트가 함께 보이는 선명한 사진(예: 기존 아카이브 `paper/workspace/IEEE_Access/figures/experiment2_setup.jpeg` 또는 Phase B 현장 촬영 시 새로 찍은 정면/측면 로봇 사진)으로 인셋을 교체한다.
- **Fig. 8**: (a), (c) 패널에 의자 하단 바닥 경계 영역의 확대 인셋 박스를 추가하고 마커 크기/대비를 높여 재생성한다.
- **Fig. 9**: 패널 (c)의 `90 s` 레이블 위치를 이동해 점선 겹침을 해소하고, 주요 clear 직후 속도 회복 구간에 간결한 화살표 주석을 추가한다.
- **ESM 1 Fig. S11(a)**: Phase B 현장 촬영 시 평판 표적·로봇·줄자 배치가 깔끔하게 보이는 사진으로 대체하거나, 기존 사진 유지 시 인물이 노출되지 않도록 깔끔하게 크롭·정비한다.

---

## 6. 🟠 [가독성 · 마무리 톤] Table 8 헤더 모호성 & Conclusion 마무리

### 6-A. Table 8 (`tab:bag-range-audit`) 열 헤더 모호성
- **발견 위치**: [main.tex](../manuscript/main.tex) L360 → [V-lidar초안_4.pdf](../V-lidar초안_4.pdf) p.14
- **현재 헤더**:
  `Session | Bags | Frames >10 m (%) | <=5.0 m (%) | (5,10] m (%) | >10 m (%)`
- **문제점**: 3열(`Frames >10 m (%)`, 48.39%)은 **프레임 단위 비율**이고, 4~6열(`<=5.0 m`, `(5,10] m`, `>10 m`, 합 100%)은 **유한 반환(return) 단위 비율**인데, 6열이 단순히 `>10 m (%)`로만 적혀 있어 3열과의 분모 차이가 한눈에 들어오지 않는다.
- **조치 방안**: 4~6열 상단에 `\multicolumn{3}{c}{Finite returns (\%)}` 그룹 헤더와 `\cmidrule(lr){4-6}`를 추가하고, 3열을 `Frames w/ >10 m (%)`로 명시한다.

### 6-B. Section 7 Conclusion 마무리 톤
- **발견 위치**: [main.tex](../manuscript/main.tex) L449 → [V-lidar초안_4.pdf](../V-lidar초안_4.pdf) p.19
- **현재 마지막 문장**:
  > `Absolute range accuracy across distances and bearings on flat floor-contact targets, quantitative metric depth accuracy comparisons under matched CPU threads, and closed-loop physical arrival rates under controlled A/B filtering remain open for experimental validation.`
- **문제점**: 논문의 최종 문장이 세 가지 대형 미검증 항목의 나열로 끝나 심사위원에게 "아직 실험이 미완성인 원고"라는 인상을 강하게 준다.
- **조치 방안**:
  - **Phase B 정지 15배치 + Metric Depth 비교 결과를 확보한 경우**: 앞 두 항목(절대 거리 오차, 동일 스레드 Metric Depth 정량 비교)을 검증된 핵심 수치로 결론에 승격하고, 마지막 문장은 "폐루프 필터 A/B 물리 도착률 및 근거리 초음파 안전 보완 통합"을 간결한 향후 과제로 마무리한다.
  - **Phase B를 확보하지 못한 경우**: 핵심 정량 성과와 실무적 설계 시사점(pre-filter range gating + 근거리 사각지대 보완)을 최종 메시지로 배치하고, 한계 문장은 그 앞 문장으로 이동해 균형 있게 구성한다.

---

## 7. 🟡 [제출 포털 행정] `Author contributions` 구체화 & p.1 MSC 쉼표 공백

### 발견 위치 및 근거
1. **`Author contributions`** ([main.tex](../manuscript/main.tex) L467, p.21):
   - 현재 `"All authors contributed equally to this work."` 한 문장만 기재됨.
   - Springer Nature / JINT 투고 포털 및 편집 기준에서는 저자별 구체적 기여(CRediT: Conceptualization, Methodology, Software, Investigation, Data curation, Writing – original draft / review & editing, Supervision, Funding acquisition 등) 기재를 권장하거나 요구하는 경우가 많다.
2. **p.1 `MSC Classification` 쉼표 앞 공백** ([main.tex](../manuscript/main.tex) L47, PDF p.1):
   - `\pacs[MSC Classification]{68T40, 68T45}`가 PDF에서 `MSC Classification: 68T40 , 68T45`로 쉼표 앞에 불필요한 공백이 들어감(`sn-jnl.cls`의 `\pacs` 매크로 처리 특성으로 추정).

### 조치 방안
1. 주저자·공저자·교신저자 합의를 거쳐 `authors.md` 및 `main.tex` L467에 CRediT 형식의 저자별 기여 문구를 추가한다(필요 시 공동 기여 문구 병기).
2. `sn-jnl.cls`에서 `\pacs` 정의를 확인해 공백 제거가 가능한지 점검하고, 클래스 내부 고정 동작이라면 수정 불가(Springer 조판 단계에서 자동 처리)로 기록한다.

---

## 실행 체크리스트 (작업 시점별 구분)

### A. 지금 당장 데스크에서 바로 수정 가능 (현장 실험 불필요)
- [ ] `main.tex` L223 백틱 오타 수정 (`` `140 - lut\_channel` `` → `\texttt{140 - lut\_channel}`)
- [ ] `main.tex` 9개 행 수학 모드 천단위 쉼표 공백 수정 + Table 5 `1,066 / 1,066` 통일
- [ ] `main.tex` L452 `Supplementary information` 긴 파일명 줄바꿈 정리 (`\allowbreak` 또는 요약)
- [ ] `references.bib` L127 `[13]` 저널 약어 오타(`J. Braz. Soc. Mech. Sci. Eng.`) 수정
- [ ] `main.tex` L360 Table 8 `\multicolumn{3}{c}{Finite returns (\%)}` 그룹 헤더 추가
- [ ] `references.bib` 및 본문 참고문헌 8~12편 보강 (Lite-Mono, FastDepth, OpenVINO, Lucas–Kanade, DWA/DWB, 초음파 보완 등)
- [ ] Fig. 8(`class5_chair_scan.pdf`), Fig. 9(`class5_pilot_recovery.pdf`), Fig. 1(`pipeline.pdf`) 인셋 그림 재생성
- [ ] `sn-jnl.cls` `\pacs` 쉼표 앞 공백 원인 확인

### B. 교수님 · 공저자 확인 필요 (즉시 요청)
- [ ] 제어로봇시스템학회지(JICROS) vs IJCAS 투고·심사·거절 상태 사실관계 확인 및 [cover_letter_draft.md](submission/cover_letter_draft.md) 수정
- [ ] `main.tex` `\pending{R3, R5, R6, R7}` 저자 확인 사항 회신 수령
- [ ] `Author contributions` CRediT 역할 초안 확정

### C. Phase B 정지 15배치 실측 및 베이스라인 평가 후 반영
- [ ] [베이스라인 선정·비교 계획](2026-12-02_baseline_selection_and_comparison_plan.md) 결과(`Depth Anything V2 Metric Indoor Small` + `Lite-Mono` + 10초 빈 반사 바닥 FPR) 본문·표 반영
- [ ] `main.tex` L449 Section 7 Conclusion 긍정적·균형 잡힌 마무리로 재작성
- [ ] 필요 시 Fig. 1 로봇 사진 / `ESM_1` Fig. S11(a) 현장 촬영 사진으로 최종 교체
- [ ] 최종 투고본 빌드 시 `\JINTAuthorReview` 제거 및 `R3`~`R7` 배지 0건 확인
