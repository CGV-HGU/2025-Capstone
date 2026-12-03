# JINT 초안 6 (`V-lidar초안_6.pdf`) 전면 개편 계획 — 12월 3일 교수님 피드백 반영

- **작성일**: 2026-12-03
- **기준 판본**: [`V-lidar초안_5.pdf`](../V-lidar%EC%B4%88%EC%95%88_5.pdf) (`db6bb6a`, 22쪽), [`main.tex`](../manuscript/main.tex) (480행)
- **목표 판본**: `V-lidar초안_6.pdf` (12월 11일 JINT 투고용 최종 문체·구조·신뢰성 완성본)
- **연계 문서**:
  - [12월 2일 수정 계획](2026-12-02_revision_plan.md)
  - [베이스라인 선정·비교 계획 및 실행 가이드](2026-12-02_baseline_selection_and_comparison_plan.md)
  - [초안 4 전수 감사 항목](2026-12-02_v4_manuscript_audit_issues.md)
  - [초안 5 동기화 보고](../conversation/2026-12-03_v5_openvino_table4_sync.md)

---

## 1. 교수님 12월 3일 피드백 원문 및 핵심 요약

> - 일단 abstract에 숫자가 지나치게 많아서 가독성이 좀 떨어지는 듯. 보다 쉽게 읽히게 해주세요.
> - 1장에 `this article~`이라는 표현이 있는데 `this paper`로 바꿔주세요. 혹시 다른 곳에서 `article`이라는 표현이 있으면 다 `paper`로.
> - 3.4가 진짜 필요한가? 뭔가 꼭 필요한 내용이 아닌 것 같습니다. 혹은 실험 셋팅에 넣는게 좋을듯.
> - 지금 데이터셋 이름이 촬영 날짜로 되어 있는데 별로 안 좋은 것 같습니다. Table 2에 촬영 날짜는 남겨두더라도 실제 언급할 때는 ID로 언급하는게 좋을 듯.
> - 전반적으로 글이 읽기 어려워서 문장을 좀 쉽게 쓸 필요가 있음.
> 1. 개인적으로 실험을 다시 하긴 어려울 것 같습니다. (그런데 나중에 실험 요청이 오면 하긴 해야합니다) 실험 권장 사항 중 오늘 내일 중으로 되는 것만 하세요.
> 2. GPT가 지적한 사항 중에 공감이 가는게 contribution이 확인이 잘 안되고, 보고서 처럼 보입니다. 엣지있게 내용 작성이 되어야 하고, 특히 초록은 조금 심각합니다. 숫자를 막 나열한다고 논문 처럼 보이는게 아닙니다.
> 3. segmentation class가 잘못 표기되었다는 내용이 있는데 이런 부분은 신뢰성에 큰 영향을 주므로 꼭 고쳐야 합니다.

### 진단 요약 (왜 초안 5가 "보고서처럼 어렵게" 읽혔는가?)
1. **숫자·괄호 과밀 문장**: 초록 208단어 안에 숫자가 25개 이상 몰려 있고, 본문에도 **45~91단어짜리 장문**과 **문단당 괄호 6~14개**가 20여 개 문단에 걸쳐 반복됨(§3.2 `L149` 최대 91단어·괄호 11개, §5.3 `L359` 256단어·괄호 14개, §5.4 `L403` 최대 76단어, §6 `L449` 194단어·괄호 10개).
2. **감사 보고서 문체 + 날짜 나열**: 서론부터 `"retrospective forensic audit"`, 본문 22곳에 `"November 26/27/28–29/30"`, `"September 21"` 등 촬영 날짜가 직접 박혀 있어 연구 논문보다 **현장 점검 일지**처럼 읽힘.
3. **내부 디버깅 고백의 본문 노출**: §3.1에 `"{0: person, 1: floor}"` 메타데이터 오기입 경위와 `floor_class_id=0` 우회 설명이 장황하게 들어가 신뢰성 우려를 자초함.

---

## 2. 항목별 상세 수정 계획 (`V-lidar초안_6.pdf`)

### Task 1. 🔴 초록(Abstract) 전면 재작성 — 숫자 최소화 · 엣지 있는 논문 서사
- **대상**: [`main.tex` L45](../manuscript/main.tex#L45)
- **원칙**:
  - **분량**: 160–185단어 (Springer JINT 권장 150–250단어 범위 내 간결 유지).
  - **숫자 제한**: 전체 초록에서 **핵심 대표 수치 4~5개만 엄선**하고, 세부 분모(`74/1,168`, `13/613`, `48.39%`, `7.78%`, `43.50%`, `0.06–3.30 cm` 등)는 본문과 표에 양보.
  - **4단 서사 구조**:
    1. **Problem (1문장)**: 단안 RGB 바닥 분할로 Nav2용 2D 가상 스캔을 만들 수 있지만, 장착 오차·반사 노이즈·필터 지연·근거리 사각지대가 실제 주행 신뢰성을 떨어뜨린다.
    2. **Method & Edge (1–2문장)**: 경량 바닥 분할(`YOLO11n-seg`)과 보정된 2D 룩업 테이블을 결합한 V-LiDAR를 제시하고, `>10 m` 비절단 원거리 반환이 시간 필터(EMA)를 오염시키는 현상을 규명해 **사전 범위 게이팅(pre-filter range gating)**을 도입한다.
    3. **Key Findings (2–3문장)**:
       - 동일 OpenVINO FP16 및 141채널 스캔 투영 기준 온보드 CPU에서 **14.22 ms**로 동작해 `MiDaS v2.1 Small` 대비 **1.8배**, `Depth Anything V2 Small`(relative/metric) 대비 **33–34배** 빠르다.
       - 시간 필터는 프레임 간 거리 변동성을 약 **23–26%** 줄이며, 사전 범위 게이팅은 원거리 이월 지연을 **368 ms에서 100 ms**로 단축해 Nav2 `5 m` 마킹 구간 진입을 지연 없이 앞당긴다.
    4. **Field Validation & Takeaway (1문장)**: 다중 실내 환경의 실차 ROS 2/Nav2 주행 분석을 통해 바닥 경계 스캔의 코스트맵 연계와 근거리 사각지대(`2.18 m`)·시야 이탈 기반 실패 모드를 규명하고, 사전 게이팅과 저가 근접 안전 센서 병용의 실무적 설계 기준을 제시한다.

---

### Task 2. 🔴 서론(§1) Contribution 엣지 강화 + `article` → `paper` 통일
- **대상**: [`main.tex` L85–97](../manuscript/main.tex#L85-L97)
- **`article` → `paper` 통일**:
  - `main.tex` 전수 검색 결과 `L91` (`This article expands upon \cite{lee2026iccas}...`) 1건 확인 → **`This paper`**로 수정. (최종 빌드 전 `grep -in "\barticle\b" main.tex` 0건 검증).
- **Contribution 3축 재작성 (보고서 표현 제거)**:
  - `"retrospective forensic audit"`, `"we verify byte-identical..."`, 괄호 속 부연 나열(`RGB is absent in the 20 September hall runs` 등)을 삭제하고, **각 항목을 2문장 이내의 명확한 기술적 주장 + 핵심 근거**로 압축:
    1. **Real-Time Ground-Plane Virtual LiDAR and Geometric Envelope**: 경량 바닥 분할 + 2D LUT 기반 가상 스캔의 온보드 CPU 실시간성(OpenVINO FP16 E2E `14.22 ms`, MDE 대비 `1.8–34×` 가속)을 입증하고, 카메라 장착 오차($\Delta h, \Delta\gamma$) 민감도와 근거리 사각지대(`2.18 m`)·제동 여유를 정량화한다.
    2. **Pre-Filter Range Gating for Temporal Virtual-Scan Stability**: 비절단 원거리(`>10 m`) 반환이 EMA 상태를 오염시켜 Nav2 `5 m` 장애물 마킹을 지연시키는 메커니즘을 규명하고, 사전 `0.1–10 m` 게이팅으로 이월 지연을 제거하면서 공통 마킹 진입을 앞당김을 보인다.
    3. **Nav2 Costmap Linkage and Perception-Bound Failure Taxonomy**: 다중 실내 환경의 실차 주행에서 바닥 경계 스캔이 로컬 코스트맵과 복구 동작에 연결되는 과정을 검증하고, 통과·Nav2 완료·물리 도착을 분리해 시야 이탈·하단 포화·오도메트리 이상 같은 실차 실패 원인을 체계적으로 분리한다.

---

### Task 3. 🔴 전체 원고 문장 가독성 전면 개선 ("문장을 쉽게 쓰기")
교수님 피드백의 핵심 중 하나인 **"글을 읽기 어렵다 — 문장을 쉽게 쓸 필요가 있다"**를 반영해, 전 섹션(§1~§7)의 문장 구조를 아래 5가지 규칙으로 리팩터링한다. **(모든 수치와 사실관계는 100% 보존하되, 문장 호흡과 정보 배치만 단순화한다.)**

#### 5대 문체·가독성 규칙
1. **1문장 1메시지 (목표 15–25단어, 최대 30단어 제한)**: 세미콜론(`;`), 관계절 중첩, 분사구문 3단 연결로 이어진 45~90단어 장문을 2~3개의 짧고 직관적인 문장으로 분할.
2. **괄호 폭탄 해체 (문장당 짧은 괄호 최대 1개)**: 문장 중간에 `(50,111 matched valid...; 3,661 of 59,643...)`처럼 통째로 들어간 긴 괄호 설명은 표(Table)나 독립 문장, 또는 Online Resource 2 참조로 분리.
3. **결론 선행 (Topic Sentence First)**: 각 문단의 첫 문장에 **"무엇을 발견했는지(핵심 결론)"**를 쉬운 평서문으로 먼저 쓰고, 뒤 문장에 조건과 수치를 제시.
4. **표와 본문의 역할 분리**: 표에 이미 모든 행이 있는 숫자(예: Table 1, Table 4, Table 6, Table 8, Table 9)를 본문에서 전부 다시 읽지 않고, **핵심 경향·최솟값/최댓값·대비 배수**만 서술.
5. **보고서식 방어 문구 압축**: `"without inferring causal false-positive mechanisms"`, `"excluding three warm-up-boundary one-frame dips at sample 0"` 같은 과도한 한정 수식어를 문장 한가운데 끼워 넣지 말고, 프로토콜 절(§4.2)이나 한계 문단으로 정리.

#### 집중 리라이팅 대상 문단 (`main.tex` 실측 과밀 구간)

| 위치 | 섹션 | 현재 상태 (실측) | 수정 방향 |
| :--- | :--- | :--- | :--- |
| `L45` | Abstract | 208단어, 숫자 25+개, 괄호 7개 | Task 1 기준 160–185단어 전면 재작성 |
| `L89–96` | §1 Intro | 51단어 장문, 괄호 밀집 Contribution | Task 2 기준 짧은 문장·3축 엣지 재작성 |
| `L124–126` | §3.1 Model | 185단어, 65단어 장문, 괄호 7개 | Task 6 기준 클래스 오표기 제거 + 2문단 간결화 |
| `L149` | §3.2 Sensitivity | **91단어 초장문**, 괄호 11개 | 4~5개 짧은 문장으로 분할 (높이 vs 피치 vs 재보정 트레이드오프) |
| `L174–176` | §3.3 Nav2/Braking | 52·54단어 장문, 괄호 10개 | Nav2 설정 / 제동거리 계산 / 사각지대 보완 3단 분리 |
| `L221–227` | §4.2 Protocols | 61·66단어 장문, 괄호 23개 | 프로토콜별 2–3개 짧은 문장으로 정리 |
| `L302, L335` | §5.3 Filter | 56단어 장문, 괄호 14개 | 표 수치 중복 제거, 핵심 효과(안정화→이월지연→게이팅) 순으로 명확화 |
| `L359` | §5.3 Full-goal | **256단어 단일 문단**, 괄호 14개, 67단어 장문 | 2문단으로 분리 + 세부 ID(`m05, m28...`)는 간결 요약 및 ESM 2 위임 |
| `L403, L419, L443` | §5.4 Field/Forensics | 76·58·65단어 장문 | 주행 결과 / 코스트맵·복구 / 접촉 2건 포렌식을 짧고 선명한 문장으로 분리 |
| `L449–455` | §6 Discussion | 194단어 문단, 괄호 10개, 62단어 장문 | 주장-근거-설계 시사점 순으로 문장 단순화 |

---

### Task 4. 🔴 데이터셋 명명 통일 — 촬영 날짜 제거 → 공식 Dataset ID 도입
- **대상**: [`main.tex`](../manuscript/main.tex) Table 2 (`L188–207`) 및 날짜가 등장하는 본문·표·캡션 **22곳 전체**
- **원칙**:
  - **Table 2 (`tab:cohort-overview`)**의 첫 열을 `ID`로 두고 `Dates` 열에 촬영 날짜를 보존한다.
  - Table 2를 제외한 **본문, 다른 표(Table 3, 5, 8, 9, 10), 그림 캡션(Fig. 1, 3, 7 등), `Data availability`에서는 촬영 날짜 대신 공식 Dataset ID만 사용**한다. (단, 모델 학습 시점 등 데이터셋 이름이 아닌 메타데이터는 필요 최소한으로만 유지하거나 제거).

#### 확정 Dataset ID 체계 (Table 2 기준)

| ID | 환경 / 코호트 설명 | Table 2 보존 날짜 | Bags | 기존 표기 (치환 대상) |
| :--- | :--- | :--- | :---: | :--- |
| **`H1`** | Hall archive (baseline) | Sep. 21 | 20 | `September 21 hall`, `September hall runs` |
| **`B1`** | Bridge exploratory | Nov. 27 | 20 | `November 27 bridge runs` |
| **`C1`** | Reading-room corridor | Nov. 27 | 17 | `November 27 corridor` |
| **`B2`** | Bridge reviewed | Nov. 28–29 | 20 | `November 28–29 bridge` |
| **`H2`** | Hall daylight | Nov. 29 | 21 | `November 29 hall` |
| **`H3`** | Hall live-observed | Nov. 30 | 2 | `November 30 observed hall starts` |
| **`S1`** | Stationary lectern | Nov. 30 | 4 | `November 30 stationary wheeled-lectern` |
| **`P0`** | Bridge static precheck | Nov. 26 | 1 | `November 26 bridge precheck` |
| **`P1`** | Bridge/setup pilots | Nov. 26 | 7 (5+2) | `seven November 26 pilots` |
| **`M1`** | Stationary-box approach | Oct. 2 | 2 | `October 2 box approach` |

- *(참고: `cover_letter_draft.md`, `ESM_1.pdf` 캡션 등도 최종 투고 전 ID 체계와 모순되지 않도록 맞춘다. `ESM_1.pdf`는 이미 S1–S11 구조이므로 본문 참조 문구만 ID로 정리하면 충돌 없음.)*

---

### Task 5. 🟠 Section 3.4 (`Language model assistance`) 삭제 및 이동
- **대상**: [`main.tex` L178–180](../manuscript/main.tex#L178-L180)
- **조치**:
  - Method(§3) 안의 독립 소절 `\subsection{Language model assistance}`를 **완전 삭제**한다.
  - 해당 1문장 공개 문구는 **Springer Nature / JINT 표준 위치인 맨 끝 `Statements and Declarations`** 아래 `\noindent\textbf{AI-assisted editing.}`(또는 `\textbf{Use of AI-assisted technologies.}`)으로 이동한다.
  - *(※ 교수님이 "혹은 실험 셋팅에 넣는게 좋을듯"이라고 하셨으므로, `Statements and Declarations` 이동을 기본안으로 하되 원하시면 §4.1 말미 1문장으로 배치 가능.)*

---

### Task 6. 🔴 [신뢰성 최우선] Segmentation Class 오표기(`{0: person, 1: floor}`) 근본 해결
- **교수님 지적**: *"segmentation class가 잘못 표기되었다는 내용이 있는데 이런 부분은 신뢰성에 큰 영향을 주므로 꼭 고쳐야 합니다."*
- **현황 및 사실 확인**:
  - [`src/freespace_detection/scripts/best.pt`](../../src/freespace_detection/scripts/best.pt) 및 [`best_openvino_model/metadata.yaml`](../../src/freespace_detection/scripts/best_openvino_model/metadata.yaml)의 `names` 딕셔너리에 `{0: person, 1: floor}`로 문자열이 오기입되어 있음.
  - 그러나 실제 신경망 가중치의 **class index `0`이 바닥(floor)을 학습·분할**하고 있음이 Fig. 1(a) 시각화 및 [`floor_class_scan_replay.csv`](../analysis/evidence/floor_class_scan_replay.csv)(ID 0으로 `0.0 mm` 오차, 1,055/1,057 프레임 완전 일치 vs ID 1은 0건 일치)로 입증됨.
- **근본 해결 2단계 (모델 재학습 없이 가중치·실험 정합성 100% 보존)**:
  1. **배포 모델 아티팩트 정정 및 재검증 (NUC 10분)**:
     - NUC에서 `best.pt`의 class 0 및 class 1 출력 마스크를 대표 현장 프레임(`B2`, `C1`)에 오버레이해 **class 0 = floor**임을 최종 육안 확인.
     - 신경망 가중치 텐서는 전혀 변경하지 않고, 오기입된 클래스명 메타데이터(`best.pt`의 `model.names` 및 `best_openvino_model/metadata.yaml`의 `names`)를 실제 학습된 의미에 맞게 **`0: floor`**로 교정(또는 `export_openvino.py` 재변환 후 `audit_floor_class.py`로 기존 기록 `/scan`과 `0.0 mm` 100% 동일 재현 확인).
     - *(참고: 새로 재학습하면 기존 57회·60-bag·20회 브릿지 주행 실험과 모델이 달라져 실험 정합성이 깨지므로, 가중치 유지 + 오기입 메타데이터 정정이 과학적으로 가장 정확하고 정직한 해결책임.)*
  2. **원고 §3.1 ([`main.tex` L124–126](../manuscript/main.tex#L124-L126)) 전면 재작성**:
     - `"records label map {0: person, 1: floor} ... sets floor_class_id=0 ... whereas class ID 1 yields zero matches"` 같은 **내부 디버깅 고백 문장을 전부 제거**.
     - 학술 논문 표준에 맞춰 깔끔하게 서술:
       - 모델 구조·학습 설정(`YOLO11n-seg`, `imgsz=320`, 100 epochs, batch size 16) 및 학습 검증 지표(mask precision `0.805`, recall `0.761`, $\text{mAP}_{50}=0.802$, $\text{mAP}_{50\text{--}95}=0.562$).
       - OpenVINO FP16 (`256×320`) 변환 후 오프라인 재생 시 기록된 배포 `/scan`을 0.1 mm 이내로 재현함(1,055/1,057 setup frames, 390/423 bridge frames)을 간결히 기술.
       - 원본 학습 데이터셋 분할 미보존 한계만 한 문장으로 담백하게 명시(훈련 검증 지표와 현장 분할 성능 구분).

---

### Task 7. 🟠 오늘·내일(12/3–12/4) 실험 범위 확정
- **교수님 지침**: *"개인적으로 실험을 다시 하긴 어려울 것 같습니다. (그런데 나중에 실험 요청이 오면 하긴 해야합니다) 실험 권장 사항 중 오늘 내일 중으로 되는 것만 하세요."*

| 구분 | 작업 항목 | 소요 / 장소 | 실행 여부 |
| :--- | :--- | :---: | :--- |
| **필수 1** | `best.pt` / `metadata.yaml` 클래스명 오기입 정정 + 기존 스캔 `0.0 mm` 재현 확인 (Task 6) | 10분 / NUC | **오늘·내일 필수 실행** |
| **필수 2** | `V-lidar초안_6.pdf` 문체·초록·Contribution·ID·§3.1/3.4 전면 개편 (Task 1–6) | 2–3시간 / 데스크 | **오늘·내일 필수 실행** |
| **필수 3** | 13타일 육안 최종 확인 ([`marking_band_2plus_contact_sheet.png`](../analysis/evidence/marking_band_2plus_contact_sheet.png)) | 5분 / 노트북 | **오늘·내일 필수 실행** |
| **선택 (가능 시)** | **Option B**: 바닥 밀착 박스 정지 15배치(5조건×3회) + 빈 반사 바닥 10초 FPR ([`eval_static_gt_baselines.py`](../analysis/eval_static_gt_baselines.py) 준비 완료) | 40분 / 현장 + 10분 NUC | **내일(12/4) 현장 가능 시만 추가, 불가 시 보류** |
| **보류 (리비전 대비)** | Option A 폐루프 짝 주행(5쌍), 필터 ON/OFF 실차 주행, 초음파 센서 장착 | 반나절~수일 | **1차 투고 제외 (심사위원 요청 시 Major Revision에서 수행)** |

---

## 3. 실행 순서 및 완료 기준 (12/11 투고 목표)

### 일정
1. **12/3(목) 밤 – 12/4(금) 오전**:
   - Task 1–6 (`main.tex` 전면 개편: 초록, `paper`, 3.4절 이동, Dataset ID 통일, Contribution 엣지 강화, 전 섹션 문장 단순화, §3.1 클래스 서술 정리) 적용.
   - NUC에서 `best.pt` / `best_openvino_model/metadata.yaml` 클래스명 정정 및 `0.0 mm` 재생 재검증 + `V-lidar초안_6.pdf` 빌드.
   - *(내일 40분 현장 가능 시)* Option B 정지 15배치 + 빈 바닥 10초 촬영 및 `eval_static_gt_baselines.py --sheet` 실행 → Table/본문 반영.
2. **12/5(토) – 12/7(월)**:
   - 선택적 시각 자료 보완 (`Fig. 1` 로봇 인셋, `Fig. 8` 확대 인셋, `Fig. 9` `90 s` 겹침 해소 — 필요 시).
   - `cover_letter_draft.md`, `ESM_2.zip`, `JINT_draft_source.zip` 동기화.
3. **12/8(화) – 12/10(목)**:
   - 교수님께 `V-lidar초안_6.pdf` + 변경 요약 1쪽 회람.
   - `R3–R7`, `Author contributions`(CRediT), 커버레터 단독 투고 선언 최종 승인.
4. **12/11(금)**: `prepare_upload.py --approved-for-submission 2026-12-11` 패키징 및 JINT 포털 최종 투고.

### `V-lidar초안_6.pdf` 완료 체크리스트
- [ ] **Abstract**: 160–185단어, 과도한 숫자 나열 제거, 문제→제안→핵심 성과 3–4개→시사점 흐름으로 매끄럽게 읽힘
- [ ] **`article` → `paper`**: `main.tex` 내 `\barticle\b` 검색 `0`건
- [ ] **Section 3.4 제거**: 본문 §3에서 삭제, `Statements and Declarations` (또는 §4 말미)로 간결 이동
- [ ] **Dataset ID 통일**: Table 2에만 `Dates` 보존, 본문·타 표·캡션의 촬영 날짜 참조를 `H1..H3, B1..B2, C1, S1, P0..P1, M1`로 전면 치환
- [ ] **Contribution 엣지 강화**: §1에서 `"retrospective forensic audit"` 및 보고서식 괄호 나열 제거, 3대 기여 명확화
- [ ] **전 섹션 문장 단순화**: 45단어 이상 초장문 및 괄호 폭탄 문단 전면 분할 (평균 18–25단어, 핵심 결론 선행)
- [ ] **Segmentation Class 오표기 해결**: NUC 배포 모델 메타데이터 `0: floor` 정정 + `0.0 mm` 재현 검증 + §3.1의 `{0: person, 1: floor}` 디버깅 서술 제거
- [ ] **빌드·동기화 무결성**: `Overfull \hbox = 0`, 미해결 참조/인용 `0`, `ESM_2.zip` 재현 일치, `cover_letter_draft.md` 동기화
- [ ] **추가 확인**: 13타일 육안 확인 완료, (내일 가능 시) Option B 15배치 + 빈 바닥 FPR 반영
