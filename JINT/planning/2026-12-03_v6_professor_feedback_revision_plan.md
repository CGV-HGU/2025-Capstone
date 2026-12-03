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

### `V-lidar초안_6.pdf` 완료 체크리스트 (2026-12-03 `5fefa49` 검수 반영)
- [x] **Abstract**: 171단어로 축소, 과도한 세부 수치 제거, 문제→제안→핵심 성과→시사점 흐름 반영 *(잔여: `$0.1$--$10\m$` 수식체 폰트 통일)*
- [x] **`article` → `paper`**: `main.tex` 및 `cover_letter_draft.md` 내 `\barticle\b` 검색 `0`건 확인
- [x] **Section 3.4 제거**: 본문 §3에서 삭제 완료, §4.2 말미 `\paragraph{Analysis tooling and operator annotations.}`로 편입
- [ ] **Dataset ID 통일 (거의 완료)**: Table 2에 `Dates` 보존, `DS-H1..DS-H3, DS-B1..DS-B2, DS-C1, DS-P0..DS-P1, DS-M1`로 본문·표·캡션 치환 완료 — **단, `L218` 및 Table 6 `L308`의 `Reflective hall`만 ID·Table 2 누락**
- [x] **Contribution 엣지 강화**: §1 핵심 연구 질문(RQ) 추가, `"retrospective forensic audit"` 제거, 3대 기여 구조화 완료
- [ ] **전 섹션 문장 단순화 (부분 완료)**: 22쪽 → 18쪽 다이어트, 평균 15.7단어 달성 — **단, p.15 §6 Discussion (`L440`, 138단어 1문단) 및 40–57단어 잔여 장문 12개 추가 분할 필요**
- [ ] **Segmentation Class 오표기 해결 (부분 완료)**: 6개 RGB 코호트 300/300 프레임 `cls==0` 감사([`audit_floor_class_cohorts.py`](../analysis/audit_floor_class_cohorts.py)) 완료 — **단, 실제 `best.pt`/`metadata.yaml` `{0: person, 1: floor}` 미수정 및 `L124` `"During export..."` 사실관계 표현 교정 필요**
- [x] **시각 자료 보완 (`Fig. 8, 9`)**: Fig. 8 줌 인셋 추가, Fig. 9 `90 s & clear (resumed)` 화살표 주석 완료 *(Fig. 1(c) 로봇 인셋 잘림 및 Fig. 7 `0.70\linewidth` 축소 가독성은 미해결)*
- [x] **빌드·동기화 무결성**: `V-lidar초안_6.pdf` 18쪽, `Overfull \hbox = 0`, 미해결 참조/인용 `0`, `ESM_1.pdf`/`ESM_2.zip`/`cover_letter_draft.md` 동기화 확인
- [ ] **추가 확인**: 13타일 육안 확인(현재 본문에서 `ESM_2`로 이관됨), 변경된 논문 제목 교수님 승인, `\pending{R3..R7}`·CRediT 최종 확정, (내일 가능 시) Option B 15배치 + 빈 바닥 FPR 반영

---

## 4. `V-lidar초안_6.pdf` (`5fefa49`) 전수 검수 결과 (2026-12-03 21:00 기준)

팀원 커밋 5건(`109e407`..`5fefa49`)으로 발행된 [`V-lidar초안_6.pdf`](../V-lidar%EC%B4%88%EC%95%88_6.pdf) (18쪽 전체 시각·OCR 검수), [`main.tex`](../manuscript/main.tex), [`cover_letter_draft.md`](submission/cover_letter_draft.md), 신규 스크립트·CSV·그림을 대조한 결과는 아래와 같다.

### 4.1. 해결 완료 항목 (PASS)
1. **Abstract 단순화**: 208단어/숫자 25+개 → **171단어**로 축소, 핵심 CPU·필터·사각지대 서사 중심으로 가독성 대폭 개선.
2. **`article` → `paper` 전수 치환**: `main.tex` 및 `cover_letter_draft.md` 모두 `0`건 잔존 확인.
3. **Section 3.4 제거**: 독립 소절 `3.4 Language model assistance`를 삭제하고 §4.2 말미 1문단으로 통합.
4. **Contribution 엣지 강화 및 분량 다이어트**: 서론에 핵심 연구 질문(RQ) 명시, 감사 보고서 문체 제거, 22쪽 → **18쪽**(평균 문장 길이 15.7단어)으로 압축.
5. **신규 300프레임 세그멘테이션 코호트 감사**: [`audit_floor_class_cohorts.py`](../analysis/audit_floor_class_cohorts.py) → [`floor_class_cohort_check.csv`](../analysis/evidence/floor_class_cohort_check.csv) (6개 RGB 코호트 PyTorch·OpenVINO 공통 `cls==0` 300/300 프레임, `cls==1` 0/300 프레임 실측, `ESM_2.zip` 수록).
6. **시각 자료 2건 선제 수정**: Fig. 8([`class5_chair_scan.pdf`](../manuscript/figures/class5_chair_scan.pdf)) 하단 경계 줌 인셋 추가, Fig. 9([`class5_pilot_recovery.pdf`](../manuscript/figures/class5_pilot_recovery.pdf)) `90 s & clear (resumed)` 주석으로 겹침 완전 해소.

### 4.2. 미해결 · 부분 해결 항목 (OPEN / PARTIAL)
1. **🔴 Segmentation Class 오표기 아티팩트 미수정 (`L124`)**:
   - 300프레임 감사는 훌륭하나, 실제 저장소 배포물(`best.pt`, `best_openvino_model/metadata.yaml`)의 `names: {0: person, 1: floor}`는 그대로 남아 있고 본문 p.3에도 여전히 노출됨.
2. **🟠 잔여 장문 및 Discussion 문단 과밀**:
   - p.15 §6 Discussion (`L440`): 138단어 단일 문단에 4가지 논점(필터, 피치, 사각지대, MDE/TCO)이 42–43단어 장문으로 압축되어 가독성이 떨어짐.
   - `L242`(57단어), `L124`(49단어), `L210`(48단어), `L395`(47단어+41단어) 등 40단어 이상 장문 12건 잔존.
3. **🟠 `Fig. 1(c)` 로봇 인셋 잘림 미교체**: p.4 Fig. 1 우하단 인셋이 여전히 바퀴 한 쪽만 잘려 보임.
4. **🟡 제출 전 행정 항목**: `\pending{R3..R7}` 5건 해소, `Author contributions` CRediT 구체화, 커버레터 단독 투고 선언 최종 승인.

### 4.3. 피드백 외 추가로 수정된 사항 (Non-Feedback Changes)
1. **논문 제목 전면 변경** ([교수님피드백_g_1203.pdf](submission/%EA%B5%90%EC%88%98%EB%8B%98%ED%94%BC%EB%93%9C%EB%B0%B1_g_1203.pdf) GPT 제안 반영, **교수님 직접 승인 필요**):
   - *From Monocular Floor Boundaries to Local Navigation with V-LiDAR* → ***V-LiDAR: Lightweight Monocular Virtual Scan Generation for Indoor Mobile Robot Navigation*** (`main.tex`, `cover_letter_draft.md`, `ESM_1.pdf` 일괄 변경).
2. **세부 텔레메트리 수치의 `ESM_2.zip` 이관 및 셀 수 합산**:
   - §3.1 `1,055/1,057`·`50,111`·`3,661/59,643` 및 §5.3 **13타일 상세 분류(`6 sunlit / 5 wall / 2 bin`, `m05, m28, m37, m91`)**를 본문에서 제거하고 `ESM_2.zip`으로 위임.
   - §5.4 접촉 시 고비용 셀 합산(`1,263+193 = 1,456`, `1,531+280 = 1,811`), 의자 셀 합산(`17/20 + 19/19 = 36/39`) — 산술 일치 확인 완료.
3. **그림 폭 일괄 축소**: 18쪽 맞춤을 위해 `Fig. 7, 8, 9`를 `0.70\linewidth`, `Fig. 4, 6`을 `0.80\linewidth`, `Fig. 1, 3, 5`를 `0.82\linewidth`로 축소.

### 4.4. 초안 6에서 신규 발견된 결함 및 즉시 수정 목록 (6건)

| 번호 | 심각도 | 위치 (`main.tex` / PDF) | 발견 내용 | 수정 방안 |
| :---: | :---: | :--- | :--- | :--- |
| 1 | 🔴 높음 | `L296` (p.10) | `26%--23% in moving pilots` — 퍼센트 범위가 내림차순 오타 | `23%--26%` 또는 `26% and 23%`로 즉시 수정 |
| 2 | 🔴 높음 | `L124` (p.3) | `"During export to OpenVINO FP16 (\texttt{256$\times$320}), an inverted label-string dictionary..."` — 실제로는 `best.pt` 학습 체크포인트(`data.yaml`)에서 이미 반전돼 있던 메타데이터인데 export 단계에서 생긴 것처럼 읽힘 + `\texttt{256$\times$320}` 폰트 혼용 | `best.pt` 학습 메타데이터 유래임을 정확히 표기(및 가능 시 메타데이터 자체 교정), `$256\times320$`으로 폰트 통일 |
| 3 | 🟠 중간 | `L395` (p.13) | `DS-H2`를 `all 21/21 runs (median 33.8 s)`로 합치면서 21번째 주행이 `best_sunlight_openvino_model`이었다는 구분이 사라짐 *(수치는 20개 중앙값 `33.78 s`, 21개 `33.80 s`로 둘 다 `33.8 s` 일치)* | `(20 original-model, 1 sunlight-finetuned; median 33.8 s)`로 모델 구분 복원 |
| 4 | 🟠 중간 | `L218` (p.7), Table 6 `L299/L308` (p.11), Fig. 6 `L349` | `Reflective hall` (110 frames) 클립만 `DS-*` ID 표기가 누락되어 *"referenced by cohort ID"* 원칙과 불일치 (`build_numeric_supplement.py` L88 확인 결과 **`DS-M1` (`vlidar_run01`)**의 0–12 s 구간) | `Reflective hall (\texttt{DS-M1})`로 `L218`, Table 6(`L299`, `L308`), Fig. 6(`L349`)에 일괄 표기 |
| 5 | 🟠 중간 | `L440` (p.15), `L45` (p.1), `L242` (p.8–9) | §6 Discussion `L440`(138단어, 4논점 한 문단) 과밀 + `L242`(57단어 장문) + Abstract `$0.1$--$10\m$`만 수식체 폰트 불일치 | §6 `L440`을 2–3개 짧은 문단으로 분리, `L242`·`L395`·`L124` 장문 분할, Abstract `0.1--10~m` 폰트 통일 |
| 6 | 🟡 낮음 | p.12–13 (`Fig. 7`, float 배치) | p.12가 본문 없는 float-only page(Table 7, Fig. 6, Table 8, Table 9)로 p.11 문장이 p.13으로 끊김; `Fig. 7`(`0.70\linewidth`) 6컷 및 축 글씨가 다소 작음 | `Fig. 7` 폭 `0.78–0.82\linewidth`로 복원 및 float 배치 미세 조정 (18–19쪽 내 유지) |

---

## 5. 심사위원(Reviewer #1/#2) 시선 심층 검수 — 추가 방어 항목 11건 (실험 불필요 · 데스크 해결 가능)

교수님 피드백 및 4.4절 조판 결함 외에, **JINT 심사 단계에서 리뷰어가 직접 공격할 가능성이 높은 내용·논리·서지·형식 항목 11건**을 정리한다. 11건 모두 추가 현장 실험 없이 `main.tex`와 `references.bib` 수정만으로 방어 가능하다.

### 5.1. 내용 · 논리 · 방법론적 방어 항목 (6건)

| 번호 | 심각도 | 위치 (`main.tex` / 코드) | 심사위원 예상 공격 포인트 | 데스크 방어 및 수정 방안 |
| :---: | :---: | :--- | :--- | :--- |
| R-1 | 🔴 높음 | `L89` (RQ), `Table 4`, `L440` | **RQ vs Table 4 논리 자충수**: 핵심 연구 질문이 *"Dense MDE의 계산 효율적 대안인가?"*인데, `MiDaS v2.1 Small (OpenVINO FP16)`도 `25.51 ms` E2E(`0/198 > 100 ms`, ~39 Hz)로 로봇의 `6.72–8.50 Hz` 주기 안에 충분히 실시간 동작함. MiDaS 대비 MAE/RMSE·오탐률·주행 비교 없이 11 ms 속도 차이만 강조하면 정면 반박 대상. | RQ 및 Discussion 프레이밍을 단순 속도 우위가 아니라 **"별도 per-scene 스케일 보정 없는 기하학적 절대 미터 스캔 + 경량 CPU 여유(14.22 ms) + Nav2 코스트맵·필터 통합 특성 규명"**으로 정교화. |
| R-2 | 🔴 높음 | `L242`, `L276` (`floor_detector.py` L95) | **`14.22 ms` (70 Hz) vs 실차 `6.72–8.50 Hz` 5–10배 격차 미설명**: 같은 CPU에서 왜 70 Hz 모델이 6.7–8.5 Hz밖에 못 내는지 설명 없음. | 배포 노드(`floor_detector.py` L95)의 **의도적 `10 Hz` (`inference_interval = 0.1 s`) CPU 스로틀링 + ROS 2/Nav2 동시 실행 오버헤드**임을 §3.1 또는 §5.3에 1문장 명시. |
| R-3 | 🔴 높음 | `L170`, `L443` | **TF `lidar_link (-0.55, 0, 0) m` · `camera_link (-0.50, 0, 0.20) m` 정합성 미해명**: `camera_link` 높이(`0.20 m`)와 LUT 높이(`1.05 m`)의 85 cm 차이 및 `lidar_link`의 `-0.55 m` 후방 오프셋이 실제 Nav2 코스트맵·인플레이션 반경(`0.75 m`)·접촉 2건 해석에 미치는 영향 불분명. | LUT는 물리 렌즈 높이(`1.05 m`)를 독립 사용하며, 소프트웨어 TF 오프셋이 코스트맵·차체 전단 여유 해석의 한계 요인임을 §3.3·§6에 투명하게 1–2문장 정리. |
| R-4 | 🔴 높음 | `L329` (p.10) | **초안 6 다이어트 중 핵심 분모(Denominator) 2곳 탈락**: ① `"advanced obstacle onset in 74 and 13 common multi-frame episodes"`의 분모(`74/1,168` [6.3%], `13/613` [2.1%]) 누락; ② `"zero withheld obstacles and zero >=3-frame misses"`의 감사 표본 수(`171` matched frames / `786` excursions, `1,240` frames / `745` excursions) 누락. | 두 문장에 정확한 분모를 즉시 복원하여 과학적 엄밀성 확보. |
| R-5 | 🟠 중간 | `L115` (§3.1), `Table 1` (§3.2) | **기하·추출 알고리즘 한계 설명 공백**: ① Table 1이 정적 $\Delta h, \Delta\gamma$만 다루고 **카메라 롤($\Delta\psi$, 좌우 비대칭 왜곡)** 및 **가감속·바닥 단차에 따른 동적 피치 변동**을 미언급; ② 열별 최하단 non-floor(`max_y`) 방식이 closing 크기 초과의 바닥 반사 구멍에 취약하고, 바닥 0픽셀(근접 가림) 시 `2.18 m`로 고정되는 구조적 특성 미설명. | §3.1에 `max_y`의 구멍·근접 포화 특성 1문장, §3.2에 롤·동적 피치 한계 1문장 추가해 §5.4 접촉 포렌식과 논리적으로 연결. |
| R-6 | 🟠 중간 | `L45`, `L94`, `L448` | **`Pre-filter 0.1–10 m screening` 기여 과대포장 위험**: 구현상 1줄짜리 범위 체크(버그 수정)가 3대 핵심 기여처럼 과도하게 보일 수 있음(`교수님피드백_g_1203.pdf` §3.1 동일 지적). | "새로운 필터 발명"이 아니라 **"비절단 원거리 반환이 Nav2 마킹 대역 EMA 상태를 오염시키는 시스템 통합 실패 메커니즘 규명 및 정량화"**로 톤 유지. |

### 5.2. 비내용(서지 · 형식 · 투고 규격) 방어 항목 (5건)

| 번호 | 심각도 | 위치 (`main.tex` / `references.bib`) | 발견 내용 | 수정 방안 |
| :---: | :---: | :--- | :--- | :--- |
| F-1 | 🔴 높음 | `references.bib` L7, L125, L147 (PDF p.16–17) | **참고문헌 저자명·조판 오류 3건**: ① `[19]` (`floorproject`) 저자명이 **`Projects`**로 인쇄됨; ② `[14]` (`jalalnezhad2025avoidance`) 저자명이 **`Adel, A.a.`**(소문자 파싱 오류) 및 `Alotaibi, Yosuef` 철자 점검 필요; ③ `[1]` (`macenski_2022_robot`) DOI 뒤 ` . Article eabm6074` 공백·조판 깨짐. | `[19]` `author = {{Roboflow Universe}}`(또는 프로젝트 저자 표기 정리), `[14]` `{Abu Alhassan}` 중괄호 교정 및 원문 철자 확인, `[1]` `note = {Article eabm6074}` → `pages = {eabm6074}` 수정. |
| F-2 | 🟠 중간 | `main.tex` L34 (PDF p.1) | **표지 부제 `\subtitle{Categories (3), (6), (7)}`**: 투고 포털 카테고리 선택 메모가 논문 제목 바로 아래 큰 부제로 인쇄됨. | JINT 투고 규정에 본문 부제 요구 사항이 없음을 확인 후 `\subtitle{...}` 삭제 또는 포털 입력란으로만 분리. |
| F-3 | 🟠 중간 | `main.tex` L195–196 (Table 2) | **Table 2 `Bags` 열 `2+4`, `5+2` 표기 불명확**: `DS-H3`(`2+4`)과 `DS-P1`(`5+2`)의 합산 구성을 표 캡션에서 설명하지 않음. | Table 2 캡션에 `DS-H3: 2 moving + 4 static lectern; DS-P1: 5 bridge + 2 setup` 1구절 추가. |
| F-4 | 🟠 중간 | `main.tex` L45, L174, L440, L448 | **초음파 근거리 안전 보완 제안에 문헌 인용 0편**: 본문 4곳에서 저가 초음파/근접 센서 병용을 제안하나 관련 실내 이동로봇 근거리 안전 융합 참고문헌이 없음. | 검증된 실내 이동로봇 초음파/비전 보완 문헌 1–2편을 `references.bib`에 추가해 §3.3 또는 §6에 인용. |
| F-5 | 🟡 낮음 | `main.tex` L463 (`Data availability`) | **런타임 코드·체크포인트 공개 범위 미기재**: 분석 스크립트(`ESM_2.zip`)만 언급하고 ROS 2 `V-LiDAR` 노드 코드 및 `best.pt` 체크포인트 공개/요청 제공 여부는 미명시. | `Data availability`에 ROS 2 노드 코드·체크포인트의 공개 또는 교신저자 요청 제공 정책 1문장 추가. |

### 5.3. 통합 수정 체크리스트 (4.4절 6건 + 5절 11건)
- [ ] **4.4절 결함 6건**: `L296` `26%--23%` 오타, `L124` `best.pt` 라벨 반전 표현·`\texttt{256$\times$320}`, `L395` `DS-H2` `(20 original, 1 sunlight-finetuned)`, `Reflective hall (DS-M1)` ID 통일, §6 `L440` 문단 분리·장문 분할·Abstract 폰트 통일, `Fig. 7` 폭 복원
- [ ] **5.1절 내용 방어 6건**: `R-1` RQ/Discussion 재정렬, `R-2` 10 Hz 스로틀링 설명, `R-3` TF 오프셋 해석 명시, `R-4` `L329` 분모 2곳 복원, `R-5` `max_y`·롤/동적 피치 한계 추가, `R-6` 사전 게이팅 프레이밍 다듬기
- [ ] **5.2절 서지·형식 5건**: `F-1` `[1]`, `[14]`, `[19]` 서지 교정, `F-2` `\subtitle` 정리, `F-3` Table 2 `2+4`/`5+2` 캡션 명시, `F-4` 초음파 보완 문헌 1–2편 추가, `F-5` `Data availability` 코드/체크포인트 정책 명시
