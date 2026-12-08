# JINT 초안 9 보고서투 개선 충분성 및 모순 방지 전수 점검 · 2026-12-08

- **기준 상태**: 브랜치 `paper/jint-2026-12`, 커밋 `10a0170` ([`V-lidar초안_9.pdf`](../V-lidar%EC%B4%88%EC%95%88_9.pdf) 19쪽, [`main.tex`](../manuscript/main.tex) 503행, [`cover_letter_draft.md`](submission/cover_letter_draft.md) 17행, [`ESM_1.pdf`](../analysis/evidence/ESM_1.pdf) 11쪽, [`ESM_2.zip`](../analysis/evidence/ESM_2.zip))
- **연계 문서**: [12/8 교수님 피드백 최종 투고 계획서](2026-12-08_professor_feedback_final_submission_plan.md)
- **목적**: 교수님 12/8 피드백(*"추가 실험은 리비전으로 넘기고 이번 주 금요일 12/11까지 초록·제목 및 보고서처럼 느껴지지 않게만 작업해 제출"*) 기준으로, ① 제목·초록 및 5줄 최소 손질만으로 "보고서 느낌(`보고서투`)"이 충분히 빠지는지 점검하고, ② 수정 과정에서 본문·표·부속자료·커버레터 사이에 생길 수 있는 모순·불일치를 사전에 차단한다.

---

## 1. 핵심 결론 요약

1. **제목·초록 + `2026-12-08` 계획서 5절 5줄(`L314, L470, L473, L476, L481`)만 고쳐서 보고서 느낌이 충분히 빠지는가? → 아니오 (반쪽 해결)**
   - 앞문(`Title`, `Abstract`)과 뒷문(`§7 Conclusion`)만 논문형 서사로 바뀌고 **`§§3–6` 본문, 표 구성, `Declarations`, `cover_letter_draft.md`는 여전히 내부 검증·QA 보고서 어조**로 남아 앞뒤 톤의 낙차(`Tone Whiplash`)가 커진다.
   - 제출용 스트립 기준(`%<*authorreview>`, `\pending{}` 제거 후)에도 `main.tex` 본문 내 내부 검증 어휘가 **`DS-*` 96회, `cohorts?` 23회, `pilots?` 20회, `bags?` 17회(독립 단어 15회), `Online Resource` 15회, `retained` 12회, `audits?` 11회** 잔존한다.
2. **제안된 제목·초록(안 A/B)과 5줄 수정을 적용하면 다른 내용과 모순이 생기는가?**
   - **치명적인 수치 모순은 없다** (`2026-12-08` 계획서 2-2절의 3건 보정이 실제 데이터·코드와 부합).
   - 다만 그대로 적용하면 **`Task-Oriented` 본문 0건 단절, `14.22 ms` 대 `4-thread` 혼동, `85%` 대 `DS-B1/B2` 혼동, `0.888 IoU` 범위(`active scan band`, `36 frames`) 누락, `multi-frame` 누락 충돌, 기존 본문 내 오기(`L273`, `L464`, `L229–230`), 제목 동기화 누락 및 `ESM_2/README.txt` 구버전 번호 오기**가 남거나 새로 노출된다.

---

## 2. 왜 제목·초록 + 5줄만으로는 "보고서 느낌"이 남는가? (`main.tex`, `cover_letter_draft.md`)

| 위치 (`main.tex` / 파일) | 보고서처럼 읽히는 구체적 요소 | 논문형 개선 방향 (수치·실험 추가 불필요) |
| :--- | :--- | :--- |
| **`§3.1` [`L127`](../manuscript/main.tex#L127)** | Method 본문에 미정의 내부 로그명(`Setup~1`, `Bridge~02`)과 `1,055/1,057`, `390/423`, `0.1 mm` 배포 재현 체크섬을 그대로 서술. | 재현 검증 상세는 `§4` 또는 Online Resource 2로 넘기고, Method에는 모델·마스크 추출 규칙만 간결히 유지. |
| **`§3.3` [`L176–178`](../manuscript/main.tex#L176-L178)** | CAD 오프셋 변명, 구설정 드리프트(`0.65 m in early DS-B2 setup`), 드라이버 `0.25 s` 정체 쿼크 노출. | 아키텍처 파라미터 요약만 남기고, 설정 편차·구동 한계는 Discussion으로 정리. |
| **`§4.1` [`L186, L189, L212, L216`](../manuscript/main.tex#L186-L216)** | 왜 녹화가 빠지거나 겹치는지 데이터 재고 정산 위주 서술; `L216`에서 정의한 `unassessable` 지표가 `§§5–6`에 한 번도 등장하지 않음. | `L216`의 미사용 `unassessable` 정의를 정리하거나 `§6`과 직접 연결; `Table 2` 각주성 재고 해명을 간소화. |
| **`§4.2` [`L224, L229–230`](../manuscript/main.tex#L224-L230)** | `bright pixels >= 245` (`16.6%`, `13.5%`), 정점 수정 델타(`+0.0004`) 등 내부 QA 미세 수치; `\paragraph{Operator labels.}` 1문장 분리. | 라벨링 규칙만 2–3문장으로 압축하고 `L229–230`은 코호트/데이터 설명에 자연스럽게 병합. |
| **`§5.1` [`L239, L263`](../manuscript/main.tex#L239-L263)** | Results 첫머리부터 class-0 sanity check(`300/300`)로 시작; `2 <= t < 12 s` ROS bag 슬라이스 문법 사용. | Results 서두는 **36프레임 GT IoU (`0.888/0.959`)**를 전면에 두고 `300/300` 체크는 1구절로 축소; `10 s stationary window` 등 자연어로 표기. |
| **`§5.2` [`L275`](../manuscript/main.tex#L275)** | `Table 5`에 열도 없는 `0/198`·`198/198 frames exceeded 100 ms` 잔여 수치 잔존. | 삭제하거나 `Table 5` 수치(`14.22 ms` vs `474–478 ms`) 요약으로 대체. |
| **`§5.3` [`L379`](../manuscript/main.tex#L379)** | 필터·거리 분포 결과 말미에 `17 bags / 24 intervals / 1.85 mm / 0.84 deg` 정지 TF/오돔 점검표 삽입. | 검증 요약 1문장(또는 Online Resource 2 위임)으로 압축. |
| **`§5.4` [`L423–435`](../manuscript/main.tex#L423-L435) (`Table 10`)** | 3행짜리 subset 강건성 방어 표(`17/20`, `15/17`, `13/15`)를 본문 독립 표로 배치; `L402, L421`에 방어성 cross-check·콜백 밀리초 나열. | `Table 10` 내용을 본문 1문장으로 통합하고 핵심 통과·완료 결과(`17/20`, `15/20`)에 집중. |
| **`§5.5` [`L460–465`](../manuscript/main.tex#L460-L465)** | 취소 `18 ms`·`39 ms` 직전 코스트맵 셀 개수(`1,456`, `1,811 cells`) 포렌식 나열. | 실패 메커니즘(측면 FOV 이탈, `2.18 m` 하단 포화, 오도메트리 스톨) 중심 설명으로 압축. |
| **`§6` [`L469–477`](../manuscript/main.tex#L469-L477) & `§7` [`L494`](../manuscript/main.tex#L494)** | 본문 대비 짧은 `§6`(~230단어) 끝이 내부 TODO(`motivate surveying... motivate wheel-joint logging`)로 마감; `L494` 분실 bag 재고 해명. | 왜 task-oriented 기하 투영이 2.7–67× 효율 대신 사각지대/오버행 한계를 맞바꾸는지 종합 고찰 보강. |
| **[`cover_letter_draft.md`](submission/cover_letter_draft.md)** | 편집장이 가장 먼저 읽는데 `"300/300 sampled frames"`, `"57-bag"`, `"198 frames"`, `"5.86 MB IR"` 나열로 보고서 인상 직결. | 새 제목·초록의 서사 톤에 맞춰 2–3문단을 간결한 저널 커버레터 어조로 재작성(R7은 ICCAS 2026만 유지). |

- 또한 `main.tex` 본문 곳곳에 반복되는 `cohort(s)`(23회), `Online Resource 2`(15회)는 핵심 위치(`§4.1`, `§5.2`, `Supplementary information`, `Data availability`)로 모으고 본문 산문에서는 `datasets` / `recording sessions` / `environments`(물리 공간 3종 맥락 한정)로 풀어 쓰는 편이 학술 논문 톤에 맞다. *(단, `6개 코호트`를 `six indoor environments`로 일괄 치환하면 3개 공간과 사실 충돌하므로 반드시 `six indoor datasets` 등으로 구분해야 함.)*

---

## 3. 제목·초록 및 최소 수정 시 모순·충돌 방지 체크리스트

### 3.1. 제목·초록 신규 표현과 본문 간 정합성 (7건)

1. **`"Task-Oriented"` 본문 0건 단절 해소**
   - 새 제목 후보(GPT안/절충안)와 새 초록(안 A/B), 제안 결론 모두 `task-oriented`를 핵심 키워드로 쓰지만 현재 `§§1–6` 본문에서는 **`task-oriented`가 0회** 등장한다.
   - → `§1`([`L90, L92`](../manuscript/main.tex#L90-L92))과 `§6`([`L473`](../manuscript/main.tex#L473))에 `task-oriented` 프레이밍을 1–2회 연결.
2. **초록 `14.22 ms` ↔ `4-thread CPU computation` 구분 명확화**
   - `Table 5`([`L292–298`](../manuscript/main.tex#L292-L298))에서 `14.22 ms`는 **default-thread 오프라인 E2E**이고, `4-thread` 누적 시간(`2.7×–67×`, `5.25 s` vs `14.25 s` / `342.04–349.58 s`) 기준 V-LiDAR 지연은 `7.86 ms`(실차 `/scan` 발행은 `6.72–8.50 Hz`)다.
   - → 초록에 `"achieves an average offline processing time of 14.22~ms per frame"`으로 **`offline`**과 **`per frame`**을 명시.
3. **초록 `85% in bridge obstacle trials` ↔ `DS-B1` vs `DS-B2` 혼동 차단**
   - 본문에 20회 브릿지 코호트가 `DS-B1`(`Table 9`, Nav2 완료 `7/20`)과 `DS-B2`(`Table 10`, 통과 `17/20 = 85%`, 완료 `15/20`) 두 개 존재한다.
   - → 초록에 **`85\% (17/20) in bridge obstacle trials`**로 분모를 붙여 `Table 9`와의 혼동 제거.
4. **초록 `0.888 IoU` 범위 단서 (`active scan band`) 및 `§7` 샘플 크기 보존**
   - 초록 **안 A**는 `0.888`을 아예 생략해 `§1` 1번 기여(`L96`)·`§7`(`L481`)과 비대칭이 생기고, **안 B**(`2026-12-08` 계획서 `L56`)는 `within the active scan band`(`y >= 120`: `0.888`, raw full-frame은 `0.872`) 단서가 빠져 있다.
   - 또한 계획서 `§7` 결론안(`L115`)이 기존 `across 36 frames`를 `across six indoor cohorts`로 바꾸면서 36장 표본 크기와 `active scan band` 조건이 빠졌다.
   - → 초록 안 B 적용 시 `"while achieving 0.888 mean intersection-over-union within the active scan band on human-verified indoor floor masks"`, 결론은 `"within the active scan band across 36 human-verified frames from six indoor datasets"`로 유지.
   - *(단어 수 확인: 계획서 `L45, L52`는 `~176/~189단어`로 적었으나 실제 공백 기준 **안 A = 215단어, 안 B = 225단어**이며, 둘 다 JINT 150–250단어 제한 이내.)*
5. **초록/논의/결론의 `multi-frame` 한정 유지 (`L470`, `L481`)**
   - 계획서 `L108, L115`가 `"without delaying common 5 m detections"`로 `multi-frame`을 생략했으나, `ESM_2.zip/marking_range_summary.csv`에서 **1-frame 에피소드에는 `bridge_pilot_1` `deployed_only = 2`가 실제로 존재**(`two_or_more`에서는 `0`)한다.
   - → [`L314`](../manuscript/main.tex#L314), [`L470`](../manuscript/main.tex#L470), [`L481`](../manuscript/main.tex#L481) 모두 **`common multi-frame 5 m detections`**로 유지.
6. **`§6` 초음파/근접 센서 병행 보완 문구 (`2026-12-02_professor_feedback.md` `L18`)**
   - 교수님이 12/2 피드백에서 직접 언급하신 `<2.18 m` 사각지대 초음파 보완 언급이 현재 `main.tex`에 **0건**이다. 미실측 향후 과제로 `§6 L470`·`§7 L481`에 `short-range proximity sensing (e.g., ultrasonic)` 1구절을 절제해 추가하는 것이 안전하다.
7. **제출용 제목 4곳 + 러닝타이틀 완전 동기화 (`ESM_1` / `ESM_2` 빌드 환경 주의)**
   - [`main.tex` L31, L37](../manuscript/main.tex#L31-L37) (`pdftitle`, `\title` + 짧은 러닝타이틀에서 `mobile` 일치 여부)
   - [`render_evidence_figures.py` L34–35](../analysis/render_evidence_figures.py#L34-L35) (`SUPPLEMENT_TITLE`) → [`ESM_1.pdf`](../analysis/evidence/ESM_1.pdf) 1쪽 제목 및 PDF `Title` 메타데이터 *(참고: `--refresh-cpu-page`·`--refresh-navigation-pages`는 1쪽을 갱신하지 못하며 `supplementary_pages()`는 원 bag/`~/data/bags` 및 `~/.local/share/Trash/files`가 필요하므로 NUC 전체 재빌드 또는 PyMuPDF 1쪽·메타데이터 직접 패치 필요)*
   - [`build_numeric_supplement.py` L224](../analysis/build_numeric_supplement.py#L224) → [`ESM_2.zip`](../analysis/evidence/ESM_2.zip) `README.txt` 1행 *(참고: `--from-archive`는 원 bag이 없어도 되지만 `cv_bridge`·`ultralytics`가 필요해 비-ROS PC에서는 ZIP 내부 `README.txt` 직접 갱신 필요)*
   - [`cover_letter_draft.md` L3](submission/cover_letter_draft.md#L3)

### 3.2. `10a0170` 원고 및 부속자료에 이미 존재하는 불일치 (수정 시 동시 교정 권장)

1. **`main.tex` [`L273`](../manuscript/main.tex#L273) (`natively` 오표현)**: `"running 1.8x--34x faster natively"`라고 되어 있으나 `1.8×–34×`는 **OpenVINO FP16**(`Table 5`) 수치이며 PyTorch 비교는 `2.8×–35.4×`다. `L473`과 맞춰 **`under default OpenVINO execution`**으로 교정.
2. **`main.tex` [`L464`](../manuscript/main.tex#L464) (오도메트리 최악 사례 불일치)**: `"Four DS-B1 ... and DS-C1 corridor run 19 ... In the worst case, odometry logged +2.49 m over 9.99 s against 0.14 px"`는 CSV(`class5_session_2026-11-27.csv`)상 `DS-C1 run 19`의 `5.59 m / 18.98 s`와 어긋나므로 **`worst optical-flow-checked case (\texttt{DS-B1} run~01)`**로 한정.
3. **`Table 9` ([`L410`](../manuscript/main.tex#L410))**: `Median time (s)` (`43.2, 41.1, 48.9, 90.5`)가 **성공 완료(`Completed`) 회차만의 중앙값**임을 헤더 또는 캡션에 명시.
4. **`main.tex` [`L229–230`](../manuscript/main.tex#L229-L230) (`independent human operator`) vs `ESM_2.zip/README.txt` ([`build_numeric_supplement.py` L368–375](../analysis/build_numeric_supplement.py#L368-L375))**: 본문은 `independent human operator`라 적었으나 `README.txt`에는 `"retrospective Korean notes"` 기반 사후 라벨링으로 기재되어 있어 표현 통일 및 사실 확인 필요.
5. **`ESM_2.zip/README.txt` ([`build_numeric_supplement.py`](../analysis/build_numeric_supplement.py#L238-L430)) & [`audit_filter_settings.py` L134](../analysis/audit_filter_settings.py#L134) 구버전 번호·내부명 오기 7건**:
   - `build_numeric_supplement.py` `L290` / `audit_filter_settings.py` `L134`: `Fig. 9(a)` → **`Fig. 5(a)`**
   - `build_numeric_supplement.py` `L299, L326`: `Table 6` → **`Table 7`**
   - `build_numeric_supplement.py` `L427`: `Table 7` → **`Table 4`**
   - `build_numeric_supplement.py` `L430`: `in the Discussion` → **`in Section 3.2`**
   - `build_numeric_supplement.py` `L419`: `"outside the v9 navigation and scan-audit cohorts"` → `"v9"` 내부 판본명 제거
   - `build_numeric_supplement.py` `L249`: 존재하지 않는 `"November cadence table"` → 본문/Table 6(`tab:recorder-timing`)에 맞게 교정
   - `build_numeric_supplement.py` `L238`: 구버전 `cpu_frames.csv` `>100 ms` 표 설명 정리; `L339, L347`: 내부 건물명 `"Fifth Reading Room"` → `DS-C1 corridor`로 통일.

---

## 4. 12/11(금) 투고 전 권장 실행 티어

- **Tier 1 (필수 — 제목·초록 + 모순 차단 + 커버레터 톤)**:
  - 최종 제목 4곳(러닝타이틀 포함) 동기화, 초록(`offline per frame`, `85% (17/20)`, `active scan band` 등 정밀 보정 반영), 본문 `task-oriented` 2곳 연결, `L273`, `L314`, `L464`, `L470`, `L473`, `L476`(쉼표 제거), `L481`(결론 3문장 + `36 frames` + `multi-frame` + 초음파 1구절), `Table 9` `(completed)`, `cover_letter_draft.md` 톤 개편, `ESM_2/README.txt` 구버전 번호 교정.
- **Tier 2 (권장 — 19쪽 골격 유지하에 보고서투 가볍게 정리)**:
  - `L127` `Setup 1 / Bridge 02` replay 체크섬·`L224` `+0.0004`/`>=245`·`L275` `0/198`·`L379` `1.85 mm` TF 점검·`Table 10` 단독 표(1문장 축약)·중복 `(Online Resource~2)` 꼬리표 압축.
- **행정 마감 (`R3–R7`, 빌드)**:
  - `R3`(원학습 분할), `R5`(`Author contributions` CRediT vs 동등 기여), `R6`(rosbag 제공 조건), `R7`(ICCAS 서지 & 커버레터 ICCAS-only 확정) 확인 후 `build_manuscript.sh` 재빌드 및 `prepare_upload.py --approved-for-submission 2026-12-11` 실행.
