# JINT 최종본(12/11 투고) 마감 체크리스트 · 2026-12-10

- **점검을 시작한 판본**: `paper/jint-2026-12` @ `46352ff` ([`V-lidar초안_10.pdf`](../../V-lidar%EC%B4%88%EC%95%88_10.pdf) 19쪽, [`main.tex`](../../manuscript/main.tex) 486행)
- **목적**: `46352ff` 전수 검증 결과 큰 수치·참고문헌·조판 결함은 없었으나, 최종 투고본 생성 전에 바로잡으면 완벽해지는 **본문 모순·누락 3건**, **부속자료·참고문서 잔여 정리 2건**, **최종 패키징 절차**를 한눈에 확인하기 위한 체크리스트.

---

## 12월 10일 반영 결과

검토용 원고는 [초안 11](../../V-lidar초안_11.pdf)이다. 12월 9일 팀이 선택한 제목을 유지했다. 초록과 커버레터는 바닥 경계를 쓰는 이유에서 출발해 동일 CPU 비교, 동일 입력 필터 재생, 구름다리 현장 관찰 순으로 정리했다. 절대 거리·종점 정확도와 개선 필터의 실차 효과는 이번 측정의 범위를 벗어난다.

| 위치 | 대조한 근거와 처리 |
| --- | --- |
| §4.1, §5.4 | Nav2 결과 57회와 스캔 분포 57회의 공통분은 복도 17회다. 복도 시도 20회 중 채택된 17회의 원래 번호와 시간제한 유무(8회/9회)를 밝혔다. |
| §5.4 | 카트 코스트맵은 보충 그림 S7, 주행 경로는 본문 그림 7이다. 카트는 두 시점에서 각각 20/20셀, 의자는 그림 8의 두 시점에서 17/20셀과 19/19셀이었다. |
| §5.5 | 구름다리 04번에서 66/68은 취소 전 8초 중 10 m 초과 반환을 하나 이상 포함한 스캔 수다. 4.51초와 바퀴 오도메트리 변위 1.28 m는 시야 이탈 이후의 구간이다. |
| 표지·보충자료 | 초안 10에 빠진 분야 번호 (3), (6), (7)을 키워드 아래 복원했다. S9의 두 시간축과 PDF 캡션 글꼴을 교정했다. 수치 ZIP의 CSV와 배열은 이전 판과 바이트 단위로 같다. [JINT 분야 표기 지침](https://link.springer.com/journal/10846/submission-guidelines) |
| §3.1·§6 | 회수하지 못한 원 학습셋 버전·분할, 현장 필터와 재생 개선안의 차이, 미실측 물리 종점 및 근거리 보조 센서의 검증 범위를 공개 원고 안에 명시했다. |

독립 빌드에서 원고 19쪽, 공저자용 20쪽, 본문 그림·표 각 9개와 참고문헌 24편을 확인했다. 소스 ZIP 15개 파일만 풀어 빌드한 PDF는 19쪽 전체의 텍스트가 원고와 일치했고, 미해결 참조·인용과 줄 넘침 경고는 없었다. 보충 ZIP 안의 스크립트 5종을 별도 폴더에서 실행해 요약 CSV 13개를 생성했고, 대조 가능한 필터·기하 표 10개가 패키지 원본과 바이트 단위로 일치했다.

## 1. 필수 확인·수정 (본문 모순 및 누락 3건 — `main.tex`)

- [x] **1) `§5.4` [`L421`](../../manuscript/main.tex#L421) 잘못된 그림 인용 교정 (`Fig. 7` ↔ `Fig. S7`)**
  - **초안 10 문구**: `"Local costmap traces confirm direct obstacle coupling (Figs.~\ref{fig:pilot} and~\ref{fig:chair-scan}): within 0.25 m of projected scan points, 20/20 cart cells in bridge run 02 (DS-B1) and 36/39 chair cells in corridor run 20 (DS-C1)..."`
  - **문제**: `Fig. 7` (`fig:pilot`, [`bridge_session_examples.pdf`](../../manuscript/figures/bridge_session_examples.pdf))에는 RGB와 wheel-odom 궤적만 있고 로컬 코스트맵 그림이 없다. 카트 run 02의 실제 로컬 코스트맵 그림은 **[`ESM_1.pdf`](../../analysis/evidence/ESM_1.pdf) p. 7 `Fig. S7`**이다.
  - **조치**: 인용을 `(Online Resource~1, Fig.~S7; Fig.~\ref{fig:chair-scan}; trajectory in Fig.~\ref{fig:pilot})`처럼 **`Fig. S7`로 바로잡기** *(필요 시 `20/20`은 시점 1건당 개수, `36/39`는 두 시점 합산임을 구분)*.

- [x] **2) `§4.1` [`L187`](../../manuscript/main.tex#L187) 데이터셋 그룹 표현 및 `17 of 20` 분모 복원**
  - **초안 10 문구**: `"initial timeout-controlled navigation sessions (DS-H1, DS-B1, and DS-C1; 57 formal runs), subsequent field deployments assessing obstacle passage, daylight navigation, and scan range distribution (DS-C1, DS-B2, and 20 baseline-model DS-H2 runs; 57 field recordings sharing only the 17 DS-C1 corridor runs with original indices preserved; exclusion details in Online Resource 2)"`
  - **문제 3가지**:
    1. `Table 9`([`L412`](../../manuscript/main.tex#L412))에서 `DS-C1` 후반 9회는 `Deadline = None`이므로 세 코호트 전부를 `"timeout-controlled"`로 묶으면 표와 모순됨.
    2. `DS-C1`(11/27)은 `"initial"` 그룹에도 속하므로 `"subsequent field deployments"` 안에 함께 두면 시간·그룹 구분이 어긋남.
    3. `1f9da39`에 있던 `"17 of 20 corridor attempts"`의 **`of 20`**이 빠져, Tables 2·8·9의 `17`과 본문·`Figs. 3(c), 8, 9`의 `run 19`/`run 20` 사이 근거가 비어 있음.
  - **조치**: `DS-C1`을 초기 탐색적 복도 주행(`17 of 20 corridor attempts with original run indices preserved`, 타임아웃 유무 조건 분리)이자 후속 `57-recording` 범위 분포에도 교차 포함된 세션으로 풀고, `"subsequent"` 표현을 `DS-B2`/`DS-H2`에만 한정.

- [x] **3) `§5.5` [`L448`](../../manuscript/main.tex#L448) 접촉 사례(`DS-B2` run 04) 시간 창 구분**
  - **초안 10 문구**: `"exited the \pm 31.5^\circ camera FOV 4.51 s before operator cancellation while the robot traveled +1.28 m. With background scans exceeding 10 m in 66/68 frames..."`
  - **문제**: `ESM_2.zip/bridge_failure_forensics.csv` 기준 `66/68`은 취소 직전 **`8 s` 구간**(`scans_with_gt10m_last_8s / scans_last_8s`)이고, `4.51 s` (`+1.28 m`)는 그중 FOV 이탈 이후 구간이므로 문맥상 두 창이 겹쳐 읽힘.
  - **조치**: `"With background scans exceeding 10 m in 66/68 scans over the final 8 s"`처럼 **`8 s` 기준을 명시**.

---

## 2. 부속자료·내부 문서

- [x] 초안 11의 초록은 200단어다. 1쪽에 제목·저자·초록·키워드·분야 번호·MSC가 들어간다.
- [x] 보충 그림 S9의 가로축 두 곳을 `Time from recording start (s)`로 교체하고 캡션이 렌더링되는지 점검했다. 수치 ZIP의 README에서 줄바꿈과 데이터셋 용어를 정리했다.
- [x] 팀 README와 투고 점검표의 현재 PDF, §5.4 참조 및 학습·투고 이력 설명을 갱신했다.

## 3. 최종 빌드·승인·업로드 마감 (`12/11` 투고 직전)

- [x] **1) 섹션 1 수정 반영 후 독립 클린 빌드**: `bash JINT/manuscript/build_manuscript.sh` 실행 → `19쪽` 유지([`V-lidar초안_12.pdf`](../../V-lidar%EC%B4%88%EC%95%88_12.pdf)), **1쪽 `MSC Classification` 유지**, `Overfull \hbox = 0`, 미해결 참조/인용 `0`, [`JINT_draft_source.zip`](../../manuscript/JINT_draft_source.zip) 독립 컴파일 통과 확인.
- [x] **1-b) 초안 12 교차감사 패치 반영 (12/10 오후)**:
  - `§5.3` `Table 7` 오인용 분리(`pilot 2` 11건→`Table 7`, 1프레임 지연→`Online Resource 2`), `§5.4` `DS-B2` 15+5 모델/3회 학습중복 맥락 복원 및 `unassessable` 연결, `§5.5` `interrupted runs`→`non-completed runs`(run 01 `TIMEOUT` 정합)·소제목 전환 및 마침표 통일, `§3.1` `nc=2` 검증 배경 및 `§3.2` `v=y` 명시, `§4.1` `DS-C1` 제외 3건 설명, `Table 2`·`§4.2` `range distribution` 통일, 초록 `human-verified` 통일 및 `retained`/단문 다듬기.
  - `\usepackage{xurl}` 추가 및 `references.bib` `[19]` `Roboflow Universe` 중복·`[8]` 날짜 형식 교정으로 p.19 내 단정 마감.
  - `ESM_1.pdf` `S9`(`pilot_command_odometry.pdf`) 범례 위치 우측 빈 영역으로 벡터 교정(원 bag 부재 가드: `pilot_trace_summary.csv` 미변동), 본문 내 `S3–S6, S8–S9` 개별 인용 추가.
  - `cover_letter_draft.md` `This paper adds...` 교정 및 `retained` 제거.
- [ ] **2) [`main.tex`](../../manuscript/main.tex#L487) `Author contributions` & 공저자 최종 승인 확정**:
  - **공저자 36장 GT 오버레이 육안 최종 확인(`§4.2 reviewed frame by frame by an author` 문구 검증)** 및 `"All authors contributed equally to this work."` 유지 vs 6인 저자 CRediT 역할 분담 기재 여부 확정.
  - `R3`(학습 데이터 미보존 문구), `R4`(실측 종점 및 결과 분모의 해석), `R5`(이해충돌 없음), `R6`(보관 rosbag 제공 조건), `R7`(ICCAS 2026 서지; [`cover_letter_draft.md`](cover_letter_draft.md)) 최종 확인.
- [ ] **3) 제출 패키지 생성**: 전원 승인 확인 뒤 아래 명령으로 최종 업로드 디렉터리 생성
  ```bash
  python3 JINT/planning/submission/prepare_upload.py <OUTPUT_DIR> --approved-for-submission 2026-12-11
  ```
  - 출력물 5종 확인: `Cover_letter.pdf`, `JINT_manuscript.pdf`, `JINT_draft_source.zip`, `ESM_1.pdf`, `ESM_2.zip`

---

## 4. 초안 10 당시 검증 이력

- **`V-lidar초안_10.pdf` (19쪽)**: 제목·저자 6명 ORCID·초록(200단어, `2.7×–67×` 일반체)·키워드·MSC 1쪽 안착, `Table 1–9` 및 `Fig. 1–9` 순번, 24편 참고문헌(`Ref. [8]` = ICCAS 2026 `FrBT3.1`) 일치 확인.
- **`ESM_2.zip` (64개 파일)**: 내장 5종 스크립트(`recompute_numeric_supplement.py`, `audit_filter_settings.py`, `screening_onsets.py`, `marking_range_replay.py`, `audit_projection_sensitivity.py`) 독립 재실행 `exit 0` 및 본문·표·커버레터 수치 100% 일치 확인.
- **`JINT_draft_source.zip` (15개 파일)**: `%<*authorreview>` 및 `\pending{R3..R7}` 제거, 모든 그림·서지·스타일 파일 동봉 확인.
- **`cover_letter_draft.md` & `prepare_upload.py`**: 제목·최신 수치·ICCAS-only 공개(`JICROS/IJCAS/IEEE Access` 비포함) 및 `--approved-for-submission` 파서 앵커(`pending coauthor review`, `Sincerely,`) 정상 확인.
