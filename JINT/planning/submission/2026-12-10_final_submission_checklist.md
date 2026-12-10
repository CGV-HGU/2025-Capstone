# JINT 최종본(12/11 투고) 마감 체크리스트 · 2026-12-10

- **기준 커밋 / 판본**: `paper/jint-2026-12` @ `46352ff` ([`V-lidar초안_10.pdf`](../../V-lidar%EC%B4%88%EC%95%88_10.pdf) 19쪽, [`main.tex`](../../manuscript/main.tex) 486행)
- **목적**: `46352ff` 전수 검증 결과 큰 수치·참고문헌·조판 결함은 없었으나, 최종 투고본 생성 전에 바로잡으면 완벽해지는 **본문 모순·누락 3건**, **부속자료·참고문서 잔여 정리 2건**, **최종 패키징 절차**를 한눈에 확인하기 위한 체크리스트.

---

## 1. 필수 확인·수정 (본문 모순 및 누락 3건 — `main.tex`)

- [ ] **1) `§5.4` [`L418`](../../manuscript/main.tex#L418) 잘못된 그림 인용 교정 (`Fig. 7` ↔ `Fig. S7`)**
  - **현황**: `"Local costmap traces confirm direct obstacle coupling (Figs.~\ref{fig:pilot} and~\ref{fig:chair-scan}): within 0.25 m of projected scan points, 20/20 cart cells in bridge run 02 (DS-B1) and 36/39 chair cells in corridor run 20 (DS-C1)..."`
  - **문제**: `Fig. 7` (`fig:pilot`, [`bridge_session_examples.pdf`](../../manuscript/figures/bridge_session_examples.pdf))에는 RGB와 wheel-odom 궤적만 있고 로컬 코스트맵 그림이 없다. 카트 run 02의 실제 로컬 코스트맵 그림은 **[`ESM_1.pdf`](../../analysis/evidence/ESM_1.pdf) p. 7 `Fig. S7`**이다.
  - **조치**: 인용을 `(Online Resource~1, Fig.~S7; Fig.~\ref{fig:chair-scan}; trajectory in Fig.~\ref{fig:pilot})`처럼 **`Fig. S7`로 바로잡기** *(필요 시 `20/20`은 시점 1건당 개수, `36/39`는 두 시점 합산임을 구분)*.

- [ ] **2) `§4.1` [`L186`](../../manuscript/main.tex#L186) 데이터셋 그룹 표현 및 `17 of 20` 분모 복원**
  - **현황**: `"initial timeout-controlled navigation sessions (DS-H1, DS-B1, and DS-C1; 57 formal runs), subsequent field deployments assessing obstacle passage, daylight navigation, and scan range distribution (DS-C1, DS-B2, and 20 baseline-model DS-H2 runs; 57 field recordings sharing only the 17 DS-C1 corridor runs with original indices preserved; exclusion details in Online Resource 2)"`
  - **문제 3가지**:
    1. `Table 9`([`L413`](../../manuscript/main.tex#L413))에서 `DS-C1` 후반 9회는 `Deadline = None`이므로 세 코호트 전부를 `"timeout-controlled"`로 묶으면 표와 모순됨.
    2. `DS-C1`(11/27)은 `"initial"` 그룹에도 속하므로 `"subsequent field deployments"` 안에 함께 두면 시간·그룹 구분이 어긋남.
    3. `1f9da39`에 있던 `"17 of 20 corridor attempts"`의 **`of 20`**이 빠져, Tables 2·8·9의 `17`과 본문·`Figs. 3(c), 8, 9`의 `run 19`/`run 20` 사이 근거가 비어 있음.
  - **조치**: `DS-C1`을 초기 탐색적 복도 주행(`17 of 20 corridor attempts with original run indices preserved`, 타임아웃 유무 조건 분리)이자 후속 `57-recording` 범위 분포에도 교차 포함된 세션으로 풀고, `"subsequent"` 표현을 `DS-B2`/`DS-H2`에만 한정.

- [ ] **3) `§5.5` [`L445`](../../manuscript/main.tex#L445) 접촉 사례(`DS-B2` run 04) 시간 창 구분**
  - **현황**: `"exited the \pm 31.5^\circ camera FOV 4.51 s before operator cancellation while the robot traveled +1.28 m. With background scans exceeding 10 m in 66/68 frames..."`
  - **문제**: `ESM_2.zip/bridge_failure_forensics.csv` 기준 `66/68`은 취소 직전 **`8 s` 구간**(`scans_with_gt10m_last_8s / scans_last_8s`)이고, `4.51 s` (`+1.28 m`)는 그중 FOV 이탈 이후 구간이므로 문맥상 두 창이 겹쳐 읽힘.
  - **조치**: `"With background scans exceeding 10 m in 66/68 scans over the final 8 s"`처럼 **`8 s` 기준을 명시**.

---

## 2. 선택 정비 (부속자료·팀 문서 정합성)

- [ ] **초록 [`L48`](../../manuscript/main.tex#L48) 길이 유지 점검**: 현재 `200단어`로 `MSC Classification: 68T40, 68T45`까지 1쪽(`y=602.2–610.2`)에 딱 들어 있으므로, 단어 수가 늘어나 `MSC`가 2쪽으로 넘어가지 않도록 주의. *(필요 시 `Table 5`와 `cover_letter_draft.md` L5의 4-thread `7.86 ms`를 본문과 대조)*
- [ ] **[`ESM_1.pdf`](../../analysis/evidence/ESM_1.pdf) p. 9 (`Fig. S9`) & [`ESM_2.zip`](../../analysis/evidence/ESM_2.zip) `README.txt` 소소한 잔여 표기**:
  - [`analyze_navigation_bags.py` L112](../../analysis/analyze_navigation_bags.py#L112): x축 `"Time from bag start (s)"` → `"Time from recording start (s)"` (재렌더링 시).
  - [`build_numeric_supplement.py` L457](../../analysis/build_numeric_supplement.py#L457): `no evaluable\nstop.` 줄바꿈 제거, `L425`/`L495–508` 잔여 `cohort(s)` 표현 정리.
- [ ] **팀 참고 문서 2종 링크·표 번호 최신화 (투고 업로드에는 미포함)**:
  - [`JINT/README.md`](../../README.md): 삭제된 `Table 10` 언급(`L27, L41`) 및 `V-lidar초안_9.pdf` 링크(`L43`)를 `V-lidar초안_10.pdf` · Tables 1–9 기준으로 정리.
  - [`JINT_draft_checklist.md`](JINT_draft_checklist.md): 깨진 `../../JINT_first_draft.pdf` 링크(`L5`), `약 204단어` → `200단어`(`L16, L24`), 구 섹션 제목(`L32–33`) 정리.

---

## 3. 최종 빌드·승인·업로드 마감 (`12/11` 투고 직전)

- [ ] **1) 섹션 1 수정 반영 후 NUC 클린 빌드**: `bash JINT/manuscript/build_manuscript.sh` 실행 → `19쪽` 이내, **1쪽 `MSC Classification` 유지**, `Overfull \hbox = 0`, 미해결 참조/인용 `0`, [`JINT_draft_source.zip`](../../manuscript/JINT_draft_source.zip) 독립 컴파일 통과 확인.
- [ ] **2) [`main.tex` L482](../../manuscript/main.tex#L482) `Author contributions` & 공저자 최종 승인 확정**:
  - `"All authors contributed equally to this work."` 유지 vs 6인 저자 CRediT 역할 분담 기재 여부 확정.
  - `R3`(학습 데이터 미보존 문구), `R5`(이해충돌 없음), `R6`(보관 rosbag 제공 조건), `R7`(ICCAS 2026 서지; [`cover_letter_draft.md`](cover_letter_draft.md) L9) 최종 확인.
- [ ] **3) 제출 패키지 생성**: 전원 승인 확인 뒤 아래 명령으로 최종 업로드 디렉터리 생성
  ```bash
  python3 JINT/planning/submission/prepare_upload.py <OUTPUT_DIR> --approved-for-submission 2026-12-11
  ```
  - 출력물 5종 확인: `Cover_letter.pdf`, `JINT_manuscript.pdf`, `JINT_draft_source.zip`, `ESM_1.pdf`, `ESM_2.zip`

---

## 4. `46352ff`에서 이미 검증 완료된 항목 (추가 확인 불필요)

- **`V-lidar초안_10.pdf` (19쪽)**: 제목·저자 6명 ORCID·초록(200단어, `2.7×–67×` 일반체)·키워드·MSC 1쪽 안착, `Table 1–9` 및 `Fig. 1–9` 순번, 24편 참고문헌(`Ref. [8]` = ICCAS 2026 `FrBT3.1`) 일치 확인.
- **`ESM_2.zip` (64개 파일)**: 내장 5종 스크립트(`recompute_numeric_supplement.py`, `audit_filter_settings.py`, `screening_onsets.py`, `marking_range_replay.py`, `audit_projection_sensitivity.py`) 독립 재실행 `exit 0` 및 본문·표·커버레터 수치 100% 일치 확인.
- **`JINT_draft_source.zip` (15개 파일)**: `%<*authorreview>` 및 `\pending{R3..R7}` 제거, 모든 그림·서지·스타일 파일 동봉 확인.
- **`cover_letter_draft.md` & `prepare_upload.py`**: 제목·최신 수치·ICCAS-only 공개(`JICROS/IJCAS/IEEE Access` 비포함) 및 `--approved-for-submission` 파서 앵커(`pending coauthor review`, `Sincerely,`) 정상 확인.
