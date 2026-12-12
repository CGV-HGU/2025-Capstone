# IJCAS 투고본(초안 6) 최종 수정 제안서 · 2026-12-12

- **기준 브랜치 / 커밋**: `paper/ijcas-2026-12` @ `10620cb` ([`V-lidar_IJCAS_초안_6.pdf`](../../V-lidar_IJCAS_초안_6.pdf), 11쪽, 2단 A4, `Overfull \hbox = 0`, `UNDEF = 0`)
- **대조 기준**: JINT 최종본 `paper/jint-2026-12` @ `2f7a3fd`, [`IJCAS_submission_checklist.md`](IJCAS_submission_checklist.md), [`cover_letter_draft.md`](cover_letter_draft.md), `ESM_1.pdf`, `ESM_2.zip`
- **작성 목적**: 초안 6에서 11쪽 레이아웃 정리(float-dump 제거)까지 완료된 상태에서, **남아 있는 사실·참조 불일치 3건(P0)**과 **그림·표 가독성(P1)**, **제출 직전 행정 마감(P2)**을 한 번에 정리하기 위한 실행 제안본.

---

## 1. 어투·논지 및 비수정 확인 항목

### 1) 어투 진단: **현행 유지 (추가 문체 개편 불필요)**
- 초안 6의 [`main.tex`](../../manuscript/main.tex)는 보고서투(명사구 나열, `audit`/`cohort` 혼용, 과장 단정)가 걷혀 제어·시스템 저널(IJCAS)에 맞는 **절제된 학술 문체**로 잘 통일돼 있습니다.
- `§1`의 연구 질문·3대 기여, `§4.1`의 57+57 분모 분리, `§5.4`의 통과(`17/20`) vs Nav2 완료(`15/20`) 분리, `§5.5`의 비전 이탈 vs 휠 오도메트리 스톨 분리, `§6–7`의 트레이드오프·한계 서술 모두 수정 없이 투고 가능한 수준입니다.

### 2) 수정 불필요로 확정된 항목 (오인 주의)
- **`20 retained bridge runs` 및 `§7` 결론 마지막 문장**: JINT 최종 `2f7a3fd`와 `10620cb` IJCAS가 이미 완전히 동일합니다(`In the observed replay, screening before smoothing shortened the delay caused by an out-of-range return.`). 구버전과의 비교에서 생긴 오인 항목이므로 **현행 유지**합니다.
- **표 텍스트 추출 시 단어 붙음 현상**: `Table 3`, `Table 7`, `Table 9`에서 일부 열 간격 축소로 PDF 텍스트 복사 시 공백이 좁게 잡히지만, 렌더링 PDF 상 열 구분은 정상입니다.

---

## 2. [P0] 사실 오류·모순 해소 (필수 수정 3건)

### P0-1. `Table 2` 캡션 괄호 위치 복원 ([`main.tex`](../../manuscript/main.tex#L163))
- **문제**: 현재 문장은 괄호가 맨 끝에 붙어 있어 `ESM_2.zip`에 포함되지 않은 `DS-H2` 미세조정 추가 1회(`sunlight-tuned run 21`, `ESM_2.zip/README.txt`상 제외 명시)까지 `Online Resource 2`에 보관된 것처럼 읽힙니다.
- **Before (L163)**:
  ```latex
  Excluded from the 57-run range distribution are two driving-start \texttt{DS-H3} logs and one supplementary fine-tuned \texttt{DS-H2} run (archived in Online Resource~2).
  ```
- **After (제안)**:
  ```latex
  Excluded from the 57-run range distribution are two driving-start \texttt{DS-H3} logs (archived in Online Resource~2) and one supplementary fine-tuned \texttt{DS-H2} run.
  ```

### P0-2. `§5.3` 1프레임 지연 출처 복원 ([`main.tex`](../../manuscript/main.tex#L326))
- **문제**: JINT `2f7a3fd`에 있던 `(Online Resource~2)`가 빠져, 본문 `Table 7`에 나오지 않는 1프레임 지연 수치의 근거 위치가 누락되었습니다.
- **Before (L326)**:
  ```latex
  Screening also recovered 11 multi-frame episodes beyond $5\m$ in pilot~2 (Table~\ref{tab:screen-duration}), although it delayed the first valid output by one frame in other episodes.
  ```
- **After (제안)**:
  ```latex
  Screening also recovered 11 multi-frame episodes beyond $5\m$ in pilot~2 (Table~\ref{tab:screen-duration}), although it delayed the first valid output by one frame in other episodes (Online Resource~2).
  ```

### P0-3. `Authors' Contributions` ↔ 커버레터 6번 일치화 ([`main.tex`](../../manuscript/main.tex#L463-L464))
- **문제**: [`cover_letter_draft.md`](cover_letter_draft.md) 6번에는 `Hyunmo Kang`과 `Minseok Lee`가 확장 온보드 벤치마킹·현장 취득·코스트맵/리플레이 포렌식에 기여해 4→6인 체제로 확장됐다고 서술했으나, 본문 `DECLARATIONS > Authors' Contributions`는 전원 동등 기여(`contributed equally to this work.`) 한 줄로만 남아 있습니다. IJCAS 공식 템플릿(`February 19, 2026`)도 저자별 기여의 개별 명시를 안내합니다.
- **수정 제안 (CRediT 기반 초안 — 집필 주체 및 공저자 실제 기여 확인 후 확정)**:
  ```latex
  \subsection*{Authors' Contributions}
  Hyunwoo Gu, Gunmin Yoo, and Hyunseo Lee conceptualized the initial virtual-scan pipeline, implemented the core ROS~2 system, and conducted the baseline navigation trials. Hyunmo Kang and Minseok Lee led the expanded onboard CPU/MDE benchmarking, field data acquisition, paired temporal-filter replay, and forensic costmap analyses, and [실제 집필자 확인 필요: e.g., drafted and revised the manuscript / all student authors contributed to drafting the manuscript]. Sung Soo Hwang supervised the study, guided the experimental methodology, and critically reviewed the manuscript. All authors reviewed and approved the final version.
  ```
  *(참고: 원고 초안 집필·수정 주체(`Writing`)를 팀 합의에 맞게 대괄호 자리에 확정한 뒤 [`cover_letter_draft.md`](cover_letter_draft.md) 6번(`L11`) 표현도 동일하게 맞춥니다.)*

---

## 3. [P1] 시각 가독성 및 레이아웃 점검 (11쪽 유지 기준)

### P1-1. `Fig. 1` 폭 확대 시험 ([`main.tex`](../../manuscript/main.tex#L97))
- **현황**: `p. 3` 상단 전폭(`figure*`)에 `width=0.60\textwidth`로 들어가 좌우 약 40% 여백이 비어 있습니다. *(7월 13일 IJCAS 판정 메일 `JCAS-D-26-00860`의 리뷰어 1·2 Fig. 1 및 Nav2 스크린샷 가독성 지적 대응)*
- **제안**: `width=0.76\textwidth`–`0.80\textwidth`로 확대해 다이어그램·코스트맵 텍스트 가독성을 개선합니다.
- **주의**: 높이가 함께 증가하므로 `bash IJCAS2027/manuscript/build_manuscript.sh` 재빌드 시 `p. 3`의 `Table 1`·`Fig. 2`가 다음 쪽으로 밀려 전체 쪽수가 12쪽으로 늘지 않는지 반드시 확인합니다.

### P1-2. `Fig. 7`·`Fig. 8` 및 `Table 9` 100% 배율 육안 확인 ([`main.tex`](../../manuscript/main.tex#L382), [L402](../../manuscript/main.tex#L402), [L409](../../manuscript/main.tex#L409))
- `Fig. 7`(`L402`, `width=0.95\columnwidth`)은 1단에 6장 RGB + 궤적 플롯이 들어가 사진 폭이 작고, `Fig. 8`(`L409`, `width=0.95\columnwidth`)도 1단 안에 줌인 인셋과 Nav2 로컬 코스트맵·경로가 함께 들어가며, `Table 9`(`L382`)는 `\tabcolsep=1.6pt`로 열 간격이 촘촘합니다.
- `V-lidar_IJCAS_초안_6.pdf` p. 8의 `Table 9`·`Fig. 7`·`Fig. 8`을 100% 배율로 확인한 뒤, **11쪽(+1쪽 초과 수준)을 깨뜨리지 않고 `Overfull \hbox = 0`을 유지하는 범위**에서만 미세 조정(`Table 9` `\tabcolsep=1.8pt` 등 시험 시 `main.log`의 `Overfull \hbox` 발생 여부 필수 점검)하고, 12쪽으로 늘어나는 변경은 지양합니다.

---

## 4. [P2] 제출 직전 행정·부속자료 마감

1. **투고 트랙 단독 확정 (`cover_letter_draft.md` L13·L15 확인)**
   - 커버레터에 `...prepared exclusively for IJCAS.`(`L13`)가 들어가 있으므로, **JINT와 동시 투고가 아닌 IJCAS 단독 투고 확정** 전제로만 제출합니다.
2. **커버레터 제출용 포맷 변환 & `pending coauthor review` 정리 (`cover_letter_draft.md`)**
   - `IJCAS2027/`에는 JINT의 `prepare_upload.py`와 같은 자동 PDF 변환 스크립트가 없으므로, 포털 텍스트 입력 또는 별도 PDF 제출 시 마크다운 기호(`*`, `**`, `\`)를 제거합니다.
   - 마지막 문단(`L15`)의 `pending coauthor review`를 공저자 최종 승인 확인 후 정식 선언 문구(단독 투고·이해충돌 없음·전원 승인)로 교체합니다.
3. **보충자료(`ESM_1.pdf`, `ESM_2.zip`) 완료 확정 & 본문 제출 월 확인**
   - `ESM_1.pdf` 1쪽 상단 파란 헤더(`International Journal of Control, Automation, and Systems | Online Resource 1`)가 PDF 렌더링상으로도 정상 출력됨을 확인했고(PDF 메타데이터 `Subject` 및 `ESM_2.zip/README.txt` 2행과 일치), 따라서 **보충자료 2건(`ESM_1.pdf`, `ESM_2.zip`)은 추가 수정 없이 현행 유지**로 마감합니다. *(기존 텍스트 추출 순서를 오인했던 헤더 누락 메모 정정)*
   - [`main.tex`](../../manuscript/main.tex#L53)의 `Manuscript submitted December 2026.` 실제 제출 월 확인.
4. **공저자·교수님 최종 확정 4건 (`IJCAS_submission_checklist.md` 연계)**
   - **분량 승인**: 권장 6–10쪽 대비 현재 **11쪽(+1쪽)** 그대로 투고 및 필요 시 초과 사유 제출 여부 확정.
   - **`R4` 확인**: 36장 바닥 분할 GT 오버레이 공저자 육안 최종 확인(`§4.2 reviewed frame by frame by an author` 검증).
   - **`R3`·`R6`·`R7` 확인**: 원 학습셋 미보존 서술(`L102`), 보관 rosbag 제공 범위(`L470`), `Ref. [8]` ICCAS 2026 서지/링크(`L491`) 최종 확인.

---

## 5. 적용 및 재빌드 순서 (NUC / LaTeX 환경)

1. `paper/ijcas-2026-12` 브랜치에서 `P0-1`, `P0-2`, `P0-3`(집필 주체 확정본 반영 및 `cover_letter_draft.md` 6번 동기화), `P1-1`(`Fig. 1` 폭 확대), `P1-2`(`Table 9` `\tabcolsep` 미세 조정 시 `Overfull \hbox` 확인) 순으로 [`IJCAS2027/manuscript/main.tex`](../../manuscript/main.tex) 반영.
2. 클린 재빌드 및 검증 실행:
   ```bash
   cd IJCAS2027/manuscript
   bash build_manuscript.sh
   ```
   - `V-lidar_IJCAS_초안_7.pdf` **11쪽 유지**, `Overfull \hbox = 0`, 미해결 인용/참조 `0`, [`IJCAS_draft_source.zip`](../../manuscript/IJCAS_draft_source.zip) 독립 컴파일 통과 확인.
3. p. 3(`Fig. 1`), p. 8(`Table 9`·`Fig. 7`·`Fig. 8`), p. 9(`Authors' Contributions`), p. 11(약력) PNG/육안 확인 후 [`IJCAS_submission_checklist.md`](IJCAS_submission_checklist.md) 및 제출용 커버레터 마감.
