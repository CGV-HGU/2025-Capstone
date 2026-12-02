# 2026-12-02 · `V-lidar초안_2.pdf` 전수 검수 검증 및 `V-lidar초안_3.pdf` 교정 완료

- **기반 커밋**: `a2b83a1` (`paper/jint-2026-12`, 로컬 미커밋 상태에서 `V-lidar초안_3.pdf` 및 `ESM_2.zip` 갱신 완료)

---

## 1. `[1]` 선확인 항목 검증 결과 (모두 PDF 추출/OCR 착시, `main.tex`·렌더링 정상)

1. **`Table 2` (`tab:cohort-overview`) `\caption` 위치**: `main.tex` L187에 `\caption{...}`이 `\begin{tabular}` **위**에 있으며, 렌더링 `p. 8`에서도 표 위에 정상 출력됨.
2. **`Table 8` (`tab:bag-range-audit`) `Hall` 두 행 열 순서**: `main.tex` L356 헤더(`Frames >10 m (%) & \le 5.0 m (%) & (5,10] m (%) & >10 m (%)`) 및 `Hall (Nov. 29)` (`44.96 & 30.04 & 57.21 & 12.75`), `Hall (Nov. 30)` (`50.69 & 36.43 & 56.75 & 6.82`)와 렌더링 `p. 14` 모두 정확히 정렬됨.
3. **`Sect. 4.2` (`> 10 m -> \le 5 m transitions`)**: `main.tex` L224 및 렌더링 `p. 9` 모두 `$>10\m \to \le 5\m$`로 `\le` 포함 정상 출력.
4. **OCR 의심 4곳(`floor_class_id=0`, `7\times7\m`, `Table 1` `r_{\min}`/`v_{5\m}`/`\Delta h=-2\text{ cm}`/`+0.473`, `Table 8` `>10 m (%)`)**: `main.tex` 원문 및 렌더링(`p. 6`, `p. 14`) 모두 정상 확인 — 수정하지 않음.

---

## 2. `[2]`·`[3]` 확정 교정 및 `ESM_2.zip` 통합 내역 (`V-lidar초안_3.pdf`)

1. **`Sect. 3.3` 내 `Sect. 3.2/6` 모순 해소**: `while tilting downward trades far-field pixel density` → `while tilting downward contracts upper field-of-view headroom for tall structures`로 통일 (`p. 7`).
2. **약어·표기 통일**:
   - `Sect. 2` 첫 등장 시 `monocular depth estimation (MDE)` 정의 (`main.tex` L104).
   - `Sect. 6` `< 2.2 m` → `< 2.18 m` 통일 (`p. 18`).
   - `Table 2` `Signals recorded` 열 8개 행 전체를 `/scan`, `/odom` 슬래시 표기로 통일 (`p. 8`).
3. **`Sect. 5.2` 초안성 문구 제거**: `remain pending flat-floor target trials.` → `remain outside the archived dataset and require dedicated flat-floor target trials.`
4. **플로트·레이아웃 정리 (`p. 16–21`)**:
   - `\usepackage{placeins}` + `Fig. 7–9` 너비 `0.84\linewidth` + `\section{Discussion}` 직전 `\FloatBarrier` 추가로 `Fig. 7–8`(`p. 16`), `Fig. 9` + `5.4` 마지막 문단 + `6 Discussion` 시작부(`p. 17`)가 끊김 없이 분리됨.
   - `p. 21`이 `Author contributions` 단독 1줄이 아니라 참고문헌 `[19]` + `Statements and Declarations` 전체(18줄)로 균형 있게 마감됨.
5. **§2.4 활성 목표 + `0.1–5.0 m` 마킹 대역 감사 편입 (`Sect. 4.2`, `5.3`, `6`, `Supplementary`, `ESM_2.zip`)**:
   - `c_bridge_14` (`171`프레임) 및 `class5_20` (`1,240`프레임) 전체 활성 목표(초기 1 s 제외): `0.1–10.0 m` 미확정 `53` / `13`건 전원 `>= 6.53 m` (`65/66` `9.574–9.999 m`, `<= 5.0 m` `0`건).
   - `0.1–5.0 m` 마킹 대역 단독(`786` / `745`건): `track_withheld = 0`, `>= 3`-프레임 `0`건; `102`(`92` 1f, `10` 2f) 및 `24`(`21` 1f, `3` 2f)건 모두 기존 원거리 트랙 EMA 관성(`5.000–8.781 m`), `2`-프레임 `13`건(`4.021–4.989 m` vs 필터 `5.000–5.623 m`) RGB 대조 결과 바닥 반사광 `6`, 벽·사물함·문틀 경계 `5`, 바퀴 달린 파란 쓰레기통(`wheeled blue bin`) 하단 `2`(`4.40/4.63 m` vs `5.25/5.04 m`).
   - `ESM_2.zip` (`59`개 항목, draft/PNG 혼입 `0`): `active_goal_withheld_episodes.csv`, `active_goal_marking_band_missed.csv` 편입 및 `recompute_numeric_supplement.py` 실행 시 11종 `recomputed_*.csv`(`recomputed_active_goal_filter_audit.csv` 포함) 재현 검증 완료.

---

## 3. 빌드 검증 요약

- `V-lidar초안_3.pdf`: **21쪽**, `Hangul=0`, `Pending:=False`, `/home/=False`, `??=False`, `Overfull \hbox=0` (`V-lidar초안_2.pdf`는 `이전버전/논문수정내역/` 아카이브 이동).
- `JINT_author_review.pdf`: **22쪽** (`\pending{R3..R7}` 유지).
- `JINT_draft_source.zip`: **18개 파일**, 클린 컴파일 통과.
