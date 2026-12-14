# IJCAS `초안_9` 전수 감사 결과 및 `초안_10` 2단계 게이트 실행 계획 (`2026-12-14`)

- **대상 브랜치**: `paper/ijcas-2026-12` (기준 커밋: `3571f38`)
- **원본 보존**: `paper/jint-2026-12` (`2f7a3fd`) 및 기존 Drive 배포본(`초안_9`)은 무수정 유지
- **Google Drive 공유 상태**:
  - 루트 폴더 [`IJCAS_V-LiDAR`](https://drive.google.com/drive/folders/1z08bXMPpPZXdY0C7ltshhGCF4H9_YDAc): `V-lidar_IJCAS_초안_9.pdf`, `main.tex`, `ESM_1.pdf`, `ESM_2.zip`, `IJCAS_draft_source.zip`, `cover_letter_draft.md`, `IJCAS_submission_checklist.md` (커밋 `3571f38`과 바이트 단위 일치)
  - 감사 데이터 하위 폴더 [`audit_v10`](https://drive.google.com/drive/folders/1hTXPjs_tA3F72AmJign4EkltKIKdNmKz): 통합 감사 보고서 2종, `check5`/`check2-3` 전수 결과, `pdffonts`/`pdfinfo` 전수 덤프, `sim_phase12.diff`/`.log`, `IJCAS.cls`, `picins.sty`, `lectern_range_rows.tex`, `build_manuscript.sh`, `zip_manifest.txt`, `layout_budget.txt`, `bio_photos_info.txt`, `Fig. 1–7` & `ESM_1` 생성 스크립트 등 33개 파일 업로드 완료

---

## 1. `V-lidar_IJCAS_초안_9.pdf` (`3571f38`) 정밀 전수 감사 요약

### 1.1 수치·수식·참고문헌 정합성 (통과)
- `recompute_numeric_supplement.py`, `Table 1–9`, `Eq. (1)–(4)`, `DS-*` 전 코호트 수치, `distance_lut_2d.npy` 모두 `main.tex`와 100% 일치.
- `Overfull \hbox = 0`, 미정의 참조/인용 `0`, 참고문헌 `[1]`–`[24]` 등장 순서 일치, `ESM_1.pdf` `S1–S13` 참조 1:1 일치.
- `pdfinfo` 메타데이터 상 로컬 경로·계정명 누수 `0건`.

### 1.2 새로 포착된 가독성·프리플라이트 결함
1. **그림 내부 폰트 `< 6.5 pt` (`Fig. 2–7` 전원 미달):**
   - `Fig. 1` (`pipeline.pdf`): `6.82–9.13 pt` 통과 (단, 코스트맵 내 `1 m` 스케일바만 `4.90 pt` 외곽선 path).
   - `Fig. 2` (`scan_visibility.pdf`): `4.26–5.48 pt` (`"35°"` 우상단 테두리·점선 충돌).
   - `Fig. 3` (`site_views_archive.pdf`): `4.99–6.24 pt`.
   - `Fig. 4` (`box_approach.pdf`): `4.71–5.00 pt`.
   - `Fig. 5` (`filter_examples.pdf`): `4.98–5.73 pt`.
   - `Fig. 6` (`bridge_session_examples.pdf`): `4.38–5.06 pt` (타임스탬프 배지 `4.38–4.41 pt`) + **흑백 인쇄 취약성**(두 궤적 모두 실선·중공 마커·유사 명도).
   - `Fig. 7` (`class5_chair_scan.pdf`): `3.45–4.44 pt` (`JCAS-D-26-00860` 리뷰어 2 Minor #1 지적 직결).
2. **내장 래스터 해상도 & 무손실 재조립 가능성 (전원 통과):**
   - `Fig. 1, 3, 4, 6, 7` 내장 래스터는 텍스트·화살표가 구워지지 않은 순수 이미지이며, 모든 라벨·축·인셋은 순수 PDF 벡터 객체.
   - 인쇄 배치 폭 기준 유효 DPI: `Fig. 1` `333.9–1509.1 DPI`, `Fig. 3` `476.3 DPI`, `Fig. 4` `441.7 DPI`, `Fig. 6` `540.0 DPI`, `Fig. 7` `608.1 DPI` — **전원 `300 DPI` 초과**이므로 로컬 무손실 재조립 가능.
3. **`pdffonts` 폰트 임베딩 & `/Type3` (`초안_9.pdf`, `ESM_1.pdf`):**
   - `초안_9.pdf`:
     - 미임베딩 `Helvetica` 1종 (`p. 5`, `Fig. 3` `"(a) Daylight hall"`).
     - Matplotlib `Type 3` 5종 (`Fig. 2, 3, 4, 6, 7`; `Fig. 1, 5`는 `Type0` 통과) → `pdf.fonttype = 42` 필수.
     - LaTeX PK 비트맵 `Type 3` 4종 (`F158, F153, F166, F179`) → `IJCAS.cls` L41 `[T1]{fontenc}` + L71 `\def\rmdefault{ptm}` 환경에서 MiKTeX `cm-super` 부재로 `\ttdefault`/`\sfdefault`가 PK 비트맵으로 출력됨(`cm-super` 설치로 `IJCAS.cls` 무수정 해소 가능).
   - `ESM_1.pdf`: 미임베딩 `Helvetica`/`Helvetica-Bold` (`p. 1, 3, 8–13`), `Type 3` 6종 (`p. 1–10, 12`), `S7` 폭만 `370.8 pt` (`S1–S6: 511.2 pt`, `S8–S13: 510.0 pt`), `S12` `y >= 120` 줄바꿈 불균일.
4. **표 배치·줄바꿈·문장·약어 (`main.tex`):**
   - `Table 6` 역배치(`p. 7` 인용 → `p. 6` 배치) 및 `p. 7` 좌단 `files.` 1단어 고아줄.
   - `Table 1–9` 실측 폰트(`8.97 pt` / `6.97 pt`)는 정상(`4.98 / 5.98 pt`는 첨자·각도 기호).
   - `§1–§3.2` 줄바꿈 민감성: `Table 1` 선언(`L126`)이 `p. 3` 상단 경계에 걸려 있어 `§1–§3.1`이 `1–2줄`만 줄어도 `Table 1`이 `p. 3`으로 올라오는 도미노(`p. 3` 비본문 `68.8%`) 발생.
   - `sim_phase12` 검증: `Table 6` 복귀 + `\medskip` + `Limitations` 일부 축소만으로는 `p. 10 L`에서 `29.9 pt`만 확보돼 `Ref. [11]`(7줄, `[1]` 4줄=`41.8 pt` 기준 약 `70 pt` 추정)이 좌단으로 못 넘어가며 `p. 10 R` 여유가 `4.37 pt`에 묶임. `sim_phase12.diff`에서 `§6` 규칙 (1) 중복 문장(`LaserScan` + `2.7–67×`)이 실제 미삭제 상태였음이 원문 대조로 확인됨.
   - 미정의 약어 중 `DWB`(`§1`), `DWA`(`§2`), `FP16`(`§3.1`), `FOV`(`§3.2`)는 동결 구간에 위치하므로, **`IQR`(`§5.1`), `CDFs`(`§5.2`), `E2E`(`Table 5`→`§5.2`)만 보완** 대상으로 확정.
   - `p. 11` 약력: 좌 4 : 우 2 (`L=695.0 pt`, `R=372.5 pt`), 사진 6장 모두 `keepaspectratio`로 비율 왜곡 없음(뒤 3명 PNG만 `226.9–237.9 DPI`).

---

## 2. `초안_10` 2단계 게이트 실행 계획

### 게이트 1 — `Fig. 2–7` & `ESM_1.pdf` 단독 재조립 (현재 백그라운드 진행 중, `main.tex` 무수정)
1. `Fig. 1` 무수정 유지.
2. `Fig. 2–7`을 `pdf.fonttype = 42` (`Type 3 = 0`, 미임베딩 `= 0`), 세로 높이 변화 `≤ 0 pt`, 최소 폰트 `≥ 6.0–6.5 pt`로 재빌드/재래핑:
   - `Fig. 2`: `"35°"` 안쪽 이동, `"Near-field gap"` 지시선 정리.
   - `Fig. 3, 4, 6, 7`: 내장 무손실 래스터 + 원본 `JINT/analysis/*.py` 좌표/축 범위 100% 유지 및 좌표 오차 `0` 검증 (`Fig. 3(a)` `Helvetica` 제거, `Fig. 6` 한쪽 궤적 `--` 파선+구분 마커로 흑백 구분, `Fig. 7` `(b)/(d)` y축 공유·여백 압축).
3. `ESM_1.pdf` (**절대 래스터화 금지**):
   - `S7` 폭 `510.0 pt` 통일, 커버/제목/캡션 스타일 및 `S12` `y >= 120` 한 줄 정렬, 미임베딩 `Helvetica`/`Helvetica-Bold` 제거.
   - `p. 1–10, 12` 내부 `Type 3`는 벡터 무손실 재빌드 가능한 페이지만 처리하고, 원본 bag 부재로 불가한 페이지는 래스터화 없이 목록만 보고.
4. 산출물(`Fig. 2–7` 전후 비교 PNG + `Fig. 6` 흑백 PNG + 높이/폰트/좌표 검증표 + `pdffonts`) 육안 승인 후 게이트 2 진입.

### 게이트 2 — `main.tex` 조판·문장 통합 및 검증 빌드 (임시 워크트리 전용)
1. **동결 유지**: `§1–§3.2` (순 줄 수 `< 0` 금지로 `Table 1` `p. 4` 고정), `IJCAS.cls`, `Table 3·4·6–9` 구조, 약력 사진 해상도.
2. **본문 반영**:
   - `Table 6` `§5.3` 복귀 + `\medskip` 통일.
   - `§6` 규칙 (1) 중복(`LaserScan / 2.7–67×`) 실제 삭제 + `L436/L440` 초장문 분리, (`p. 10` 버퍼 유지 조건 하에) `§4.1/5.1/5.3` 장문 분리·`§4–§7` 단위 통일·`IQR/CDFs/E2E` 보완.
   - `p. 11` 3번 약력 뒤 2단 `\newpage`(좌 3 : 우 3 균형 검증), `cover_letter_draft.md` L13 꼬리 문구 제거, `cm-super` 적용 본문 Type 3 해소 테스트.
3. **통과 기준**: `11쪽` 유지, `Overfull \hbox = 0`, `UNDEF = 0`, 역배치 `0건`, `p. 3` 비본문 `≤ 65%`, `p. 6–8` 각 `≤ 60%`, **`p. 10 R` 하단 여유 `≥ 25 pt`** (부족 시 `Table 8 → ESM_1` 조건부 분기 + `Supplementary Information`·커버레터 표 수 동기화), `pdffonts` Type 3 / 미임베딩 `0건`.

---

## 3. 최종 투고 전 남은 행정·외부 확인 항목
- `DECLARATIONS > Use of AI-Assisted Tools` (`main.tex` L463–464): 실제 사용한 구체적 AI 도구명·역할 확정
- `cover_letter_draft.md` L17: 공저자 6인 전원 승인 후 `[PENDING COAUTHOR APPROVAL: ...]` 정식 문구 교체
- `Funding` (`main.tex` L458): `"and the Gyeongsangbuk-do"` 공식 영문 사사 표기 확인
- 외부 확인: `Ref. [19]`(Roboflow) 비로그인 브라우저 접속 및 `JCAS-D-26-00860` 기한 경과 후 Editorial Manager 투고 경로 확인
