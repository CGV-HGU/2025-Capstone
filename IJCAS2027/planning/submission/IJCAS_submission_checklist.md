# IJCAS 투고 준비 점검표 · 2026-12-16 (`IJCAS2027/`)

- **대상 브랜치**: `paper/ijcas-2026-12` (`JINT/` 최종 `2f7a3fd` 문구 동기화 완료 + `초안_10` 가독성·폰트·배치 마감 + `초안_11` 영문 윤문 + `초안_12` IJCAS 본지 인용 2편 추가 및 `§6` 수일치 교정)
- **템플릿 버전**: IJCAS 공식 LaTeX 템플릿 (`IJCAS.cls`, `picins.sty`, `February 19, 2026` 배포판 — 기존 7월 저장소 커밋 `31344e8`에서 확보)
- **생성 산출물**:
  - 본문 PDF: [`IJCAS2027/V-lidar_IJCAS_초안_12.pdf`](../../V-lidar_IJCAS_초안_12.pdf) (**11쪽**, 2단 A4, 본문 그림 7 + 표 8 = 15개 `p. 3–8` 각 ≤ 3개 균등 분산, `Fig. 2–7` 재조립 ≥ 6.0 pt, `cm-super` 적용 `Type 3 = 0` · `unemb = 0`, 참고문헌 `[1]`–`[26]` `p. 9–10` 수납 및 `p. 10 R` 여유 확보, `p. 11` 3:3 약력·사진 전용, `Overfull \hbox = 0`, `UNDEF = 0`)
  - 편집 가능 소스 ZIP: [`IJCAS2027/manuscript/IJCAS_draft_source.zip`](../../manuscript/IJCAS_draft_source.zip) (18개 참조 파일만 선별 패키징; 미사용 그림 `archive_floor_reflection.pdf`, `class5_pilot_recovery.pdf` 제외, 주석 제외 Python 파서 적용)
  - 보충자료 1·2: [`ESM_1.pdf`](../../analysis/evidence/ESM_1.pdf) (**14쪽 (`S1–S13`, `Table S1`)**, 기존 `Fig. 6·9` → `Fig. S12·S13` 및 기존 본문 `Table 8` → `Table S1` 이관 반영, `subset_fonts()` 적용, `pdffonts stderr = 0`, `unemb = 0`) · [`ESM_2.zip`](../../analysis/evidence/ESM_2.zip) (`README.txt` 2행 저널명만 IJCAS로 동기화, 모든 CSV/NPZ/스크립트 바이트 동일)
  - 커버레터: [`cover_letter_draft.md`](cover_letter_draft.md) (**Ms. No. JCAS-D-26-00860** 연계 재투고 + `handling Editorial Board Member` 및 Reviewer 1–2 대응 6항목 + 4→6인 저자 확대·순서 변경 + `seven figures, eight tables` 및 `p. 11` 약력 전용 초과 사유 + 마크다운/이스케이프 제거 평문; `PENDING COAUTHOR APPROVAL` 문구만 승인 후 교체)

---

## 1. IJCAS 투고 규정 대조 결과

| 항목 | IJCAS 공식 기준 | 현재 반영 상태 |
| --- | --- | --- |
| 단 구성 / 용지 | 2단 A4 권장 (`IJCAS.cls` 기본) | **충족** (2단, `table*`/`figure*` 전폭 배치 적용) |
| 초록(Abstract) | 정규 논문 **300단어 이하**, 수식·참고문헌·각주 없음 | **충족** (200단어 / `~` 분리 202단어, 수식·참고문헌·각주 0건) |
| 키워드 | **4개 이상, 알파벳순**, 쉼표 구분 | **충족** (`Floor segmentation, Mobile robot, Monocular vision, Obstacle avoidance, ROS 2, Virtual scan.`) |
| 저자 소속 / ORCID / 교신 | 1쪽 저자 전원 소속 번호·ORCID·교신저자(`*`) 및 이메일 | **충족** (6인 전원 `¹`, 4+2 줄바꿈으로 저자 줄간 균등 정렬 및 ORCID 쉼표 간격 보정, 이현서 `iamhslee@handong.ac.kr` 반영, `sshwang@handong.edu`) |
| 참고문헌 스타일 | 대괄호 숫자 인용 `[1]`–`[26]`, IJCAS 스타일(vol/no/pp/year) | **충족** (`\begin{reference}` + `\doi{...}{...}` 26편; 18개월 이내 7편, IJCAS 본지 2편 `[9], [16]`) |
| Author Biography & 사진 | 마지막 페이지 약력 + 인물 사진 (`25 mm × 30 mm`) | **충족** (`\end{reference}\newpage` 및 3번 뒤 `\vspace*{\stretch{1}}\newpage`로 `p. 11` 3:3 상단 정렬 일괄 배치) |
| 정규 논문 페이지 제한 | 정규 논문 **6–10쪽 권장 (10쪽 초과 시 초과 사유/게재료 기준 대상)** | **선택 완료 (현재 11쪽 · 약력 전용 11쪽)** — 본문·그림 7개·표 8개·참고문헌 `[1]`–`[26]`까지 전부 `p. 1–10` 수납 완료(`Use of AI-Assisted Tools` `+3줄` 여유 포함), `p. 11`은 6인 약력·사진만 배치(2026년 초과 게재료 0원, 커버레터 사유 구체화 반영) |

---

## 2. 7월 투고본(`JCAS-D-26-00860`) 대비 추가·수정 및 행정 확인 항목

1. **신규 공저자 2인(Hyunmo Kang, Minseok Lee) 약력 보완**
   - 7월 IJCAS 투고본에는 기존 4인(`Hyunseo Lee`, `Gunmin Yoo`, `Hyunwoo Gu`, `Sung Soo Hwang`) 약력·사진만 있었고, 이번 원고는 6인 체제로 확장됨.
   - 6인 전원 현 소속 학부명(`School of Artificial Intelligence, Computer and Electrical Engineering`) 및 출생 정보 통일 완료(`Minseok Lee`: `Incheon, South Korea, in 2000`, `Hyunmo Kang`: `Daejeon, South Korea, in 2002`, 이메일 `hmkang012@gmail.com` 확인 완료).
2. **DECLARATIONS — `Authors' Contributions` 및 `Use of AI-Assisted Tools`**
   - `Authors' Contributions`는 IJCAS 공식 템플릿(`February 19, 2026`) 및 커버레터 6번(4→6인 확대·순서 변경 사유)에 맞춰 6인 개별 기여 역할을 반영 완료(`All student authors contributed to drafting and revising the manuscript.`).
   - `Use of AI-Assisted Tools`는 `ijcas.org` §8 기준에 맞춰 **12월 개편에 실제 사용한 구체적 AI 도구명**을 교수님·공저자 확인 후 최종 기재 필요(현재는 일반 표현 유지; `+3줄` 추가 시에도 `p. 9 R` 안착 및 `p. 10 R` ≥ 150 pt 버퍼 검증 완료).
3. **가독성·폰트·배치·분량 정리 완료 (`초안 10`)**
   - `Fig. 2–7`을 인쇄 폭 기준 `≥ 6.00 pt`, 무손실 래스터, 흑백 파선/마커 구분, TrueType 임베딩(`Type 3 = 0`)으로 재조립하고 `ESM_1.pdf` (`S1–S13` + `Table S1` 14쪽, `6.280 MB`, `subset_fonts()`, `pdffonts stderr = 0`)을 정비함.
   - `§1–§3.2` 동결 유지 상태에서 `Table 6` `§5.3` 복귀, `\medskip` 통일, 기존 본문 `Table 8` → `ESM_1 Table S1` 이관 및 `§5.3`/`§6`/`§7` 군더더기·중복 정리(핵심 방어 수치 보존), `cm-super` 적용(`Type 3 = 0`), `p. 11` 3:3 상단 정렬(`\vspace*{\stretch{1}}\newpage`)까지 반영 완료(`p. 3` `64.7%`, `p. 6–8` 도표 `2 / 3 / 3`, `p. 10 R` `> 200 pt` 여유).
4. **공저자 최종 승인 (`PENDING COAUTHOR APPROVAL`) 및 잔여 확인 항목**
   - `cover_letter_draft.md` 마지막 단락의 `[PENDING COAUTHOR APPROVAL: ...]`을 공저자·교수님 최종 승인(저자 순서·`Authors' Contributions`·단독 투고·이해충돌 없음) 후 정식 문구로 교체 필요, `Ref. [21]`(Roboflow) 일반 브라우저 공개 여부 및 `Funding` `"the Gyeongsangbuk-do"` 공식 영문 사사 표기 확인(`Ref. [8]` ICCAS 2026은 `HTTP 200` 확인 완료), 36장 GT 오버레이 저자 최종 육안 확인(`§4.2`), 및 보관 rosbag 제공 정책 최종 확정 필요.
