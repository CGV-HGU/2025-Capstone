# IJCAS 투고 준비 점검표 · 2026-12-11 (`IJCAS2027/`)

- **대상 브랜치**: `paper/ijcas-2026-12` (`JINT/` 원본 `1beb5e5` 무수정 보존)
- **템플릿 버전**: IJCAS 공식 LaTeX 템플릿 (`IJCAS.cls`, `picins.sty`, `February 19, 2026` 배포판 — 기존 7월 저장소 커밋 `31344e8`에서 확보)
- **생성 산출물**:
  - 본문 PDF: [`IJCAS2027/V-lidar_IJCAS_초안_1.pdf`](../../V-lidar_IJCAS_초안_1.pdf) (**13쪽**, 2단 A4, `Overfull \hbox = 0`, `UNDEF = 0`)
  - 편집 가능 소스 ZIP: [`IJCAS2027/manuscript/IJCAS_draft_source.zip`](../../manuscript/IJCAS_draft_source.zip)
  - 보충자료 1·2: [`ESM_1.pdf`](../../analysis/evidence/ESM_1.pdf) (11쪽, IJCAS 표지·Subject 메타데이터 동기화) · [`ESM_2.zip`](../../analysis/evidence/ESM_2.zip) (`README.txt` 2행 저널명만 IJCAS로 동기화, 모든 CSV/NPZ/스크립트 바이트 동일)
  - 커버레터: [`cover_letter_draft.md`](cover_letter_draft.md) (**Ms. No. JCAS-D-26-00860** 연계 + Reviewer 1–2 대응 6항목 + 4→6인 저자 확대 사유)

---

## 1. IJCAS 투고 규정 대조 결과

| 항목 | IJCAS 공식 기준 | 현재 반영 상태 |
| --- | --- | --- |
| 단 구성 / 용지 | 2단 A4 권장 (`IJCAS.cls` 기본) | **충족** (2단, `table*`/`figure*` 전폭 배치 적용) |
| 초록(Abstract) | 정규 논문 **300단어 이하**, 수식·참고문헌·각주 없음 | **충족** (199단어, 수식·참고문헌·각주 0건) |
| 키워드 | **4개 이상, 알파벳순**, 쉼표 구분 | **충족** (`Floor segmentation, Mobile robot, Monocular vision, Obstacle avoidance, ROS 2, Virtual scan.`) |
| 저자 소속 / ORCID / 교신 | 1쪽 저자 전원 소속 번호·ORCID·교신저자(`*`) 및 이메일 | **충족** (6인 전원 `¹`, ORCID 배지, `sshwang@handong.edu`) |
| 참고문헌 스타일 | 대괄호 숫자 인용 `[1]`–`[24]`, IJCAS 스타일(vol/no/pp/year) | **충족** (`\begin{reference}` + `\doi{...}{...}` 24편) |
| Author Biography & 사진 | 마지막 페이지 약력 + 인물 사진 (`25 mm × 30 mm`) | **충족** (6인 전원 약력 및 사진 반영, p.12–13) |
| 정규 논문 페이지 제한 | 정규 논문 **6–10쪽 권장 (10쪽 초과 시 초과 사유/게재료 기준 대상)** | **확인 필요 (현재 13쪽)** — 그림 9개·표 9개·6인 약력 포함 분량으로, 제출 시 초과 페이지 안내/사유 제출 또는 그림·여백 압축 여부 결정 필요 |

---

## 2. 7월 투고본(`JCAS-D-26-00860`) 대비 추가·수정 및 행정 확인 항목

1. **신규 공저자 2인(Hyunmo Kang, Minseok Lee) 약력 보완**
   - 7월 IJCAS 투고본에는 기존 4인(`Hyunseo Lee`, `Gunmin Yoo`, `Hyunwoo Gu`, `Sung Soo Hwang`) 약력·사진만 있었고, 이번 원고는 6인 체제로 확장됨.
   - 사진(`hyunmo.png`, `minseok.png`), ORCID, 이메일은 모두 확보해 넣었으나, 기존 `IEEE_Access`/`IOP_MST`에서 가져온 약력 초안에 **출생 연도/출생지(예: `was born in ..., in 20..`)와 현재 학위 과정 세부 표기**가 빠져 있음(다른 4인과 형식을 맞추려면 2인 본인 확인 필요).
   - 기존 4인 약력(`School of Computer Science and Electrical Engineering` 표기 일부 vs 현재 `School of Artificial Intelligence, Computer and Electrical Engineering`)도 최신 학부명 통일 여부 확인 필요.
2. **DECLARATIONS — `Authors' Contributions` 구체화**
   - IJCAS 공식 템플릿(`February 19, 2026`)은 *"ensure that all authors' contributions are individually mentioned with their full names"*라고 안내함.
   - 현재 6인 성명을 모두 명시해 두었으나(`...contributed equally to this work.`), 최종 투고 전 6인별 역할 분담(CRediT 등)을 구체화할지 확정 필요.
3. **초과 페이지(현재 13쪽 vs IJCAS 기본 10쪽) 판단**
   - Editorial Manager 초기 투고 시 10쪽 초과 정당화 사유서(justification) 입력이 필요한지, 혹은 10–12쪽 이내로 그림 크기·배치를 더 압축할지 교수님·공저자 결정 필요.
4. **공저자 최종 승인 (`pending coauthor review`) 및 JINT 기준 잔여 R3–R7 항목**
   - `cover_letter_draft.md` 마지막 단락의 `pending coauthor review` 문구 확정, ICCAS 2026 (`Ref. [8]`) 개별 proceedings 서지 확인 시 갱신, 36장 GT 오버레이 저자 최종 육안 확인 및 보관 rosbag 제공 정책 확정.
