# IJCAS 투고 준비 점검표 · 2026-12-14 (`IJCAS2027/`)

- **대상 브랜치**: `paper/ijcas-2026-12` (`JINT/` 최종 `2f7a3fd` 문구 동기화 완료)
- **템플릿 버전**: IJCAS 공식 LaTeX 템플릿 (`IJCAS.cls`, `picins.sty`, `February 19, 2026` 배포판 — 기존 7월 저장소 커밋 `31344e8`에서 확보)
- **생성 산출물**:
  - 본문 PDF: [`IJCAS2027/V-lidar_IJCAS_초안_9.pdf`](../../V-lidar_IJCAS_초안_9.pdf) (**11쪽**, 2단 A4, 본문 그림 7 + 표 9 = 16개 `p. 3–8` 각 ≤ 3개 균등 분산, 참고문헌 `[1]`–`[24]` `p. 10` 수납, `p. 11` 약력·사진 전용, `Overfull \hbox = 0`, `UNDEF = 0`)
  - 편집 가능 소스 ZIP: [`IJCAS2027/manuscript/IJCAS_draft_source.zip`](../../manuscript/IJCAS_draft_source.zip) (18개 참조 파일만 선별 패키징; 미사용 그림 `archive_floor_reflection.pdf`, `class5_pilot_recovery.pdf` 제외, 주석 제외 Python 파서 적용)
  - 보충자료 1·2: [`ESM_1.pdf`](../../analysis/evidence/ESM_1.pdf) (**13쪽 (`S1–S13`)**, 기존 `Fig. 6·9` → `Fig. S12·S13` 이관 반영, IJCAS 표지·Subject 메타데이터 동기화 및 1쪽 기존 JINT 헤더 텍스트 완전 제거) · [`ESM_2.zip`](../../analysis/evidence/ESM_2.zip) (`README.txt` 2행 저널명만 IJCAS로 동기화, 모든 CSV/NPZ/스크립트 바이트 동일)
  - 커버레터: [`cover_letter_draft.md`](cover_letter_draft.md) (**Ms. No. JCAS-D-26-00860** 연계 재투고 + `handling Editorial Board Member` 및 Reviewer 1–2 대응 6항목 + 4→6인 저자 확대·순서 변경 + `p. 1–10` 본문/참고문헌 수납 및 `p. 11` 약력 전용 초과 사유 + 마크다운/이스케이프 제거 평문; `PENDING COAUTHOR APPROVAL` 문구만 승인 후 교체)

---

## 1. IJCAS 투고 규정 대조 결과

| 항목 | IJCAS 공식 기준 | 현재 반영 상태 |
| --- | --- | --- |
| 단 구성 / 용지 | 2단 A4 권장 (`IJCAS.cls` 기본) | **충족** (2단, `table*`/`figure*` 전폭 배치 적용) |
| 초록(Abstract) | 정규 논문 **300단어 이하**, 수식·참고문헌·각주 없음 | **충족** (200단어 / `~` 분리 202단어, 수식·참고문헌·각주 0건) |
| 키워드 | **4개 이상, 알파벳순**, 쉼표 구분 | **충족** (`Floor segmentation, Mobile robot, Monocular vision, Obstacle avoidance, ROS 2, Virtual scan.`) |
| 저자 소속 / ORCID / 교신 | 1쪽 저자 전원 소속 번호·ORCID·교신저자(`*`) 및 이메일 | **충족** (6인 전원 `¹`, 4+2 줄바꿈으로 저자 줄간 균등 정렬 및 ORCID 쉼표 간격 보정, 이현서 `iamhslee@handong.ac.kr` 반영, `sshwang@handong.edu`) |
| 참고문헌 스타일 | 대괄호 숫자 인용 `[1]`–`[24]`, IJCAS 스타일(vol/no/pp/year) | **충족** (`\begin{reference}` + `\doi{...}{...}` 24편) |
| Author Biography & 사진 | 마지막 페이지 약력 + 인물 사진 (`25 mm × 30 mm`) | **충족** (6인 전원 약력 및 사진 p.11 일괄 배치) |
| 정규 논문 페이지 제한 | 정규 논문 **6–10쪽 권장 (10쪽 초과 시 초과 사유/게재료 기준 대상)** | **선택 완료 (현재 11쪽 · 약력 전용 11쪽)** — 본문·그림 7개·표 9개·참고문헌 `[1]`–`[24]`까지 전부 `p. 1–10` 수납 완료, `p. 11`은 6인 약력·사진만 배치(2026년 초과 게재료 0원, 커버레터 사유 구체화 반영) |

---

## 2. 7월 투고본(`JCAS-D-26-00860`) 대비 추가·수정 및 행정 확인 항목

1. **신규 공저자 2인(Hyunmo Kang, Minseok Lee) 약력 보완**
   - 7월 IJCAS 투고본에는 기존 4인(`Hyunseo Lee`, `Gunmin Yoo`, `Hyunwoo Gu`, `Sung Soo Hwang`) 약력·사진만 있었고, 이번 원고는 6인 체제로 확장됨.
   - 6인 전원 현 소속 학부명(`School of Artificial Intelligence, Computer and Electrical Engineering`) 및 출생 정보 통일 완료(`Minseok Lee`: `Incheon, South Korea, in 2000`, `Hyunmo Kang`: `Daejeon, South Korea, in 2002`, 이메일 `hmkang012@gmail.com` 확인 완료).
2. **DECLARATIONS — `Authors' Contributions` 및 `Use of AI-Assisted Tools`**
   - `Authors' Contributions`는 IJCAS 공식 템플릿(`February 19, 2026`) 및 커버레터 6번(4→6인 확대·순서 변경 사유)에 맞춰 6인 개별 기여 역할을 반영 완료(`All student authors contributed to drafting and revising the manuscript.`).
   - `Use of AI-Assisted Tools`는 `ijcas.org` §8 기준에 맞춰 **12월 개편에 실제 사용한 구체적 AI 도구명**을 교수님·공저자 확인 후 최종 기재 필요(현재는 일반 표현 유지).
3. **초과 페이지(현재 11쪽) 및 `Fig. 1` 폭·배치 정리 완료 (`초안 9`)**
   - `Fig. 1`을 `0.76\textwidth`로 확대하고, `Fig. 6·9`를 `ESM_1`(`S12–S13`)로 이관했으며, 프리앰블 여백 완화·`\FloatBarrier` 제거·`Table 4/5/6` 선언 위치 최적화·`Table 5` 캡션 정리·`Table 9` 열 간격(`2.2pt`, `Med. (s)`)·`§5.3–§5.4` 볼드 리드인 및 `§5.4`/`§6` 논리 보강(MDE 폐루프 불가 방어·3대 설계 원칙)을 모두 반영해 `p. 3–8` 각 ≤ 3개·`[1]–[24]` `p. 10` 수납으로 안정화 완료.
   - 현행 11쪽(약력·사진 6인 포함, `p. 11` 약력 전용) 유지 시 2026년 정액 구독 모델 기준 초과 게재료는 0원이며, 커버레터에 구체적 초과 사유를 반영 완료(템플릿 §4.6 근거로 약력 제외 시 본문 수정 없이 10쪽 전환 가능).
4. **공저자 최종 승인 (`PENDING COAUTHOR APPROVAL`) 및 잔여 확인 항목**
   - `cover_letter_draft.md` 마지막 단락의 `[PENDING COAUTHOR APPROVAL: ...]`을 공저자·교수님 최종 승인(저자 순서·`Authors' Contributions`·단독 투고·이해충돌 없음) 후 정식 문구로 교체 필요, `Ref. [19]`(Roboflow) 일반 브라우저 공개 여부 및 `Funding` `"the Gyeongsangbuk-do"` 공식 영문 사사 표기 확인(`Ref. [8]` ICCAS 2026은 `HTTP 200` 확인 완료), 36장 GT 오버레이 저자 최종 육안 확인(`§4.2`), 및 보관 rosbag 제공 정책 최종 확정 필요.
