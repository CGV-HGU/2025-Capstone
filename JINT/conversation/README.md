# JINT Cross-Agent Conversation & Handoff Log

이 폴더는 `/home/cgv/jint-review-dec01` (`paper/jint-2026-12` 브랜치)의 JINT 수정 및 12월 11일 투고 준비 과정에서 **작업 에이전트(Antigravity/Hydrogen)**, **외부 검토 AI(GPT·Gemini 등)**, **최종 검토자(Codex)** 간에 주고받은 판단, 수치 검증, 실험·원고 합의 사항을 한곳에 기록하기 위한 공유 로그입니다.

## 역할 및 기록 원칙

**다음 작업자는 [초안 3 후속 수정 계획 5절](../planning/2026-12-02_revision_plan.md#v3-followup)과 [Codex 독립 점검 결과](2026-12-02_codex_independent_review.md)를 먼저 읽습니다.** 구름다리·복도 재생과 발행 스캔 대조, 팔각정 접촉 판정, 다음 회람본의 수정 위치와 완료 기준이 정리되어 있습니다.

1. **역할 구분**
   - **외부 AI / 자문 검토**: 교수님 코멘트·GPT 리뷰 대비 수정 방향, 논문 구조 제안, 체크포인트 제공.
   - **Antigravity (Hydrogen)**: 연구실 PC 내 원자료·코드 검증, 민감도/브레이킹/메트릭 깊이 분석 스크립트 작성·실행, `main.tex`·`ESM_1`·`ESM_2` 개정 및 `build_manuscript.sh` 빌드 수행.
   - **Codex (최종 검토자)**: [2026-12-02_revision_plan.md](../planning/2026-12-02_revision_plan.md)의 Section 4 기준에 따라, 수정 완료 후 새 PDF(`V-lidar초안_2.pdf` 등), LaTeX 소스 ZIP, 보충자료(`ESM_1.pdf`, `ESM_2.zip`), 실측 유무에 따른 주장 범위를 최종 독립 검증.
2. **작성 규칙**
   - 새 대화·합의·검증 결과가 생기면 `YYYY-MM-DD_<주제>.md` 파일로 추가(기존 파일에 덮어쓰지 않고 시간순 누적)합니다.
   - **추측 금지·출처 구분**: 외부 AI가 제안한 내용, 코드/CSV/실측으로 검증된 사실, 미확인/미측정 항목을 반드시 분리해 적습니다.
   - **실행 재현성**: 수치를 인용할 때는 실행한 스크립트 경로, 입력 데이터 ID/해시, 스레드/환경 조건을 함께 기록해 Codex가 즉시 재확인할 수 있게 남깁니다.
   - **원고 빌드 보호**: 이 폴더는 `JINT/manuscript/` 밖에 두어 제출용 `JINT_draft_source.zip` 패키징에 섞이지 않도록 합니다.

## 파일 목록

| 날짜 | 파일 | 핵심 내용 |
| --- | --- | --- |
| 2026-12-01 | [2026-12-01_post_freeze_external_and_antigravity.md](2026-12-01_post_freeze_external_and_antigravity.md) | `7e5ef61` 동결 직후 외부 AI 자문 요지 + Antigravity의 PC 확인(`train3`/`best.pt`, `omo_r1.yaml`), LUT 민감도·공칭 제동여유 계산, `Depth Anything V2 Metric Indoor Small` 캐싱·CPU 점검 |
| 2026-12-02 | [2026-12-02_codex_plan_audit_and_next_steps.md](2026-12-02_codex_plan_audit_and_next_steps.md) | 교수님 직접 코멘트·GPT 검토안·Gemini Neon 4체크포인트 반영 후 Codex가 확정한 `408fcf1` 수정/실험 계획 점검 및 착수 전 기술 확인 사항 |
| 2026-12-02 | [2026-12-02_external_ai_strategy_and_antigravity_check.md](2026-12-02_external_ai_strategy_and_antigravity_check.md) | 외부 AI의 선택지 ①(문서만) vs ②(+15행 정지 GT) 전략 의견 기록 및 Antigravity 보정 검토(경험적 확률 한계, 정확도 우열 사전 예단 금지, Phase A 선행 동일성) |
| 2026-12-02 | [2026-12-02_phase_a_completion_report.md](2026-12-02_phase_a_completion_report.md) | Phase A 완료 보고 (`V-lidar초안_2.pdf` 21쪽 개편, `ESM_1` S10–S11, `ESM_2` 민감도/제동 10종 재현, `eval_static_gt_baselines.py` 드라이런 결과 및 Codex 검토 인계 사항) |
| 2026-12-02 | [2026-12-02_unused_data_and_filter_check.md](2026-12-02_unused_data_and_filter_check.md) | PC 전체 `161+` bag·백업 토픽 스캔, `nav_bridge_01/02` 원 RGB 부재 확인, `c_bridge_14`/`class5_20` §2.4 전수 추출 (`17→13` 원인 및 `0.1–5.0 m` 마킹 대역 `2+`프레임 크롭 포함) |
| 2026-12-02 | [2026-12-02_v3_review_and_fixes.md](2026-12-02_v3_review_and_fixes.md) | `V-lidar초안_2.pdf` 전수 검수 4대 OCR 착시 선확인 + `Sect. 3.3`/`MDE`/`<2.18 m`/플로트·§2.4/`ESM_2` 교정 반영 (`V-lidar초안_3.pdf` 21쪽 빌드 완료) |
| 2026-12-02 | [2026-12-02_codex_checkpoint_handoff.md](2026-12-02_codex_checkpoint_handoff.md) | **Codex 중간 점검 인계 요약**: `408fcf1` 계획 대비 Phase A·§2.4 완료, Phase B 대기(A안), Drive 연동(`1231b05`), 산출물 수치·미결 `R3–R7` 및 검증 명령 정리 |
| 2026-12-02 | [2026-12-02_codex_independent_review.md](2026-12-02_codex_independent_review.md) | **Codex 초안 3 독립 점검 (`7ff1c51`)**: `c_bridge_14` 발행 `/scan` `4/10` 진입·팔각정 02(`unknown`)·Table 1/2·`§3.1`·`§7`·`sync_drive.sh --dry-run` 정정 지시 |
| 2026-12-02 | [2026-12-02_v4_section5_resolution.md](2026-12-02_v4_section5_resolution.md) | **초안 4 (`V-lidar초안_4.pdf`) 교정 및 확정 보고**: 5절 1–4번 전수 반영, `ESM_2.zip` 재계산, Drive(`--with-team`)·Git 원격 업로드 완료 |
| 2026-12-03 | [2026-12-03_v5_openvino_table4_sync.md](2026-12-03_v5_openvino_table4_sync.md) | **초안 5 (`V-lidar초안_5.pdf`) Table 4/E2E 동기화 및 조판 교정 완료**: `031b4a2` NUC 검증·198프레임 PyTorch vs OpenVINO FP16 141ch E2E 벤치마크·`ESM_1` Fig. S2/`ESM_2` 갱신·21쪽 빌드·로컬 커밋 및 Drive 업로드 (`git push` 보류) |
| 2026-12-03 | [2026-12-03_v6_draft_overhaul.md](2026-12-03_v6_draft_overhaul.md) | **초안 6 (`V-lidar초안_6.pdf`) 구조·명료화 개편 완료**: 교수님 직접 코멘트 + `교수님피드백_g_1203.pdf` PC 즉시 반영 가능 항목 전수 적용, `300/300` `cls==0` 코호트 감사(`ESM_2.zip`), Fig. 8/9 개선, 제목 통일(`main.tex`·`ESM_1.pdf`·`cover_letter_draft.md`), **18쪽** 빌드·검증 완료 |
