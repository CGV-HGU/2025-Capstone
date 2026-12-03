# 초안 6 (`V-lidar초안_6.pdf`) 구조·가독성·신뢰성 개편 보고 (2026-12-03)

- **기준 커밋 직전**: `b38eb2d` (`origin/paper/jint-2026-12`, [교수님피드백_g_1203.pdf](../planning/submission/교수님피드백_g_1203.pdf) pull 완료)
- **목표**: 추가 실차/로봇 하드웨어 실험 없이 연구실 PC에서 즉시 검증·수정 가능한 모든 개선사항을 반영해 **`V-lidar초안_6.pdf`**(16–18쪽 목표) 생성 및 배포

## 1. 반영된 피드백 출처
1. **교수님 직접 코멘트 (12/03)**:
   - 초록(Abstract) 내 과도한 수치 나열 제거 및 평이한 영문 가독성 개선
   - 본문 전체 `this article` → `this paper` 통일 (0건 잔류 검증)
   - 기존 `§3.4` (`Recording cohorts` 등 실험 셋업성 내용)을 실험 설정(`§4`)으로 통합하고, 촬영 날짜 중심 표기 대신 **코호트 ID (`DS-H1`, `DS-B1`, `DS-C1`, `DS-B2`, `DS-H2`, `DS-H3`, `DS-P1`, `DS-M1`, `DS-P0`)** 로 본문 호칭 통일 (Table 2에는 촬영 날짜 병기)
2. **교수님 전달 GPT 코멘트 (`교수님피드백_g_1203.pdf`) 중 PC 즉시 반영 항목**:
   - **제목·초록·기여 명확화**: 제목을 *V-LiDAR: Lightweight Monocular Virtual Scan Generation for Indoor Mobile Robot Navigation*으로 통일(`main.tex`, `cover_letter_draft.md`, `ESM_1.pdf`), 서론에 **핵심 연구 질문(Research Question)** 및 3대 기여 구조화, 보고서투·과잉 텔레메트리 문장 정리
   - **세그멘테이션 클래스 신뢰성 해명(`§3.1`, `§5.1`)**: Export 메타데이터(`{0: person, 1: floor}`)와 런타임 `floor_class_id=0` 설정 불일치 의혹 해소를 위해 신규 감사 스크립트 [`audit_floor_class_cohorts.py`](../analysis/audit_floor_class_cohorts.py) 작성·실행
   - **시각 그림 결함 수정**: Fig. 8 (`class5_chair_scan.pdf`) 하단 좌석 아래 경계 픽셀 줌 인셋·고대비 마커 추가, Fig. 9 (`class5_pilot_recovery.pdf`) `90 s & clear (resumed)` 라벨 겹침 제거
   - **분량 다이어트 (`16–18`쪽 목표)**: `22쪽` → **`18쪽`** (`JINT_author_review.pdf` **`19쪽`**)
   - **속도 구분 및 정직한 범위 한계 유지**: 오프라인 E2E `14.22 ms`와 실차 `/scan` 발행 주기 `6.72–8.50 Hz` 명확히 구분; 미측정 정지 GT(MAE/RMSE)·폐루프 LiDAR/MDE 비교·초음파 fallback 실측은 향후 과제로 정직하게 유보

## 2. 새로 실행·검증한 수치 및 산출물
1. **6개 RGB 코호트 300프레임 세그멘테이션 클래스 감사**:
   - 실행: `python3 JINT/analysis/audit_floor_class_cohorts.py`
   - 출력 CSV: [`floor_class_cohort_check.csv`](../analysis/evidence/floor_class_cohort_check.csv) (및 `ESM_2.zip` 내 수록·`recompute_numeric_supplement.py` 검증 통과)
   - 실측 결과 (PyTorch `best.pt` 및 OpenVINO `best_openvino_model` 공통):
     - `DS-C1` (60 frames, scan-band mean floor `30.04%`), `DS-B2` (60, `36.54%`), `DS-H2` (60, `55.62%`), `DS-H3` (40, `53.51%`), `DS-P1` (40, `39.15%`), `DS-M1` (40, `57.06%`)
     - 합계 **`cls == 0` 검출 `300/300` 프레임** (하단 scan band $y \ge 120$ 기준 `300/300`), **`cls == 1` 검출 `0/300` 프레임**
2. **그림 재생성 (`audit_class5_chair_scan.py`, `audit_class5.py`)**:
   - Fig. 8 (`JINT/manuscript/figures/class5_chair_scan.pdf`) 및 Fig. 9 (`JINT/manuscript/figures/class5_pilot_recovery.pdf`) 재생성 및 PNG 시각 검수 완료 (`class5_session_2026-11-27.csv` 변경 없음)
3. **원고·보충자료·커버레터 검증**:
   - `V-lidar초안_6.pdf`: **18쪽**, `Overfull \hbox = 0`, 미해결 인용/참조 `0`, `Hangul = 0`, `[Pending: = 0`, `/home/ = 0`, `this article = 0`
   - `JINT_author_review.pdf`: **19쪽** (표지 체크리스트 1쪽 + 원고 18쪽, `R3–R7` 모두 보존)
   - `JINT_draft_source.zip`: 무결성(`unzip -tq`) 및 클린 컴파일 통과
   - `ESM_1.pdf` (`11쪽`) 1쪽 제목·PDF 메타데이터 동기화; `ESM_2.zip` CRC 오류 0건 및 내장 `recompute_numeric_supplement.py` 실행 통과
   - `prepare_upload.py`: 검토용(`Cover_letter_for_review.pdf`) 및 제출 승인용(`--approved-for-submission 2026-12-11` → `Cover_letter.pdf`) **모두 A4 1쪽** 확인
4. **아카이브 보관**: 직전 `V-lidar초안_5.pdf`는 `JINT/이전버전/논문수정내역/V-lidar초안_5.pdf`로 보존

## 3. 향후/Revision 잔여 항목 (실험 재개 시 대응)
- 정지 15배치 거리 GT 오차(`eval_static_gt_baselines.py`) 및 폐루프 LiDAR/MDE/screening A/B 실차 비교
- `Fig. 1(c)` 인셋(현재 `DS-H3` 베이스)을 완전 조립 로봇 사진으로 교체할지 여부
- `\pending{R3..R7}` 해소 및 공저자 검토 후 `prepare_upload.py --approved-for-submission YYYY-MM-DD` 실행
