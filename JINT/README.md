# JINT 원고 · 팀 공유 현황

**다음 현장 작업은 팔각정 한 번이다.** 자연광과 실내광이 함께 드는 넓은 복도에서 같은 장착 상태로 강대상 수직면을 정면 2.50·3.00·4.00 m와 왼쪽 20°의 3.00 m에 놓아 실측하고, 의자를 고정한 10 m 주행을 연속 10회 시작한다. 11월 30일 로봇 PC에서 확인한 정지 실측은 0/4배치, 의자 출발 기록은 0/10회다. [JINT 지침·게재 사례와 투고 판단](planning/submission/2026-11-30_JINT_venue_assessment.md) · [현장 녹화·주행·결과표 생성 순서](planning/2026-11-30_plan.md#현장에서-바로-시작하기) · [최신 팀 계획과 그림 1–10 편집표](planning/2026-11-30_plan.md) · [팔각정 현장 기록표 · 인쇄용 PDF](planning/field/palgakjeong_field_sheet.pdf) · [정지 거리 기록표](planning/field/palgakjeong_static_range_sheet.csv) · [의자 기록·실행 절차](planning/field/2026-11-28_hall_confirmation.md#현장-실행과-집계)

투고형 원고는 참고문헌 포함 21쪽이다. 그림 1에는 구름다리 파란 통의 RGB·이진 마스크, 투영 2.89 m와 필터 출력 2.98 m, 실제 경로와 팔각정에서 촬영한 로봇 사진을 반영했다. 11월 28–29일 구름다리 보관본의 실험자 통과 판정 17/20과 Nav2 완료 15/20은 별도 지표로 보고한다. [현재 원고](JINT_first_draft.pdf) · [그림 1](manuscript/figures/pipeline.pdf) · [22쪽 공동저자 검토본](planning/submission/JINT_author_review.pdf)

## 팀 작업 순서

| 담당 | 다음 작업과 인계물 |
| --- | --- |
| 운용자·관찰자 | 팔각정의 시각·조명·배치, 실제 모델과 카메라 장착을 기록한다. 정지 거리에서는 렌즈 아래 바닥점부터 수직면까지, 주행에서는 목표 중심부터 최종 차축 중앙까지 잰다. [두 실험의 기록 순서](planning/2026-11-30_plan.md#팔각정-한-번-방문으로-마치는-순서) |
| 주저자·그림 담당 | 강대상 거리 표와 의자 관찰 표를 원자료와 대조한다. 현재 그림 1은 인쇄 크기로 검토하고, 그림 6의 의자 확대와 그림 7의 정체·재출발 표기를 우선 편집한다. [현재 번호별 편집안](planning/2026-11-30_plan.md#본문-그림별-개선-방향) |
| 모델 담당·교신저자 | 원 학습 데이터와 분할 기록을 찾고 연구비·이해충돌·데이터 접근·선행 투고 상태·공저자 승인을 확인한다. [외부 코멘트 대조표](planning/submission/2026-11-30_evidence_review.md) · [제출 점검표](planning/submission/JINT_draft_checklist.md) |

## 완성도 평가

아래 8개는 검증 대상을 명시한 팀 내부 기준이다. **충족 3개, 부분 충족 3개, 미완료 2개**다. 항목마다 투고에 미치는 영향이 달라 이를 게재 확률로 환산할 근거는 없다.

| 항목 | 판정 | 확인한 근거와 남은 일 |
| --- | --- | --- |
| 1. 원고와 소스 패키지 일치 | 충족 | ZIP에 담긴 소스·그림을 작업 사본과 대조했다. ZIP만 풀어 새 폴더에서 독립 컴파일한 결과, 현재 21쪽 PDF와 추출 텍스트가 일치했고 미해결 인용·참조 경고가 없었다. 본문 그림은 10개다. [소스 ZIP](manuscript/JINT_draft_source.zip) |
| 2. 핵심 수치 재현 | 충족 | ESM 2의 코드·배열로 CPU·스캔 시각·필터·박스 접근 결과를 재계산했다. 이동 영상 두 개에서 평균 거리 변화 감소 26.03%·22.55%, 확인 지연 중앙값 135.52·100.18 ms, OpenVINO 평균 13.49 ms였다. [수치 ZIP](analysis/evidence/ESM_2.zip) · [보충 그림 PDF](analysis/evidence/ESM_1.pdf) |
| 3. 주행 결과의 출처 구분 | 충족 | Table 1은 9/21 팔각정 20회와 11/27 구름다리 20회·5열람실 17회다. Table 2는 11/28–29 구름다리 보관본의 사후 통과 판정과 Nav2 상태를 전체 20회, 후속 학습 영상 출처 3회 제외, 기존 모델 디렉터리 사용 회차에 대해 각각 제시한다. |
| 4. 원래 모델 재현 정보 | 부분 | 배포 클래스와 실제 스캔의 재생 일치는 확인됐다. 원 학습용 export·라벨 정의·분할 수가 미확정이다. 햇빛 모델 v2의 자료와 구분한다. [클래스 재생 수치](analysis/evidence/floor_class_scan_replay.csv) |
| 5. 기여와 비교 근거 | 부분 | 단안 스캔 생성, 필터 재생, 같은 영상에서의 방법 비교, 실차 관측·제어 추적은 설명할 수 있다. 동일 경로에서 센서만 바꾼 폐루프 비교가 없어 센서 간 주행 우열로 확장하기는 어렵다. [기존 심사 의견](../paper/review/01_IEEE_Access_Decision_and_Raw_Reviews.md) |
| 6. 실제 회피의 독립 판정 | 부분 | 구름다리 20회의 장애물 통과와 실패 유형에 대한 실험자 사후 판정이 있다. 같은 설정으로 연속 출발한 세션의 접촉·개입·실측 종점은 확인이 남았다. [현장 판정과 중단 사유](planning/field/2026-11-28_29_c_bridge_adjudication_notes.md) |
| 7. 선언·자료 접근 확정 | 미완료 | 투고형 PDF에도 연구비와 이해충돌 확인 문구가 남았다. 원자료 접근 조건과 공저자 승인도 확정해야 한다. [JINT 투고 지침](https://link.springer.com/journal/10846/submission-guidelines) |
| 8. 선행 투고 상태와 공개 범위 | 미완료 | IEEE Access 거절과 ICCAS FrBT3.1 프로그램은 확인했다. IJCAS 최종 통지와 ICCAS 개별 proceedings 서지·재사용 범위는 교신저자 확인이 남았다. [ICCAS 공식 프로그램](https://ras.papercept.net/conferences/scripts/rtf/ICCAS2026_ContentListWeb_4.html) · [커버레터 근거표](planning/submission/cover_letter_draft.md#공저자-확인용) |

## 본문에 실린 결과와 새 보관본

| 자료 | Nav2 완료 | 어떻게 읽을 것인가 |
| --- | --- | --- |
| 9/21 팔각정 | 18/20 | 10 m 상대 목표에 대한 클라이언트 결과. 바퀴 odom으로 계산한 종점과 현장 실측을 구별한다. [목표 로그](analysis/evidence/hall_session_2026-09-21_nav_logs.csv) |
| 11/27 구름다리 | 7/20 | 의자 1회·카트 3회·파란 통 16회. 타임아웃 3회와 운영자 중단 10회도 표에 남아 있다. [회차별 근거](analysis/evidence/bridge_session_2026-11-27_audit.csv) |
| 11/27 5열람실 | 90초 제한 1/8, 제한 해제 8/9 | 시작 때 의자가 보인 보존 17회다. 두 구간의 종료 규칙이 다르다. [회차별 근거](analysis/evidence/class5_session_2026-11-27.csv) |
| 11/28–29 구름다리 · 본문 | 15/20 | 보관본 20회의 실험자 판정은 통과 17회, 접촉 2회, 통과 전 유턴 1회다. 통과 뒤 취소가 2회였다. 18–20번을 제외하면 통과 15/17·Nav2 완료 13/17, 기존 모델 디렉터리만 보면 13/15·11/15다. 18–20번의 47장은 주행 종료 후 내보낸 햇빛 모델 v2의 학습·검증에 쓰였다. 분모는 보관본이다. [시간순서와 영상 대조](planning/field/2026-11-28_29_c_bridge_adjudication_notes.md#후속-학습에-사용된-영상과-시각) [회차별 판정](analysis/evidence/c_bridge_2026-11-28_29_field_adjudication.csv) |
| 11/28–29 주간 보관본 · 본문 참고 기록 | 21/21 | 01–20은 기존 모델, 21은 햇빛 모델 실행 구간이다. 두 장소 합쳐 휴지통에 별도 녹화 34개가 있다. [기록·학습 중복 확인](planning/2026-11-29_JINT_master_plan.md#11월-29일-재검증과-원고에-미치는-영향) |

11/27 구름다리 그림을 다시 뽑을 때에는 원본의 RGB 시각이 [11/27 판독표](analysis/evidence/bridge_session_2026-11-27_audit.csv)의 해당 회차와 맞는지 확인한다. 현재 같은 이름의 bag은 11/28–29 기록이라 파일명만으로 재생하면 다른 주행이 나온다.

## 자료 위치와 빌드

| 폴더 | 용도 |
| --- | --- |
| [planning](planning/2026-11-30_plan.md) | 현재 팀 계획. [11/29 마스터 플랜](planning/2026-11-29_JINT_master_plan.md)에 당시 대조와 이전 그림 번호를 보존했다. [field](planning/field/)에 현장 절차·빈 양식, [figures](planning/figures/)에 편집안·사진 후보, [submission](planning/submission/)에 공동저자 검토본·커버레터, [archive](planning/archive/)에 11/27 당시 계획·분석 인계가 있다. |
| [manuscript](manuscript/) · [template](template/) | 현재 LaTeX, 채택된 그림과 투고 소스 ZIP, 저널 양식. [이전버전](이전버전/)에는 이전 4조건 초안 백업이 있다. |
| [analysis](analysis/README.md) | 분석 코드, 근거 CSV, 두 보충자료. 원본 rosbag은 로봇 PC의 `~/data/bags`에서 회차와 녹화 시각으로 찾는다. |

현재 원고는 `JINT/`에서 `bash manuscript/build_manuscript.sh`로 빌드한다. 팔각정의 두 작업표를 확인하면 ROS Humble 환경에서 `bash manuscript/build_manuscript.sh --palgakjeong ~/data/jint/hallcheck_20261128`로 정지 거리·의자 주행 결과표와 공개용 CSV를 생성한다. [현장 기록 방법과 결과 반영](planning/field/2026-11-28_hall_confirmation.md#결과를-원고에-반영하는-방법)
