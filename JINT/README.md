# JINT 원고 · 팀 공유 현황

**11월 30일 현재 투고형 원고는 참고문헌 포함 20쪽이다.** 11월 28–29일 구름다리 보관본 20회에서 실험자가 판정한 장애물 통과는 17회, Nav2 목표 완료는 15회였다. 두 결과를 초록·본문·보충자료에 반영했다. 단일 의자 실험이 보강할 부분은 실제 접촉·개입과 재배치 전 종점 거리다. [20쪽 원고](JINT_first_draft.pdf) · [22쪽 공동저자 검토본](planning/submission/JINT_author_review.pdf) · [실험 전 팀 인계](planning/2026-11-29_JINT_master_plan.md#11월-30일--실험-전-팀-인계)

11월 30일 재검토에서 주간 21회도 본문에 소프트웨어 완료 기록으로 추가했다. 팀원이 제기한 각 의견의 근거와 남은 결정은 [외부 코멘트 대조표](planning/submission/2026-11-30_evidence_review.md)에 있다.

수정된 [그림 1](manuscript/figures/pipeline.pdf)은 파란 통의 RGB·바닥 마스크, 필터 전후 거리, 로봇 좌표의 경로를 연결한다. 플랫폼 사진은 이전 팔각정 세팅에서 가져왔다. 의자 결과표는 무접촉 통과와 실측 반경 도달의 분모를 각각 표시한다. [두 실험이 뒷받침하는 주장](planning/submission/2026-11-30_evidence_review.md#두-실험을-마친-뒤의-투고-판단)

## 지금 팀이 결정할 일

담당은 역할 기준 제안이다. 날짜는 내부 마감 목표다.

| 언제 · 누가 | 필요한 일 | 완료 기준과 다음 단계 |
| --- | --- | --- |
| 출발 전 · 촬영자·기록 담당 | 구름다리 사후 판정에 없는 실측·개입 자료를 찾는다. 같은 모델·장소·배치로 연속 수행한 세션 하나를 고른다. 원본 외부 영상 또는 당시 관찰표, 시작한 회차 목록, 중단 사유, 표시된 목표·종점 측정 근거를 회차 ID나 시간에 맞춘다. | 전체 시도와 물리 판정을 추적할 수 있으면 추가 0회. 일부만 보이면 그 회차는 사례로 보존하고 아래 한 세션으로 간다. |
| 11/30 · 운용자·관찰자 | 필요할 때만 준비되는 한 장소에서 의자 하나·같은 위치·원고 설정으로 연속 10회 **시작**한다. 현재 자동 기동은 햇빛 모델을 선택할 수 있으므로 가중치 경로와 새 마스크 안정화 설정을 첫 출발 전에 기록한다. | 매회 통과·접촉·개입·재배치 전 종점 거리·bag·JSON 연결. 성공은 무접촉·무개입 의자 통과와 종점 0.50 m 이내. 총 시도를 성공·실패·확인된 외부 방해·미판정으로 대조하고 10번째 시도에서 종료한다. [현장 절차와 CSV](planning/field/2026-11-28_hall_confirmation.md) |
| 11/29–30 · 주저자·모델 담당 | 기존 57회와 새 41회의 날짜, 종료 규칙, 모델, 관찰 근거를 구별한다. 원 학습 데이터의 버전·라벨·분할을 확인한다. | 확인한 근거를 Methods와 표에 연결한다. 새 보정 모델의 학습에 들어간 구름다리 장면은 v2의 독립 검증에서 제외한다. [41회 모델 대조표](analysis/evidence/navigation_2026-11-28_29_model_log_audit.csv) |
| 11/30 · 그림 담당 | 의자 사진과 같은 시각의 스캔·지도부터 검토하고 Fig. 1·6·9에 각 한 문장의 메시지를 쓴다. | 공동저자 한 명이 장애물, 대응 관측, 시간축을 스스로 읽을 수 있는지 확인하고 채택할 장면을 정한다. [사진 후보 3종과 원본](planning/figures/rosbag_shortlist/) · [11/29 그림 편집안과 번호 대조](planning/2026-11-29_JINT_master_plan.md#그림-편집-순서) |
| 12/1 · 주저자·교신저자 | 최종 수치를 초록·본문·표·보충자료에 대조한다. 교신저자가 지원 과제, 이해충돌, 데이터 접근 조건, 이전 투고 종결, 공저자 승인을 확인한다. | 제출 PDF의 확인 문구와 커버레터의 대괄호를 실제 정보로 교체한다. 소스 ZIP 독립 빌드와 상호 참조를 최종본에서 다시 확인한다. [공저자 체크리스트](planning/submission/JINT_draft_checklist.md) · [커버레터 초안](planning/submission/cover_letter_draft.md) |

## 완성도 평가

아래 8개는 검증 대상을 명시한 팀 내부 기준이다. **충족 3개, 부분 충족 3개, 미완료 2개**다. 항목마다 투고에 미치는 영향이 달라 이를 게재 확률로 환산할 근거는 없다.

| 항목 | 판정 | 확인한 근거와 남은 일 |
| --- | --- | --- |
| 1. 원고와 소스 패키지 일치 | 충족 | ZIP에 담긴 소스·그림을 작업 사본과 대조했다. ZIP만 풀어 새 폴더에서 독립 컴파일한 결과, 현재 20쪽 PDF와 추출 텍스트가 일치했고 미해결 인용·참조 경고가 없었다. 본문 그림은 10개다. [소스 ZIP](manuscript/JINT_draft_source.zip) |
| 2. 핵심 수치 재현 | 충족 | ESM 2의 코드·배열로 CPU·스캔 시각·필터·박스 접근 결과를 재계산했다. 이동 영상 두 개에서 평균 거리 변화 감소 26.03%·22.55%, 확인 지연 중앙값 135.52·100.18 ms, OpenVINO 평균 13.49 ms였다. [수치 ZIP](analysis/evidence/ESM_2.zip) · [보충 그림 PDF](analysis/evidence/ESM_1.pdf) |
| 3. 주행 결과의 출처 구분 | 충족 | Table 1은 9/21 팔각정 20회와 11/27 구름다리 20회·5열람실 17회다. 별도 Results 문단은 다음 날부터 기록된 구름다리 20회의 실험자 사후 판정과 Nav2 상태를 대조한다. |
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
| 11/28–29 구름다리 · 본문 | 15/20 | 보관본 20회의 실험자 판정은 통과 17회, 접촉 2회, 통과 전 유턴 1회다. 통과 뒤 취소가 2회였다. 모델 디렉터리가 달랐고 폐기본도 있어 전체 시도 성공률을 추정할 수 없다. [회차별 판정](analysis/evidence/c_bridge_2026-11-28_29_field_adjudication.csv) |
| 11/28–29 주간 보관본 · 본문 참고 기록 | 21/21 | 01–20은 기존 모델, 21은 햇빛 모델 실행 구간이다. 두 장소 합쳐 휴지통에 별도 녹화 34개가 있다. [기록·학습 중복 확인](planning/2026-11-29_JINT_master_plan.md#11월-29일-재검증과-원고에-미치는-영향) |

11/27 구름다리 그림을 다시 뽑을 때에는 원본의 RGB 시각이 [11/27 판독표](analysis/evidence/bridge_session_2026-11-27_audit.csv)의 해당 회차와 맞는지 확인한다. 현재 같은 이름의 bag은 11/28–29 기록이라 파일명만으로 재생하면 다른 주행이 나온다.

## 자료 위치와 빌드

| 폴더 | 용도 |
| --- | --- |
| [planning](planning/2026-11-29_JINT_master_plan.md) | 현재 마스터 플랜. [field](planning/field/)에 현장 절차·빈 양식, [figures](planning/figures/)에 편집안·사진 후보, [submission](planning/submission/)에 공동저자 검토본·커버레터, [archive](planning/archive/)에 11/27 당시 계획·분석 인계가 있다. |
| [manuscript](manuscript/) · [template](template/) | 현재 LaTeX, 채택된 그림과 투고 소스 ZIP, 저널 양식. [이전버전](이전버전/)에는 이전 4조건 초안 백업이 있다. |
| [analysis](analysis/README.md) | 분석 코드, 근거 CSV, 두 보충자료. 원본 rosbag은 로봇 PC의 `~/data/bags`에서 회차와 녹화 시각으로 찾는다. |

현재 원고는 `JINT/`에서 `bash manuscript/build_manuscript.sh`로 빌드한다. 현장 기록을 확인하면 `bash manuscript/build_manuscript.sh --chair-log ~/data/jint/hallcheck_20261128/field_log.csv`로 결과 표와 공개용 회차 CSV를 생성한다. [현장 기록 방법과 결과 반영](planning/field/2026-11-28_hall_confirmation.md#결과를-원고에-반영하는-방법)
