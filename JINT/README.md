# JINT 원고 · 팀 공유 현황

**12월 11일(금) JINT 투고를 목표로 초안 7(`V-lidar초안_7.pdf`, 19쪽)까지 반영했다.** 기준 브랜치는 `paper/jint-2026-12`다. [교수님 직접 코멘트와 항목별 반영 상태](planning/submission/2026-12-02_professor_feedback.md) · [현재 원고 PDF](V-lidar초안_7.pdf) · [공동저자 검토본(21쪽)](planning/submission/JINT_author_review.pdf) · [제출 파일과 재빌드 방법](planning/submission/2026-12-01_handoff.md#제출-파일과-재빌드)

다음 담당자·팀원은 [12월 수정 계획 및 정지 실험 프로토콜](planning/2026-12-02_revision_plan.md), [정지 15배치 기록표](planning/field/screening_ab/static_log.csv), [12월 3일 초안 6 개편 보고](conversation/2026-12-03_v6_draft_overhaul.md)에서 교수님·GPT 피드백 반영 내역과 마감 절차를 확인한다.

**11월 30일 팔각정 현장 실험을 마치고 원고에 반영했다.** 정식 보관한 `DS-H2`/`DS-H3` 주행과 `DS-H3` 정지 네 배치를 구분한다. 두 현장 주행 모두 강대상을 통과했고 01번만 Nav2를 완료했다(02번은 접촉 여부 미상·우측 이탈 후 개입 취소). [일자별 결과·검증·남은 작업](planning/2026-11-30_plan.md#철수-후-원고-반영)

초안 7(`V-lidar초안_7.pdf`)은 참고문헌·선언 포함 **19쪽**(`JINT_author_review.pdf` **21쪽**, 그림 **9개**·표 **10개**)이며, 초안 6(18쪽)의 교수님·[교수님피드백_g_1203.pdf](planning/submission/교수님피드백_g_1203.pdf) 반영 내용에 더해 가독성·양식·학술 문체 마감을 완료했다: (1) 논문 제목·Abstract 간결화(IoU 풀이 포함)·`this paper` 통일·서론 Research Question 명시·Contribution 1 학술화·`§3.1`/`§4.2`/`§5` 두괄식 문장 호흡 정리·`§5.4`/`§5.5` 분리·`§6 Discussion` 3소주제 분리·Springer 표준 `Declarations`(AI 도구 고지 포함)·PDF Title/Author 메타데이터 기입 및 구현 변수/로거 표(`Table 6`) 정리, (2) 데이터셋 ID (`DS-H1..DS-H3`, `DS-B1..DS-B2`, `DS-C1`, `DS-P0..DS-P1`, `DS-M1`) 본문·Table 2·Table 10 통일(환경명 병기), (3) 6개 RGB 코호트 300프레임 `cls==0` 전수 검증([audit_floor_class_cohorts.py](analysis/audit_floor_class_cohorts.py)) 및 저자 검수 **36프레임 독립 현장 바닥 GT 평가**([eval_floor_segmentation_gt.py](analysis/eval_floor_segmentation_gt.py), scan-band mean IoU `0.881`, median `0.959` → `Table 3`, `ESM_2.zip`), (4) 동일 4스레드/1스트림 CPU 상한 OpenVINO FP16 4종 모델 연산량·메모리(`VmHWM`)·IR 크기 실측([bench_openvino_resources.py](analysis/bench_openvino_resources.py) → `Table 5`, `ESM_2.zip`) 및 `Table 5` 열 간격(`2.6pt`) 확대, (5) `Fig. 7–9` 폭 확대(`0.74–0.76\linewidth`)·Fig. 8 줌 인셋·Fig. 9 라벨 겹침 해소 및 `ESM_1.pdf`/`cover_letter_draft.md` 동기화. 이전 판본(`V-lidar초안_1..6.pdf`)은 [수정 내역 아카이브](이전버전/논문수정내역/)에 보관한다. [강대상 배치와 두 주행](manuscript/figures/lectern_field.pdf) · [공동저자 검토본](planning/submission/JINT_author_review.pdf) · [LaTeX 소스](manuscript/JINT_draft_source.zip)

## 팀 작업 순서

| 담당 | 다음 작업과 인계물 |
| --- | --- |
| 운용자·관찰자 | `DS-H3` 01·02번 통과와 개입 기록을 확인한다. 02번의 접촉 여부는 미확인이고 두 종점 모두 실측값이 없다. [회차별 판정](analysis/evidence/lectern_field.csv) |
| 주저자·그림 담당 | `§5.1`·`Table 4`의 정지 정밀도(IQR)와 `§5.4`–`§5.5`·`Fig. 7–9`의 통과/실패 기준을 교차 검토한다. [정지 집계](analysis/evidence/lectern_ranges.csv) · [목표별 시간·상태](analysis/evidence/lectern_goals.csv) |
| 모델 담당·교신저자 | 확보한 학습 검증 수치는 본문에 기재했다. `R3–R7` 항목(원본 데이터 분할·정지 정렬·이해충돌·보관 rosbag 제공 범위·ICCAS 서지) 및 공저자별 CRediT 역할 분담을 확정한다. [공동저자 검토본](planning/submission/JINT_author_review.pdf) · [제출 점검표](planning/submission/JINT_draft_checklist.md) |

## 완성도 평가

아래 표는 현재 최신 **`V-lidar초안_7.pdf`(19쪽, 그림 9개·표 10개)** 기준의 내부 점검 기록이다. 교수님·GPT 피드백 대조 내역은 [12월 3일 초안 6 개편 보고](conversation/2026-12-03_v6_draft_overhaul.md) 및 [12월 2일 대조표](planning/submission/2026-12-02_professor_feedback.md)에 있다.

| 항목 | 판정 | 확인한 근거와 남은 일 |
| --- | --- | --- |
| 1. 원고와 소스 패키지 일치 | 충족 | 제출용 ZIP에서 내부 `R3–R7` 메모를 제거했다. ZIP만 풀어 독립 컴파일한 결과 **19쪽** `V-lidar초안_7.pdf`(`Overfull \hbox = 0`, 미해결 인용·참조 0건)와 일치했다. 본문 그림은 **9개**, 표는 **10개**, 참고문헌은 **24편**이다. [소스 ZIP](manuscript/JINT_draft_source.zip) |
| 2. 핵심 수치 재현 | 충족 | `ESM_2.zip`의 코드·배열로 MDE 4종 자원 비교(`Table 5`, 4T `2.8×`–`58×` 지연·`2.7×`–`67×` 연산량 절감), 36장 현장 바닥 GT(`Table 3`, scan-band Mean IoU `0.881`, Median `0.959`), 필터 재생(`26%`·`23%`, `368→100 ms`), 300프레임 클래스 검사를 재계산했다. [수치 ZIP](analysis/evidence/ESM_2.zip) · [보충 그림 PDF](analysis/evidence/ESM_1.pdf) |
| 3. 주행 결과의 출처 구분 | 충족 | `DS-H1..DS-M1` 코호트 ID 기준으로 보관 `57`회차(`DS-H1`/`DS-B1`/`DS-C1`), `DS-B2` `20`회(`17/20` 통과, `15/20` Nav2 완료, 접촉 2회+비접촉 유턴 1회), `DS-H2`/`DS-H3` `23`회차 및 `Table 10` 부분집합을 분리 제시한다. |
| 4. 원래 모델 재현 정보 | 부분 | 300프레임 채널 0 검출, `DS-P1` `/scan` 재생 일치(`1,055/1,057`, `390/423`), 36장 현장 바닥 IoU(`0.881`)를 확보했다. 원 학습셋 분할 수·라벨 정의(`R3`)만 공저자 확인이 남았다. [클래스 재생 수치](analysis/evidence/floor_class_scan_replay.csv) |
| 5. 기여와 비교 근거 | 부분 | 동일 4T CPU 효율(`Table 5`), 필터 사전 게이팅 오프라인 비교, 현장 IoU·정지 정밀도·실패 메커니즘(`§5.5`)은 입증했다. 실차 절대 거리 오차(`MAE/RMSE`)와 폐루프 LiDAR/MDE 비교는 향후 과제로 명시했다. [기존 심사 의견](../paper/review/01_IEEE_Access_Decision_and_Raw_Reviews.md) |
| 6. 실제 회피의 독립 판정 | 부분 | `DS-B2` `20`회 통과(`17/20`)와 팔각정 `01·02`번 현장 통과는 기록했으나 물리적 종점 및 정지 강대상 접촉 정렬(`R4`)은 미측정이다. [현장 판정](analysis/evidence/lectern_field.csv) |
| 7. 선언·자료 접근 확정 | 부분 | `References` 앞에 연구비 `2026-ANCHOR-15-119`, 이해충돌 없음, ROS 2 코드/체크포인트/보관 rosbag 제공 정책(`R5–R6`), AI 도구 고지를 배치했다. `Author contributions` CRediT 구체화와 공저자 최종 동의가 남았다. [JINT 투고 지침](https://link.springer.com/journal/10846/submission-guidelines) |
| 8. 선행 투고 상태와 공개 범위 | 부분 | [cover_letter_draft.md](planning/submission/cover_letter_draft.md)와 서론 `[8]`에 ICCAS 2026 `FrBT3.1` 대비 확장 범위를 명시했다. ICCAS 최종 proceedings 서지 확인(`R7`) 및 승인 문구 확정이 남았다. [ICCAS 공식 프로그램](https://ras.papercept.net/conferences/scripts/rtf/ICCAS2026_ContentListWeb_4.html) · [커버레터 근거표](planning/submission/JINT_draft_checklist.md#공저자-확인용) |

## 본문에 실린 코호트별 핵심 결과

| 코호트 | Nav2 완료 | 어떻게 읽을 것인가 |
| --- | --- | --- |
| `DS-H1` (Hall) | 18/20 | 10 m 상대 목표(60초 제한)에 대한 클라이언트 결과. 바퀴 odom 종점과 현장 실측을 구별한다. [목표 로그](analysis/evidence/hall_session_2026-09-21_nav_logs.csv) |
| `DS-B1` (Bridge) | 7/20 | 의자 1회·카트 3회·파란 통 16회. 타임아웃 3회와 운영자 중단 10회도 `Table 9`에 반영됐다. [회차별 근거](analysis/evidence/bridge_session_2026-11-27_audit.csv) |
| `DS-C1` (Corridor) | 90초 제한 1/8, 제한 해제 8/9 | 시작 때 의자가 보인 보존 17회다. 두 구간의 종료 규칙이 다르다. [회차별 근거](analysis/evidence/class5_session_2026-11-27.csv) |
| `DS-B2` (Bridge) | 15/20 | 보관본 20회의 실험자 판정은 통과 17회(목표 불가로 통과 후 취소 2회), 접촉 2회(`run 04/19`), 유턴 재계획 실패 취소 1회(`run 16`)다. `Table 10`에서 미세튜닝 중복·햇빛 모델 회차를 분리 제시한다. [회차별 판정](analysis/evidence/c_bridge_2026-11-28_29_field_adjudication.csv) |
| `DS-H2` (Hall daylight) | 21/21 | 햇빛 환경 강대상 120초 제한(기본 모델 20회 + 햇빛 미세튜닝 1회, 중앙값 33.8초). [목표별 시간·상태](analysis/evidence/lectern_goals.csv) |
| `DS-H3` (Hall obstacle) | 1/2 | 두 번 모두 현장 통과. 01번은 34.3초에 Nav2 완료, 02번은 접촉 여부 미상·우측 이탈 후 개입 취소. 정지 거리 4배치는 `Table 4`에 수록했다. [결과 §5.1·§5.5](V-lidar초안_7.pdf) · [정지 집계](analysis/evidence/lectern_ranges.csv) |

`DS-B1` 구름다리 그림을 재추출할 때는 원본 RGB 시각이 [11/27 판독표](analysis/evidence/bridge_session_2026-11-27_audit.csv)의 해당 회차와 맞는지 확인한다(`DS-B2`와 파일명이 같아 파일명만으로 재생하면 다른 주행이 나옴).

## 자료 위치와 빌드

| 폴더 | 용도 |
| --- | --- |
| [planning](planning/2026-11-30_plan.md) | 11월 30일 현장 계획과 결과. [11/29 마스터 플랜](planning/2026-11-29_JINT_master_plan.md)에 당시 대조와 이전 그림 번호를 보존했다. [field](planning/field/)에 현장 절차·빈 양식, [figures](planning/figures/)에 편집안·사진 후보, [submission](planning/submission/)에 공동저자 검토본·커버레터, [archive](planning/archive/)에 11/27 당시 계획·분석 인계가 있다. |
| [manuscript](manuscript/) · [template](template/) | 현재 LaTeX, 채택된 그림과 투고 소스 ZIP, 저널 양식. [이전버전](이전버전/)에는 이전 4조건 초안 백업이 있다. |
| [analysis](analysis/README.md) | 분석 코드, 근거 CSV, 두 보충자료. 원본 rosbag은 로봇 PC의 `~/data/bags`에서 회차와 녹화 시각으로 찾는다. |

현재 원고는 `JINT/`에서 `bash manuscript/build_manuscript.sh`로 빌드한다. 원자료 재계산과 두 빌드의 대조 절차는 [11/30 인계 기록](planning/2026-11-30_plan.md#철수-후-원고-반영)에 있다.
