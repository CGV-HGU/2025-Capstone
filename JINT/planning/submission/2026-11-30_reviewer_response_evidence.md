# JINT 심사 대응용 재분석 · 2026-11-30

회람본 `fdc2611`의 Fig. 9(a)에는 필터의 실제 약점이 있다. 유효 범위 밖의 이전 거리값이 EMA에 남아, 가까운 입력이 이어져도 같은 채널이 Nav2 기준 마킹 범위에 들어오는 데 468 ms가 걸린 사례다. 복도에서는 정체 직전 목표 주변의 고비용 셀이 스캔 원점에 얼마나 가까웠는지도 계산할 수 있었다. 두 결과는 배포 파이프라인에서 어떤 신호를 언제 사용할 수 있었는지 보여준다. 물리 장애물 위치나 충돌 원인을 독립 측정한 자료는 없다. 아래 재분석은 보관본과 보조자료만 사용했다.

## 네 가지 구조적 비판에 대한 답

| 쟁점 | 기록으로 확인한 사실 | 논문에서 방어할 범위 |
| --- | --- | --- |
| 1. EMA와 근거리 사각지대 | 두 번 연속 비유한 값이 들어오면 트랙을 해제한다. 큰 **유한** 값에서 작은 유한 값으로 바뀔 때 리셋하는 조건은 없다. Fig. 9(a)에서 발행 순서를 뒤집기 전 배열 인덱스 28은 ROS 기준 **좌측 21°**다. 이 채널에서 LUT 최하단의 최소 거리가 이미 **2.330 m**다. | 2.33 m를 전방 실물까지의 측정값으로 해석해 정면 한계 2.18 m를 빼면 서로 다른 방위와 기준을 섞는다. 0.3 m/s가 368 ms 유지되면 11 cm라는 산술은 맞지만, 해당 구간의 실제 이동량과 충돌 여유는 측정되지 않았다. 급격한 근거리 변화가 늦게 출력될 수 있다는 비판은 수용한다. [배포 필터](../../../src/freespace_detection/freespace_detection/floor_detector.py) · [프레임별 수치](../../analysis/evidence/filter_case_trace.csv) |
| 2. odom과 코스트맵 잔류 | 11/26 파일럿 02에서는 같은 지도 구역의 고비용 셀 두 개가 마지막 인접 스캔 끝점 이후 2.36초 유지됐다. 2.49 m 불일치는 11/27 구름다리 01번의 9.99초 구간, 211°는 11/26 파일럿 05의 두 이미지 사이, 1.75 m는 복도 19번 취소 후 **별도 녹화**에서 나온 값이다. | 기록 좌표에서 셀이 유지되는 현상은 관찰됐다. 그 좌표가 실제 장애물을 계속 가리키려면 odom과 TF가 정확해야 한다. 서로 다른 세션의 세 사례를 9월 20회 전체나 팔각정 02번 고장으로 일반화할 수 없다. Nav2 완료는 목표 클라이언트의 판정으로 보고한다. [잔류 추적](../../analysis/evidence/pilot_near_field_trace.csv) · [기록의 세션과 조건](../../manuscript/main.tex) |
| 3. −0.55 m와 inflation | 기록된 평면 TF로는 전방 좌표가 `x_base = −0.55 + r cos θ`다. 같은 차체 기준 소프트웨어 camera_link의 x는 −0.50 m였으며, 물리 렌즈의 차축 기준 위치는 실측하지 않았다. 지난 59개 프레임에서 가상 원점을 0과 −0.55 m로 바꾸면 명목 기준 거리 차이가 0.51–0.55 m였다. | 장착 방향은 앞을 보지만 렌즈의 물리 위치가 차축 앞이라는 전제는 근거가 없다. 원점 등록 오차는 가정한 위치와 실측 위치의 차이다. Inflation 0.65/0.75 m는 셀 주위의 비용 분포 폭이어서 위치 오차에 더할 수 없다. Fig. 1·6은 기록 프레임에서 플래너가 받은 입력을 설명하며, 차체와 장애물 사이의 실제 여유는 별도 측정 대상이다. [원점 비교 59프레임](../../analysis/evidence/scan_origin_reference_sensitivity.csv) |
| 4. 선별과 사후 판정 | 11/28–29 구름다리 보관본은 운용자 판정 통과 17/20, Nav2 완료 15/20이다. 중복 출처가 확인된 18–20 제외 시 15/17·13/17, 기존 모델 디렉터리만 보면 13/15·11/15다. 복도는 배정 ID 20개 중 동적 장애물이 있던 접촉 2건, 녹화 전 초기화 실패 1건, 판독 가능한 녹화 17건이다. | 18–20번에서 나중에 내보낸 햇빛 모델의 학습·검증 이미지와 중복이 확인됐다. 당시 로그에는 모델 디렉터리만 있고 회차별 가중치 해시가 없다. 세 분모가 답하는 질문을 명시하고 복도의 두 접촉도 함께 공개한다. 모델별 민감도 분석은 보관본 선택이나 운용자 판정의 편향을 제거하지 않는다. 폐기본을 추정해 전체 시도 성공률을 산출할 근거가 없다. [구름다리 회차별 판정](../../analysis/evidence/c_bridge_2026-11-28_29_field_adjudication.csv) · [복도 집계](../../analysis/evidence/class5_session_2026-11-27.csv) |

## 여섯 가지 재분석 제안에서 실제로 답할 수 있는 질문

### 1. Fig. 9(a)에서 무엇이 지연됐는가

바로 이전 프레임에 같은 채널의 필터 전 값은 327.74 m, 필터 상태는 199.78 m였다. 발행 스캔의 유효 구간은 0.1–10 m지만 필터 내부에서 유한성만 검사하므로 이 상태가 다음 입력과 섞였다.

| 첫 2.33 m 입력 후 경과 | 필터 전 거리 | 배포 필터 출력 | 그 시점 전후가 의미하는 것 |
| ---: | ---: | ---: | --- |
| 0 ms | 2.33 m | 81.31 m | 초기 출력이 유효 범위 밖 |
| 100 ms | 2.33 m | 33.92 m | 두 번째 관측에서도 유효 범위 밖 |
| 236 ms | 2.33 m | 14.97 m | 세 번째 관측에서도 유효 범위 밖 |
| 368 ms | 2.33 m | 7.38 m | 첫 10 m 이내 출력. 주변 11개 채널 중 다른 두 채널은 이미 5 m 이내 |
| 468 ms | 2.33 m | 4.35 m | 같은 채널의 첫 5 m 이내 출력. 5 m는 기준 YAML의 마킹 한계 |

**원인 대조.** 같은 배열에서 0.1–10 m 밖 입력만 EMA **앞에서** 무효 처리하고 확인·해제·α를 그대로 두었더니, 이 채널은 약 100 ms에 2.33 m를 출력했다. 따라서 이 사례의 추가 지연을 두 프레임 확인이나 CPU 처리시간 하나로 설명할 수 없다. 이는 한 사례의 소프트웨어 비교이며 폐루프 동작과 안전성은 측정하지 않았다. 다른 두 채널이 같은 장애물을 관찰했는지와 실제 회피 경로가 확보됐는지도 불명이다. [프레임별 원자료와 대조 결과](../../analysis/evidence/filter_case_trace.csv) · [재생 코드](../../analysis/audit_filter_settings.py)

두 개의 연속 표본으로 처음 확정할 때 첫 관측부터 대기는 통상 한 표본 간격이다. 10 Hz 처리 시작 상한을 일률적인 0.24초 대기나 관측에서 제어까지의 보장 시간으로 해석할 근거는 없다. 두 이동 클립의 109/228·107/166은 처음 보류됐다가 유효 출력 전에 끝난 **채널 관측**이다. 첫 클립의 109건은 모두 1프레임, 둘째 클립은 96건이 1프레임이고 11건은 2프레임 이상 지속됐다. 시간 길이만으로 각 반환을 실물·잡음으로 나눌 수 없다. 368 ms는 첫 클립에서 확인된 관측 지연의 p95이고 이 표본의 최댓값과도 반올림 후 같지만, 모든 환경의 최대 지연을 뜻하지 않는다. 이번 확인에서 이동 파일럿 01·02의 원본 bag은 정식 보관 경로에서 찾지 못했다. 같은 이름의 정지 점검 bag은 입력 해시가 다르다. 공개 보조자료에는 계산 가능한 채널 배열이 남아 있다. [입력 해시](../../analysis/evidence/temporal_filter_inputs.sha256) · [ESM 2](../../analysis/evidence/ESM_2.zip)

### 2. 나머지 주행도 odom 고장이었는가

아래는 이 PC의 정식 보관 폴더에서 bag 메타데이터상 메시지 수가 양수인 주행의 수다. 서로 다른 날짜에 ID를 재사용한 기록은 녹화 시작 시각으로 구별했다. RGB와 바퀴가 독립적으로 가리키는 이동량을 전 회차에서 대조할 수 있다는 제안은 자료 범위를 벗어난다.

| 세션 | 주행 | RGB | /odom·/scan·/cmd_vel 각각 | /joint_states | local costmap·global plan 각각 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 9/21 팔각정 | 20 | 0 | 20 | 0 | 0 |
| 11/27 5열람실 | 17 | 17 | 17 | 0 | 17 |
| 11/28–29 구름다리 보관본 | 20 | 20 | 20 | 0 | 20 |
| 11/29 팔각정 보관본 | 21 | 21 | 21 | 0 | 21 |
| 11/30 팔각정 현장 관찰 | 2 | 2 | 2 | 0 | 2 |

11/27 구름다리 01번은 추적 특징점 250개의 이동 중앙값이 0.14 px인 구간에 odom이 2.49 m 변했다. 복도 19번의 **취소 후** 기록에는 관절 위치가 일정한 표본 218개가 있었다. 따라서 두 사례에서 신호 간 불일치는 보고할 수 있다. 광학 흐름의 크기는 시야에 보이는 깊이, 카메라 회전, 질감, 움직이는 물체에도 좌우된다. 전 세션 고장률이나 정상 궤적 인증에 쓸 독립 기준은 없다. [회차별 토픽 수](../../analysis/evidence/review_topic_counts.csv) · [구름다리 영상 연속성](../../analysis/evidence/bridge_session_2026-11-27_image_continuity.csv)

### 3. 팔각정 02번에서 좌측 반사가 우회전을 유발했는가

사후에 화면을 골라 의미를 붙이는 일을 줄이려고 목표 수락 후 **전진하며 각 방향으로 처음 0.5초 이상 이어지는 회전 명령**을 택했다. 문턱은 전진 속도 >0.02 m/s, 해당 방향 각속도 ≥0.10 rad/s, 명령 간격 ≤0.15초다. 전방 좌우 35°·반경 0.5–2.5 m 격자는 기록 차체 좌표로, 스캔 각도는 센서 원점으로 계산했다.

| 첫 지속 명령 | 전진·각속도 | 직근 격자의 좌측·우측 고비용 셀(값 ≥99) | 관찰 |
| --- | --- | --- | --- |
| 좌회전, +1.284 s | 0.284 m/s, +0.120 rad/s | 1/184 · 17/186 | 가까운 스캔 최소값은 좌 3.66 m·우 2.55 m |
| 우회전, +83.534 s | 0.284 m/s, −0.227 rad/s | 0/188 · 0/182 | 명령 **12 ms 전**의 좌측 188셀 전부 비용 0. 우측 27셀은 양의 비용, 최댓값 86. 명령 **55 ms 후** 스캔 최소값 좌 6.51 m·우 4.74 m |

첫 지속 우회전 근처의 좌측 검사 구역에 회피를 강제할 고비용 덩어리가 있었다는 설명은 해당 격자와 맞지 않는다. 이 시각은 운용자가 이탈을 인지한 시각과 정합되지 않았다. 다른 위치·시간의 오검출, 계획 경로, 구동계, 점진적 드리프트를 구별할 외부 궤적과 컨트롤러의 궤적별 채점 기록도 없다. 4,869개 odom의 최대 인접 변화량 0.032 m·2.58°는 단일 대형 점프 설명을 뒷받침하지 않는다. 현장 판정은 강대상 통과 후 우측 이탈·수동 중단, 접촉 미확인·종점 미실측으로 유지한다. [조향·스캔·격자·경로 시각](../../analysis/evidence/lectern_turn_samples.csv) · [현장 판정표](../../analysis/evidence/lectern_field.csv)

### 4. N=2, α=0.6이 타당한가

정지 클립 2개와 이동 클립 2개에서 동일 입력으로 **12조합**을 재생했다. 진입 확인 프레임 수 N=1·2·3과 α=0.3·0.6·0.8·1.0을 바꾸고 해제는 2프레임으로 고정했다. 각 클립의 처음 30프레임을 제외한 뒤 배포 설정이 보조자료의 기존 출력과 전 채널에서 일치하는지 검사했다(절대 허용오차 0.00001 m). 거리 변화는 모든 설정에서 공통으로 유효한 인접 표본에 한해 비교했다. 미출력 수의 분모는 평가 구간 안에서 시작·종료한 **모든 필터 전 유효 채널 구간**이다. 마지막 열은 처음 보류됐다가 실제로 확인된 관측에 조건부인 p95다.

| 이동 클립 | N·α | 인접 거리 평균 변화 | 끝까지 유효 출력이 없었던 구간 | 보류 후 확인 지연 p95 |
| --- | --- | ---: | ---: | ---: |
| 구름다리 파일럿 1 | 2·0.6 | 20.84 cm | 109/712 | 368 ms |
| 같은 입력 | 2·0.8 | 24.81 cm | 42/712 | 236 ms |
| 구름다리 파일럿 2 | 2·0.6 | 18.95 cm | 107/380 | 136 ms |
| 같은 입력 | 2·0.8 | 21.72 cm | 46/380 | 136 ms |

두 이동 클립에서 α를 0.8로 올리면 관측이 끝까지 출력되지 않는 경우는 줄고 인접 거리 변동은 커졌다. 원고 Table 5는 배포·우회 두 조건을 비교하므로 공통 표본과 계산 구간이 위 표와 다르다. 12조합의 파일별 비지배 여부도 CSV에 적었다. 비교 축은 거리 변화량, 미출력 수, **모든 완결 입력 구간 중 출력이 있었던 구간**의 첫 유효 지연 p95이며, 즉시 출력은 0 ms다. 배포 설정은 두 이동 클립에서 이 세 축으로 비지배였으나 목적함수, 표본, 수치 정밀도에 의존한다. 이 자료로 N=2의 필연성, 물체 검출 정답률, 충돌 예방 최적값을 정할 수 없다. [48행 결과](../../analysis/evidence/filter_setting_sensitivity.csv) · [분모와 재생 구현](../../analysis/audit_filter_settings.py)

### 5. 사각지대 유령 셀이 복도 진행 실패를 일으켰는가

먼저 분모를 바로잡는다. 5회 주행에서 **진행 실패 9건**, 그중 클리어 요청과 전진 명령 재개가 뒤따른 사례가 **8건**이다. 각 사건의 클리어 요청 직전(요청이 없는 경우 실패 직전) 격자에서 명목 목표 반경 0.50 m 안 비용 99–100인 셀을 찾았다. 해당 격자에 가장 가까운 odom과 기록된 TF로 각 셀 중심에서 가상 스캔 원점까지의 거리를 계산했다.

9건 중 **7건**은 목표 원 전체가 격자에 담겼다. 그 일곱 스냅숏에서 셀 관측 **96/96개**가 원점 기준 **1.13–1.88 m** 안에 있었고, 그중 90개가 카메라의 채워진 좌우 방위 범위(±31.5°)에도 들었다. 나머지 2건은 목표 영역 전체를 관찰할 수 없었다. 같은 셀이 여러 사건에서 집계될 수 있다. 클리어 전후에 목표 원이 모두 담긴 **클리어 사건 6건 중 5건**에서 고비용 셀 수가 줄었다. 복도 20번의 첫 클리어에서는 7→7이었으며, 다음 격자가 발행되기 전에 전진 명령이 재개됐다.

따라서 가까운 고비용 셀이 실제로 존재했다는 비판에는 동의한다. 합성 격자는 해당 셀을 만든 레이어·광선·나이 또는 실물의 존부를 담고 있지 않다. 실물 의자·벽, 인플레이션, 과거 마킹, 부정확한 odom의 기여와 컨트롤러가 정지한 이유를 이 집계로 가를 수 없다. [18개 격자 재계산](../../analysis/evidence/progress_cell_ranges.csv) · [사건별 전후 명령과 격자 시각](../../analysis/evidence/class5_session_2026-11-27_progress.csv)

### 6. 반사광에서 MDE보다 허위 장애물이 적은가

현 근거는 동일 이미지 27장에서 박스 접근 순서 일치도, 별도 198프레임에서 계산한 CPU 처리시간, Fig. 10의 상단 반사 영역 사례다. 관심 영역 바깥의 상단 성분을 제거하는 예시로 하단 스캔 띠 안의 허위 장애물률을 계산할 수 없다. 팔각정은 운용자 설명에 따라 **자연광과 실내등이 함께 있는 넓은 복도**로 기술할 수 있다. 조도나 같은 배치의 대조 조건은 기록하지 않았다. [접근 순서 원표](../../analysis/evidence/box_approach_cues.csv) · [팔각정 배치 사진](../field/photos/2026-11-30_palgakjeong_static_range_setup.jpg)

기존 RGB로 비교를 확장하려면 모델 출력 보기 전에 주행 단위로 반사·그림자 구간과 평가 영역을 고정하고, 평가자가 모델 출력을 보지 않은 채 해당 영역에 보이는 장애물·빈 바닥·판정 곤란을 표시해야 한다. 하단 스캔 띠 안팎을 구분하고 같은 장면·각도 창에서 비교한다. 상대 깊이 출력을 미터 단위 근거리 경보로 바꾸려면 별도 보정 자료와 공통 경보 문턱도 필요하다. 평가 가능 구간과 불확실 구간의 분모를 분리하고 연속 프레임은 주행별로 묶어 보고한다. 지금 원고가 지지하는 성과는 시각적 박스 접근 순서의 비교까지다.

## 최종 원고에 바로 넣을 영문 문안

**Fig. 9(a) 및 Discussion.** “The raw range at +21° reached the lower limit of that lookup-table bin (2.33 m) after an above-range input of 327.74 m. The retained EMA state delayed the first output within the published scan interval to 368 ms and the first output within the reference 5 m marking range to 468 ms. Applying the published range limits before the same filter in an offline replay yielded 2.33 m at 100 ms in this example.”

**시간 필터 설정.** “Increasing the EMA weight from 0.6 to 0.8 at fixed two-frame confirmation reduced the number of raw in-range episodes with no in-range output from 109 to 42 of 712 and from 107 to 46 of 380. The mean adjacent range change on common valid samples increased from 20.84 to 24.81 cm and from 18.95 to 21.72 cm, respectively.” 표 5와 함께 사용할 때에는 위 30프레임 제외 및 공통 표본 규칙도 방법에 명시한다.

**복도 결과와 해석.** “Seven of the nine pre-event grids covered the complete goal disk. All 96 high-cost cell observations in those grids lay 1.13–1.88 m from the recorded scan origin. Their positions establish that high costs were present within the nominal near-field gap in the logged coordinate system. The composite grids do not identify the physical surface, the age of each cell, or the controller’s reason for stopping.”

**팔각정과 표본 선택.** “At the onset of the first sustained forward right-turn command, a grid recorded 12 ms earlier showed zero cost in all 188 cells of the left forward sector examined. The time of the operator-observed departure was unavailable, so the cause of that departure remains unresolved.” 구름다리에는 별도로 “Passage and Nav2 outcome fractions describe the 20 retained recordings. The records do not provide a complete denominator for all starts.”를 쓸 수 있다.

## 재현

저장소 루트에서 기존 ROS 2 Humble 및 프로젝트 Python 환경을 사용한다. 필터 실험에는 보조자료의 배열, 팔각정·복도 분석에는 원 bag과 목표 JSON이 필요하다. 모두 오프라인으로 읽는다. 회람 PDF에 표를 반영할 때는 네 가지 분석의 평가 대상을 같은 단위로 합산하지 않는다.

```bash
source /opt/ros/humble/setup.bash
python3 JINT/analysis/audit_filter_settings.py
python3 JINT/analysis/audit_review_topics.py
python3 JINT/analysis/audit_lectern_turn.py
python3 JINT/analysis/audit_progress_cell_ranges.py
```
