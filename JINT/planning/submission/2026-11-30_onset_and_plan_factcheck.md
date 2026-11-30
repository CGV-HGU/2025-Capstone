# 구름다리 필터 개시 거리, 그림 수정안 및 투고본 점검

11월 30일 점검 당시 로컬·원격 브랜치 모두 `ab631a7`였다. `d1aeabd` 이후 커밋에서 새 계획 문서 2건과 후보 그림 2종이 추가됐으며, 당시 회람용 PDF와 원고 소스는 `d1aeabd`와 같았다. 이번 개정은 같은 두 이동 영상의 재생 배열을 사용한다. 파일럿 2는 보존한 배열에서 재생했다. [그림 3 연결안](../figures/2026-11-30_fig3_lectern_continuity_revision.md) · [세부 점검 원문](2026-11-30_manuscript_minor_issues_audit.md)

## 1. 개시 거리 재집계

표 6과 동일한 두 프레임 이상 구간 387개와 203개를 모두 집계했다. 첫 입력의 거리는 시간 필터 전 LUT의 방사 거리다. 아래 비율의 분모는 각 행의 구간 수다. 구간은 같은 장면·채널에서 반복되므로 독립 장애물 수로 해석할 수 없다. 5 m는 기준 Nav2 설정에서 가져온 거리 경계다. 특정 셀의 비용이나 컨트롤러 반응은 이 분석의 측정 대상에 들어 있지 않다.

| 파일럿 | 선행 범위 검사 결과 | 구간 수 | 개시 거리 ≤5 m | >5–10 m | 중앙값 [Q1, Q3], m |
| --- | --- | ---: | ---: | ---: | --- |
| 1 | 1프레임 지연 | 190 | 14 (7.4%) | 176 (92.6%) | 8.98 [7.20, 9.02] |
| 1 | 단축 | 41 | 39 (95.1%) | 2 (4.9%) | 2.75 [2.30, 2.89] |
| 1 | 선행 검사에서만 출력 | 0 | — | — | — |
| 1 | 동일 프레임 | 156 | 60 (38.5%) | 96 (61.5%) | 7.60 [2.56, 9.01] |
| 2 | 1프레임 지연 | 84 | 6 (7.1%) | 78 (92.9%) | 9.02 [8.23, 9.17] |
| 2 | 단축 | 10 | 0 (0.0%) | 10 (100.0%) | 9.92 [9.91, 9.93] |
| 2 | 선행 검사에서만 출력 | 11 | 0 (0.0%) | 11 (100.0%) | 9.92 [9.75, 9.93] |
| 2 | 동일 프레임 | 98 | 18 (18.4%) | 80 (81.6%) | 8.99 [8.04, 9.20] |

지연 구간의 첫 프레임에서 중심 채널을 빼고 바로 옆 두 채널(각 ±0.5°)의 선행 검사 출력을 읽었다. 한쪽이라도 해당 범위이면 1건으로 셌다. 배열 경계에서 반대 끝 채널을 연결하지 않았다.

| 파일럿 | 지연 전체 중 이웃 0.1–10 m | 지연 전체 중 이웃 ≤5 m | 개시 ≤5 m인 지연 중 이웃 0.1–10 m | 개시 ≤5 m인 지연 중 이웃 ≤5 m |
| --- | ---: | ---: | ---: | ---: |
| 1 | 58/190 (30.5%) | 10/190 (5.3%) | 8/14 (57.1%) | 6/14 (42.9%) |
| 2 | 38/84 (45.2%) | 4/84 (4.8%) | 4/6 (66.7%) | 4/6 (66.7%) |

**본문 판단.** 두 영상 모두 지연의 대부분은 5 m 밖에서 시작했다. 반면 단축은 첫 영상에서는 주로 5 m 이내, 둘째 영상에서는 전부 5 m 밖에서 시작했다. 5 m 안의 지연에서 이웃도 5 m 안이었던 비율은 6/14와 4/6이었다. 이웃의 반사면이나 장애물 동일성은 식별되지 않는다. 5.8절에 이 세 관측을 넣었다. 특정 거리에서 순이득, 셀 마킹, 충돌 감소나 주행 성공률 개선을 주장할 근거는 없다. 파일럿 2의 복구 11건은 모두 개시 직전 raw와 배포 필터 상태가 각각 유한한 10 m 초과 값이었다.

[Online Resource 2](../../analysis/evidence/ESM_2.zip)의 `filter_onset_samples.csv`에는 초기에 유효한 범위가 두 프레임 이상 지속된 590개 채널 구간 전체가 있다. `filter_onset_summary.csv`에는 동률을 포함한 각 집단의 분모·사분위수와 인접 채널 수가 있다. ZIP만 빈 디렉터리에 풀어 아래 명령으로 동일한 두 파일을 생성한다.

```bash
python3 screening_onsets.py --inputs . --output-dir reproduced
cmp filter_onset_samples.csv reproduced/filter_onset_samples.csv
cmp filter_onset_summary.csv reproduced/filter_onset_summary.csv
```

## 2. 새 계획과 두 채팅의 판정

| 지적 | 원자료와 대조한 결과 |
| --- | --- |
| Fig. 3과 강대상 장소 연결 | 4.1절은 이미 강대상과 두 후속 세션을 소개했다. 부족한 것은 참조 홀과 팔각정 이름의 연결이다. 이전 Fig. 3(a)의 `experiment2_setup.jpeg` EXIF 촬영일은 5월 27일이며 9월 개별 회차와 연결할 RGB가 없다. 이전 (b)는 11월 26일 파일럿 프레임이다. 최종 그림의 (a,b,c)는 11/29 팔각정 01·11/29 구름다리 14·11/27 5열람실 20번 원본 RGB다. Fig. 1 하단 사진은 11/30 팔각정 현장 사진에서 로봇 본체 부분만 발췌했다. 세 사진을 모두 57회에서 뽑았다는 인상을 피하고, 4.1절은 5.9절을 예고한다. Fig. 11 번호를 Fig. 4보다 먼저 인용할 필요가 없다. 넓은 동일 장소라는 사실로 동일 코스·장애물 배치·조도를 전제할 수 없다. [Fig. 3 원본 명세](../../analysis/evidence/site_views_archive.json) |
| 의자 후보 그림 2건 | 검은 의자 그림은 11월 27일 `c_bridge_01`의 검토용 MP4 첫 프레임(목표 수락 기준)이다. 11월 28–29일 파란 통 `c_bridge_01`과 ID가 겹친다. 그림의 5.02 m와 3.10 m는 선택한 좌판 경계와 두 다리 끝 픽셀에 동일 LUT를 적용한 값이다. +1.92 m는 두 영상 추정치의 차이이며 실측 거리 오차로 인용할 수 없다. 5열람실 후보는 원본 bag 시각을 검증한 타당한 마스크 시각화다. 둘 다 현재 본문 채택 그림에 포함되지 않았다. [후보 생성 코드](../../analysis/render_chair_floor_mask.py) · [11/27 판독표](../../analysis/evidence/bridge_session_2026-11-27_audit.csv) |
| 박스 폭·TF·장소명 | 첫 영상 폭은 43 px로 시작, 최대 68 px, 마지막 67 px다. 기존의 43→67은 끝점 비교로는 맞다. 두 번째 영상은 38→94 px다. 9개 보관 파일 모두 같은 카메라 TF가 기록됐다. 기존 문장은 11/30에만 있었다고 단정하지 않지만 출처를 명확히 했다. `nav_test_11_26`는 좁은 복도가 보이는 준비 기록으로 정확한 장소가 확인되지 않았다. Table 3에서 Setup 1·2로 구분했다. [박스 폭 원표](../../analysis/evidence/box_approach_cues.csv) · [TF 표](../../analysis/evidence/scan_frame_transforms.csv) |
| 강대상 CSV 네 개 | ESM 2에는 범위·목표·현장 판정과 우회전 시점 샘플, 총 4종이 있다. 본문은 용도로 구분해 썼다. LaTeX 소스 ZIP에는 직접 연결된 세 CSV가 있으며 별도 보조자료와 구성 목적이 다르다. |
| Fig. 1과 표 인용 순서 | 수정 전 실제 4쪽에도 +6.5° 뒤 문장 마침표가 있었다. 수평 방위각이 측면도의 각도로 보이는 문제는 실제 있었다. 선택 방위에서 자른 수직 단면이라고 표시해 바닥 방향 화살표가 해당 방위의 방사 거리를 뜻하게 했다. 카메라 장착 피치는 2°로, 선택 픽셀의 시선각과도 구별한다. 기하 수치 2.889 m와 기록 스캔 2.983 m는 동일 시각에서 다시 확인했다. Methods의 Table 5 선인용도 실제였고 조정했다. 처리시간 13.49 ms를 먼저 설명하는 것 자체는 표 번호 인용 위반이 아니다. 그림 캡션 끝의 마침표 생략은 JINT 지침과 맞는다. [JINT 투고 지침](https://link.springer.com/journal/10846/submission-guidelines) |
| 설정·라벨·시간 표기 | 스캔 밴드 시작은 행 120이고 2.18–5.00 m는 비교 구간이다. 59프레임은 두 자료의 31+28이다. 마스크 안정화 기본값은 현재 코드에서 켜져 있지만 11/30 현장 설정·로그에는 꺼짐이 기록됐다. 이를 모든 과거 회차로 소급하지 않는다. Fig. 5·6의 카메라 표시는 녹화 시작 이후이며 캡션에 이를 명시했다. Fig. 6의 0.25 m는 원래 본문에 있었고 캡션에도 반영했다. Fig. 4·5에서 측방 변위는 세로축이다. Fig. 11(c)의 평탄부는 초기 진행방향 바퀴 odom 성분이 거의 일정한 구간이며 실제 차체 정지를 입증하지 않는다. |
| 80개 bag과 선별 편향 | 토픽 인벤토리의 5개 집단(20+17+20+21+2)에서 `/joint_states`는 0건이고 9월 홀 20회의 RGB도 0건이다. 11/27 구름다리 20개 전체가 이 80개 안에 포함된다는 뜻은 아니다. 취소 후 진단 녹화는 별개다. 두 파일럿의 배열은 모두 ESM 2에 있고 2번의 원본 bag은 당시 PC 인벤토리에서 찾지 못했다. 영구 분실로 단정할 수 없다. [토픽 인벤토리](../../analysis/evidence/review_topic_counts.csv) |
| 수식 검증·15분 실측·채택 전망 | 전체 4배치의 IQR은 0.06–3.30 cm이고 정면 3배치의 값은 0.54·1.89·3.30 cm다. 대응 LUT 민감도는 2.26·3.19·5.72 cm/px다. 정면 배치에서 변화 방향이 일치한다. 단위가 다르고 독립 반복 배치와 물리 대응점이 없어 식의 실측 정확도 검증까지 되지 않는다. 렌즈 바로 아래를 영점으로 한 정지 거리 비교에 차축 오프셋은 필요하지 않다. 바닥에 닿은 표적의 동일 접점과 줄자 거리, 방위가 확인되면 해당 배치에서의 오차를 별도로 구할 수 있다. '15분이면 해결'이나 리비전·채택 확률 변화는 검증할 수 없다. [강대상 정지 원표](../../analysis/evidence/lectern_ranges.csv) |
| 기타 편집 지적 | 저널 지침상 본문 그림·표는 각각 번호순 첫 인용을 점검한다. 보조 PDF는 S1–S9이며 S1(c)는 같은 녹화의 약 10.50초 뒤 장면이다. 부록의 모든 세부 패널을 따로 인용하는 의무로 확대하지 않는다. Table 4는 높이×너비를 명시한다. 256×320과 본문의 너비×높이 320×256은 같은 영상이다. Ref. [1]의 논문번호는 PDF에서 정상이며 [10]은 학회 BibTeX에 있는 쪽수 21875–21911을 반영했다. 첫 페이지의 분야 번호도 JINT의 요청사항이다. 후보 그림의 색·범례·플로트 위치는 개별 편집 판단이다. [NeurIPS 원문 서지](https://proceedings.neurips.cc/paper_files/paper/2024/hash/26cfdcd8fe6fd75cc53e92963a656c58-Abstract-Conference.html) |

## 3. Conclusion 변경 전후 전문

### 이전

V-LiDAR turned monocular floor boundaries into usable Nav2 observations in the recorded cart and chair encounters. Filtering stabilized ranges but delayed or suppressed some new returns. With input screening, every multi-frame episode yielded an in-range output in the two replays. That output could appear later than with the deployed filter. Across the bin and lectern encounters, obstacle passage and goal completion could diverge within a single run. The selected scan channel returned a finite range throughout each of the four stationary sampling windows. The field observations support local passage in the documented cases. A physical arrival rate and an absolute obstacle-range accuracy remain open.

### 수정

In the recorded cart and chair encounters, selected floor-boundary pixels could be traced to virtual scan returns and occupied or inflated Nav2 costmap cells. Filtering stabilized ranges at the cost of delayed or lost returns. Screening inputs recovered some multi-frame returns but delayed others by one frame. Across four stationary lectern placements, the selected channel returned an in-range value at all 340 timestamps (IQR 0.06–3.30 cm). Across the three frontal placements, both the observed spread and the modeled range change per pixel increased with distance.

Obstacle passage and Nav2 goal completion diverged in the bridge and hall records. Physical arrival rate, absolute obstacle-range accuracy, and the effect of screening or changing the filter weight on closed-loop navigation remain open. For similar systems, report both the fraction of channel episodes yielding a range and the time to first output. Check wheel-odometry consistency and record passage, software completion, and independently measured arrival separately.

## 4. 회람본과 정식 제출물

- 본문 23쪽, 내부 검토본 25쪽. 본문 그림 1–11, 표 1–7의 번호·첫 인용 순서를 대조했다. 보조 그림 S1–S9의 대상과 Online Resource 1·2를 확인했다. 23쪽 한 면에 선언 제목과 연구비·이해충돌·데이터 접근·저자 기여가 모두 들어간다.
- 소스 ZIP을 단독 컴파일해 저장 PDF의 추출 텍스트와 비교했다. ESM 2의 새 CSV 2개 및 기존 필터 CSV 3개는 새 디렉터리에서 독립 실행한 결과와 바이트 단위로 일치했다.
- 제출 전에는 교신저자와 공저자가 선언·자료 제공 범위·동등 기여·AI 사용 기술 및 단독 투고에 최종 동의하고, 커버레터의 대괄호와 내부 메모를 정리한다. PDF에서는 숨긴 검토용 매크로와 메모가 회람용 LaTeX 소스에 남아 있다. 정식 제출용 소스를 따로 내보내고 다시 컴파일한다. 커버레터에는 IJCAS 거절이 이미 기재됐다. ICCAS 개별 proceedings 서지 확인이 남았다.
- 물리 도착률, 절대 거리 정확도, 필터 변경의 폐루프 주행 효과, 원 체크포인트의 학습 분할은 확인된 범위로 제한한다. 이번 분석에는 추가 주행이 없었다.

### 변경 파일

| 산출물 | 파일 |
| --- | --- |
| 원고·서지 | `JINT/manuscript/main.tex`, `JINT/manuscript/references.bib` |
| 그림·출처 | `JINT/manuscript/figures/pipeline.pdf`, `JINT/manuscript/figures/site_views_archive.pdf`, `JINT/analysis/evidence/site_views_archive.json`, `JINT/analysis/render_pipeline_figure.py`, `JINT/analysis/render_archive_figures.py` |
| 재분석·보조자료 | `JINT/analysis/screening_onsets.py`, `JINT/analysis/build_numeric_supplement.py`, `JINT/analysis/README.md`, `JINT/analysis/evidence/ESM_2.zip` |
| 회람·제출 패키지 | `JINT/JINT_first_draft.pdf`, `JINT/planning/submission/JINT_author_review.pdf`, `JINT/manuscript/JINT_draft_source.zip` |
| 팀 인계 | 이 점검 문서와 `JINT/planning/2026-11-30_plan.md` |
