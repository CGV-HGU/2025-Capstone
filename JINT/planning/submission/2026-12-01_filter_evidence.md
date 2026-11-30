# 투고 전 검토안 · 단안 스캔의 유효 거리와 Nav2 마킹 거리

회람본 cfc2ba2의 두 이동 파일럿에 대해 사후 분석했다. 원고의 Table 6은 0.1–10 m 원 입력이 연속인 구간에서 첫 0.1–10 m 출력을 비교하고, 나중에 시작 프레임의 원 입력을 5 m 기준으로 분류했다. 아래 질문은 다르다. **같은 방위에서 원 입력이 연속으로 0.1–5 m일 때 실제로 필터 출력도 그 구간에 들어왔는가? 어느 규칙이 먼저 들어왔는가?**

| 파일럿 | 원 입력 지속 | 구간 | 양쪽 출력 | A만 | B만 | 둘 다 없음 | B 빠름 / 동일 / 늦음 (양쪽 출력) |
|---|---|---:|---:|---:|---:|---:|---:|
| 1 | 1프레임 | 351 | 193 | 2 | 17 | 139 | 0 / 193 / 0 |
| 1 | 2프레임 이상 | 1,176 | 1,168 | 0 | 4 | 4 | 74 / 1,094 / 0 |
| 2 | 1프레임 | 120 | 64 | 0 | 0 | 56 | 0 / 64 / 0 |
| 2 | 2프레임 이상 | 617 | 613 | 0 | 0 | 4 | 13 / 600 / 0 |

A는 보관된 배포 필터 출력, B는 0.1–10 m 바깥의 입력을 결측으로 처리한 뒤 같은 필터를 적용한 출력이다. 처음 30프레임은 필터 초기화에 사용했다. 분석 창의 양 경계를 모두 관측한 채널별 구간만 세고, 해당 구간 안에서 첫 적격 출력까지를 입력 취득 시각으로 계산한다. 구간 시작 시 이전 트랙의 값이 남아 있을 수 있다. 양쪽 출력이 있는 다중 프레임 구간에서 B−A 지연차 중앙값과 IQR은 두 영상 모두 0 ms였다. 5 m 경계로 구간을 **다시 나누므로** 이 분모를 10 m 기준 712·380개에서 단순 차감하거나 합산할 수 없다. 서로 인접한 채널·시점은 상관되어 있다. 관측 대상은 거리값이고 개별 물체, 원시 레이저 반사, 셀 등록, 조향 또는 제동 시각을 뜻하지 않는다. 이 두 클립에서 더 빨리 나온 값이 실제로 바람직했는지는 영상 판독과 독립적인 주행 판정이 필요하다.

## 영문 원고 후보

**Introduction에 넣을 기여 세 가지**

- We quantify how temporal filtering changes the continuity and timing of monocular floor-boundary returns by replaying the same inputs under different filter rules.
- In selected cart and chair encounters, we trace image columns to scan-bin minima and compare the recorded returns with costs in nearby cells of the local map.
- We distinguish operator-observed obstacle passage from Nav2 goal completion on retained runs and identify the independent endpoint measurement needed to assess physical arrival.

**Related Work에 넣을 문단**

Recent systems use monocular depth to form local traversability observations for motion control. For example, mono-MORP summarizes depth gradients along virtual lanes for a learned local planner. V-LiDAR presents a different interface to the planner: it converts a segmented floor boundary into a timestamped planar scan that the standard Nav2 obstacle layer can consume. That interface lets us compare filter rules on identical inputs and trace selected image boundaries through their angular bins to the recorded local map. [Lim et al., 2026](https://doi.org/10.1109/LRA.2026.3728308) · [Nav2 Humble obstacle layer](https://api.nav2.org/nav2-humble/html/obstacle__layer_8cpp_source.html)

**Discussion에 넣을 문단**

The choice of output threshold changes the timing comparison. We followed complete episodes in which the raw range in one channel stayed within the reference 5 m marking limit for at least two frames. Both filters produced an output within that limit in 1,168 of 1,176 episodes in the first pilot and 613 of 617 in the second. Among these common episodes, input screening advanced the first such output in 74 and 13 cases, respectively, and left its timing unchanged in the rest. At this threshold the median paired difference was zero in each clip. These counts describe when a numerical range became available to the obstacle layer. Identifying the surface or establishing a change in robot motion requires separate evidence.

**Discussion 요약표 후보 (지면이 필요하면 기존 서술을 대체)**

| Observation | Evidence | Implication for deployment or evaluation |
|---|---|---|
| A distant input can affect a later near-range report. | In one channel the first valid output was 7.38 m at 368 ms. The same channel crossed 5 m at 468 ms. | Report time to the output threshold used by the consuming layer, alongside the fraction of episodes producing an output. |
| Map costs can persist across observations. | In one pilot, two high-cost cells remained for 2.36 s after the last nearby scan endpoint. | Inspect cell history, scan transforms, and wheel feedback when interpreting a near-field cost. |
| A clear request, a new command, and wheel feedback have distinct timestamps. | Eight of nine corridor progress failures were followed by a clear request after 10–19 ms. Commands resumed 40–188 ms and wheel-reported motion 97–268 ms after the request. | Use an explicit event origin and identify the source of motion feedback. |
| Local passage and software completion can diverge. | Two bridge goals were canceled after reported bin passage. Both observed lectern passes lacked a measured endpoint. | Record passage, contact, intervention, Nav2 status, and the final chassis-to-goal distance separately. |

## 채택할 주장과 근거

- 198개 타이밍 표본의 561.39/13.49 = 41.62와 561.39/20.18 = 27.82는 해상도·백엔드가 표기된 **구현별 평균 시간의 비**이다. 27장 박스의 35/35·118/118은 각 클립 안에서 폭 차이가 4 px를 넘는 쌍의 순서 일치이다. 두 결과를 일반 깊이 인지 동급이나 종단간 실시간성으로 확장할 수 없다.
- 57회는 9월 20회와 11월 27일 37회이다. 별도 구름다리 보관본 20회, 팔각정 11월 29일 21회 및 30일 2회까지 산술상 100회지만, 영상·모델·판정 기준과 보존 선택이 다르다. 성능표의 분모는 세션별로 유지한다. 공개 ZIP에서 재생할 수 있는 것은 지정한 분석·배열이다.
- 화이트박스·안전 계층이라는 표현 대신 관측한 연결을 명시한다. 여러 열이 한 스캔 빈의 최솟값에 기여할 수 있고, 코스트맵은 과거 입력과 팽창도 반영한다. 일부 격자는 대조 RGB보다 먼저 기록됐다. 특정 픽셀이 특정 복구 명령을 일으켰다는 판단, 물리 LiDAR와의 우열, VLM 플래너 통합, 기능안전 검증은 이 자료에 없다.
- 0.1 s는 처리 개시 간격 하한, 13.49 ms는 리사이즈부터 투영까지 별도 오프라인 처리시간, 19.25–19.95 ms는 5개 bag의 기록 시각 차이 중앙값 범위(22.84–24.06 ms는 p95), 100/136 ms는 확인 지연 중앙값, 368/468 ms는 하나의 채널이 같은 시작점에서 서로 다른 거리 문턱을 통과한 시각이다. 더해서 종단간 지연이나 제동거리 손실을 계산할 수 없다.
- 시각 자료가 있는 클립만 독립 판독 후보로 삼는다. 11월 26일 파일럿 2의 원 bag은 보관분에서 확인되지 않았다. 다른 날짜의 같은 번호 bag을 대신 쓰지 않는다. 판독 전에는 근거리 출력을 잡음 제거 또는 충돌 방지 성과로 분류하지 않는다.

## 인용의 용도

- 배포 소프트웨어 버전과 단안 IPM 계보의 직접 출처. [Ultralytics v8.3.4](https://github.com/ultralytics/ultralytics/releases/tag/v8.3.4) · [Mallot et al.](https://doi.org/10.1007/BF00201978)
- 정의된 목표·종료 조건으로 평가해야 한다는 근거. 02·07번의 통과 후 취소는 이 연구의 현장 근거다. [Anderson et al.](https://arxiv.org/abs/1807.06757)
- ViNT/NoMaD는 학습된 시각 내비게이션, Kadian은 시뮬레이션과 실차에서 방법들의 순위, Furgale는 센서의 시공간 보정을 다룬다. 모두 이번 Nav2 기록 순서나 회피 실패의 원인을 검증한 연구와는 질문이 다르다. RPP는 이 로봇에서 쓴 DWB와 다른 컨트롤러다. [ViNT](https://general-navigation-models.github.io/vint/) · [NoMaD](https://general-navigation-models.github.io/nomad/) · [Kadian et al.](https://arxiv.org/abs/1912.06321) · [Furgale et al.](https://www.research-collection.ethz.ch/items/487b06bb-dcbe-411d-ab46-8580147273ac) · [Macenski et al.](https://arxiv.org/abs/2305.20026)

[구간별 CSV](../../analysis/evidence/marking_range_episodes.csv) · [집계표](../../analysis/evidence/marking_range_summary.csv) · [재생 코드](../../analysis/marking_range_replay.py)

기존 회람본의 Online Resource 2만 사용할 때는 ZIP을 빈 폴더에 풀고 새 재생 코드를 그 폴더에 복사한 다음 실행한다.

```bash
python3 marking_range_replay.py --inputs . --output-dir reproduced
```
