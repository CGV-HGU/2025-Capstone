# 선택 현장 실험 · 팔각정과 5열람실

[주행 기록표](field_log.csv)는 사이트별 10쌍으로 구성했다. 각 장소에서 AB와 BA가 5쌍씩이다. A는 배포 필터이고 B는 같은 필터에 입력 거리 스크리닝만 적용한다. ID와 예정 순서는 미리 채웠다. 실제 방법, 출발 시각, 외부 영상, 목표 결과 JSON, bag, 종료 사유는 실행한 회차에만 기입한다. 실패와 개입도 같은 분모에 유지한다. 물리 판정은 기존 paired field 분석의 세 가지 값(success, failure, unassessable)과 요건을 따른다. A의 actual_method에는 V-LiDAR, B에는 V-LiDAR screened를 쓴다.

## 녹화

이 도구는 이미 구동한 ROS 2 Humble 스택에서 녹화만 한다. B의 재생 기준 구현은 [range_gated_replay](../../../analysis/audit_filter_settings.py)이다. 현 배포 노드에는 이 모드 선택기가 없다. 실차 B를 구현·설치한 뒤 시작 로그 또는 읽기 전용 파라미터로 실제 모드를 확인할 때 사용한다. 두 파일의 이름만 바꾸어 B로 기입하지 않는다. 각 회차 실행 전 실제 로드된 모델, LUT, Nav2, 드라이버, 정적 TF, 속도·종료 설정을 확인한다. 양쪽에 같은 측정·제어 설정을 적용한다. active 파일은 실제 프로세스가 읽는 설치 경로다.

아래의 대문자 경로는 실제 설치본·부팅 로그에서 확인한 경로로 교체한다. 공통 목록에는 모델 XML/BIN, LUT 두 파일, Nav2 및 드라이버 설정, TF/속도/목표 설정 등 고정할 파일들을 넣는다. 실험 폴더에는 원본 시트의 작업용 사본을 보관한다.

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
cd ~/ros2_ws/JINT/planning/field/screening_ab
session="$HOME/data/screening_ab"
mkdir -p "$session"
cp -n field_log.csv static_log.csv "$session/"
python3 record_ab.py lock --lock "$session/lock.json" \
  --reference-a A_STARTUP_CONFIG --reference-b B_STARTUP_CONFIG --active-file ACTIVE_CONFIG \
  --common MODEL_XML MODEL_BIN COLUMN_LUT RANGE_LUT NAV2_CONFIG DRIVER_CONFIG TF_CONFIG GOAL_CONFIG
python3 record_ab.py check palgakjeong_01_1 --lock "$session/lock.json" --sheet "$session/field_log.csv"
python3 record_ab.py record palgakjeong_01_1 --lock "$session/lock.json" \
  --sheet "$session/field_log.csv" --output "$session/runs"
```

실제 boolean 모드 파라미터가 있으면 마지막 명령에 `--arm-param 파라미터명`을 추가한다. 생략 시 해시와 런타임 파라미터 덤프는 남고 실제 적용 모드는 시작 로그로 별도 확인한다. 시작 전 해시와 토픽 발행자를 검사하고, rosbag2의 구독 시작 로그를 확인한 뒤 기존 목표 클라이언트를 별도로 실행한다. 동일 ID로 기존 폴더를 덮어쓰지 않는다. 예비 녹화는 별도 출력 경로에서 한다. Ctrl+C 후 출력된 bag 경로와 message_counts.json을 시트에 연결한다. /joint_states 등 필수 토픽 0건이면 종료 상태는 오류이고 녹화물은 보존한다. 목표 상태·피드백 토픽은 발행된 경우에만 집계된다. 목표 수락 및 종료 시각은 별도 클라이언트 로그와 함께 확인한다.

## 현장 판독

- **여유거리**는 고정 외부 영상에서 장애물의 바닥 기준 윤곽과 차체 외곽의 바닥 투영 사이 최솟값(m)으로 정한다. 같은 평면의 서로 일직선에 있지 않은 4점 이상으로 보정하고, 별도 기준길이로 오차를 확인한다. 바닥에서 떠 있는 범퍼·의자판의 영상점을 바닥 눈금에 그대로 대입하면 시차가 생긴다. 판독이 어려우면 거리칸을 비우고 이유를 적는다. 여유거리·접촉·개입은 별도 기록한다.
- **시각**은 녹화 시작·끝에서 ROS 기록과 외부 영상 모두에 남는 공통 물리 이벤트를 맞춘다(예: 두 카메라가 동시에 보는 발광 마커). 독립 중간 이벤트로 잔차를 확인하고 가변 프레임률 영상은 실제 PTS를 쓴다. 시스템 시각 화면 촬영만으로 한 프레임 정확도를 보장할 수 없다. 실제 로봇은 보통 use_sim_time=false이며 /clock이 없을 수 있다. /cmd_vel이 헤더 없는 Twist이면 recorder 시각임을 기록한다. 시계 대응과 오차를 확인하기 어려운 회차는 영상 내 여유거리와 종점만 사용한다.
- 양 바퀴 위치, 시작 방향, 표적 방향, 목표 중심을 표시한다. 매 회차 차체가 완전히 정지한 뒤 재배치 전에 차축 중앙–목표 중심 거리(m)를 기록한다. 외부 조명 변화·배터리 변화는 AB/BA 균형으로 줄이되 회차별로 메모한다. 바닥 테이프가 영상의 주행 경계를 바꾸는지도 예비 녹화에서 확인한다. /joint_states 기록은 odom 불일치 진단에 쓰며 패킷 신선도나 차체 이동의 독립 정답을 대신하지 않는다.
- [정지 기록표](static_log.csv)의 5개 배치는 정면 2.50/3.00/4.00 m, 좌우 20도 각 3.00 m이다. 각 배치마다 표적을 완전히 치웠다가 세 번 독립적으로 다시 놓고 렌즈 바닥점에서 표적면까지 반경을 매번 잰다. 배치 후 안정화 구간과 5초 분석 창을 사전 고정해 bag 또는 연속 녹화의 구간으로 기록한다. 차축 기준 전후·좌우 오프셋과 렌즈 바닥높이를 별도 기록한다. 통계에는 배치별 유효율·오차, 재배치 사이 변동 및 이용한 각도 빈을 함께 보존한다.
