# 에이전트가 동행하는 OMO-R1 현장 파일럿

운영자가 로봇 옆에서 배치와 실제 움직임을 보고, 에이전트가 로봇 PC에서 ROS 2·녹화·목표·저장을 맡을 때 쓰는 절차다. **“4 m에 있어, 확인해”는 정지 측정 한 건, “1번 주행 시작”은 목표 한 개, “끊어줘”는 현재 회차의 즉시 중단**으로 처리한다. 교수님 회신을 기다리는 정지 실측이나 다음 주행은 이 문서를 읽는 것만으로 시작되지 않는다.

## 1. 처음 들어온 에이전트가 알아야 할 것

| 현장 운영자 | 에이전트 |
| --- | --- |
| 표적을 놓고 줄자 영점·방위·실측값을 알려준다. 출발 위치와 진행 방향, 리모컨 상태, 통행 공간, 비상정지 수단을 확인한다. 위험하면 채팅 응답을 기다리지 않고 현장에서 즉시 정지한다. | 연결한 장비와 ROS 환경을 확인한다. 각 지시마다 한 배치 또는 한 회차만 실행한다. 시작·중단·저장 확인을 구분해 짧게 보고한다. |
| 통과·접촉·개입을 관찰하고, 정지 직후 차체를 옮기기 전에 차축 중앙에서 표시한 목표 중심까지 잰다. | 관찰값과 소프트웨어 결과를 같은 ID로 연결한다. 미관찰은 `unknown`, 미실측 숫자 칸은 공란과 사유로 남긴다. |

- **실행 위치.** 실차 러너·드라이버·ROS 설치본은 로봇 PC의 `/home/cgv/ros2_ws`, 논문·분석·계획은 `/home/cgv/jint-review-dec01`에 있다. 논문 체크아웃에는 `scripts/run_trial.sh`가 없다. SSH라면 기존에 승인된 로봇 PC 연결에서 실행하고, `hostname`과 설치 경로를 확인한다. 개발 PC에서 다른 로봇의 ROS 그래프에 연결된 채 주행시키지 않는다.
- **한 회차의 작업 상태.** 현장 폴더에 `trial_id, mode, bag_path, result_json, 작업 터미널 ID, 단계, 마지막 지시와 시각(KST)`를 남긴다. 단계는 준비 → 녹화 중 → 목표 수락(주행 시) → 종료·저장 중 → 저장 확인 순이다. 다른 에이전트가 이어받으면 이 기록과 현재 프로세스를 먼저 대조한다. 통신이 끊긴 뒤 같은 ID로 목표를 다시 보내면 두 번 출발할 수 있다.
- **터미널 두 개.** 한 개는 러너 또는 녹화기를 전경에 두고, 다른 한 개에서 상태를 읽는다. 기동한 ROS 스택도 별도 터미널에서 유지한다. Codex류 도구는 `tty=true`, 짧은 최초 대기(예: 500 ms)로 실행하고 반환받은 세션 ID를 보관한다. 이후 짧게 로그를 조회하면서 운영자의 중단 지시를 받는다. 에이전트 교대·SSH 재접속이 예정되면 로봇 PC의 `tmux` 창을 사용한다. `tmux list-panes -a -F '#{session_name}/#{window_name} #{pane_id} #{pane_current_command}'`로 실제 pane ID를 기록하면 새 터미널에서도 회차를 찾을 수 있다.
- **첫 합의.** 장소, 정지/주행, 장애물, 주행이라면 목표 거리·종료 시간·판정 기준을 세션당 한 번 정한다. 같은 조건에서 “2번 ㄱㄱ”라고 하면 전 회차 저장과 재배치를 확인한 뒤 2번만 시작한다. 11월 30일에는 10 m, 제한 없음이었고 런타임 기본값은 90초다. 새로운 세션은 합의한 값을 명시한다.

현장 메모 한 줄 예시는 `01 | nav | 목표 수락 17:01 KST | pane %7 | bag …/nav_<ID> | json …/<ID>.json | 관찰자 현장 대기`다. 중단 요청·차체 정지·bag 마감 시각을 차례대로 추가한다. 공동 작업 중에는 한 에이전트만 실차에 명령을 보낸다.

## 2. 로봇 PC 준비와 읽기 전용 점검

새 Bash 터미널마다 ROS 환경을 읽는다. 준비한 정상 스택이 이미 있으면 그대로 쓴다.

```bash
hostname
source /opt/ros/humble/setup.bash
source /home/cgv/ros2_ws/install/setup.bash
cd /home/cgv/ros2_ws
test -x scripts/run_trial.sh && ./scripts/run_trial.sh --help
df -h "$HOME/data/bags"
ros2 node list
ros2 topic list -t
printf 'ROS_DOMAIN_ID=%s\n' "${ROS_DOMAIN_ID:-0}"
```

- **정지 측정**은 살아 있는 `/camera/image_raw`와 `/scan`이 우선이다. 센서가 보이는지와 새 메시지가 오는지를 각각 확인한다. 아래 두 명령에서 반환되는 것은 영상·스캔 원본 대신 헤더다. 지연이 크면 다시 읽어 시각이 갱신되는지 본다.
- **주행**은 여기에 `/odom`, `map → base_link`, `/navigate_to_pose` 액션 서버가 필요하다. `/cmd_vel` 발행자와 리모컨의 실제 조작 상태를 대조하고, 현장 정지 중 odom이 움직이거나 TF가 끊기면 원인을 확인한 뒤 출발한다. 휠 진단이 목적이면 `/joint_states` 발행 및 **녹화 목록**도 확인한다. 기본 `nav` 녹화 목록에는 이 토픽이 없다.

```bash
timeout 6s ros2 topic echo /camera/image_raw --once --field header --qos-reliability best_effort
timeout 6s ros2 topic echo /scan --once --field header --qos-reliability best_effort
ros2 param get /floor_detector_node model_variant
ros2 param get /floor_detector_node enable_mask_stabilizer
# 아래는 주행 준비 시
ros2 action info /navigate_to_pose
ros2 topic info /cmd_vel --verbose
timeout 5s ros2 topic echo /odom --field twist.twist --qos-reliability best_effort
timeout 5s ros2 run tf2_ros tf2_echo map base_link
```

`timeout`으로 끝낸 연속 조회는 종료 전 출력된 시각·값을 확인한다. 모델은 요청 파라미터와 시작 로그의 실제 로드 경로를 함께 기록한다. 팔각정 원 모델 조건은 `default`, `best_openvino_model`, 마스크 안정화 `False`였다. 이 조건으로 스택 기동이 필요한 현장에서는 설치 환경을 읽은 별도 터미널에서 아래 런치를 사용한다. 동일 노드가 이미 동작하면 중복 기동을 피한다. [현장 런치](palgakjeong.launch.xml) · [검출기 설정](palgakjeong_detector.yaml)

```bash
ros2 launch /home/cgv/jint-review-dec01/JINT/planning/field/palgakjeong.launch.xml
```

세션 최초 한 번, 로봇 PC의 작업 터미널에서 아래처럼 새 이름과 기록 폴더를 만든다. `pilot_session`, `pilot_dir`의 **실제 값**을 기록한다. 다른 터미널이나 교대 에이전트는 기록된 값을 다시 설정한다. 날짜를 다시 생성하면 다른 세션이 된다.

```bash
pilot_session="palgak_$(TZ=Asia/Seoul date +%Y%m%d_%H%M%S)"
pilot_dir="$HOME/data/jint/$pilot_session"
mkdir -p "$HOME/data/jint" "$HOME/data/bags" "$HOME/data/trial_outcomes"
mkdir "$pilot_dir" && printf 'session=%s\nfield_dir=%s\n' "$pilot_session" "$pilot_dir"
```

## 3. “정면 4 m야. 확인해줘” — 정지 한 배치

1. 운영자가 실제 줄자값, 렌즈 직하 바닥점에서 표적 앞면 하단까지의 반경, 좌우 방위를 말하면 그대로 적는다. “대략 2.95 m”에는 근사값임을 표시한다. 전방 2.8 m·오른쪽 1 m가 같은 원점 기준이면 성분으로 계산한 반경은 약 2.97 m, ROS 방위는 약 −19.7°다(왼쪽이 양수). 별도로 줄자로 잰 2.95 m는 실측란에 그대로 남긴다. GT 측정이라면 평평한 바닥에 밀착한 표적과 독립 재배치 번호를 기록한다.
2. 로봇과 표적이 멈춘 뒤 아래처럼 **녹화기만** 켠다. 짧은 ID는 작업표의 배치·반복 행에 대응시킨다. `Subscribed to topic`과 수신 상태를 확인하고, 사람이 화면 밖에 나간 뒤 분석 창을 포함해 기록한다. 11/30 재검산은 bag 시작 후 `[2,12) s`, 새 15행 계획은 안정화 후 `[2,7) s`다. 배치가 늦게 안정됐다면 기준 시각을 기록한다.
3. 예를 들어 15초를 확보한 뒤 이 녹화기 전경에 **Ctrl+C 한 번**을 보내고 종료를 기다린다. “2.5 m로 옮겼어”가 도착했을 때 이전 배치가 아직 녹화 중이었다면 이동 시각을 남기고 새 배치를 새 ID로 녹화한다.

```bash
placement=static_3_1
bag_path="$HOME/data/bags/vlidar_${pilot_session:-}_${placement}"
if [[ -z "${pilot_session:-}" || ! -d "${pilot_dir:-}" ]]; then
  printf '세션 ID와 기록 폴더를 먼저 지정하세요.\n'
elif test -e "$bag_path"; then
  printf '이미 존재하는 배치 경로 %s\n' "$bag_path"
else
  ros2 bag record -o "$bag_path" /camera/image_raw /scan /camera/camera_info /tf /tf_static
fi
```

주행 스택과 `/odom`까지 이미 동작하면 현장 러너의 `--mode vlidar --no-goal --duration 15 --no-json --no-bringup --no-rviz`도 사용할 수 있다. 러너는 정지 모드에서도 `/odom` 발행자를 준비 조건으로 검사한다. 11/30 정지 원본처럼 카메라와 스캔만으로 확인할 때는 위 녹화 경로로 충분하다.

**현장 회신.** “녹화 끝” 뒤에는 §6에서 파일을 열고, 목표 방위의 유효/전체·중앙값·동일 취득 시각 RGB 수를 보고한다. 가능한 경우 해당 RGB에서 표적 앞면 하단이 방위선과 만나는지도 확인한다. 확인 전에는 `RGB 정렬 미확인`으로 둔다. 단일 빈의 유효 반환만으로 실제 표적까지의 거리 정확도를 판정할 수 없다.

## 4. “배치했고 리모컨 껐어. 1번 주행 시작” — 한 번만 출발

현장 운영자가 주행 공간을 보고 정지 수단을 잡은 상태에서 시작한다. 세션의 목표 거리와 시간은 러너 터미널에서 `pilot_distance_m`, `pilot_timeout_s`에 지정한다(예: 합의값이 10 m·90초면 각각 `10`, `90`). `0`은 제한 없음이다. 런타임의 목표는 **출발 자세 기준 상대 목표**이며, 현장 독립 종점은 바닥에 따로 표시한다.

```bash
trial_no=01
trial_id="${pilot_session:-}_${trial_no}"
bag_path="$HOME/data/bags/nav_$trial_id"
result_json="$HOME/data/trial_outcomes/$trial_id.json"
if [[ -z "${pilot_session:-}" || ! -d "${pilot_dir:-}" || -z "${pilot_distance_m:-}" || -z "${pilot_timeout_s:-}" ]]; then
  printf '세션 ID·기록 폴더·합의한 거리 및 제한시간을 먼저 지정하세요.\n'
elif test -e "$bag_path" || test -e "$result_json"; then
  printf '이미 사용한 회차 ID %s\n' "$trial_id"
else
  /home/cgv/ros2_ws/scripts/run_trial.sh --name "$trial_id" --trial-id "$trial_id" \
    --mode nav --distance "$pilot_distance_m" --timeout "$pilot_timeout_s" \
    --out-json "$result_json" --no-bringup --no-rviz
fi
```

- `--no-bringup`은 기존 스택을 사용한다. 주행 모드에서 러너는 기본적으로 **활성 목표 일괄 취소 → 정지 → odom 원점·코스트맵 리셋**을 시도한 뒤 녹화를 시작한다. 첫 실행 전 장비가 이 실험 단독 사용 중인지 확인한다. 리셋 실패나 활성 목표의 상태가 불분명하면 해당 로그를 보존한다.
- 러너는 bag DB 생성·녹화 프로세스 생존을 확인하고 대기한 뒤 목표를 보낸다. `Goal accepted!`가 보이면 “01 목표 수락, 녹화 중”이라고 보고한다. `Distance remaining`은 Nav2의 추정값이다. 클라이언트가 `using origin (0, 0)` 경고를 내면 현재 TF 확인에 실패한 상태에서 목표를 보낼 수 있으므로 즉시 중단 절차를 따른다.
- 새 상태를 확인할 땐 별도 터미널을 사용한다. 상태 조회를 위해 러너를 다시 실행하면 새 목표·리셋이 발생할 수 있다. 타임아웃, 리셋 실패, 운용자 취소, 접촉, 외부 방해를 각각 기록한다. 재시도는 원래 행과 파일을 유지하고 새 ID에 시도 사유를 연결한다.
- 필터 A/B나 휠–odom 대조가 **이번 목적**이면 기본 러너의 토픽 목록을 확인한 뒤 전용 녹화 절차를 선택한다. `record_ab.py`는 설정 해시와 `/joint_states` 등을 확인해 녹화만 한다. 별도 목표 클라이언트와 조합하며, 일반 러너까지 동시에 띄워 이중 녹화·리셋·목표 전송을 만들지 않는다. [A/B 녹화 절차](screening_ab/README.md)

## 5. “실패했어, 지금 끊어줘” — 정지가 먼저

1. **현재 주행 전경에 즉시 Ctrl+C를 보낸다.** 확인 질문이나 파일 검사보다 먼저 한다. 위험하거나 통신이 끊겼으면 현장 운영자가 즉시 물리 정지한다. Codex류 도구는 저장해 둔 해당 PTY에 인터럽트 문자(U+0003)를 한 번 쓴다. tmux라면 미리 기록한 정확한 pane에서 `tmux send-keys -t "$pilot_pane" C-c`를 쓴다. 동일 ID의 프로세스와 pane을 확인해 다른 회차나 스택으로 신호가 가지 않게 한다.
2. 목표 수락 후 실행 중인 `test_avoidance_goal.py`는 인터럽트에서 보유한 목표 핸들로 취소를 요청하고 0 속도 명령을 낸다. **취소 요청, Nav2 최종 상태, 현장 차체 정지**를 각각 확인한다. 운영자에게 정지 보고를 받고 별도 터미널에서 아래 상태·속도를 확인한다. 상태 배열에는 과거 목표도 남으므로 해당 목표 UUID와 수락 시각을 맞춘다. ROS 액션 상태 2는 실행 중, 3은 취소 중, 4·5·6은 완료·취소·중단이다.
3. 초기화 도중 끊었거나 원 PTY를 잃었으면 결과 JSON이 없을 수 있다. 현장은 정지를 유지하고, 남은 러너가 뒤늦게 목표를 보낼 수 있는지도 확인한다. 목표가 여전히 활성이고 해당 회차 UUID를 식별할 수 있으면 그 목표만 취소한다. UUID·단말을 특정할 수 없으면 현장 정지 상태에서 운영자와 복구한다. JSON의 `CANCELED`는 이 클라이언트가 중단 경로를 밟았음을 기록하므로 서버 응답·차체 정지의 독립 증거로 사용하지 않는다.
4. 러너가 녹화기를 닫고 zstd·메타데이터를 마칠 때까지 기다린다. 러너 구현상 압축 대기가 최대 90초일 수 있다. 이때는 “주행 중단, bag 마감 중”으로 보고한다. DB 파일을 지우거나 전원을 내리는 작업은 마감 후에 한다. 정지 녹화만 하던 중이었다면 해당 녹화기만 마감하면 된다.

**해당 목표만 별도로 취소할 때.** 원래 터미널에서의 인터럽트가 전달되지 않았고 현장 차체 정지를 확보한 경우, 아래 상태 조회에서 이 회차로 확인한 UUID 16바이트로 취소 서비스를 호출할 수 있다. `goal_uuid`에는 상태 메시지의 실제 배열(대괄호 포함)을 넣는다. 0으로만 된 UUID는 다른 목표까지 취소할 수 있어 아래에서 거른다. 서비스의 `goals_canceling` 뒤에도 해당 UUID가 최종 상태로 바뀌는지 확인한다.

```bash
timeout 5s ros2 topic echo /navigate_to_pose/_action/status --once --qos-profile action_status_default
timeout 5s ros2 topic echo /cmd_vel
timeout 5s ros2 topic echo /odom --field twist.twist --qos-reliability best_effort
```

```bash
python3 - "${goal_uuid:?이 회차로 확인한 UUID 배열}" <<'PY'
import json, subprocess, sys

uid = json.loads(sys.argv[1])
if not isinstance(uid, list) or len(uid) != 16 or not all(type(v) is int and 0 <= v <= 255 for v in uid) or not any(uid):
    raise SystemExit("use the 16-byte nonzero ID of this trial's active goal")
request = {"goal_info": {"goal_id": {"uuid": uid}, "stamp": {"sec": 0, "nanosec": 0}}}
subprocess.run(["ros2", "service", "call", "/navigate_to_pose/_action/cancel_goal",
                "action_msgs/srv/CancelGoal", json.dumps(request)], check=True, timeout=6)
PY
```

## 6. “rosbag 저장했어?” — 파일을 열어 대답

먼저 해당 터미널에서 실제 `bag_path`와, 주행이면 `result_json`을 복구한다. 러너 종료 코드나 폴더가 보인다는 사실만으로 저장 완료를 보고하지 않는다. 아래 검사는 닫힌 원본을 읽기만 한다. `pilot_mode`는 정지면 `static`, 주행이면 `nav`로 지정한다.

```bash
ros2 bag info "$bag_path"
python3 - "$bag_path" "${pilot_mode:?static 또는 nav 지정}" <<'PY'
from pathlib import Path
import sys, yaml

bag, mode = Path(sys.argv[1]), sys.argv[2]
if mode not in {"static", "nav"}:
    raise SystemExit("mode must be static or nav")
info = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
files = [bag / name for name in info["relative_file_paths"]]
if not files or any(not p.is_file() or not p.stat().st_size for p in files):
    raise SystemExit("missing or empty bag storage file")
counts = {t["topic_metadata"]["name"]: t["message_count"] for t in info["topics_with_message_count"]}
required = ["/camera/image_raw", "/scan"]
if mode == "nav":
    required += ["/odom", "/cmd_vel"]
print(bag, "duration_s", info["duration"]["nanoseconds"] / 1e9, "messages", info["message_count"])
for topic in required:
    print(topic, counts.get(topic, 0))
if info["duration"]["nanoseconds"] <= 0 or any(counts.get(t, 0) == 0 for t in required):
    raise SystemExit("incomplete recording: retain attempt and report missing data")
PY
```

- 주행이면 `python3 -m json.tool "$result_json"`을 열어 `trial_id`, `goal_accepted_time_ns`, `result_or_cancel_time_ns`, `goal_end_event`, `nav_status`를 확인한다. 필요 토픽이 0건이거나 JSON이 누락돼도 bag 자체의 저장 여부, 기록에 쓸 수 있는 항목, 누락 사유를 나눠 보고한다. 코스트맵 분석이면 `/local_costmap/costmap`·`/tf`, 휠 진단이면 `/joint_states`의 양수 건수도 따로 확인한다.
- 종료 직후 운영자에게 통과·접촉·수동 개입·재배치 전 종점 실측·외부 영상 ID를 받아 기록한다. “통과했다”는 답만 있으면 접촉·개입은 각각 묻거나 `unknown`으로 남긴다. **Nav2 완료와 차축의 물리 도착은 별도 칸**이다. 기존 양식 사용 시 예약돼 있는 11월 ID는 새 세션 ID로 바꾼 작업 사본에 적는다. [주행 판정 양식](2026-11-28_hall_confirmation_sheet.csv) · [정지 15배치 양식](screening_ab/static_log.csv)
- 11/30 정지 절차처럼 `[2,12) s`에 발표된 스캔을 빠르게 검산하려면 아래 예시를 쓴다. ROS 방위는 정면 `0`, 왼쪽 `+20`, 오른쪽 `-20`이다. `rgb_matched_scans`는 동일한 취득 시각의 RGB가 있는 스캔 수다. 새 GT 15배치의 `[2,7) s`·독립 ROI·재배치별 오차 분석은 [현재 수정 계획](../2026-12-02_revision_plan.md)에 따른다.

```bash
python3 - "$bag_path" "${bearing_deg:?실제 검사할 ROS 방위각}" <<'PY'
from pathlib import Path
from statistics import median
import sys

sys.path.insert(0, "/home/cgv/jint-review-dec01/JINT/analysis")
from static_range_results import scan_window

stats, valid, full_window = scan_window(Path(sys.argv[1]), float(sys.argv[2]))
print(stats, "full_window", full_window, "median_m", median(valid) if valid else None)
PY
```

**방위가 실제로 어느 물체를 가리켰는지 확인하는 법.** 아래는 정지 분석 창 안에서 스캔과 취득 시각이 같은 RGB 한 장을 골라 현장 폴더에 저장한다. `qc_end_s=7`은 새 정지 계획, `12`는 11/30 재검산용이다. 출력된 JPG를 열어 표적 앞면·바닥 접점·가림을 보고한다. 이 배포본은 발행 시 채널 순서를 뒤집는다. ROS 스캔 인덱스가 `i`이면 `col_to_ch_lut.npy`에서 값이 `len(ranges) - 1 - i`인 열들을 찾고, 원본 이미지 너비에 맞게 320열 기준에서 환산해 검사 방위가 지나는 위치를 본다. 논문 GT용 ROI는 두 모델의 출력값을 보기 전에 정한다.

```bash
python3 - "$bag_path" "${pilot_dir:?현장 기록 폴더}" "${qc_end_s:?7 또는 12}" <<'PY'
import sys
from pathlib import Path
import cv2
from cv_bridge import CvBridge
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image

sys.path.insert(0, "/home/cgv/jint-review-dec01/JINT/analysis")
from bag_sqlite import bag_messages, bag_metadata
from scan_recorder_timing import IMAGE, SCAN, header_timestamp

bag, out, end_s = Path(sys.argv[1]), Path(sys.argv[2]), int(sys.argv[3])
if end_s not in (7, 12):
    raise SystemExit("choose the agreed recording window")
info = bag_metadata(bag)
start = info["starting_time"]["nanoseconds_since_epoch"]
window = (start + 2_000_000_000, start + end_s * 1_000_000_000)
stamps = {header_timestamp(p) for _, _, p in bag_messages(bag, info, (SCAN,), window, payload_bytes=12)}
stamps.discard(0)
middle = sum(window) // 2
best = None
for _, _, payload in bag_messages(bag, info, (IMAGE,), window):
    stamp = header_timestamp(payload[:12])
    if stamp in stamps and (best is None or abs(stamp - middle) < abs(best[0] - middle)):
        best = (stamp, payload)
if best is None:
    raise SystemExit("no RGB and scan pair with the same acquisition timestamp")
filename = out / f"{bag.name}_rgb_{best[0]}.jpg"
image = CvBridge().imgmsg_to_cv2(deserialize_message(best[1], Image), "bgr8")
if not filename.is_file() and not cv2.imwrite(str(filename), image):
    raise SystemExit("RGB preview could not be written")
print(filename)
PY
```

**지난 회차로 보는 보고 예시.** 11/30 팔각정 02는 종료된 bag에 RGB 4,022건·스캔 1,122건·odom 5,019건·속도명령 2,603건이 있다. JSON은 `CANCELED / operator_interrupt`다. 운영자 기록은 “강대상 통과, 우측 이탈 후 개입, 접촉 미상, 종점 미실측”이다. 이 정도로 확인했으면 저장 여부와 실험 결과를 한 번에 정확히 답할 수 있다. [두 주행 현장 판정](../../analysis/evidence/lectern_field.csv)

## 7. 회차 종료와 에이전트 교대

- “다음 거 해” → 직전 회차를 저장·판정하고 운영자가 재배치한 뒤 새 회차 하나를 연다. “철수해도 돼?” → 실제 시작 ID, 완결된 bag/JSON, 현장 관찰·종점·영상, 정지 배치별 줄자값을 맞춰 **지금 옮기면 복원할 수 없는 값**을 먼저 알려준다. 목표 개수 대비 실제 확보 건수를 함께 보고한다.
- 연결이 바뀌면 새 에이전트는 현장 메모의 활성 ID·pane·마지막 지시·저장 경로를 확인한다. 살아 있는 녹화나 목표가 있으면 그 상태부터 이어받는다. 실험 종료 후에는 자신이 올린 스택과 공유 스택을 구분해 현장 운영자와 종료 범위를 맞춘다. 원 bag과 실패·중단 회차는 그대로 보존한다.
- 새 에이전트에 보낼 문장 — “이 파일을 읽고 로봇 PC에서 파일럿을 맡아줘. 내가 거리·배치를 말하면 정지 녹화와 검산, ‘N번 주행 시작’이면 한 회차, ‘끊어’면 해당 목표 즉시 중단과 저장 확인을 해줘. 회차별 bag 경로·메시지 수·목표 결과·현장 판정을 알려줘.”
