#!/bin/bash
# ==============================================================================
# V-LiDAR / OMO-R1 단일 명령 자율주행 실험 통합 러너 (All-in-One Trial Runner)
# ==============================================================================
# 기존 3개 터미널 작업(로봇 스택 기동 + Rosbag 녹화 + Nav2 목표 전송/JSON 저장)을
# 하나의 명령으로 순차·자동 실행합니다.
#
# 사용 예시:
#   # 1) 기본 10m 주행 실험 (로봇 스택 자동 감지: 없으면 기동 후 종료, 있으면 재사용)
#   ./scripts/run_trial.sh --name pilot_placeA_S1_01
#
#   # 2) 실측 lidar_x_offset 지정 + 스택 유지 (연속 회차 실험 시 매번 재기동 생략)
#   ./scripts/run_trial.sh --name placeA_S1_01 --lidar-x-offset -0.50 --keep-bringup
#
#   # 3) 코너/목표/타임아웃/녹화모드 지정
#   ./scripts/run_trial.sh --name corner_01 --corner left -t 90 --mode nav
#
#   # 4) 정적 클립(D1/D2) 녹화만 (목표 전송 없이 10초 녹화 등)
#   ./scripts/run_trial.sh --name static_d1_2p5m --mode vlidar --no-goal --duration 10
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

source /opt/ros/humble/setup.bash
if [ -f "$WS_DIR/install/setup.bash" ]; then
  source "$WS_DIR/install/setup.bash"
fi

# 기본값
TRIAL_NAME=""
BAG_MODE="nav"
BAG_BASE_DIR="$HOME/data/bags"
NO_BAG="false"

TRIAL_ID=""
OUT_JSON=""
NO_JSON="false"

GOAL_X="10.0"
GOAL_Y="0.0"
GOAL_ANGLE="0.0"
GOAL_DISTANCE=""
GOAL_CORNER=""
TIMEOUT_SEC="90.0"
NO_GOAL="false"
STATIC_DURATION="10.0"

BRINGUP_POLICY="auto"   # auto | force | never
KEEP_BRINGUP="false"
RESET_IF_REUSED="true"
USE_RVIZ="true"
ENABLE_GUI="false"
LIDAR_X_OFFSET="-0.55"
USE_OPENVINO="true"
INFERENCE_DEVICE="CPU"
WAIT_READY_SEC="45"
SETTLE_SEC="2.0"

usage() {
  cat <<'EOF'
사용법: run_trial.sh [옵션] [세션이름]

[세션 / 저장 옵션]
  -n, --name <이름>           실험 세션 이름 (기본: trial_YYYYmmdd_HHMMSS)
  -m, --mode <모드>           rosbag 모드: nav | vlidar | minimal (기본: nav)
      --no-bag                rosbag 녹화 생략
      --bag-dir <경로>        rosbag 저장 상위 폴더 (기본: ~/data/bags)
      --trial-id <ID>         JSON에 기록할 trial_id (기본: 세션 이름)
      --out-json <경로>       결과 JSON 경로 (기본: ~/data/trial_outcomes/<이름>.json)
      --no-json               결과 JSON 저장 생략

[Nav2 주행 목표 옵션]
  -x <m>                      전진 목표 거리 (기본: 10.0)
  -y <m>                      횡방향 목표 거리 (+좌/-우, 기본: 0.0)
  -a, --angle <deg>           목표 헤딩 각도 (기본: 0.0)
  -d, --distance <m>          직진 거리 단축 옵션 (-x <m>)
      --corner <left|right>   코너 프리셋
  -t, --timeout <sec>         주행 제한시간 초 (기본: 90.0, 0: 제한 없음)
      --no-goal               목표 전송 없이 녹화만 수행 (정적 클립용)
      --duration <sec>        --no-goal 시 녹화 유지 시간 초 (기본: 10.0)

[로봇 스택 / 런치 옵션]
      --with-bringup          기존 프로세스 정리 후 로봇 스택 새로 기동
      --no-bringup            이미 실행 중인 로봇 스택만 사용 (미실행 시 오류)
      --keep-bringup          이번 실행에서 기동한 로봇 스택을 종료하지 않고 유지
      --no-reset              기존 스택 재사용 시 자동 상태 리셋(/reset_odom 등) 생략
      --rviz                  RViz2 GUI 포함 실행 (기본값)
      --no-rviz               RViz2 GUI 끄기 (헤드리스 모드)
      --gui                   OpenCV 바닥 인식 창 표시 (enable_gui:=true)
      --lidar-x-offset <m>    base_link->lidar_link X 오프셋 (기본: -0.55)
      --openvino <true|false> OpenVINO 사용 여부 (기본: true)
      --device <DEV>          OpenVINO 추론 디바이스 (기본: CPU)
      --wait-ready <sec>      스택 준비 대기 최대 시간 (기본: 45)
      --settle <sec>          녹화 시작 후 목표 전송 전 대기 시간 (기본: 2.0)
  -h, --help                  도움말 출력
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -n|--name) TRIAL_NAME="$2"; shift 2 ;;
    -m|--mode) BAG_MODE="$2"; shift 2 ;;
    --no-bag) NO_BAG="true"; shift ;;
    --bag-dir) BAG_BASE_DIR="$2"; shift 2 ;;
    --trial-id) TRIAL_ID="$2"; shift 2 ;;
    --out-json) OUT_JSON="$2"; shift 2 ;;
    --no-json) NO_JSON="true"; shift ;;
    -x) GOAL_X="$2"; shift 2 ;;
    -y) GOAL_Y="$2"; shift 2 ;;
    -a|--angle) GOAL_ANGLE="$2"; shift 2 ;;
    -d|--distance) GOAL_DISTANCE="$2"; GOAL_X="$2"; GOAL_Y="0.0"; GOAL_ANGLE="0.0"; shift 2 ;;
    --corner)
      GOAL_CORNER="$2"
      if [ "$GOAL_CORNER" = "left" ]; then
        GOAL_X="4.0"; GOAL_Y="3.0"; GOAL_ANGLE="90.0"
      elif [ "$GOAL_CORNER" = "right" ]; then
        GOAL_X="4.0"; GOAL_Y="-3.0"; GOAL_ANGLE="-90.0"
      fi
      shift 2
      ;;
    -t|--timeout) TIMEOUT_SEC="$2"; shift 2 ;;
    --no-goal) NO_GOAL="true"; shift ;;
    --duration) STATIC_DURATION="$2"; shift 2 ;;
    --with-bringup) BRINGUP_POLICY="force"; shift ;;
    --no-bringup) BRINGUP_POLICY="never"; shift ;;
    --keep-bringup) KEEP_BRINGUP="true"; shift ;;
    --no-reset) RESET_IF_REUSED="false"; shift ;;
    --rviz) USE_RVIZ="true"; shift ;;
    --no-rviz) USE_RVIZ="false"; shift ;;
    --gui) ENABLE_GUI="true"; shift ;;
    --lidar-x-offset) LIDAR_X_OFFSET="$2"; shift 2 ;;
    --openvino) USE_OPENVINO="$2"; shift 2 ;;
    --device) INFERENCE_DEVICE="$2"; shift 2 ;;
    --wait-ready) WAIT_READY_SEC="$2"; shift 2 ;;
    --settle) SETTLE_SEC="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    -*)
      echo "❌ 알 수 없는 옵션: $1" >&2
      usage >&2
      exit 2
      ;;
    *)
      if [ -z "$TRIAL_NAME" ]; then
        TRIAL_NAME="$1"
        shift
      else
        echo "❌ 알 수 없는 위치 인자: $1" >&2
        usage >&2
        exit 2
      fi
      ;;
  esac
done

if [ -z "$TRIAL_NAME" ]; then
  TRIAL_NAME="trial_$(date +%Y%m%d_%H%M%S)"
fi
if [ -z "$TRIAL_ID" ]; then
  TRIAL_ID="$TRIAL_NAME"
fi
if [ "$NO_JSON" = "false" ] && [ -z "$OUT_JSON" ]; then
  OUT_JSON="$HOME/data/trial_outcomes/${TRIAL_NAME}.json"
fi
if [ "$USE_RVIZ" = "true" ] && [ -z "${DISPLAY:-}" ]; then
  echo "⚠️  DISPLAY 환경변수가 없어 RViz2를 비활성화합니다 (use_rviz:=false)."
  USE_RVIZ="false"
fi

BAG_PID=""
ACTIVE_BAG_DIR=""
BAG_VERIFIED="pending"
BRINGUP_PID=""
STARTED_BRINGUP="false"
CLEANED_UP="false"

check_stack_ready() {
  local timeout_s="$1"
  local need_nav="$2"
  local watch_pid="${3:-}"
  python3 - "$timeout_s" "$need_nav" "$watch_pid" <<'PY'
import os, sys, time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose

timeout_s = float(sys.argv[1])
need_nav = (sys.argv[2] == "true")
watch_pid = int(sys.argv[3]) if len(sys.argv) > 3 and sys.argv[3] else None

rclpy.init()
node = Node("_trial_readiness_probe")
client = ActionClient(node, NavigateToPose, "navigate_to_pose") if need_nav else None
deadline = time.monotonic() + timeout_s
ok = False
missing = []

try:
    while True:
        if watch_pid is not None:
            try:
                os.kill(watch_pid, 0)
            except OSError:
                print("LAUNCH_EXITED", file=sys.stderr)
                sys.exit(2)

        rclpy.spin_once(node, timeout_sec=0.1)
        scan_ok = node.count_publishers("/scan") > 0
        odom_ok = node.count_publishers("/odom") > 0
        nav_ok = True if not need_nav else client.server_is_ready()

        missing = []
        if not scan_ok:
            missing.append("/scan")
        if not odom_ok:
            missing.append("/odom")
        if not nav_ok:
            missing.append("/navigate_to_pose")

        if not missing:
            ok = True
            break
        if time.monotonic() >= deadline:
            break
        time.sleep(0.2)
finally:
    node.destroy_node()
    rclpy.shutdown()

if not ok:
    print(",".join(missing), file=sys.stderr)
    sys.exit(1)
PY
}

verify_saved_bag() {
  local bag_dir="$1"
  local mode="$2"
  python3 - "$bag_dir" "$mode" <<'PY'
import glob, os, sys, yaml

bag_dir, mode = sys.argv[1], sys.argv[2]
meta_path = os.path.join(bag_dir, "metadata.yaml")
if not os.path.isfile(meta_path) or os.path.getsize(meta_path) == 0:
    print(f"metadata.yaml 없음 또는 빈 파일: {meta_path}", file=sys.stderr)
    sys.exit(1)

data_files = glob.glob(os.path.join(bag_dir, "*.db3.zstd")) + glob.glob(os.path.join(bag_dir, "*.db3"))
if not data_files or sum(os.path.getsize(f) for f in data_files) == 0:
    print(f"저장된 .db3/.db3.zstd 데이터 파일 없음: {bag_dir}", file=sys.stderr)
    sys.exit(1)

with open(meta_path, "r", encoding="utf-8") as f:
    meta = yaml.safe_load(f) or {}

info = meta.get("rosbag2_bagfile_information", {})
msg_count = int(info.get("message_count", 0) or 0)
dur_ns = int((info.get("duration") or {}).get("nanoseconds", 0) or 0)
topics = {
    t["topic_metadata"]["name"]: int(t.get("message_count", 0) or 0)
    for t in info.get("topics_with_message_count", [])
    if t.get("topic_metadata", {}).get("name")
}

required = ["/scan", "/odom"]
if mode in ("nav", "vlidar"):
    required.append("/camera/image_raw")
missing = [t for t in required if topics.get(t, 0) <= 0]

total_bytes = sum(os.path.getsize(f) for f in data_files)
size_mb = total_bytes / (1024 * 1024)
print(
    f"BAG_VERIFY_OK: msgs={msg_count}, dur={dur_ns/1e9:.1f}s, "
    f"size={size_mb:.2f}MiB, missing={','.join(missing) if missing else 'none'}"
)
if msg_count <= 0:
    sys.exit(1)
if missing:
    sys.exit(2)
PY
}

stop_bag() {
  if [ -n "$BAG_PID" ] && kill -0 "$BAG_PID" 2>/dev/null; then
    echo "🛑 Rosbag 녹화 정상 종료 중 (zstd 압축 및 metadata.yaml 마무리 대기)..."
    kill -INT -- "-$BAG_PID" 2>/dev/null || kill -INT "$BAG_PID" 2>/dev/null || true
    # 대용량(1~2GB+) ZSTD 압축 마무리를 위해 최대 90초까지 정상 종료 대기
    for i in $(seq 1 180); do
      if ! kill -0 "$BAG_PID" 2>/dev/null; then
        break
      fi
      if [ $((i % 20)) -eq 0 ]; then
        echo "   ⏳ zstd 압축 마무리 중... ($((i / 2))s 경과)"
      fi
      sleep 0.5
    done
    if kill -0 "$BAG_PID" 2>/dev/null; then
      echo "⚠️  90초 초과로 SIGTERM 전송 (강제 종료 시도)" >&2
      kill -TERM -- "-$BAG_PID" 2>/dev/null || kill -TERM "$BAG_PID" 2>/dev/null || true
    fi
    wait "$BAG_PID" 2>/dev/null || true
    BAG_PID=""
  fi

  if [ "$NO_BAG" = "false" ] && [ -n "$ACTIVE_BAG_DIR" ] && [ "$BAG_VERIFIED" = "pending" ] && [ -d "$ACTIVE_BAG_DIR" ]; then
    local verify_out=""
    local verify_rc=0
    set +e
    verify_out=$(verify_saved_bag "$ACTIVE_BAG_DIR" "$BAG_MODE" 2>&1)
    verify_rc=$?
    set -e
    if [ "$verify_rc" -eq 0 ]; then
      BAG_VERIFIED="true"
      echo "✅ Rosbag 저장 완료 검증 통과: $verify_out"
    elif [ "$verify_rc" -eq 2 ]; then
      BAG_VERIFIED="warn"
      echo "⚠️  Rosbag 파일은 저장되었으나 일부 핵심 토픽이 0건입니다: $verify_out" >&2
    else
      BAG_VERIFIED="false"
      echo "❌ Rosbag 저장 검증 실패: $verify_out" >&2
    fi
  fi
}

cleanup() {
  if [ "$CLEANED_UP" = "true" ]; then
    return
  fi
  CLEANED_UP="true"
  trap - EXIT INT TERM

  stop_bag

  if [ "$STARTED_BRINGUP" = "true" ] && [ "$KEEP_BRINGUP" = "false" ]; then
    echo "🧹 이번 실행에서 기동한 로봇 스택을 정리합니다..."
    if [ -n "$BRINGUP_PID" ] && kill -0 "$BRINGUP_PID" 2>/dev/null; then
      kill -INT -- "-$BRINGUP_PID" 2>/dev/null || true
      sleep 2
    fi
    "$WS_DIR/stop_all.sh" >/dev/null 2>&1 || true
  elif [ "$STARTED_BRINGUP" = "true" ] && [ "$KEEP_BRINGUP" = "true" ]; then
    echo "💡 --keep-bringup 설정으로 로봇 스택은 계속 실행 상태로 유지됩니다 (종료 시: exp_stop)."
  fi
}

trap cleanup EXIT
trap 'echo -e "\n⚠️  인터럽트 수신 — 안전하게 종료합니다..."; exit 130' INT TERM

NEED_NAV="true"
if [ "$NO_GOAL" = "true" ]; then
  NEED_NAV="false"
fi

echo "================================================================="
echo "🧪 단일 명령 자율주행 실험 시작: $TRIAL_NAME"
echo "================================================================="
echo "  • Rosbag 모드 : $([ "$NO_BAG" = "true" ] && echo "OFF" || echo "$BAG_MODE ($BAG_BASE_DIR/${BAG_MODE}_${TRIAL_NAME})")"
if [ "$NO_GOAL" = "true" ]; then
  echo "  • 주행 목표   : 없음 (--no-goal, ${STATIC_DURATION}s 녹화)"
else
  timeout_label="${TIMEOUT_SEC}s"
  if [[ $TIMEOUT_SEC =~ ^0+(\.0+)?$ ]]; then
    timeout_label="없음"
  fi
  echo "  • 주행 목표   : x=${GOAL_X}m, y=${GOAL_Y}m, angle=${GOAL_ANGLE}deg, timeout=${timeout_label}"
fi
echo "  • 결과 JSON   : $([ "$NO_JSON" = "true" ] && echo "OFF" || echo "$OUT_JSON")"
echo "================================================================="

# 1. 로봇 스택 상태 점검 및 기동
STACK_ALREADY_UP="false"
PRECHECK_SEC="3.0"
if [ "$BRINGUP_POLICY" = "never" ]; then
  PRECHECK_SEC="8.0"
fi
PRECHECK_ERR=""
if [ "$BRINGUP_POLICY" != "force" ]; then
  if PRECHECK_ERR=$(check_stack_ready "$PRECHECK_SEC" "$NEED_NAV" 2>&1); then
    STACK_ALREADY_UP="true"
  fi
fi

if [ "$STACK_ALREADY_UP" = "true" ]; then
  echo "✅ [1/3] 이미 실행 중인 로봇 스택을 감지하여 재사용합니다."
  if [ "$RESET_IF_REUSED" = "true" ] && [ "$NO_GOAL" = "false" ]; then
    if ! "$SCRIPT_DIR/reset_trial.sh"; then
      echo "❌ 로봇 상태 리셋 실패 — 안전을 위해 녹화 및 주행을 중단합니다." >&2
      exit 1
    fi
  fi
else
  if [ "$BRINGUP_POLICY" = "never" ]; then
    echo "❌ [1/3] 로봇 스택이 준비되지 않았습니다 (미감지 항목: ${PRECHECK_ERR:-unknown}, ${PRECHECK_SEC}s 대기)." >&2
    echo "   ./start_all.sh 가 실행 중인지 확인하거나, 아니면 '--no-bringup' 옵션을 빼고 실행하세요." >&2
    exit 1
  fi

  if [ "$BRINGUP_POLICY" = "force" ]; then
    echo "🧹 [1/3] 기존 ROS 2 프로세스 정리 후 새로 기동합니다..."
    "$WS_DIR/stop_all.sh" >/dev/null 2>&1 || true
    sleep 1
  else
    echo "🤖 [1/3] 로봇 스택이 미실행 상태이므로 자동 기동합니다..."
  fi

  LAUNCH_LOG="/tmp/vlidar_bringup_${TRIAL_NAME}.log"
  setsid bash -c "
    trap - INT TERM
    source /opt/ros/humble/setup.bash
    [ -f '$WS_DIR/install/setup.bash' ] && source '$WS_DIR/install/setup.bash'
    exec ros2 launch robot_launch_package multi_node_launch.py \
      use_rviz:=$USE_RVIZ \
      use_sim_time:=false \
      lidar_x_offset:=$LIDAR_X_OFFSET \
      enable_gui:=$ENABLE_GUI \
      use_openvino:=$USE_OPENVINO \
      inference_device:=$INFERENCE_DEVICE
  " >"$LAUNCH_LOG" 2>&1 &
  BRINGUP_PID=$!
  STARTED_BRINGUP="true"

  echo "   • 런치 로그: $LAUNCH_LOG"
  echo "   • 센서(/scan, /odom) 및 Nav2 준비 대기 중 (최대 ${WAIT_READY_SEC}s)..."

  PROBE_ERR=""
  if ! PROBE_ERR=$(check_stack_ready "$WAIT_READY_SEC" "$NEED_NAV" "$BRINGUP_PID" 2>&1); then
    echo "❌ 로봇 스택 준비 실패 (미준비 항목/상태: $PROBE_ERR)" >&2
    echo "--- 최근 로그 ($LAUNCH_LOG) ---" >&2
    tail -n 25 "$LAUNCH_LOG" >&2 || true
    exit 1
  fi
  echo "✅ 로봇 스택 준비 완료!"
fi

# 2. Rosbag 녹화 시작
if [ "$NO_BAG" = "false" ]; then
  BAG_OUTPUT_DIR="${BAG_BASE_DIR}/${BAG_MODE}_${TRIAL_NAME}"
  if [ -e "$BAG_OUTPUT_DIR" ]; then
    echo "❌ 이미 동일한 bag 폴더가 존재합니다: $BAG_OUTPUT_DIR" >&2
    exit 1
  fi
  echo "🔴 [2/3] Rosbag 녹화 시작 ($BAG_MODE -> $BAG_OUTPUT_DIR)..."
  ACTIVE_BAG_DIR="$BAG_OUTPUT_DIR"
  setsid bash -c "
    trap - INT TERM
    export HOME='$HOME'
    export BAG_BASE_DIR='$BAG_BASE_DIR'
    exec '$SCRIPT_DIR/record_rosbag.sh' '$BAG_MODE' '$TRIAL_NAME'
  " &
  BAG_PID=$!
  # rosbag2가 DB 파일을 실제로 생성할 때까지 대기 후 settle 대기
  for _ in $(seq 1 40); do
    if ! kill -0 "$BAG_PID" 2>/dev/null; then
      echo "❌ Rosbag 녹화 프로세스가 시작 직후 종료되었습니다." >&2
      exit 1
    fi
    if ls "$BAG_OUTPUT_DIR"/*.db3* >/dev/null 2>&1; then
      break
    fi
    sleep 0.25
  done
  if ! ls "$BAG_OUTPUT_DIR"/*.db3* >/dev/null 2>&1; then
    echo "❌ 10초 안에 Rosbag DB가 생성되지 않아 주행 목표를 보내지 않습니다: $BAG_OUTPUT_DIR" >&2
    exit 1
  fi
  sleep "$SETTLE_SEC"
  if ! kill -0 "$BAG_PID" 2>/dev/null; then
    echo "❌ Rosbag 녹화 프로세스가 예기치 않게 종료되었습니다." >&2
    exit 1
  fi
else
  echo "⏭️  [2/3] Rosbag 녹화 생략 (--no-bag)"
fi

# 3. 주행 목표 전송 또는 정적 녹화 대기
GOAL_EXIT=0
if [ "$NO_GOAL" = "true" ]; then
  echo "⏱️  [3/3] 정적 클립 녹화 유지 중 (${STATIC_DURATION}s)..."
  sleep "$STATIC_DURATION"
else
  echo "🚀 [3/3] Nav2 주행 목표 전송..."
  GOAL_CMD=(
    python3 "$SCRIPT_DIR/test_avoidance_goal.py"
    -x "$GOAL_X"
    -y "$GOAL_Y"
    -a "$GOAL_ANGLE"
    -t "$TIMEOUT_SEC"
    --trial-id "$TRIAL_ID"
  )
  if [ -n "$GOAL_DISTANCE" ]; then
    GOAL_CMD+=(-d "$GOAL_DISTANCE")
  fi
  if [ -n "$GOAL_CORNER" ]; then
    GOAL_CMD+=(--corner "$GOAL_CORNER")
  fi
  if [ "$NO_JSON" = "false" ]; then
    GOAL_CMD+=(--out-json "$OUT_JSON")
  fi

  set +e
  "${GOAL_CMD[@]}"
  GOAL_EXIT=$?
  set -e
fi

# 주행 종료 직후 Rosbag만 먼저 깔끔히 마무리 (cleanup에서 나머지 정리)
stop_bag

echo "================================================================="
echo "🏁 실험 종료: $TRIAL_NAME (Goal Exit Code: $GOAL_EXIT)"
if [ "$NO_JSON" = "false" ] && [ -f "$OUT_JSON" ]; then
  echo "📄 결과 JSON: $OUT_JSON"
fi
if [ "$NO_BAG" = "false" ] && [ -d "${BAG_BASE_DIR}/${BAG_MODE}_${TRIAL_NAME}" ]; then
  echo "📦 저장된 Bag: ${BAG_BASE_DIR}/${BAG_MODE}_${TRIAL_NAME} (검증: $BAG_VERIFIED)"
fi
echo "================================================================="

if [ "$NO_BAG" = "false" ] && [ "$BAG_VERIFIED" = "false" ]; then
  exit 1
fi
exit "$GOAL_EXIT"
