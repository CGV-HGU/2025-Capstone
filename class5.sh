#!/usr/bin/env bash
set -euo pipefail
shopt -s nullglob

if [[ ${1-} == -h || ${1-} == --help ]]; then
  printf '%s\n' '사용법: ./class5.sh' \
    '5열람실에서 전방 10 m Nav2 목표를 보내고 class5_01, class5_02 순으로 저장합니다.' \
    '주행 전체 제한시간 없이 Nav2 결과 또는 운영자 중단까지 녹화합니다.' \
    'Ctrl+C를 한 번 누른 뒤 녹화 마무리와 저장 경로 안내를 기다리세요.'
  exit 0
fi
if (( $# != 0 )); then
  printf '%s\n' '사용법: ./class5.sh' >&2
  exit 2
fi

ws_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
runner="$ws_dir/scripts/run_trial.sh"
bag_root="$HOME/data/bags"
result_root="$HOME/data/trial_outcomes"
last_file="$result_root/.class5_last_number"

if [[ ! -x $runner ]]; then
  printf '통합 러너를 실행할 수 없습니다: %s\n' "$runner" >&2
  exit 1
fi

mkdir -p -- "$bag_root" "$result_root"
exec {lock_fd}>"$result_root/.class5.lock"
if ! flock -n "$lock_fd"; then
  printf '%s\n' '이미 5열람실 주행 또는 녹화 마무리가 진행 중입니다.' >&2
  exit 1
fi

last=0
if [[ -f $last_file ]]; then
  candidate=$(<"$last_file")
  if [[ $candidate =~ ^[0-9]{1,12}$ ]]; then
    last=$((10#$candidate))
  fi
fi
for path in "$bag_root"/nav_class5_* "$result_root"/class5_*.json; do
  name=${path##*/}
  if [[ $name =~ ^(nav_)?class5_([0-9]{1,12})(\.json)?$ ]]; then
    number=$((10#${BASH_REMATCH[2]}))
    if (( number > last )); then
      last=$number
    fi
  fi
done

number=$((last + 1))
printf -v trial_id 'class5_%02d' "$number"
bag_path="$bag_root/nav_$trial_id"
result_path="$result_root/$trial_id.json"
new_counter=$(mktemp "$result_root/.class5_number.XXXXXX")
printf '%s\n' "$number" > "$new_counter"
mv -- "$new_counter" "$last_file"

printf '5열람실 %d번 (%s) · 전방 목표 10 m\n' "$number" "$trial_id"
# The foreground runner and goal client receive the terminal interrupt together.
# Keep this wrapper alive until the runner has finished closing the bag.
interrupted=false
trap 'interrupted=true' INT
runner_status=0
"$runner" --name "$trial_id" --mode nav --no-rviz \
  --bag-dir "$bag_root" --out-json "$result_path" -x 10.0 --timeout 0 {lock_fd}>&- || runner_status=$?
trap - INT

bag_files=("$bag_path"/*.db3 "$bag_path"/*.db3.zstd)
saved=false
if [[ -s $bag_path/metadata.yaml ]]; then
  for file in "${bag_files[@]}"; do
    if [[ -s $file ]]; then
      saved=true
      break
    fi
  done
fi

if [[ $saved == true ]]; then
  printf '5열람실 %d번 (%s) rosbag 저장: %s\n' "$number" "$trial_id" "$bag_path"
elif [[ -d $bag_path ]]; then
  printf '5열람실 %d번 (%s) rosbag 저장 미완료: %s\n' "$number" "$trial_id" "$bag_path" >&2
else
  printf '5열람실 %d번 (%s) rosbag 없음\n' "$number" "$trial_id" >&2
fi
if [[ -s $result_path ]]; then
  printf '결과 JSON: %s\n' "$result_path"
fi

if [[ $interrupted == true ]]; then
  exit 130
fi
if [[ $saved == false && $runner_status -eq 0 ]]; then
  exit 1
fi
exit "$runner_status"
