#!/usr/bin/env bash
set -eo pipefail

if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  printf '使い方: bash %s [LiDARのUSBポート]\nEnterで地図保存、qを入力してEnterで終了します。\n' "$0"
  exit 0
fi
if (( $# > 1 )); then
  printf '使い方: bash %s [LiDARのUSBポート]\n' "$0" >&2
  exit 2
fi

launcher_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
workspace="$launcher_dir/toilet_robot_ros2"
if [[ ! -r "$workspace/install/local_setup.bash" ]]; then
  workspace="$HOME/toilet_robot_ros2"
fi
if [[ ! -r /opt/ros/jazzy/setup.bash || ! -r "$workspace/install/local_setup.bash" ]]; then
  printf 'ROS 2 Jazzyとビルド済みの toilet_robot_ros2 ワークスペースが必要です。\n' >&2
  exit 1
fi

lidar_port=${1:-/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0}
use_rviz=${MAPPING_USE_RVIZ:-true}
if [[ "$use_rviz" != true && "$use_rviz" != false ]]; then
  printf 'MAPPING_USE_RVIZ は true または false を指定してください。\n' >&2
  exit 2
fi
if [[ ! -c "$lidar_port" || ! -r "$lidar_port" || ! -w "$lidar_port" ]]; then
  printf 'LiDARのポートを読み書きできません。 %s\n' "$lidar_port" >&2
  exit 1
fi

source /opt/ros/jazzy/setup.bash
source "$workspace/install/local_setup.bash"

robot_data="$HOME/.toilet-robot-navigation"
mkdir -p "$robot_data" "$workspace/mapping_sessions"
exec {robot_lock}>>"$robot_data/.robot.lock"
if ! flock -n "$robot_lock"; then
  printf 'マッピング、走行用、または速度計測が起動中です。先に終了してください。\n' >&2
  exit 1
fi

session_dir=$(mktemp -d "$workspace/mapping_sessions/$(date '+%Y-%m-%d_%H-%M-%S')_XXXXXX")
export ROS_LOG_DIR="$session_dir/ros"
mkdir -p "$ROS_LOG_DIR" "$session_dir/maps"
printf '今回のログと地図の保存先 %s\n' "$session_dir"

setsid ros2 launch "$launcher_dir/mapping.launch.py" "lidar:=$lidar_port" "use_rviz:=$use_rviz" \
  {robot_lock}>&- >"$session_dir/mapping.log" 2>&1 &
mapping_pid=$!
cleanup() {
  kill -TERM -- "-$mapping_pid" 2>/dev/null || true
  wait "$mapping_pid" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

printf 'LiDARの全周を使って地図を作成します。Enterで地図保存、qで終了します。\n'
map_number=0
while kill -0 "$mapping_pid" 2>/dev/null; do
  if IFS= read -r -t 1 action; then
    case "$action" in
      '')
        ((++map_number))
        printf -v map_dir '%s/maps/map_%02d' "$session_dir" "$map_number"
        mkdir -- "$map_dir"
        if ros2 run nav2_map_server map_saver_cli -t /map -f "$map_dir/map" --fmt pgm \
             --ros-args -p map_subscribe_transient_local:=true -p save_map_timeout:=10.0 \
             {robot_lock}>&- 2>&1 | tee "$map_dir/save.log"; then
          printf '保存した地図 %s/map.yaml\n' "$map_dir"
        else
          printf '保存に失敗しました。 %s/save.log\n' "$map_dir" >&2
        fi
        ;;
      q|Q) exit 0 ;;
      *) printf 'Enterで地図保存、qで終了します。\n' ;;
    esac
  elif (( $? <= 128 )); then
    exit 0
  fi
done

printf 'マッピングが終了しました。 %s/mapping.log\n' "$session_dir" >&2
wait "$mapping_pid"
