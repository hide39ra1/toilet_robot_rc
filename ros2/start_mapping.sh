#!/usr/bin/env bash
set -e

if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  printf '使い方: bash %s [LiDARのUSBポート]\n' "$0"
  exit 0
fi
if (( $# > 1 )); then
  printf '使い方: bash %s [LiDARのUSBポート]\n' "$0" >&2
  exit 2
fi

launcher_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
mapping_script="$launcher_dir/toilet_robot_ros2/scripts/mapping.sh"
if [[ ! -r "$mapping_script" ]]; then
  mapping_script="$HOME/toilet_robot_ros2/scripts/mapping.sh"
fi
if [[ ! -r "$mapping_script" ]]; then
  printf 'toilet_robot_ros2 の scripts/mapping.sh が見つかりません。\n' >&2
  exit 1
fi

lidar_port=${1:-/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0}

# この機体ではSDKの0°が正面。sllidar_ros2の角度変換に合わせて
# laserフレームを車体に対して180°回し、正面をbase_linkの+Xに合わせる。
laser_yaw=3.141592653589793
exec bash "$mapping_script" "$lidar_port" 0 0 0 0 0 "$laser_yaw"
