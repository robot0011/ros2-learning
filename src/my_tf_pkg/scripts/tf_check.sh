#!/usr/bin/env bash
# Cek TF tanpa perlu buka dua terminal.
# Script ini menyalakan demo (tanpa RViz), menunggu frame siap,
# lalu menjalankan tf2_echo SEKALI, kemudian mematikan semuanya.

source /opt/ros/lyrical/setup.bash
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)/install/setup.bash" 2>/dev/null || true

set -u

PARENT="${1:-base_link}"
CHILD="${2:-laser_frame}"

echo ">>> menyalakan demo (tanpa RViz)..."
ros2 launch my_tf_pkg tf_demo.launch.py use_rviz:=false > /tmp/tf_check_launch.log 2>&1 &
LAUNCH_PID=$!

# pastikan selalu dimatikan, termasuk kalau di-Ctrl+C
cleanup() {
  kill "$LAUNCH_PID" 2>/dev/null
  pkill -f "odom_broadcaster|tf_listener|robot_state_publisher" 2>/dev/null
  wait "$LAUNCH_PID" 2>/dev/null
}
trap cleanup EXIT INT TERM

# tunggu sampai frame benar-benar ada (maks ~15 detik)
echo ">>> menunggu frame tersedia..."
READY=0
for _ in $(seq 1 30); do
  if ros2 run tf2_ros tf2_echo "$PARENT" "$CHILD" 2>&1 | grep -q "Translation"; then
    READY=1
    break
  fi
  sleep 0.5
done

if [ "$READY" -ne 1 ]; then
  echo ">>> GAGAL: frame $PARENT -> $CHILD tidak muncul."
  echo "--- log launch (50 baris terakhir) ---"
  tail -50 /tmp/tf_check_launch.log
  exit 1
fi

echo ">>> hasil $PARENT -> $CHILD:"
ros2 run tf2_ros tf2_echo "$PARENT" "$CHILD" 2>&1 | grep -A3 "At time" | head -8

echo ">>> selesai, demo dimatikan."
