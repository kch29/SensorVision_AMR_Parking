#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
mode=${1:-drive}
sensors=${2:-}
usage='Usage: bash start.sh [drive|lite|full] [sensors|locate|mapping]'
case "$mode" in
  drive) file=parking-drive.sdf ;;
  lite) file=parking-lite.sdf ;;
  full) file=parking.sdf ;;
  *) echo "$usage" >&2; exit 2 ;;
esac
extra=
case "$sensors" in
  ''|sensors) ;;
  mapping) sensors=sensors; extra=mapping:=true ;;   # sensors plus map drawing
  locate) sensors=sensors; extra=locate:=true ;;     # sensors plus position on the map
  *) echo "$usage" >&2; exit 2 ;;
esac
source /opt/ros/jazzy/setup.bash
export GZ_SIM_RESOURCE_PATH="$PWD/worlds:$PWD/models/low_amr${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/tmp/gazebo-$UID}"
if [[ ! -d "$XDG_RUNTIME_DIR" ]]; then mkdir -m 700 "$XDG_RUNTIME_DIR"; fi
exec 9>/tmp/gazebo-lab.lock
flock -n 9 || { echo "Close the running parking world first."; exit 1; }
mkdir -p results
runtime=$(mktemp -d "$XDG_RUNTIME_DIR/amr.XXXXXXXX")
python3 scripts/prepare.py "$file" "$runtime" $sensors
/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' '/world/parking/control@ros_gz_interfaces/srv/ControlWorld' 9>&- &
bridge=$!
python3 scripts/keyboard.py 9>&- &
controller=$!
vision=
if [[ -n "$sensors" ]]; then
  # Own process group: stopping only ros2 launch would leave RViz and the bridge running
  setsid ros2 launch "$PWD/vision/sensors.launch.py" $extra 9>&- &
  vision=$!
fi
cleanup() {
  kill -TERM "$controller" "$bridge" 2>/dev/null || true
  if [[ -n "$vision" ]]; then kill -TERM -- "-$vision" 2>/dev/null || true; fi
  wait "$controller" "$bridge" $vision 2>/dev/null || true
  rm -f "$runtime/drive.config" "$runtime/drive.sdf"
  rmdir "$runtime" || true
}
trap cleanup EXIT
gz sim -r "$runtime/drive.sdf" --gui-config "$runtime/drive.config"
