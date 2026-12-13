#!/usr/bin/env bash
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARDUPILOT_HOME="${ARDUPILOT_HOME:-/opt/ardupilot}"
GZ_WORKSPACE="${GZ_WORKSPACE:-/opt/ardupilot_gazebo}"
source /opt/ros/jazzy/setup.bash
set -u
export AERIS_SIMULATION_ONLY=1
export GZ_SIM_SYSTEM_PLUGIN_PATH="$GZ_WORKSPACE/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="/opt/aeris_models:$GZ_WORKSPACE/models:$GZ_WORKSPACE/worlds:${GZ_SIM_RESOURCE_PATH:-}"

pids=()
cleanup() {
  for pid in "${pids[@]:-}"; do
    kill "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT INT TERM

gz sim -s -r -v4 "$ROOT/worlds/aeris_sitl.sdf" &
pids+=("$!")
sleep 3

for instance in 0 1; do
  (
    source /home/aeris/venv-ardupilot/bin/activate
    instance_dir="$ARDUPILOT_HOME/aeris_instance_${instance}"
    mkdir -p "$instance_dir"
    cd "$instance_dir"
    python3 "$ARDUPILOT_HOME/Tools/autotest/sim_vehicle.py" \
      -v ArduCopter \
      -f gazebo-iris \
      --model JSON \
      --instance "$instance" \
      --sysid "$((instance + 1))" \
      --no-rebuild \
      --no-mavproxy \
      --use-dir "$instance_dir"
  ) >"/tmp/aeris-sitl-${instance}.log" 2>&1 &
  pids+=("$!")
done

ros2 launch "$ROOT/launch/mavros_sitl.launch.py"
