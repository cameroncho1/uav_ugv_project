#!/usr/bin/env bash
# Repeated live-detector runs with server-only Gazebo (no windows). Run in Linux:
#   paper/sim/live_campaign.sh <built repository> <output directory> [cases file]
# Each cases line is: name seed wheel_speed_scale imu_yaw_bias_rate
# Finished runs are skipped, so the command resumes an interrupted campaign.
set -eo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$1" && pwd)"
OUTPUT="$2"
CASES="${3:-$HERE/live_cases.txt}"
mkdir -p "$OUTPUT/logs"

source /opt/ros/humble/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"
source "$ROOT/scripts/process_cleanup.sh"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-62}" GZ_IP=127.0.0.1
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/config/fastdds_local_shm.xml"
export WORLD_FILE="$ROOT/simulation/worlds/simple_goal_demo.sdf"

groups=()
cleanup() {
  if (( ${#groups[@]} )); then stop_process_groups "${groups[@]}"; fi
  groups=()
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

while read -r name seed scale bias <&3; do
  [[ -z "$name" || "$name" == \#* ]] && continue
  result="$OUTPUT/${name}_${seed}.json"
  if [[ -f "$result" ]] && grep -q '"completed":true' "$result"; then continue; fi
  export GZ_PARTITION="paper_${name}_${seed}"
  log="$OUTPUT/logs/${name}_${seed}"

  setsid "$ROOT/scripts/world.sh" --render-engine-server ogre >"$log.world.log" 2>&1 </dev/null &
  groups+=("$!")
  setsid MicroXRCEAgent udp4 -p 8888 >"$log.agent.log" 2>&1 </dev/null &
  groups+=("$!")
  setsid "$ROOT/scripts/px4_goal_demo.sh" >"$log.px4.log" 2>&1 </dev/null &
  groups+=("$!")
  setsid ros2 launch mission_manager simple_goal_demo.launch.py start_simulation:=false \
    world_file:="$WORLD_FILE" goal_x:=4.0 goal_y:=0.0 seed:="$seed" evaluation_trace:=true \
    fault_detection:=true fault_hold:=true dashboard:=true dashboard_view:=ml \
    uav_dropout_control:=true start_rviz:=false >"$log.launch.log" 2>&1 </dev/null &
  groups+=("$!")

  python3 "$HERE/live_campaign.py" --case "$name" --seed "$seed" --wheel-scale "$scale" \
    --yaw-bias "$bias" --output "$result" || echo "run ${name}_${seed} incomplete"
  cleanup
  sleep 3
done 3<"$CASES"
echo "campaign finished"
