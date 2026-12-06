#!/usr/bin/env bash
# run_stride_variant.sh NAME PHASE WORKERS "key=val;key=val" [MISSION ...]
# STRIDE with anymal_d_grandtour.yaml + --set overrides, output bags kept (for the LIO backend):
#   data/grandtour/lio/stride_NAME/<m>.d/<m>/        STRIDE output MCAP
#   data/grandtour/bench_v2/<m>/stride_NAME.tum      factor-chained trajectory (+ _debug_odom, .extra.json)
# Default missions: every mission dir in bench_v2. PHASE = dashboard phase id ("-" = none).
set -o pipefail
R=/home/avnish/Documents/stride
G=$R/data/grandtour
cd "$R" || exit 1
source /opt/ros/jazzy/setup.bash; source install/setup.bash
NAME=$1; PH=$2; W=$3; SETS=$4; shift 4
if [ $# -gt 0 ]; then MS=("$@"); else mapfile -t MS < <(ls -d "$G"/bench_v2/*/ | xargs -n1 basename); fi
P="python3 benchmarks/grandtour/lio_progress.py"
[ "$PH" != "-" ] && $P start "$PH" --total ${#MS[@]} --workers "$W"
$P log "variant $NAME: $SETS on ${#MS[@]} missions"

one() {
  n=$1; t0=$(date +%s)
  out=$G/lio/stride_$NAME/$n.d; B=$G/bench_v2/$n; mkdir -p "$out" "$B"
  args=(); IFS=';' read -ra kv <<< "$SETS"; for x in "${kv[@]}"; do [ -n "$x" ] && args+=(--set "$x"); done
  if [ ! -f "$out/$n.summary.json" ]; then
    timeout 3600 ros2 run lo_tools bag_suite.py "$out" "$G/ros2/$n" --robot default \
      --config src/lo_ros/config/anymal_d_grandtour.yaml --requests-imu /livox/imu --request-rate 10 \
      --gt /ground_truth/odom --keep --scan-log "${args[@]}" > "$out/suite.log" 2>&1 || $P log "variant $NAME $n: FAILED"
  fi
  tt() { ros2 run lo_tools to_tum.py "$@" > /dev/null 2>&1; }
  [ -s "$B/stride_$NAME.tum" ] || tt "$out/$n" /stride_lo/factor "$B/stride_$NAME.tum" --factors
  [ -s "$B/stride_${NAME}_debug_odom.tum" ] || tt "$out/$n" /stride_lo/odometry "$B/stride_${NAME}_debug_odom.tum"
  [ -f "$out/$n.summary.json" ] && cp "$out/$n.summary.json" "$B/stride_$NAME.extra.json"
  [ "$PH" != "-" ] && $P tick "$PH" --seconds $(( $(date +%s) - t0 )) --msg "$NAME $n"
  true
}
export -f one; export G P R NAME PH SETS
printf '%s\n' "${MS[@]}" | xargs -P "$W" -I{} bash -c 'one {}'
[ "$PH" != "-" ] && $P done "$PH"
true
