#!/usr/bin/env bash
# run_stride_v2.sh [WORKERS] [MISSION ...] : STRIDE with the current anymal_d_grandtour.yaml on the
# GT missions (default: every mission in data/grandtour/bench), output bags kept for the LIO backend.
#   data/grandtour/lio/stride/<m>.d/<m>/      STRIDE output MCAP (factors, requests, odometry)
#   data/grandtour/bench_v2/<m>/              stride.tum, stride_debug_odom.tum, stride.extra.json and
#                                             symlinks to gt/bridge/fastlio2/kiss_icp*.tum from bench/
# Progress goes to the LIO dashboard (phase s0).
set -o pipefail
R=/home/avnish/Documents/stride
G=$R/data/grandtour
cd "$R" || exit 1
source /opt/ros/jazzy/setup.bash; source install/setup.bash
W=${1:-5}; shift || true
if [ $# -gt 0 ]; then MS=("$@"); else mapfile -t MS < <(ls -d "$G"/bench/*/ | xargs -n1 basename); fi
P="python3 benchmarks/grandtour/lio_progress.py"
$P start s0 --total ${#MS[@]} --workers "$W"

one() {
  n=$1; t0=$(date +%s)
  out=$G/lio/stride/$n.d; B=$G/bench_v2/$n; mkdir -p "$out" "$B"
  if [ ! -f "$out/$n.summary.json" ]; then
    timeout 3600 ros2 run lo_tools bag_suite.py "$out" "$G/ros2/$n" --robot default \
      --config src/lo_ros/config/anymal_d_grandtour.yaml --requests-imu /livox/imu --request-rate 10 \
      --gt /ground_truth/odom --keep > "$out/suite.log" 2>&1 || { $P log "s0 $n: bag_suite FAILED"; }
  fi
  for f in gt bridge fastlio2 kiss_icp kiss_icp_r20; do
    [ -e "$G/bench/$n/$f.tum" ] && ln -sfn "$G/bench/$n/$f.tum" "$B/$f.tum"
  done
  tt() { ros2 run lo_tools to_tum.py "$@" > /dev/null 2>&1; }
  [ -s "$B/stride.tum" ] || tt "$out/$n" /stride_lo/factor "$B/stride.tum" --factors
  [ -s "$B/stride_debug_odom.tum" ] || tt "$out/$n" /stride_lo/odometry "$B/stride_debug_odom.tum"
  [ -f "$out/$n.summary.json" ] && cp "$out/$n.summary.json" "$B/stride.extra.json"
  $P tick s0 --seconds $(( $(date +%s) - t0 )) --msg "$n ($(( $(date +%s) - t0 )) s)"
}
export -f one; export G P R
printf '%s\n' "${MS[@]}" | xargs -P "$W" -I{} bash -c 'one {}'
$P done s0
