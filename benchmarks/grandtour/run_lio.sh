#!/usr/bin/env bash
# run_lio.sh MISSION [extra lio_offline args...] : the lo_lio_example backend (Livox IMU + STRIDE
# LoFactors) on one GrandTour mission.
#   input   data/grandtour/ros2/<m>/                original bag (/livox/imu, /tf_static, /bridge/odom)
#           data/grandtour/lio/stride/<m>.d/<m>/    STRIDE output bag (run_stride_v2.sh, phase s0)
#   output  data/grandtour/bench_v2/<m>/<method>.tum, <method>_smoothed.tum, <method>.timing.csv,
#           <method>.stats.json, <method>.log
# Env: STRIDE_RUN (STRIDE output dir under data/grandtour/lio, default stride), METHOD (default stride_lio), OUT_ROOT (default data/grandtour/bench_v2), TIMEOUT (s, default 1800).
# Example: METHOD=stride_lio_legs benchmarks/grandtour/run_lio.sh ARC-2 --legs
set -o pipefail
R=/home/avnish/Documents/stride
G=$R/data/grandtour
[ $# -ge 1 ] || { echo "usage: $0 MISSION [lio_offline args...]" >&2; exit 2; }
m=$1; shift
METHOD=${METHOD:-stride_lio}
OUT_ROOT=${OUT_ROOT:-$G/bench_v2}
cd "$R" || exit 1
if [ -z "${AMENT_PREFIX_PATH:-}" ] || ! command -v ros2 > /dev/null; then
  source /opt/ros/jazzy/setup.bash
fi
source "$R/install/setup.bash"
bag=$G/ros2/$m
stride=$G/lio/${STRIDE_RUN:-stride}/$m.d/$m
[ -d "$bag" ] || { echo "no bag $bag" >&2; exit 1; }
[ -d "$stride" ] || { echo "no STRIDE output $stride" >&2; exit 1; }
out=$OUT_ROOT/$m
mkdir -p "$out"
timeout "${TIMEOUT:-1800}" ros2 run lo_lio_example lio_offline --bag "$bag" --stride "$stride" \
  --out "$out/$METHOD" "$@" > "$out/$METHOD.log" 2>&1
rc=$?
tail -n 1 "$out/$METHOD.log"
exit $rc
