#!/usr/bin/env bash
# Run FAST-LIO2 (ROS 2 port, Ericsii/FAST_LIO, built out of tree) on a converted GrandTour bag and
# record its /Odometry.
#
#   benchmarks/grandtour/run_fast_lio.sh BAG OUT_DIR [RATE] [START_S]
#
# START_S: start playback this far into the bag. FAST-LIO initialises gravity and the accelerometer
# scale from its first ~10 IMU samples assuming a static robot; GrandTour missions start walking, so
# every method is started at the first standstill (the time STRIDE's cold INIT needs, same rule).
#
# FAST_LIO_WS: the out-of-tree workspace (default data/baselines/ws). Configuration: the port's own
# config/mid360.yaml, with only output-side changes (no PCD save, no map/scan publishing: CPU only,
# no effect on the estimate). Those are the values that belong next to the results (README
# fairness rules). /Odometry is stamped with the scan end time (message time), so the play rate
# only matters if FAST-LIO falls behind: compare the pose count with the scan count.
# Then map to the base frame:
#   ros2 run lo_tools to_tum.py OUT_DIR/odom /Odometry OUT_DIR/raw.tum
#   ros2 run lo_tools to_tum.py BAG OUT_DIR/raw.tum fastlio2.tum --body-frame livox_imu
set -eo pipefail
BAG=$(realpath "$1"); OUT=$(realpath -m "$2"); RATE=${3:-2}; START=${4:-0}
REPO=$(cd "$(dirname "$0")/../.." && pwd)
WS=${FAST_LIO_WS:-$REPO/data/baselines/ws}
source /opt/ros/jazzy/setup.bash
source /opt/stride_underlay/install/setup.bash
source "$WS/install/setup.bash"
mkdir -p "$OUT"; rm -rf "$OUT/odom"
CFG="$OUT/mid360_bench.yaml"
sed -e 's/pcd_save_en: true/pcd_save_en: false/' -e 's/map_en: true/map_en: false/' \
    -e 's/scan_publish_en:  true/scan_publish_en:  false/' \
    ${FL_SED:+-e "$FL_SED"} "$WS/src/FAST_LIO/config/mid360.yaml" > "$CFG"   # FL_SED: one extra sed program (variants)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}      # keep it off any other live ROS graph
DUR=$(ros2 bag info "$BAG" | awk '/Duration/{gsub("s","",$2); print int($2)}')
LIMIT=$(( DUR / RATE + 120 ))
timeout $LIMIT ros2 run fast_lio fastlio_mapping --ros-args --params-file "$CFG" -p use_sim_time:=true \
    > "$OUT/fastlio.log" 2>&1 &
FL=$!
timeout $LIMIT ros2 bag record -o "$OUT/odom" /Odometry --use-sim-time > "$OUT/record.log" 2>&1 &
REC=$!
sleep 3
timeout $LIMIT ros2 bag play "$BAG" --clock 200 -r "$RATE" --start-offset "$START" --topics /livox/lidar /livox/imu \
    > "$OUT/play.log" 2>&1 || true
sleep 5
kill -INT $REC 2>/dev/null || true; wait $REC 2>/dev/null || true
kill -INT $FL 2>/dev/null || true; wait $FL 2>/dev/null || true
N=$(ros2 bag info "$OUT/odom" 2>/dev/null | awk '/Topic: \/Odometry/{for(i=1;i<=NF;i++) if($i=="Count:") print $(i+1)}')
echo "fast-lio: $N poses recorded -> $OUT/odom (rate $RATE, start $START s, config $CFG)"
