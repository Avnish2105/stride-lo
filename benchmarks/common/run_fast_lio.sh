#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
# Run FAST-LIO2 (ROS 2 port, https://github.com/Ericsii/FAST_LIO, built in its own workspace) on a
# ROS 2 bag and write its /Odometry (IMU body frame) as TUM.
#
#   benchmarks/common/run_fast_lio.sh BAG CONFIG.yaml OUT_DIR "TOPIC [TOPIC...]" [RATE]
#
# FAST_LIO_WS: the workspace with FAST-LIO2 built (default data/baselines/ws). Writes
# OUT_DIR/odom (recorded bag), OUT_DIR/fastlio2.tum and logs. /Odometry is stamped with message
# time, so RATE (default 1) matters only if FAST-LIO2 falls behind: the pose count is printed
# next to the scan count to check that.
set -eo pipefail
BAG=$(realpath "$1"); CFG=$(realpath "$2"); OUT=$(realpath -m "$3"); TOPICS=$4; RATE=${5:-1}
REPO=$(cd "$(dirname "$0")/../.." && pwd)
WS=${FAST_LIO_WS:-$REPO/data/baselines/ws}
source /opt/ros/jazzy/setup.bash
[ -f /opt/stride_underlay/install/setup.bash ] && source /opt/stride_underlay/install/setup.bash
source "$WS/install/setup.bash"
source "$REPO/install/setup.bash"
mkdir -p "$OUT"; rm -rf "$OUT/odom"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}      # keep it off any other live ROS graph
# MB-sized clouds: with the default transports Fast DDS dropped most scans (Hilti: 291 of 740 kept)
export FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS:-LARGE_DATA}
DUR=$(ros2 bag info "$BAG" | awk '/Duration/{gsub("s","",$2); print int($2)}')
LIMIT=$(awk -v d="$DUR" -v r="$RATE" 'BEGIN{print int(d / r + 120)}')
timeout $LIMIT ros2 run fast_lio fastlio_mapping --ros-args --params-file "$CFG" -p use_sim_time:=true \
    > "$OUT/fastlio.log" 2>&1 &
FL=$!
timeout $LIMIT ros2 bag record -o "$OUT/odom" /Odometry --use-sim-time > "$OUT/record.log" 2>&1 &
REC=$!
sleep 3
# shellcheck disable=SC2086
timeout $LIMIT ros2 bag play "$BAG" --clock 200 -r "$RATE" --topics $TOPICS > "$OUT/play.log" 2>&1 || true
sleep 5
kill -INT $REC 2>/dev/null || true; wait $REC 2>/dev/null || true
kill -INT $FL 2>/dev/null || true; wait $FL 2>/dev/null || true
ros2 run stride_tools to_tum.py "$OUT/odom" /Odometry "$OUT/fastlio2.tum" > /dev/null
N=$(wc -l < "$OUT/fastlio2.tum")
echo "fast-lio2: $N poses -> $OUT/fastlio2.tum (rate $RATE, config $CFG)"
