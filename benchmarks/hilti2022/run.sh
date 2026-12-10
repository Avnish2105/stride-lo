#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
# Hilti SLAM Challenge 2022: STRIDE, FAST-LIO2 and KISS-ICP on converted sequences, then the table.
#
#   benchmarks/hilti2022/run.sh DATA_DIR SEQ [SEQ ...]      e.g. run.sh data/hilti exp14 exp18
#
# DATA_DIR/SEQ/{bag,gt.tum} come from download.sh + convert.py. Results go to DATA_DIR/bench/SEQ/
# (gt.tum, stride.tum, fastlio2.tum, kiss_icp.tum, *.extra.json, logs) and DATA_DIR/bench/BENCH.md.
# Methods run one after another (never in parallel: timing and memory). A method whose TUM file
# already exists is skipped; delete it to rerun. Needs: the built workspace (install/), FAST-LIO2
# in FAST_LIO_WS (see benchmarks/README.md; skipped if missing), `pip install kiss-icp rosbags`
# (BENCH_PYTHONPATH: where they are, if not on the default path; used only for those steps).
set -eo pipefail
REPO=$(cd "$(dirname "$0")/../.." && pwd)
D=$(realpath "$1"); shift
HERE=$REPO/benchmarks/hilti2022
COMMON=$REPO/benchmarks/common
source /opt/ros/jazzy/setup.bash
source "$REPO/install/setup.bash"
# LiDAR in the IMU (= base) frame, from stride.yaml / calibration/lidar_calibration.yaml
BASE_T_LIDAR="-0.001 -0.00855 0.055 0.7071068 -0.7071068 0.0 0.0"

for SEQ in "$@"; do
  IN=$D/$SEQ; B=$D/bench/$SEQ
  mkdir -p "$B"
  cp "$IN/gt.tum" "$B/gt.tum"

  # STRIDE (lo_replay = the node's pipeline, bag time; --arrival stamp: Hilti bag times are scan starts)
  if [ ! -s "$B/stride.tum" ]; then
    out=$B/stride_out; rm -rf "$out"
    ros2 run stride_tools lo_replay --bag "$IN/bag" --robot default --sensor hesai_xt32 \
      --config "$HERE/stride.yaml" --requests-imu /imu --request-rate 10 --arrival stamp \
      --gt /ground_truth/odom --out "$out" > "$B/stride.log" 2>&1
    # exits 1 when plain GT scoring finds a false accept; the numbers are in the JSON either way
    ros2 run stride_tools evaluate.py "$out" --gyro-bag "$IN/bag" --json "$B/stride.eval.json" \
      > "$B/stride.eval.txt" || true
    ros2 run stride_tools to_tum.py "$out" /stride_lo/factor "$B/stride.tum" --factors > /dev/null
    python3 - "$out/summary.json" "$B/stride.eval.json" "$B/stride.extra.json" <<'PY'
import json, sys
s, e = json.load(open(sys.argv[1])), json.load(open(sys.argv[2]))
keep = ('timing_median_ms', 'timing_p99_ms', 'losts', 'output_hash', 'peak_rss_mb')
json.dump({**{k: s.get(k) for k in keep}, **e}, open(sys.argv[3], 'w'), indent=1)
PY
    rm -rf "${out:?}"
    head -2 "$B/stride.eval.txt"
  fi

  # FAST-LIO2: published velodyne.yaml + sensor facts (fast_lio.yaml); every 4th point pre-applied
  if [ ! -s "$B/fastlio2.tum" ]; then
    WS=${FAST_LIO_WS:-$REPO/data/baselines/ws}
    if [ -f "$WS/install/setup.bash" ]; then
      [ -d "$IN/fl_bag" ] || PYTHONPATH=${BENCH_PYTHONPATH:-$PYTHONPATH} python3 "$COMMON/decimate_cloud.py" "$IN/bag" "$IN/fl_bag" /velodyne_points 4 --keep /imu
      FAST_LIO_WS=$WS "$COMMON/run_fast_lio.sh" "$IN/fl_bag" "$HERE/fast_lio.yaml" "$B/fl" "/velodyne_points /imu" 1
      cp "$B/fl/fastlio2.tum" "$B/fastlio2.tum"
      rm -rf "${B:?}/fl/odom"
    else
      echo "FAST-LIO2 workspace not found ($WS): skipped"
    fi
  fi

  # KISS-ICP: its defaults, LiDAR only; same minimum range as the others
  if [ ! -s "$B/kiss_icp.tum" ]; then
    # shellcheck disable=SC2086
    PYTHONPATH=${BENCH_PYTHONPATH:-$PYTHONPATH} python3 "$COMMON/run_kiss_icp.py" "$IN/bag" /hesai/pandar "$B/kiss_icp.tum" \
      --base-T-lidar $BASE_T_LIDAR --time-field timestamp --min-range 0.5 \
      --timing "$B/kiss_icp.timing.csv" > "$B/kiss_icp.log" 2>&1
    tail -1 "$B/kiss_icp.log"
  fi
done

ros2 run stride_tools benchmark.py "$D/bench"
