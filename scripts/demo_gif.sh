#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
# Rebuild docs/media/demo.gif: the synthetic `demo` scene (room -> 70 m featureless corridor -> room)
# as a bag, replayed through STRIDE, rendered with scripts/demo_gif.py. Synthetic on purpose: the
# GIF must be redistributable, and the ground truth is exact. ~2 GB scratch in WORK (deleted).
#   scripts/demo_gif.sh [WORK_DIR]        default data/demo
set -eo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)
W=$(realpath -m "${1:-$REPO/data/demo}")
source /opt/ros/jazzy/setup.bash
source "$REPO/install/setup.bash"
mkdir -p "$W" "$REPO/docs/media"
rm -rf "${W:?}/bag" "${W:?}/out"
ros2 run stride_tools stride_synth_bag demo "$W/bag" --seed 1
ros2 run stride_tools lo_replay --bag "$W/bag" --robot anymal_c --out "$W/out" \
  --requests-from /estimator/odometry_keyframe --request-latency 0.005 --gt /ground_truth/odom \
  --cloud-dump "$W/clouds.bin"
ros2 run stride_tools evaluate.py "$W/out" | head -2
python3 "$REPO/scripts/demo_gif.py" "$W/out" "$W/clouds.bin" "$REPO/docs/media/demo.gif"
rm -rf "${W:?}/bag"
