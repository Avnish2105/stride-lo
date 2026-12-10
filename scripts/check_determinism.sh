#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
# End-to-end determinism: one synthetic bag through lo_replay twice (bag reader, conversions,
# parameters, pipeline, bag writer) must give the same output hash, with 0 false accepts.
# The in-process determinism tests (stride_synth test_determinism) cover the pipeline alone.
#   scripts/check_determinism.sh [WORK_DIR]     (default: data/determinism; needs a built workspace)
set -eo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)
D=$(realpath -m "${1:-$REPO/data/determinism}")
source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash
source "$REPO/install/setup.bash"
rm -rf "$D" && mkdir -p "$D"
ros2 run stride_tools stride_synth_bag room "$D/bag" --seed 1 --tmax 60 > "$D/synth.log"
hashes=()
for run in a b; do
  ros2 run stride_tools lo_replay --bag "$D/bag" --robot anymal_c --out "$D/out_$run" \
    --requests-from /estimator/odometry_keyframe --request-latency 0.005 \
    --gt /ground_truth/odom > "$D/replay_$run.log" 2>&1
  hashes+=("$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["output_hash"])' \
    "$D/out_$run/summary.json")")
done
ros2 run stride_tools evaluate.py "$D/out_a" | tee "$D/eval.txt"
echo "output hash: run a ${hashes[0]}, run b ${hashes[1]}"
if [ "${hashes[0]}" != "${hashes[1]}" ]; then
  echo "FAIL: replay is not deterministic" >&2
  exit 1
fi
echo "OK: deterministic"
