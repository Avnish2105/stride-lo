#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
# Sample data for the quick start (docs/quickstart.md).
#
#   scripts/get_sample_data.sh [DIR]            synthetic bag, generated locally (~1 min, ~0.5 GB)
#   scripts/get_sample_data.sh --hilti [DIR]    + real data: Hilti 2022 exp14 (handheld Hesai XT32,
#                                               6 GB download, CC BY-NC-SA 3.0, needs `pip install rosbags`)
# DIR defaults to data/sample. The synthetic bag is the `room` scenario: an emulated Mid-360 with
# IMU, joint states, node requests and exact ground truth, in the real drivers' message types.
set -eo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)
HILTI=0
if [ "$1" = "--hilti" ]; then HILTI=1; shift; fi
D=$(realpath -m "${1:-$REPO/data/sample}")
source /opt/ros/jazzy/setup.bash
source "$REPO/install/setup.bash"
mkdir -p "$D"
if [ ! -d "$D/room" ]; then
  ros2 run stride_tools stride_synth_bag room "$D/room" --seed 1
fi
echo "synthetic sample: $D/room"
if [ "$HILTI" = 1 ]; then
  "$REPO/benchmarks/hilti2022/download.sh" "$D/hilti" exp14
  echo "Hilti exp14: $D/hilti/exp14 (see benchmarks/hilti2022/README.md)"
fi
