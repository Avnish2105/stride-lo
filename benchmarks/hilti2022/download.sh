#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
# Download and convert the Hilti SLAM Challenge 2022 sequences used by the benchmark.
#
#   benchmarks/hilti2022/download.sh DATA_DIR [SEQ ...]     default: exp14 exp18
#
# Per sequence: the ROS 1 bag (6-9 GB) and its ground truth from the dataset's Hugging Face mirror,
# then convert.py writes DATA_DIR/SEQ/{bag,gt.tum} (~3-4.5 GB) and the raw bag is deleted.
# Needs ~9 GB free during one conversion, `pip install rosbags numpy`.
# License: CC BY-NC-SA 3.0 (hilti-challenge.com). Do not redistribute the data outside its terms.
set -eo pipefail
REPO=$(cd "$(dirname "$0")/../.." && pwd)
D=$(realpath -m "$1"); shift || true
[ $# -gt 0 ] || set -- exp14 exp18
URL=https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2022/resolve/main
declare -A NAME=([exp14]=exp14_basement_2 [exp18]=exp18_corridor_lower_gallery_2)
mkdir -p "$D/raw"
for SEQ in "$@"; do
  n=${NAME[$SEQ]}
  [ -n "$n" ] || { echo "unknown sequence $SEQ (known: ${!NAME[*]})"; exit 1; }
  if [ -f "$D/$SEQ/gt.tum" ]; then echo "$SEQ: already converted"; continue; fi
  curl -fL --retry 3 -o "$D/raw/${n}_imu.txt" "$URL/ground_truth/${n}_imu.txt"
  curl -fL --retry 3 -C - -o "$D/raw/$n.bag" "$URL/rosbags/$n.bag"
  python3 "$REPO/benchmarks/hilti2022/convert.py" "$D/raw/$n.bag" "$D/$SEQ" --gt "$D/raw/${n}_imu.txt"
  rm -f "${D:?}/raw/$n.bag"
done
