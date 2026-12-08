#!/usr/bin/env bash
# Flag-off identity check for opt-in front-end features (long map, DECISIONS I53).
# Replays a fixed sample of bags with an install tree and records the sha256 of a full-precision
# dump of every output factor and debug pose (scripts/dump_replay_output.py; independent of
# lo_replay's own output_hash, which hashed CDR padding before the 9e157da fix). Run once with a frozen baseline install and once with the current
# install; `compare` reports any mission whose hash differs.
#
#   scripts/check_flag_off.sh run  LABEL INSTALL_DIR [--set k=v ...]
#   scripts/check_flag_off.sh compare LABEL_A LABEL_B
#
# Outputs: data/flag_off/LABEL/<bag>.json (lo_replay summary) and hashes.txt.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT_ROOT="$ROOT/data/flag_off"
GT="$ROOT/data/grandtour/ros2"
GT_CFG="$ROOT/src/lo_ros/config/anymal_d_grandtour.yaml"
MISSIONS=(SBB-1 LEICA-1 ETH-1 SPX-2 ARC-2)
SIM=(/data/bags/batch_1123_stride/outdoor_rough/attempt_01_seed1/bag /data/bags/batch_1123_stride/warehouse/attempt_01_seed1/bag)

cmd="${1:-}"; shift || true
case "$cmd" in
run)
  label="$1"; install="$2"; shift 2
  sets=("$@")
  out="$OUT_ROOT/$label"; mkdir -p "$out"
  # shellcheck disable=SC1091
  set +u; source /opt/ros/jazzy/setup.bash; source "$install/local_setup.bash"; set -u
  replay="$install/lo_tools/lib/lo_tools/lo_replay"
  pids=()
  for m in "${MISSIONS[@]}"; do
    ( timeout 3600 "$replay" --bag "$GT/$m" --robot default --config "$GT_CFG" \
        --requests-imu /livox/imu --request-rate 10 --gt /ground_truth/odom \
        --out "$out/$m" "${sets[@]}" > "$out/$m.log" 2>&1
      cp "$out/$m/"*summary.json "$out/$m.json" 2>/dev/null || true
      python3 "$ROOT/scripts/dump_replay_output.py" "$out/$m" "$out/$m.dump" && \
        sha256sum "$out/$m.dump" | cut -c1-16 > "$out/$m.sha"
      rm -rf "${out:?}/$m" "$out/$m.dump" ) &
    pids+=($!)
  done
  for b in "${SIM[@]}"; do
    n="sim_$(basename "$(dirname "$(dirname "$b")")")"
    ( timeout 3600 "$replay" --bag "$b" --robot anymal_c --out "$out/$n" "${sets[@]}" \
        > "$out/$n.log" 2>&1
      cp "$out/$n/"*summary.json "$out/$n.json" 2>/dev/null || true
      python3 "$ROOT/scripts/dump_replay_output.py" "$out/$n" "$out/$n.dump" && \
        sha256sum "$out/$n.dump" | cut -c1-16 > "$out/$n.sha"
      rm -rf "${out:?}/$n" "$out/$n.dump" ) &
    pids+=($!)
  done
  for p in "${pids[@]}"; do wait "$p" || true; done
  : > "$out/hashes.txt"
  for j in "$out"/*.json; do
    b="${j%.json}"
    h=$(cat "$b.sha" 2>/dev/null || echo '?')
    echo "$(basename "$b") $h" >> "$out/hashes.txt"
  done
  cat "$out/hashes.txt"
  ;;
compare)
  a="$OUT_ROOT/$1/hashes.txt"; b="$OUT_ROOT/$2/hashes.txt"
  if grep -q ' ?$' "$a" "$b"; then echo "MISSING HASH (a replay failed)"; exit 1; fi
  if diff <(sort "$a") <(sort "$b"); then
    echo "IDENTICAL ($(wc -l < "$a") bags)"
  else
    echo "DIFFERENT"; exit 1
  fi
  ;;
*)
  sed -n 2,11p "$0"; exit 2 ;;
esac
