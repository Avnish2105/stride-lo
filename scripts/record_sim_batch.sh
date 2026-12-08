#!/usr/bin/env bash
# Record a batch of lo_sim bags unattended, then verify every bag.
#
#   scripts/record_sim_batch.sh [OUT_DIR] [SCENARIO...]
#   default OUT_DIR data/sim_bags/lo_sim_<date> (not data/bags: that is the read-only bag link,
#   which may point into the GPS-denied repo), default scenarios: all 7 lo_sim scenarios
#   start detached (survives the terminal / Claude session, not a container stop):
#     setsid nohup scripts/record_sim_batch.sh > data/status/record_batch.log 2>&1 &
#
# Each bag: headless lo_sim (no Gazebo, no RViz, no STRIDE node; lo_sim has no camera or VSLAM),
# rate 1.0, recorded with the launch's own `record:=true` topic list. lo_sim_rig never exits by
# itself, so a bag is stopped (SIGINT to the launch, in order) 3 s after the rig logs "scenario
# finished", or at the per-bag cap (scenario duration + 60 s; 600 s if the duration is unknown),
# which marks it TIMEOUT. A failed or timed-out bag never stops the batch. All bags are verified
# at the end (ros2 bag info counts vs. the scenario duration) into OUT_DIR/SUMMARY.txt.
# Live progress: data/status/board.json (scripts/board.py).
set -uo pipefail
ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
out="${1:-$ws/data/sim_bags/lo_sim_$(date +%Y%m%d)}"
shift || true
scenarios=("$@")
[[ ${#scenarios[@]} -eq 0 ]] && scenarios=(room warehouse corridor open_field stairs crowd turn180)
board="$ws/data/status/board.json"
mkdir -p "$(dirname "$board")"
if ! mkdir -p "$out" || ! out="$(cd "$out" && pwd)"; then
  echo "record_sim_batch.sh: cannot create output dir $out" >&2
  exit 1
fi

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$ws/install/setup.bash"
set -u
# Keep this batch's DDS traffic to itself and this machine.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID_BATCH:-77}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# ---- live board ---------------------------------------------------------------------------
# board ACTION ARGS: init | start ID LOG | done ID | fail ID | wait TEXT | note TEXT
board() {
  python3 - "$board" "$@" <<'EOF'
import json, sys, time
path, action, args = sys.argv[1], sys.argv[2], sys.argv[3:]
now = time.time()
try:
    b = json.load(open(path))
except Exception:
    b = {}
if action == 'init':
    est = {'room': 3, 'warehouse': 2.5, 'corridor': 2.5, 'open_field': 2.5, 'stairs': 2,
           'crowd': 3, 'turn180': 1.5}
    b = {'title': 'session 3a: record lo_sim bags (unattended)', 'waiting': '', 'note': '',
         'steps': [{'id': f'3a.{i + 1}', 'name': f'record {s}', 'est_min': est.get(s, 3),
                    'state': 'todo'} for i, s in enumerate(args)]
                  + [{'id': f'3a.{len(args) + 1}', 'name': 'verify all bags', 'est_min': 1,
                      'state': 'todo'}]}
else:
    for s in b.get('steps', []):
        if args and s['id'] == args[0]:
            if action == 'start':
                s.update(state='run', start=now, log=args[1] if len(args) > 1 else '')
            elif action in ('done', 'fail'):
                s.update(state=action, end=now)
    if action == 'note':
        b['note'] = args[0]
    if action == 'wait':
        b['waiting'] = args[0]
json.dump(b, open(path, 'w'), indent=1)
EOF
}

stop_launch() {  # SIGINT the launch's process group, escalate if it does not exit
  local pgid=$1
  kill -INT -- "-$pgid" 2>/dev/null
  for _ in $(seq 1 40); do kill -0 -- "-$pgid" 2>/dev/null || return 0; sleep 0.5; done
  kill -TERM -- "-$pgid" 2>/dev/null; sleep 3
  kill -KILL -- "-$pgid" 2>/dev/null
}

board init "${scenarios[@]}"
echo "batch: ${scenarios[*]} -> $out  (ROS_DOMAIN_ID $ROS_DOMAIN_ID)"
declare -A status
i=0
for sc in "${scenarios[@]}"; do
  i=$((i + 1))
  id="3a.$i"
  log="$out/$sc.launch.log"
  board start "$id" "$log"
  echo "== $sc  $(date +%H:%M:%S)"
  ( cd "$out" && exec setsid "$ws/scripts/run_fg" ros2 launch lo_sim sim.launch.py \
      scenario:="$sc" gazebo:=false rviz:=false lo:=false record:=true ) > "$log" 2>&1 &
  pid=$!
  t0=$SECONDS
  cap=600
  result=TIMEOUT
  while kill -0 "$pid" 2>/dev/null; do
    if [[ $cap -eq 600 ]]; then
      d="$(grep -oP "scenario '$sc' \(seed \d+, \K[0-9.]+(?= s\))" "$log" | head -1)"
      [[ -n "$d" ]] && cap=$(( ${d%.*} + 60 ))
    fi
    if grep -q "scenario finished" "$log"; then sleep 3; result=OK; break; fi
    if (( SECONDS - t0 > cap )); then result=TIMEOUT; break; fi
    sleep 1
  done
  if kill -0 "$pid" 2>/dev/null; then
    stop_launch "$pid"
  elif [[ $result != OK ]]; then
    result=EXITED
  fi
  wait "$pid" 2>/dev/null
  status[$sc]=$result
  echo "   $sc: $result after $((SECONDS - t0)) s (cap $cap s)"
  if [[ $result == OK ]]; then board done "$id"; else board fail "$id"; fi
  sleep 2
done

# ---- verify -------------------------------------------------------------------------------
vid="3a.$((i + 1))"
board start "$vid" "$out/SUMMARY.txt"
{
  echo "lo_sim batch $(date '+%F %T'), out $out"
  printf '%-11s %-8s %8s %7s %7s %7s %6s %5s %5s  %s\n' scenario run dur_s lidar lid_hz imu gt tf_st urdf verdict
  for sc in "${scenarios[@]}"; do
    bag="$(ls -d "$out"/sim_"${sc}"_* 2>/dev/null | tail -1)"
    if [[ -z "$bag" ]]; then
      printf '%-11s %-8s %s\n' "$sc" "${status[$sc]}" "NO BAG"; continue
    fi
    info="$(ros2 bag info "$bag" 2>&1)"
    cnt() { grep -F "Topic: $1 " <<< "$info" | grep -oP 'Count: \K[0-9]+' | head -1; }
    dur="$(grep -oP 'Duration:\s*\K[0-9.]+' <<< "$info" | head -1)"
    lid="$(cnt /livox/lidar)"; imu="$(cnt /livox/imu)"; gt="$(cnt /ground_truth/odom)"
    tfs="$(cnt /tf_static)"; urdf="$(cnt /robot_description)"
    sd="$(grep -oP "scenario '$sc' \(seed \d+, \K[0-9.]+" "$out/$sc.launch.log" | head -1)"
    verdict="$(python3 - "${dur:-0}" "${lid:-0}" "${imu:-0}" "${gt:-0}" "${tfs:-0}" "${urdf:-0}" "${sd:-0}" "${status[$sc]}" <<'EOF'
import sys
dur, lid, imu, gt, tfs, urdf, sd = (float(x) for x in sys.argv[1:8])
run = sys.argv[8]
bad = []
if run != 'OK':
    bad.append(run)
if sd > 0 and lid < 0.95 * 10 * sd:
    bad.append(f'lidar {lid:.0f} < 95% of {10 * sd:.0f}')
if imu < 10 * lid:
    bad.append('imu low')
if gt == 0:
    bad.append('no gt')
if tfs == 0 or urdf == 0:
    bad.append('no tf_static/urdf')
print('OK' if not bad else 'BAD: ' + ', '.join(bad))
EOF
)"
    lhz="$(python3 -c "print(f'{${lid:-0}/max(${dur:-1},1e-9):.1f}')")"
    printf '%-11s %-8s %8s %7s %7s %7s %6s %5s %5s  %s\n' "$sc" "${status[$sc]}" "${dur:-?}" \
      "${lid:-0}" "$lhz" "${imu:-0}" "${gt:-0}" "${tfs:-0}" "${urdf:-0}" "$verdict"
  done
  echo
  du -sh "$out" | cut -f1 | sed 's/^/total size: /'
} > "$out/SUMMARY.txt" 2>&1
cat "$out/SUMMARY.txt"
board done "$vid"
nbad=$(grep -c -E 'BAD|NO BAG' "$out/SUMMARY.txt" || true)
board note "batch finished: $nbad bad bag(s). Summary: $out/SUMMARY.txt"
echo "batch finished $(date +%H:%M:%S)"
