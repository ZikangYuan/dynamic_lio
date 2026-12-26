#!/usr/bin/env bash
# Give complete UTBM sequences to the Dynamic-LIO node, one after the other, and score the poses. With `kitti` in
# SEQUENCES, label the points of the SemanticKITTI windows first (a stand-in, not used for the result).
set -eo pipefail
DATA_DIR=${DATA_DIR:-/data}
OUT_DIR=${OUT_DIR:-/out}
SEQUENCES=${SEQUENCES:-utbm_1 utbm_2 utbm_3}
LOOP=${LOOP:-0}
RINGS=${RINGS:-}    # KITTI: 1 = line numbers from the order of the points, else from the vertical angle
SPEED=${SPEED:-2}   # highest play speed, times real time; the player also waits for the node
NODE=${NODE:-lio_optimization}   # the released node; build_variants.sh describes the others
KITTI=kitti_windows
[[ $NODE != lio_paper ]] || KITTI=kitti_windows_paper
HERE=$(cd "$(dirname "$0")" && pwd)
# shellcheck disable=SC1091
source /catkin_ws/devel/setup.bash
WORK=$(mktemp -d)
export ROS_HOME=$WORK/ros HOME=$WORK ROSCONSOLE_STDOUT_LINE_BUFFERED=1 OMP_WAIT_POLICY=passive
LAUNCH=
stop() {
  [[ -z $LAUNCH ]] || { kill "$LAUNCH" 2>/dev/null || true; wait "$LAUNCH" 2>/dev/null || true; }
  LAUNCH=
}
trap 'stop; rm -rf "$WORK"' EXIT

wait_for() {  # <command that must succeed>, while the last background job lives
  until timeout 20 bash -c "$1" >/dev/null 2>&1; do
    kill -0 "$LAUNCH" 2>/dev/null || return 1
    sleep 1
  done
}

run_utbm() {
  local name=$1 out=$OUT_DIR/$1 loop=false
  [[ $LOOP == 0 ]] || { loop=true; SPEED=1; }
  mkdir -p "$out"
  rm -f "${out:?}"/{pose,velocity,bias,final_pose,scans}.txt "${out:?}"/node.log
  echo "[demo] $name: node $NODE, load average $(cut -d' ' -f1-3 /proc/loadavg)"
  roslaunch "$HERE/headless.launch" config:="$HERE/config/utbm.yaml" output_path:="$out" utbm:=true \
    loop:=$loop node:="$NODE" > "$out/node.log" 2>&1 &
  LAUNCH=$!
  wait_for "rosnode list | grep -q '^/lio_optimization$'" || { cat "$out/node.log"; return 1; }
  sleep 3
  python3 "$HERE/play.py" "$DATA_DIR/$name.bag" "$out/scans.txt" "$SPEED" || true
  [[ $LOOP == 0 ]] || sleep 30   # the loop closure node works on in its own threads
  if ! kill -0 "$LAUNCH" 2>/dev/null; then
    echo "[demo] $name: the node stopped before the end"
    tail -n 5 "$out/node.log"
  fi
  stop
  echo "[demo] $name: finished, load average $(cut -d' ' -f1-3 /proc/loadavg)"
}

run_kitti() {
  local seq=$1 first=$2 last=$3 sequence=$DATA_DIR/sequences/$1 out=$OUT_DIR/kitti_$1
  mkdir -p "$out" "$WORK/$seq"
  python3 "$HERE/kitti.py" poses "$sequence" "$first" "$last" "$out/poses.txt"
  "/catkin_ws/devel/lib/sr_lio/$KITTI" "$sequence/velodyne" "$first" "$last" "$out/poses.txt" \
    "$WORK/$seq" ${RINGS:+rings} > "$out/node.log" 2>&1 || { tail -n 5 "$out/node.log"; return 1; }
  grep '^\[kitti\]' "$out/node.log" | sed "s/kitti\]/kitti] $seq:/"
  python3 "$HERE/kitti.py" score "$sequence" "$first" "$last" "$out/poses.txt" "$WORK/$seq" \
    | tee "$out/score.txt"
  rm -rf "${WORK:?}/$seq"
}

odometry=()
kitti=0
for name in $SEQUENCES; do
  if [[ $name == kitti ]]; then
    kitti=1
    need=$DATA_DIR/sequences/07/velodyne/000820.bin
  else
    odometry+=("$name")
    need=$DATA_DIR/$name.bag
  fi
  if [[ ! -e $need ]]; then
    echo "[demo] $need is missing: run docker/fetch_data.py <data> on the host first"
    echo "[demo] RESULT: FAIL"
    exit 1
  fi
done

if [[ $kitti == 1 ]]; then
  echo "[kitti] detection of the authors, but driver and poses are ours: not used for the result"
  roscore > "$OUT_DIR/roscore.log" 2>&1 &
  LAUNCH=$!
  wait_for "rosparam load '$HERE/config/kitti.yaml'"
  while read -r seq first last; do
    run_kitti "$seq" "$first" "$last" < /dev/null
  done <<< $'00 4390 4530\n01 150 250\n02 860 950\n05 2350 2670\n07 630 820'
  stop
fi
[[ ${#odometry[@]} -gt 0 ]] || exit 0
for name in "${odometry[@]}"; do
  run_utbm "$name"
done
export NODE
python3 "$HERE/evaluate.py" "$DATA_DIR" "$OUT_DIR" "${odometry[@]}" | tee "$OUT_DIR/result.txt"
grep -q "RESULT: PASS" "$OUT_DIR/result.txt"
