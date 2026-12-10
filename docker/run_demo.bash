#!/usr/bin/env bash
# Headless InGVIO demo on (a prefix of) the GVINS sports_field bag.
set -uo pipefail
source /ws/devel/setup.bash
MODE=${MODE:-mono}; RATE=${RATE:-1.0}; BAG=${BAG:-/data/sports_field_head.bag}
OUT_DIR=${OUT_DIR:-/data/ingvio_out_${MODE}}; export OUT_DIR
PORT=${ROS_MASTER_URI##*:}; PORT=${PORT:-11311}
export ROS_MASTER_URI=http://localhost:${PORT} ROS_HOSTNAME=localhost
LOG=/tmp/ingvio_${MODE}.log

[ -f "$BAG" ] || { echo "[demo] bag $BAG not found (run docker/fetch_sample.sh)"; echo "[demo] RESULT: FAIL"; exit 1; }
# a truncated bag (range download) has no index: reindex once
if ! timeout 120 rosbag info "$BAG" > /tmp/baginfo.txt 2>&1; then
  echo "[demo] reindexing $BAG (truncated download) ..."
  mkdir -p "$(dirname "$BAG")/reindexed"
  rosbag reindex --output-dir="$(dirname "$BAG")/reindexed" "$BAG" >/dev/null 2>&1 || true
  if [ -f "$(dirname "$BAG")/reindexed/$(basename "$BAG")" ]; then
    mv -f "$(dirname "$BAG")/reindexed/$(basename "$BAG")" "$BAG" && rmdir "$(dirname "$BAG")/reindexed"
  fi
  rosbag info "$BAG" > /tmp/baginfo.txt 2>&1 || { cat /tmp/baginfo.txt; echo "[demo] RESULT: FAIL"; exit 1; }
fi
grep -E "^(duration|start|end|size|messages)" /tmp/baginfo.txt | sed 's/^/[demo] bag /'

roscore -p "$PORT" > /tmp/roscore.log 2>&1 &
for i in $(seq 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done
python3 /ws/src/InGVIO/docker/evaluate.py > /tmp/eval.log 2>&1 &
EVAL=$!
roslaunch /ws/src/InGVIO/docker/ingvio_headless.launch mode:=$MODE > "$LOG" 2>&1 &
LAUNCH=$!
sleep 5
echo "[demo] playing $BAG (mode=$MODE, rate=$RATE${DURATION:+, duration=${DURATION}s})"
rosbag play -q -r "$RATE" -d 1 ${DURATION:+-u $DURATION} "$BAG"
sleep 3
kill -INT $EVAL; wait $EVAL
kill -INT $LAUNCH; wait $LAUNCH 2>/dev/null
cp "$LOG" /tmp/eval.log "$OUT_DIR"/ 2>/dev/null

echo "[demo] ---- estimator log excerpts ----"
grep -aE "ImuPropagator\]: Gravity|GnssSync\]: gnss time|GvioAligner|GnssManager\]: Local to ENU" "$LOG" | sed 's/\x1b\[[0-9;]*m//g' | head -20
grep -aE "One loop (mono|stereo) callback" "$LOG" | sed 's/\x1b\[[0-9;]*m//g' | tail -1
grep -a "^\[eval\]" /tmp/eval.log
python3 - "$OUT_DIR/summary.json" <<'PY'
import json, sys
r = json.load(open(sys.argv[1]))
aligned = r.get("gt", 0) > 0
ok = r.get("w", 0) > 100 and r.get("nan", 1) == 0 and aligned and r.get("ate_rmse_m", 1e9) < 20.0
print("[demo] poses=%d gnss_aligned=%s gt_matched=%s ATE_RMSE=%s m horiz_RMSE=%s m SPP_RMSE=%s m path=%s m"
      % (r.get("w", 0), aligned, r.get("gt_matched"), round(r.get("ate_rmse_m", float("nan")), 3),
         round(r.get("horiz_rmse_m", float("nan")), 3), round(r.get("spp_rmse_m", float("nan")), 3),
         round(r.get("gt_path_m", float("nan")), 1)))
print("[demo] RESULT: " + ("PASS" if ok else "FAIL"))
sys.exit(0 if ok else 1)
PY
