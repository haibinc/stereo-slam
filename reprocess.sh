#!/bin/bash
# reprocess.sh <scan-name> [--mounted] - rebuild a scan's map from its recording at higher quality
# (better depth model, 2 cm detail). Runs on the robot, copies the result to scans/<name>_hq/.
set -u
PROJ="$(cd "$(dirname "$0")" && pwd)"
NAME="${1:?usage: ./reprocess.sh <scan-name>}"
EXTRA=""; [ "${2:-}" = "--mounted" ] && EXTRA="--min-depth 1.2 --carve 0.5"   # --mounted: the camera rode on the robot, so hide the robot's own body
. "$PROJ/config.sh"; SSH_OPTS=(-o ControlMaster=no -o ControlPath=none -o ServerAliveInterval=15)
ssh "${SSH_OPTS[@]}" $ROBOT "test -s ~/almond_slam_runs/$NAME/recording.svo2" || { echo "No recording for '$NAME' on the robot."; exit 1; }
scp -q "${SSH_OPTS[@]}" "$PROJ/live_capture.py" $ROBOT:~/live_capture.py
echo "==> Reprocessing '$NAME' on the robot (a few minutes)..."
ssh "${SSH_OPTS[@]}" $ROBOT "rm -rf ~/almond_slam_runs/${NAME}_hq; python3 ~/live_capture.py --name '${NAME}_hq' --svo-input ~/almond_slam_runs/$NAME/recording.svo2 --depth neural --map-resolution 0.02 --duration 0 $EXTRA 2>&1 | grep --line-buffered -E '^\[live\]|Traceback|rror'"
OUT="$PROJ/scans/${NAME}_hq"; mkdir -p "$OUT"
scp -q "${SSH_OPTS[@]}" $ROBOT:~/almond_slam_runs/${NAME}_hq/map.ply $ROBOT:~/almond_slam_runs/${NAME}_hq/live/cloud.bin $ROBOT:~/almond_slam_runs/${NAME}_hq/live/meta.json "$OUT/" || { echo "Reprocess produced no map."; exit 1; }
cp "$PROJ/viewer/viewer.html" "$OUT/"
pkill -f "[h]ttp.server 8092" 2>/dev/null; (cd "$OUT" && python3 -m http.server 8092 --bind 127.0.0.1 >/dev/null 2>&1 &)
sleep 1; [ -z "${NO_OPEN:-}" ] && open "http://localhost:8092/viewer.html"
echo "==> Saved: $OUT   view: http://localhost:8092/viewer.html"
