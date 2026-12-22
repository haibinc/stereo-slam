#!/bin/bash
# scan.sh - start a live 3D scan with Almond's ZED X Mini, from the Mac.
#
#   ./scan.sh                 # scan named livingroom_<time>, stop with Ctrl+C
#   ./scan.sh kitchen         # give the scan a name
#   ./scan.sh kitchen 120     # stop by itself after 120 seconds
#   ./scan.sh room_night --extend room_day   # continue an existing scan's map (same coordinates), e.g. in
#                             # different lighting or to fill gaps; the old scan is not changed.
#
# What it does: starts the capture on the robot, opens the live 3D view in your
# browser (http://localhost:8088/viewer.html), and when you press Ctrl+C it saves
# the map on the robot and copies it into scans/<name>/ here, then opens the result.
# Needs: Mac on the robot's Wi-Fi, SSH to the robot working (see config.example), no Axol operation running.

set -u
PROJ="$(cd "$(dirname "$0")" && pwd)"
NAME="${1:-livingroom_$(date +%H%M)}"
DURATION=1200; BASE=""
if [ "${2:-}" = "--extend" ]; then BASE="${3:?usage: ./scan.sh <name> --extend <existing-scan>}"; elif [ -n "${2:-}" ]; then DURATION="$2"; fi
. "$PROJ/config.sh"
EXTRA="${SLAM_CAMERA_SERIAL:+--serial $SLAM_CAMERA_SERIAL}"   # extra capture options; set automatically when the camera rides on the robot
RUN="almond_slam_runs/$NAME"
SSH_OPTS=(-o ControlMaster=no -o ControlPath=none -o ServerAliveInterval=15)

echo "==> Checking the robot..."
ssh "${SSH_OPTS[@]}" -o BatchMode=yes -o ConnectTimeout=8 $ROBOT true || { echo "Cannot reach the robot with 'ssh $ROBOT'. Is the Mac on the robot's Wi-Fi?"; exit 1; }
BUSY=$(ssh "${SSH_OPTS[@]}" $ROBOT 'curl -k -s -m5 https://127.0.0.1:8001/api/op/status' 2>/dev/null)
case "$BUSY" in *'"running":true'*)
  # Teleoperation may run alongside, but only if it is not using the overhead camera.
  OVERHEAD=$(ssh "${SSH_OPTS[@]}" $ROBOT 'curl -k -s -m5 https://127.0.0.1:8001/api/settings' 2>/dev/null | python3 -c 'import sys,json; print(json.load(sys.stdin)["cameras"]["stream"].get("overhead"))' 2>/dev/null)
  if [ "$OVERHEAD" != "False" ]; then echo "An Axol operation is running and uses the overhead camera. Stop it, or turn off the overhead camera's Stream in Settings > Cameras and restart it."; exit 1; fi
  echo "    Teleoperation is running without the overhead camera - scanning alongside it."
  echo "    Camera-on-robot mode: ignoring anything nearer than 1.2 m (the robot's own arms and base)."
  EXTRA="$EXTRA --min-depth 1.2 --carve 0.5";;
esac
if ssh "${SSH_OPTS[@]}" $ROBOT "pgrep -f '[l]ive_capture.py|[z]ed_slam.py' >/dev/null"; then echo "A capture is already running on the robot. Stop it first: ssh $ROBOT 'pkill -INT -f live_capture.py'"; exit 1; fi
if ssh "${SSH_OPTS[@]}" $ROBOT "test -e ~/$RUN/map.ply"; then echo "A scan named '$NAME' already exists on the robot. Pick another name."; exit 1; fi

if [ -n "$BASE" ]; then
  ssh "${SSH_OPTS[@]}" $ROBOT "test -s ~/almond_slam_runs/$BASE/map.area" || { echo "No saved map for '$BASE' on the robot (~/almond_slam_runs/$BASE/map.area)."; exit 1; }
  EXTRA="$EXTRA --area-in \$HOME/almond_slam_runs/$BASE/map.area --extends $BASE"
  echo "    Continuing the map of '$BASE'. Start by looking at an area that scan covered; mapping begins once it is recognised."
fi

# free the local port the live view uses (a forward left over from an earlier session)
ssh -O cancel -L 8088:127.0.0.1:8088 $ROBOT 2>/dev/null
if lsof -ti tcp:8088 -sTCP:LISTEN >/dev/null 2>&1; then echo "Port 8088 on this Mac is in use by: $(lsof -i tcp:8088 -sTCP:LISTEN | tail -1 | awk '{print $1, "pid", $2}'). Close it and run again."; exit 1; fi

echo "==> Copying the capture script and viewer to the robot..."
ssh "${SSH_OPTS[@]}" $ROBOT "mkdir -p ~/$RUN/live; pkill -f '[h]ttp.server 8088' 2>/dev/null; true"
scp -q "${SSH_OPTS[@]}" "$PROJ/live_capture.py" $ROBOT:~/live_capture.py || exit 1
scp -q "${SSH_OPTS[@]}" "$PROJ/viewer/viewer.html" $ROBOT:~/$RUN/live/viewer.html || exit 1

if [ -z "${NO_OPEN:-}" ]; then (sleep 9; open "http://localhost:8088/viewer.html") & fi

echo "==> Scanning '$NAME'. Live 3D view: http://localhost:8088/viewer.html"
echo "    Hold still until the badge is green, then walk the room slowly."
echo "    Press Ctrl+C here when you are done (it saves the map; do not close this window)."
trap : INT   # Ctrl+C goes to the robot's capture, and this script carries on to the copy step
TTY=-tt; [ -t 0 ] || TTY=-T
ssh $TTY "${SSH_OPTS[@]}" -o ExitOnForwardFailure=yes -L 8088:127.0.0.1:8088 $ROBOT "
  cd ~/$RUN/live
  python3 -m http.server 8088 --bind 127.0.0.1 >/dev/null 2>&1 &
  python3 ~/live_capture.py --name '$NAME' --duration $DURATION --keyframes 150 $EXTRA 2>&1 | (trap '' INT; exec grep --line-buffered -E '^\[live\]|Traceback|rror')
  pkill -f '[h]ttp.server 8088'
"
trap - INT

echo "==> Copying the result to the Mac..."
OUT="$PROJ/scans/$NAME"; mkdir -p "$OUT"
scp -q "${SSH_OPTS[@]}" $ROBOT:~/$RUN/map.ply $ROBOT:~/$RUN/run.json "$OUT/" 2>/dev/null
scp -q "${SSH_OPTS[@]}" $ROBOT:~/$RUN/live/cloud.bin $ROBOT:~/$RUN/live/meta.json "$OUT/" 2>/dev/null
scp -q -r "${SSH_OPTS[@]}" $ROBOT:~/$RUN/keyframes "$OUT/" 2>/dev/null   # camera pictures with positions: used by label.sh and the localization status page
cp "$PROJ/viewer/viewer.html" "$OUT/"
if [ ! -s "$OUT/map.ply" ]; then echo "No map came back. Look at the messages above; the recording (if any) is on the robot in ~/$RUN."; exit 1; fi
cat "$OUT/run.json" 2>/dev/null | grep -E '"frames"|"tracked"|"seconds"|"points"'
echo "==> Saved: $OUT  (map.ply opens in MeshLab / CloudCompare)"
echo "    The raw recording and area memory stay on the robot in ~/$RUN"

PORT=8091
if [ -z "${NO_OPEN:-}" ]; then
  pkill -f "[v]iewer_server.py .* $PORT" 2>/dev/null
  (python3 "$PROJ/viewer/viewer_server.py" "$OUT" $PORT >/dev/null 2>&1 &)
  sleep 1; open "http://localhost:$PORT/viewer.html"
  echo "==> Final 3D map (you can add labels in it): http://localhost:$PORT/viewer.html"
  echo "    Open it again later with: ./label.sh $NAME"
fi
echo "    Sharper version (2 cm, better depth, takes a few minutes):  ./reprocess.sh $NAME"
