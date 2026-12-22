#!/bin/bash
# localize.sh <scan-name> [seconds] - test whether the camera can find itself in a saved map.
# Loads that scan's map.area on the robot, builds NO new map, and shows the saved 3D map with
# a green dot where the camera thinks it is:  http://localhost:8088/viewer.html
# Stop with Ctrl+C.  Needs scans/<scan-name>/cloud.bin here and ~/almond_slam_runs/<scan-name>/map.area on the robot.
set -u
PROJ="$(cd "$(dirname "$0")" && pwd)"
NAME="${1:?usage: ./localize.sh <scan-name> [seconds]}"; DURATION="${2:-1200}"
. "$PROJ/config.sh"; RUN="almond_slam_runs/${NAME}_loc"; AREA="almond_slam_runs/$NAME/map.area"
SSH_OPTS=(-o ControlMaster=no -o ControlPath=none -o ServerAliveInterval=15)
[ -s "$PROJ/scans/$NAME/cloud.bin" ] || { echo "No scans/$NAME/cloud.bin on this Mac."; exit 1; }
ssh "${SSH_OPTS[@]}" -o BatchMode=yes -o ConnectTimeout=8 $ROBOT "test -s ~/$AREA" || { echo "No ~/$AREA on the robot (or robot unreachable)."; exit 1; }
BUSY=$(ssh "${SSH_OPTS[@]}" $ROBOT 'curl -k -s -m5 https://127.0.0.1:8001/api/op/status' 2>/dev/null)
case "$BUSY" in *'"running":true'*)
  # Teleoperation may run alongside, but only if it is not using the overhead camera.
  OVERHEAD=$(ssh "${SSH_OPTS[@]}" $ROBOT 'curl -k -s -m5 https://127.0.0.1:8001/api/settings' 2>/dev/null | python3 -c 'import sys,json; print(json.load(sys.stdin)["cameras"]["stream"].get("overhead"))' 2>/dev/null)
  if [ "$OVERHEAD" != "False" ]; then echo "An Axol operation is running and uses the overhead camera. Stop it, or turn off the overhead camera's Stream in Settings > Cameras and restart it."; exit 1; fi
  echo "    Teleoperation is running without the overhead camera - scanning alongside it.";;
esac
if ssh "${SSH_OPTS[@]}" $ROBOT "pgrep -f '[l]ive_capture.py|[z]ed_slam.py' >/dev/null"; then
  # A session is already running (often started by ./goto.sh). Do not start a second one: show its links, and bring the
  # tunnel and the status page back if they have gone.
  echo "A capture is already running on the robot - using it."
  if ! curl -s -m 3 -o /dev/null -f http://localhost:8088/meta.json; then
    ssh -f -N "${SSH_OPTS[@]}" -o ExitOnForwardFailure=yes -L 8088:127.0.0.1:8088 $ROBOT 2>/dev/null; sleep 1
    curl -s -m 3 -o /dev/null -f http://localhost:8088/meta.json || { echo "    It is not serving a live view on port 8088 (it may be a ./scan.sh run, or just ending). Stop it with ./goto.sh --stop and run this again."; exit 1; }
    echo "    Reconnected the tunnel to it."
  fi
  VIEW=http://localhost:8088/viewer.html
  if [ -x "$PROJ/.venv/bin/python" ] && [ -s "$PROJ/scans/$NAME/keyframes/keyframes.json" ]; then
    if ! curl -s -m 2 -o /dev/null -f http://localhost:8089/meta.json; then
      pkill -f "[r]elocalize_test.py .* --watch" 2>/dev/null; sleep 0.5
      nohup "$PROJ/.venv/bin/python" -u "$PROJ/relocalize_test.py" "$NAME" --watch > "$PROJ/.reloc_watch.log" 2>&1 &
      disown; echo "    Restarted the localization status page (ready in a few seconds)."
    fi
    VIEW=http://localhost:8089/viewer.html; echo "    Localization status page: http://localhost:8094/"
  fi
  echo "    Live map view:            $VIEW?camoff=$SLAM_CAM_AHEAD"
  echo "    Stop the session with:    ./goto.sh --stop"
  if [ -z "${NO_OPEN:-}" ]; then (sleep 4; open "$VIEW?camoff=$SLAM_CAM_AHEAD") & fi
  exit 0
fi
ssh -O cancel -L 8088:127.0.0.1:8088 $ROBOT 2>/dev/null
if lsof -ti tcp:8088 -sTCP:LISTEN >/dev/null 2>&1; then echo "Port 8088 on this Mac is in use. Close it and run again."; exit 1; fi
ssh "${SSH_OPTS[@]}" $ROBOT "rm -rf ~/$RUN; mkdir -p ~/$RUN/live; pkill -f '[h]ttp.server 8088' 2>/dev/null; true"
scp -q "${SSH_OPTS[@]}" "$PROJ/live_capture.py" $ROBOT:~/live_capture.py || exit 1
scp -q "${SSH_OPTS[@]}" "$PROJ/viewer/viewer.html" "$PROJ/scans/$NAME/cloud.bin" $ROBOT:~/$RUN/live/ || exit 1
if [ -s "$PROJ/scans/$NAME/nav.json" ]; then scp -q "${SSH_OPTS[@]}" "$PROJ/scans/$NAME/nav.json" $ROBOT:~/$RUN/live/; echo "    Route guidance to: $(python3 -c "import json,sys;print(json.load(open(sys.argv[1]))['goal_name'])" "$PROJ/scans/$NAME/nav.json")"; fi
if [ -s "$PROJ/scans/$NAME/labels.json" ]; then scp -q "${SSH_OPTS[@]}" "$PROJ/scans/$NAME/labels.json" $ROBOT:~/$RUN/live/; echo "    Labels from scans/$NAME/labels.json will be drawn on the camera picture."; else echo "    No labels yet for '$NAME' (add some with ./label.sh $NAME)."; fi
# Live "is it localized, and what does it see" page (relocalize_test.py --watch). Needs .venv with numpy + opencv and the scan's pictures.
WATCH=""; VIEW=http://localhost:8088/viewer.html
pkill -f "[r]elocalize_test.py .* --watch" 2>/dev/null; sleep 0.5
if [ -x "$PROJ/.venv/bin/python" ] && [ -s "$PROJ/scans/$NAME/keyframes/keyframes.json" ] && "$PROJ/.venv/bin/python" -c 'import cv2, numpy' 2>/dev/null; then
  "$PROJ/.venv/bin/python" -u "$PROJ/relocalize_test.py" "$NAME" --watch > "$PROJ/.reloc_watch.log" 2>&1 & WATCH=$!
  echo "    Localization status page: http://localhost:8094/   (opens when the first camera picture arrives)"
  VIEW=http://localhost:8089/viewer.html      # the same live session, with the position filled in from picture matching while ZED is searching
else echo "    No status page: it needs .venv (python3 -m venv .venv && .venv/bin/pip install numpy opencv-python-headless) and a scan made with pictures."; fi
if [ -z "${NO_OPEN:-}" ]; then (sleep 9; open "$VIEW?camoff=$SLAM_CAM_AHEAD") & fi
echo "==> Localizing in '$NAME'. View: $VIEW   (Ctrl+C to stop)"
echo "    'map memory: KNOWN_MAP' or 'LOOP_CLOSED' below means it recognised the saved map."
# the robot's own body as the camera sees it: everything up to 7 cm past the base's front edge and 10 cm past its sides (an antenna sticks out there; SLAM_BODY_MARGIN changes it)
BODY_FRONT=$(python3 -c "print(round($SLAM_BASE_SIZE/2 - $SLAM_CAM_AHEAD + 0.07, 3))"); BODY_HALF=$(python3 -c "print(round($SLAM_BASE_SIZE/2 + ${SLAM_BODY_MARGIN:-0.10}, 3))")
trap : INT
TTY=-tt; [ -t 0 ] || TTY=-T
ssh $TTY "${SSH_OPTS[@]}" -o ExitOnForwardFailure=yes -L 8088:127.0.0.1:8088 $ROBOT "
  cd ~/$RUN/live
  python3 -m http.server 8088 --bind 127.0.0.1 >/dev/null 2>&1 &
  python3 ~/live_capture.py ${SLAM_CAMERA_SERIAL:+--serial $SLAM_CAMERA_SERIAL} --name '${NAME}_loc' --localize --obstacles --overhang-height ${SLAM_OVERHANG_HEIGHT:-0.40} ${SLAM_OBSTACLE_OPTS:---depth neural} --body-front $BODY_FRONT --body-half $BODY_HALF --area-in ~/$AREA --duration $DURATION 2>&1 | (trap '' INT; exec grep --line-buffered -E '^\[live\]|Traceback|rror')
  pkill -f '[h]ttp.server 8088'
"
[ -n "$WATCH" ] && kill "$WATCH" 2>/dev/null
trap - INT
