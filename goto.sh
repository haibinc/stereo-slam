#!/bin/bash
# goto.sh <scan>                     Open the map, click the exact spot and facing direction, then drive there. THIS MOVES THE ROBOT.
# goto.sh <scan> "<place>" [speed]   Drive to a labeled place instead (stops on the nearest clear floor, no set direction).
# goto.sh <scan> --list              List the labeled places.
# goto.sh --stop                     Stop what goto uses: localization, Jog and the command tunnel.
#
# It plans the route, starts localization and Almond's Jog operation (base only, arms off) if they are
# not already running, waits until the saved map is recognised, then drives with drive_route.py.
# Ctrl+C stops the robot. Localization and Jog are left running afterwards so the next goto starts at once.
# speed is in m/s (default 0.05, hard limit 0.10). Someone must be at the E-stop: it cannot see new obstacles.
set -u
PROJ="$(cd "$(dirname "$0")" && pwd)"; . "$PROJ/config.sh"
SSH_OPTS=(-T -o ControlMaster=no -o ControlPath=none -o BatchMode=yes -o ConnectTimeout=8)
rsh() { ssh "${SSH_OPTS[@]}" $ROBOT "$@"; }
api() { rsh "curl -k -s -m 20 $1 https://127.0.0.1:8001$2"; }
field() { python3 -c 'import sys,json
try: d=json.load(sys.stdin)
except Exception: d={}
for k in sys.argv[1].split("."): d=(d or {}).get(k) if isinstance(d,dict) else None
print("" if d is None else d)' "$1"; }
detach() { local log="$1"; shift; python3 -c 'import subprocess,sys; subprocess.Popen(sys.argv[2:], stdin=subprocess.DEVNULL, stdout=open(sys.argv[1],"w"), stderr=subprocess.STDOUT, start_new_session=True)' "$log" "$@"; }
TUNNEL="127.0.0.1:8001:127.0.0.1:8001"

if [ "${1:-}" = "--stop" ]; then
  rsh "pkill -INT -f '[l]ive_capture.py.*--localize'" && echo "localization: stopping" || echo "localization: was not running"
  if [ "$(api '' /api/op/status | field session.command)" = "jog" ] && [ "$(api '' /api/op/status | field running)" = "True" ]; then api '-X POST' /api/op/stop >/dev/null; echo "Jog: stopped"; else echo "Jog: was not running"; fi
  pkill -f "ssh.*-L $TUNNEL" && echo "command tunnel: closed" || echo "command tunnel: was not open"
  exit 0
fi

SCAN="${1:?usage: ./goto.sh <scan>   |   ./goto.sh <scan> \"<place>\" [speed]   |   ./goto.sh <scan> --list   |   ./goto.sh --stop}"; PLACE="${2:-}"; SPEED="${3:-0.05}"
LIST=0; [ "$PLACE" = "--list" ] && { LIST=1; PLACE=""; }
case "$PLACE" in [0-9]*.[0-9]*|0.*) case "$PLACE" in *,*) ;; *) SPEED="$PLACE"; PLACE="";; esac;; esac   # ./goto.sh <scan> 0.08 = pick on the map, at that speed
[ -s "$PROJ/scans/$SCAN/cloud.bin" ] || { echo "No scan called '$SCAN' on this Mac (scans/$SCAN)."; exit 1; }
# match the place loosely: case, gray/grey, and "gray bed" for "grey daybed"; coordinates x,y pass through
GOAL=$(python3 - "$PROJ/scans/$SCAN/labels.json" "$PLACE" <<'EOF'
import json, re, sys
try: names = [l["name"] for l in json.load(open(sys.argv[1]))["labels"]]
except Exception: names = []
q = sys.argv[2].strip(); norm = lambda s: s.lower().replace("gray", "grey")
if not q: print("LIST:" + ", ".join(names)); sys.exit()
if re.fullmatch(r"\s*-?[\d.]+\s*,\s*-?[\d.]+\s*", q): print(q); sys.exit()
hit = [n for n in names if norm(n) == norm(q)] or [n for n in names if all(w in norm(n) for w in norm(q).split())]
print(hit[0] if len(hit) == 1 else ("AMBIGUOUS:" if hit else "NONE:") + ", ".join(hit or names))
EOF
)
PICKED=""
case "$GOAL" in
  LIST:*)
    if [ $LIST = 1 ]; then echo "Places in '$SCAN': ${GOAL#LIST:}"; exit 0; fi
    # no place named: open the map and wait for a clicked spot + direction
    DIR="$PROJ/scans/$SCAN"; cp "$PROJ/viewer/viewer.html" "$DIR/"; [ -s "$DIR/meta.json" ] || echo '{"state":"map","version":1}' > "$DIR/meta.json"; rm -f "$DIR/goal.json"
    pkill -f "[v]iewer_server.py .* 8093" 2>/dev/null
    python3 "$PROJ/viewer/viewer_server.py" "$DIR" 8093 >/dev/null 2>&1 & SRV=$!
    trap 'kill $SRV 2>/dev/null; echo; echo "Cancelled. Nothing was driven."; exit 1' INT
    sleep 1; open "http://localhost:8093/viewer.html?pick=1"
    echo "==> The map is open in your browser: click the spot, click the direction, then press Go here. (Ctrl+C here to cancel)"
    while [ ! -s "$DIR/goal.json" ]; do sleep 0.5; kill -0 $SRV 2>/dev/null || { echo "The map server stopped. Nothing was driven."; exit 1; }; done
    kill $SRV 2>/dev/null; trap - INT
    PICKED=$(python3 -c 'import json,sys; g=json.load(open(sys.argv[1])); print("%.3f,%.3f %.1f" % (g["x"], g["y"], g["heading_deg"]))' "$DIR/goal.json")
    GOAL="the picked spot (${PICKED%% *}, facing ${PICKED##* } deg)";;
  NONE:*) echo "'$PLACE' is not a place in '$SCAN'. Places: ${GOAL#NONE:}"; exit 1;;
  AMBIGUOUS:*) echo "'$PLACE' matches more than one place: ${GOAL#AMBIGUOUS:}. Use the full name."; exit 1;;
esac
rsh true || { echo "Cannot reach the robot over SSH. Is this Mac on the robot's Wi-Fi?"; exit 1; }

echo "==> Planning the route to $GOAL"
if [ -n "$PICKED" ]; then python3 "$PROJ/plan.py" "$SCAN" --at="${PICKED%% *}" --heading="${PICKED##* }" --margin 0.2 || exit 1
else python3 "$PROJ/plan.py" "$SCAN" --to "$GOAL" --margin 0.2 || exit 1; fi

# Almond must be free, or already in Jog
OP=$(api '' /api/op/status); OPCMD=$(echo "$OP" | field session.command); OPRUN=$(echo "$OP" | field running)
if [ "$OPRUN" = "True" ] && [ "$OPCMD" != "jog" ]; then echo "Almond is running '$OPCMD'. Stop it in the control panel, then run this again."; exit 1; fi

# where to read the position: the picture-matching feed (started by localize.sh) when it is up, else the robot's own
pose_url() { if curl -s -m 2 -o /dev/null -f http://localhost:8089/meta.json; then echo http://localhost:8089; else echo http://localhost:8088; fi; }
# localization: reuse a running session for this scan, otherwise start one
CAP=$(rsh "pgrep -af '[l]ive_capture.py' | grep -v 'bash -c'"); START_LOC=1
if [ -n "$CAP" ]; then
  case "$CAP" in
    *"--name ${SCAN}_loc --localize"*)
      LEFT=$(curl -s -m 3 http://localhost:8088/meta.json | python3 -c 'import sys,json,re
try: print(int(float(re.search(r"--duration (\d+)", sys.argv[1]).group(1)) - json.load(sys.stdin)["elapsed"]))
except Exception: print(-1)' "$CAP")
      if [ "$LEFT" -gt 240 ]; then START_LOC=0; rsh "cat > ~/almond_slam_runs/${SCAN}_loc/live/nav.json" < "$PROJ/scans/$SCAN/nav.json"; echo "==> Using the localization session that is already running ($LEFT s left)"
      else echo "==> The running localization session is about to end (or its view is not open here); restarting it"; rsh "pkill -INT -f '[l]ive_capture.py.*--localize'"; sleep 8; fi;;
    *) echo "A scan or another session is using the camera on the robot. Stop it first."; exit 1;;
  esac
fi
if [ $START_LOC = 1 ]; then
  echo "==> Starting localization in '$SCAN' (view: http://localhost:8088/viewer.html)"
  detach "$PROJ/.goto_localize.log" "$PROJ/localize.sh" "$SCAN" 3600
fi

if [ "$OPRUN" != "True" ]; then
  echo "==> Starting Jog on Almond (base only, arms off)"
  R=$(api "-X POST -H 'Content-Type: application/json' -d '{\"op\":\"jog\",\"args\":{\"arms\":false}}'" /api/op/start)
  [ "$(echo "$R" | field status)" = "running" ] || { echo "Jog did not start: $R"; exit 1; }
fi
lsof -ti tcp:8001 -sTCP:LISTEN >/dev/null 2>&1 || detach /dev/null ssh -N -T -o ControlMaster=no -o ControlPath=none -o BatchMode=yes -o ServerAliveInterval=5 -o ServerAliveCountMax=2 -o ExitOnForwardFailure=yes -L $TUNNEL $ROBOT

echo "==> Waiting for Jog and for the saved map to be recognised (Ctrl+C to give up)"
READY=0; LAST=""
for i in $(seq 1 60); do
  J=$(curl -k -s -m 3 https://127.0.0.1:8001/api/jog/state | field ready)
  POSE=$(pose_url)
  M=$(curl -s -m 3 $POSE/meta.json | python3 -c 'import sys,json
try: m=json.load(sys.stdin); print("recognised" if m.get("state")=="OK" and not m.get("waiting_for_map") and m.get("T") else "tracking %s, map %s" % (m.get("state"), m.get("memory")))
except Exception: print("starting")')
  [ "$J" = "True" ] && [ "$M" = "recognised" ] && { READY=1; break; }
  NOW="Jog ready: ${J:-no} | localization: $M"; [ "$NOW" != "$LAST" ] && echo "    $NOW"; LAST="$NOW"
  sleep 2
done
if [ $READY != 1 ]; then
  echo "Not ready after 2 minutes ($LAST). Nothing was driven."
  echo "If the map is not recognised, the camera needs a view it saw during the scan: turn the robot with the Jog page, then run this again."
  [ -s "$PROJ/.goto_localize.log" ] && tail -3 "$PROJ/.goto_localize.log"
  exit 1
fi

[ "$POSE" = http://localhost:8089 ] && echo "    Position source: $(curl -s -m 3 $POSE/meta.json | python3 -c 'import sys,json; print({"pictures":"picture matching (ZED has not recognised its map)","zed":"ZED map"}.get(json.load(sys.stdin).get("source"),"?"))')"
echo "==> Driving to $GOAL. Ctrl+C stops the robot. Keep the path clear and stay at the E-stop."
cd "$PROJ" && exec python3 drive_route.py --go --speed "$SPEED" --turn 8 --robot 127.0.0.1 --camera-ahead "$SLAM_CAM_AHEAD" --camera-left "$SLAM_CAM_LEFT" --url "$POSE"
