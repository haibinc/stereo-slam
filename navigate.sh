#!/bin/bash
# navigate.sh <scan> "<goal label or x,y>" [margin]
# Plan a route on a saved scan to a labeled object, then start localization with live steering guidance.
# YOU drive the robot (Teleoperation thumbsticks); the viewer shows the route and tells you which way to go.
set -u
PROJ="$(cd "$(dirname "$0")" && pwd)"; SCAN="${1:?usage: ./navigate.sh <scan> \"<goal>\" [margin]}"; GOAL="${2:?give a goal, e.g. \"black table\"}"; MARGIN="${3:-0.2}"
. "$PROJ/config.sh"; python3 "$PROJ/plan.py" "$SCAN" --to "$GOAL" --margin "$MARGIN" || exit 1
exec "$PROJ/localize.sh" "$SCAN"
