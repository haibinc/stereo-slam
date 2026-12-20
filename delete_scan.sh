#!/bin/bash
# delete_scan.sh            - list all scans (Mac and robot) with their sizes
# delete_scan.sh <name>...  - permanently delete those scans from BOTH the Mac (scans/<name>) and the
#                             robot (~/almond_slam_runs/<name>: map, area file, raw recording). Asks first.
# Only the exact names you give are deleted: "livingroom2" does not touch "livingroom2_hq".
set -u
PROJ="$(cd "$(dirname "$0")" && pwd)"; . "$PROJ/config.sh"
SSH_OPTS=(-n -o ControlMaster=no -o ControlPath=none -o ConnectTimeout=8)
robot_ok=1; ssh "${SSH_OPTS[@]}" -o BatchMode=yes $ROBOT true 2>/dev/null || robot_ok=0

list() {
  echo "On this Mac (scans/):"
  (cd "$PROJ/scans" 2>/dev/null && du -sh -- */ 2>/dev/null | sed 's#/$##; s/^/  /') || echo "  (none)"
  echo "On the robot (~/almond_slam_runs/):"
  if [ $robot_ok = 1 ]; then ssh "${SSH_OPTS[@]}" $ROBOT 'cd ~/almond_slam_runs 2>/dev/null && du -sh -- */ 2>/dev/null | sed "s#/\$##; s/^/  /"' || echo "  (none)"
  else echo "  (robot not reachable)"; fi
}
if [ $# -eq 0 ]; then list; echo; echo "Delete with: ./delete_scan.sh <name> [<name> ...]"; exit 0; fi

for NAME in "$@"; do
  case "$NAME" in ""|.|..|*/*|*' '*|-*|*[!A-Za-z0-9_.-]*) echo "Not a valid scan name: '$NAME'"; exit 1;; esac
done
if [ $robot_ok = 1 ] && ssh "${SSH_OPTS[@]}" $ROBOT "pgrep -f '[l]ive_capture' >/dev/null"; then echo "A scan or reprocess is running on the robot. Stop it before deleting."; exit 1; fi

echo "This will PERMANENTLY delete:"
found=0
for NAME in "$@"; do
  if [ -d "$PROJ/scans/$NAME" ]; then echo "  Mac:   scans/$NAME ($(du -sh "$PROJ/scans/$NAME" | cut -f1))"; found=1; fi
  if [ $robot_ok = 1 ]; then
    SZ=$(ssh "${SSH_OPTS[@]}" $ROBOT "test -d ~/almond_slam_runs/'$NAME' && du -sh ~/almond_slam_runs/'$NAME' | cut -f1")
    if [ -n "$SZ" ]; then echo "  Robot: ~/almond_slam_runs/$NAME ($SZ, includes the raw recording and area file)"; found=1; fi
  fi
done
[ $found = 0 ] && { echo "  nothing - no scan with that name on the Mac or the robot."; exit 1; }
[ $robot_ok = 0 ] && echo "  (robot not reachable: only the Mac copies will be deleted)"
printf "Type yes to delete: "; read -r ANSWER
[ "$ANSWER" = "yes" ] || { echo "Nothing deleted."; exit 0; }
for NAME in "$@"; do
  [ -d "$PROJ/scans/$NAME" ] && rm -rf -- "$PROJ/scans/$NAME" && echo "deleted Mac:   scans/$NAME"
  [ $robot_ok = 1 ] && ssh "${SSH_OPTS[@]}" $ROBOT "test -d ~/almond_slam_runs/'$NAME' && rm -rf -- ~/almond_slam_runs/'$NAME' && echo 'deleted robot: ~/almond_slam_runs/$NAME'"
done
