#!/bin/bash
# merge.sh <new-name> <scan> <scan> [<scan> ...] [--force]
# Combine scans into one new map in scans/<new-name>/. The original scans are NOT changed or deleted.
# Only scans that share coordinates can be combined: the first one, plus scans made by continuing it
# (./scan.sh <name> --extend <first-scan>). Unrelated scans each have their own origin, so their maps
# would land on top of each other at the wrong place; merge.sh refuses those unless you add --force.
set -u
PROJ="$(cd "$(dirname "$0")" && pwd)"
[ $# -ge 3 ] || { sed -n '2,6p' "$0" | sed 's/^# \{0,1\}//'; exit 1; }
exec python3 - "$PROJ" "$@" <<'PY'
import json, os, shutil, sys, time
proj, out, *names = sys.argv[1:]
force = "--force" in names; names = [n for n in names if n != "--force"]
scans = os.path.join(proj, "scans"); dst = os.path.join(scans, out)
if os.path.exists(dst): sys.exit(f"scans/{out} already exists. Pick another name (or delete it with ./delete_scan.sh {out}).")
if len(names) < 2: sys.exit("Give at least two scans to merge.")
for n in names:
    if not os.path.isfile(os.path.join(scans, n, "cloud.bin")): sys.exit(f"No scans/{n}/cloud.bin on this Mac.")
def info(n):
    try: return json.load(open(os.path.join(scans, n, "run.json")))
    except Exception: return {}
problems = []
for n in names[1:]:
    r = info(n)
    if r.get("extends") not in names: problems.append(f"'{n}' was not made by continuing any of the other scans (./scan.sh {n} --extend {names[0]})")
    elif not r.get("relocalized"): problems.append(f"'{n}' never recognised the map it was continuing, so its coordinates are its own")
if problems and not force:
    sys.exit("Not merging, because these scans do not share coordinates:\n  - " + "\n  - ".join(problems) + "\nAdd --force to combine them anyway (they will overlap at the wrong place).")
pos, col, total, parts = [], [], 0, []
for n in names:
    b = open(os.path.join(scans, n, "cloud.bin"), "rb").read(); k = len(b) // 15
    pos.append(b[:k * 12]); col.append(b[k * 12:k * 15]); total += k; parts.append(f"{n}: {k:,}")
os.makedirs(dst)
with open(os.path.join(dst, "cloud.bin"), "wb") as f:
    for p in pos: f.write(p)
    for c in col: f.write(c)
json.dump({"state": "map", "version": int(time.time()), "n": total, "note": "merged: " + " + ".join(names)}, open(os.path.join(dst, "meta.json"), "w"))
json.dump({"merged_from": names, "points": total, "forced": bool(problems)}, open(os.path.join(dst, "run.json"), "w"), indent=1)
labels = []
for n in names:
    try: labels += json.load(open(os.path.join(scans, n, "labels.json")))["labels"]
    except Exception: pass
if labels: json.dump({"labels": labels}, open(os.path.join(dst, "labels.json"), "w"), indent=1)
shutil.copy(os.path.join(proj, "viewer", "viewer.html"), dst)
print(f"Merged {total:,} points into scans/{out}/  ({'; '.join(parts)})" + (f", {len(labels)} labels" if labels else ""))
if problems: print("WARNING: forced merge of scans that do not share coordinates.")
print(f"The original scans are unchanged. View it with: ./label.sh {out}")
PY
