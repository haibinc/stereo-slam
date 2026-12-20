#!/usr/bin/env python3
"""
shadow_drive.py - "shadow mode" for route following. It works out, several times a second, what
movement would take the robot along the planned route, and checks every stop condition, then PRINTS
and LOGS the result. It has no connection to the robot's wheels: nothing here can move anything.

Use it while you drive the route yourself with Teleoperation (./navigate.sh ...). If its suggestions
match what you do with the thumbsticks, and its stop reasons fire when they should, the logic is sound.

  python3 shadow_drive.py                      # reads the live session at http://localhost:8088
  python3 shadow_drive.py --replay scans/livingroom3     # test on the scan's saved camera positions

Output per line:  time | status | suggested forward m/s, turn deg/s | distance to goal | reason
Log: shadow_log.csv in the current folder.
"""
import argparse, array, csv, json, math, os, sys, time, urllib.request

MAX_SPEED = 0.10        # m/s
MAX_TURN = 20.0         # deg/s
ALIGN_DEG = 20.0        # turn on the spot when the route is more than this far off the heading
ARRIVE_M = 0.15
STALE_S = 0.6           # status older than this = localization stalled
JUMP_M = 0.25           # position change between updates larger than this = tracking slip / map correction
BASE = float(os.environ.get("SLAM_BASE_SIZE") or 0.606)   # width of the square base in metres (config.sh)

def fetch(base, name):
    with urllib.request.urlopen(f"{base}/{name}?_={time.time()}", timeout=1.5) as r: return r.read()

class Nav:
    def __init__(self, d): self.__dict__.update(d)
    def cell(self, x, y): return int(math.floor((x - self.origin[0]) / self.res)), int(math.floor((y - self.origin[1]) / self.res))
    def d(self, cx, cy): return -1 if cx < 0 or cy < 0 or cx >= self.w or cy >= self.h else self.dist[cy * self.w + cx]
    def route(self, x, y, lookahead=0.5):
        """(aim point about `lookahead` m along the route, distance remaining, off_floor) or None"""
        cx, cy = self.cell(x, y); off = False
        if self.d(cx, cy) < 0:
            best = None; bd = 1e9
            for dy in range(-14, 15):
                for dx in range(-14, 15):
                    if self.d(cx + dx, cy + dy) >= 0 and dx * dx + dy * dy < bd: bd = dx * dx + dy * dy; best = (cx + dx, cy + dy)
            if best is None: return None
            cx, cy = best; off = True
        remaining = self.d(cx, cy); px, py, acc = x, y, 0.0
        for _ in range(4000):
            if self.d(cx, cy) <= 0: break
            b = None; bd = self.d(cx, cy)
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    v = self.d(cx + dx, cy + dy)
                    if 0 <= v < bd: bd = v; b = (cx + dx, cy + dy)
            if b is None: break
            cx, cy = b; nx, ny = self.origin[0] + (cx + .5) * self.res, self.origin[1] + (cy + .5) * self.res
            acc += math.hypot(nx - px, ny - py); px, py = nx, ny
            if acc >= lookahead: break
        return (px, py), remaining, off

def perimeter_hits(cloud, n, cx, cy, fx, fy, floor, half):
    """map points 5 cm - 1.7 m above the floor inside the square of half-width `half` around the robot"""
    lx, ly = -fy, fx; hits = 0; step = max(1, n // 300000)
    for i in range(0, n, step):
        dx, dy = cloud[i * 3] - cx, cloud[i * 3 + 1] - cy
        if abs(dx) > half * 1.5 or abs(dy) > half * 1.5: continue
        a, b = dx * fx + dy * fy, dx * lx + dy * ly
        if -half < a < half and -half < b < half and 0.05 < cloud[i * 3 + 2] - floor < 1.7: hits += step
    return hits

def decide(meta, nav, cloud, n, prev, margin, cam_offset):
    """returns (status, forward m/s, turn deg/s, remaining m, reason)"""
    if meta.get("waiting_for_map"): return "STOP", 0, 0, None, "saved map not recognised yet"
    if meta.get("state") != "OK" or not meta.get("T"): return "STOP", 0, 0, None, f"tracking {meta.get('state')}"
    T = meta["T"]; fx, fy = T[0] + T[2], T[4] + T[6]; l = math.hypot(fx, fy) or 1.0; fx /= l; fy /= l
    x, y = T[3] - fx * cam_offset, T[7] - fy * cam_offset
    if prev and math.hypot(x - prev[0], y - prev[1]) > JUMP_M: return "STOP", 0, 0, None, "position jumped (map correction or tracking slip)"
    r = nav.route(x, y)
    if r is None: return "STOP", 0, 0, None, "no route from here"
    (tx, ty), remaining, off = r
    if off: return "STOP", 0, 0, remaining, "robot is outside the planned floor"
    if cloud is not None and perimeter_hits(cloud, n, x, y, fx, fy, nav.floor_z, BASE / 2 + margin) > 40:
        return "STOP", 0, 0, remaining, "map shows an obstacle inside the safety perimeter"
    if remaining < ARRIVE_M: return "ARRIVED", 0, 0, remaining, f"at {nav.goal_name}"
    ang = math.degrees(math.atan2(fx * (ty - y) - fy * (tx - x), fx * (tx - x) + fy * (ty - y)))   # + = left
    turn = max(-MAX_TURN, min(MAX_TURN, ang * 1.0))
    if abs(ang) > ALIGN_DEG: return "TURN", 0.0, turn, remaining, f"route is {abs(ang):.0f} deg to the {'left' if ang > 0 else 'right'}"
    fwd = min(MAX_SPEED, 0.5 * remaining) * math.cos(math.radians(ang))
    return "GO", fwd, turn, remaining, "following route"

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="http://localhost:8088"); ap.add_argument("--replay", help="scan folder: step through its saved keyframe positions instead of a live session")
    ap.add_argument("--margin", type=float, default=0.2); ap.add_argument("--camera-ahead", type=float, default=0.0, help="metres the camera sits ahead of the base centre")
    ap.add_argument("--hz", type=float, default=5.0)
    a = ap.parse_args()
    if a.replay:
        nav = Nav(json.load(open(os.path.join(a.replay, "nav.json")))); b = open(os.path.join(a.replay, "cloud.bin"), "rb").read()
        frames = json.load(open(os.path.join(a.replay, "keyframes", "keyframes.json")))["keyframes"]
    else:
        try: nav = Nav(json.loads(fetch(a.url, "nav.json"))); b = fetch(a.url, "cloud.bin")
        except Exception as e: sys.exit(f"Could not read the live session at {a.url} ({e}). Start it with ./navigate.sh <scan> \"<goal>\" first.")
        frames = None
    n = len(b) // 15; cloud = array.array("f"); cloud.frombytes(b[: n * 12])
    print(f"SHADOW MODE - nothing is sent to the robot. Goal: {nav.goal_name} at {nav.goal}. Limits: {MAX_SPEED} m/s, {MAX_TURN:.0f} deg/s.")
    log = csv.writer(open("shadow_log.csv", "w", newline="")); log.writerow(["time", "status", "forward_m_s", "turn_deg_s", "remaining_m", "reason", "x", "y"])
    prev = None; last_frames = None; last_change = time.time(); i = 0
    try:
        while True:
            if frames is not None:
                if i >= len(frames): break
                meta = {"state": "OK", "T": frames[i]["T"], "waiting_for_map": False}; i += 1; prev = None   # keyframes are seconds apart: no jump check
            else:
                try: meta = json.loads(fetch(a.url, "meta.json"))
                except Exception: meta = {"state": "NO DATA"}
                if meta.get("frames") != last_frames: last_frames = meta.get("frames"); last_change = time.time()
                if meta.get("state") == "stopped": print("session ended"); break
                if time.time() - last_change > STALE_S: meta = {"state": "STALE (localization not updating)"}
            status, fwd, turn, rem, why = decide(meta, nav, cloud, n, prev, a.margin, a.camera_ahead)
            T = meta.get("T"); x, y = (T[3], T[7]) if T else (None, None)
            if T and frames is None: prev = (x, y)
            print(f"{time.strftime('%H:%M:%S')} | {status:7s} | forward {fwd:+.2f} m/s, turn {turn:+5.1f} deg/s | {('%.2f m' % rem) if rem is not None else '   -  '} | {why}", flush=True)
            log.writerow([round(time.time(), 2), status, round(fwd, 3), round(turn, 1), rem, why, x, y])
            if frames is None: time.sleep(1.0 / a.hz)
    except KeyboardInterrupt:
        pass
    print("log written to shadow_log.csv")

if __name__ == "__main__":
    main()
