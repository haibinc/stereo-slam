#!/usr/bin/env python3
"""
drive_route.py - drive Almond's base slowly along the planned route. THIS MOVES THE ROBOT.

It sends base velocity to Almond's own Jog operation (the same channel the Jog page's drive pad uses),
so Almond's controller does the ramping, and stops the wheels by itself if commands stop for 0.25 s.

Before running:
  1. ./navigate.sh <scan> "<goal>" is running and the map is recognised (viewer shows the green dot).
  2. The Jog operation is running on the robot (control panel > Jog). Teleoperation must be stopped.
  3. Built for Almond's Jelly base: the speed scaling assumes its wheel size and Jog's default max_speed.
  4. A person is at the physical E-stop. This program CANNOT see new obstacles or people: it only
     knows the saved map. Keep the path clear.

  python3 drive_route.py            # dry run: prints what it would send, moves nothing
  python3 drive_route.py --zero     # connects to Jog and sends only zeros (connection test), moves nothing
  python3 drive_route.py --go       # drives

Ctrl+C stops the robot at once. So does closing the terminal, losing Wi-Fi, or killing this program.
It stops by itself, and stays stopped, when: tracking is not OK, the position is stale or jumps, the
robot is off the planned floor, a mapped obstacle is inside its footprint, it is not moving or moving
the wrong way, Jog reports a fault, the time limit passes, or it arrives.
Log: drive_log.csv in the current folder.
"""
import heapq
import argparse, base64, csv, json, math, os, signal, socket, ssl, struct, subprocess, sys, threading, time
import shadow_drive as sd

FULL_LINEAR = 20.0 * 0.06335 * math.sqrt(2.0)                       # m/s at a normalized command of 1 (max_speed 20 rad/s)
FULL_TURN = math.degrees(20.0 * 0.06335 / math.hypot(0.215834, 0.215832))   # deg/s at 1
ALIGN_DEG = 12.0; ARRIVE_M = 0.15; STALE_S = 0.8; JUMP_M = 0.15; ESCAPE_MAX_M = 0.60
FOOT_PAD = float(os.environ.get("SLAM_FOOT_PAD", 0.0))   # extra band round the base's outline in which a mapped obstacle stops the drive (was 0.03)
FACE_TOL_DEG = 4.0; EXACT_TOL_M = 0.015; LINEUP_TOL_M = 0.02; APPROACH_MAX_M = 0.9
ODO_LINEAR = float(os.environ.get("SLAM_ODO_LINEAR", 0.90)); ODO_TURN = float(os.environ.get("SLAM_ODO_TURN", 0.95))   # the wheels report a little more than the base really moves (measured against the camera)
ODO_CAMERA_AGE_S = float(os.environ.get("SLAM_CAMERA_AGE", 0.3)); DECIDE_S = 0.1; USE_ODO = os.environ.get("SLAM_ODOMETRY", "1") != "0"
OBSTACLE_MIN_CELLS = int(os.environ.get("SLAM_OBSTACLE_MIN_CELLS", 2))   # touching cells needed before something counts as an obstacle
SEEN_HITS = 6; SEEN_S = 3.0; SEEN_CAP = 12; SEEN_RANGE_M = 1.8; LIVE_MARGIN_M = 0.14; REPLAN_AFTER_S = 4.0   # obstacles that stay put: how surely seen, how long, and the room to leave round them
CURVE_START_M = 1.0; CURVE_LOOK_M = 0.22; CURVE_END_M = 0.12; CURVE_MIN_RUN_M = 0.40; CURVE_TURN_DEG = 50.0   # the curved way in to a picked pose   # final pose: heading tolerance, position tolerance, longest final slide
CAM_AHEAD = float(os.environ.get("SLAM_CAM_AHEAD") or 0); CAM_LEFT = float(os.environ.get("SLAM_CAM_LEFT") or 0)   # camera position relative to the base's turning centre (config.sh; measure with calibrate_camera_offset.py)
OFF_TOL_CELLS = 2   # may stray this many 5 cm cells off the planned floor (the plan keeps 20 cm spare) before stopping
HARD_SPEED = 0.10; HARD_TURN = 15.0                                 # the flags cannot go above these

class JogSocket:
    """Minimal websocket client (standard library only) for wss://<robot>:8001/api/jog/ws"""
    def __init__(self, host, port=8001):
        ctx = ssl.create_default_context(); ctx.check_hostname = False; ctx.verify_mode = ssl.CERT_NONE   # robot uses a self-signed certificate
        self.s = ctx.wrap_socket(socket.create_connection((host, port), timeout=3), server_hostname=host)
        key = base64.b64encode(os.urandom(16)).decode()
        self.s.sendall((f"GET /api/jog/ws HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                        f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\nOrigin: https://{host}:{port}\r\n\r\n").encode())
        buf = b""
        while b"\r\n\r\n" not in buf:
            c = self.s.recv(4096)
            if not c: raise ConnectionError("robot closed the connection during the handshake")
            buf += c
        head, self.buf = buf.split(b"\r\n\r\n", 1)
        if b" 101 " not in head.split(b"\r\n")[0]: raise ConnectionError("Jog websocket refused: " + head.split(b"\r\n")[0].decode(errors="replace"))
        self.s.settimeout(2.0); self.state = None; self.state_at = 0.0; self.error = None; self.alive = True; self.lock = threading.Lock()
        threading.Thread(target=self._reader, daemon=True).start()
    def _frame(self, op, payload):
        mask = os.urandom(4); n = len(payload)
        head = bytes([0x80 | op]) + (bytes([0x80 | n]) if n < 126 else bytes([0x80 | 126]) + struct.pack(">H", n))
        with self.lock: self.s.sendall(head + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(payload)))
    def send(self, obj): self._frame(1, json.dumps(obj).encode())
    def _need(self, n):
        while len(self.buf) < n:
            c = self.s.recv(65536)
            if not c: raise ConnectionError("closed")
            self.buf += c
        out, self.buf = self.buf[:n], self.buf[n:]; return out
    def _reader(self):
        try:
            msg = b""
            while True:
                b0, b1 = self._need(2); op = b0 & 0x0F; n = b1 & 0x7F
                if n == 126: n = struct.unpack(">H", self._need(2))[0]
                elif n == 127: n = struct.unpack(">Q", self._need(8))[0]
                data = self._need(n)
                if op == 8: break
                if op == 9: self._frame(10, data[:125]); continue
                if op in (0, 1):
                    msg += data
                    if b0 & 0x80:
                        try: m = json.loads(msg)
                        except Exception: m = None
                        msg = b""
                        if isinstance(m, dict):
                            if m.get("type") == "error": self.error = m.get("error")
                            elif m.get("type") != "preview": self.state = m; self.state_at = time.time()
        except Exception: pass
        self.alive = False
    def close(self):
        try: self._frame(8, b"")
        except Exception: pass
        try: self.s.close()
        except Exception: pass

class Pose(threading.Thread):
    """keeps the newest meta.json and when its frame counter last changed"""
    def __init__(self, url):
        super().__init__(daemon=True); self.url = url; self.meta = None; self.changed = 0.0; self.seq = 0; self.frames = None
    def run(self):
        while True:
            try:
                m = json.loads(sd.fetch(self.url, "meta.json"))
                if m.get("frames") != self.frames: self.frames = m.get("frames"); m["obs"] = solid(m.get("obs"), *getattr(self, "cam", (None, None))); self.meta = m; self.changed = time.time(); self.seq += 1
            except Exception: pass
            time.sleep(0.05)

def deep(nav, cx, cy, r=3):
    """True if every cell within r cells (15 cm) is planned floor"""
    return all(nav.d(cx + dx, cy + dy) >= 0 for dy in range(-r, r + 1) for dx in range(-r, r + 1) if dx * dx + dy * dy <= r * r)

def nearest_floor(nav, cx, cy, reach=12, want_deep=False):
    best = None
    for dy in range(-reach, reach + 1):
        for dx in range(-reach, reach + 1):
            if nav.d(cx + dx, cy + dy) >= 0 and (not want_deep or deep(nav, cx + dx, cy + dy)):
                dd = math.hypot(dx, dy) * nav.res
                if best is None or dd < best[0]: best = (dd, cx + dx, cy + dy)
    return best

def footprint_blocked(nav, x, y, fx, fy):
    """True if a mapped obstacle cell lies inside the base's square footprint (+ FOOT_PAD)"""
    half = getattr(nav, "robot", sd.BASE) / 2 + FOOT_PAD; cx, cy = nav.cell(x, y); r = int(half * 1.5 / nav.res) + 1
    for yy in range(max(0, cy - r), min(nav.h, cy + r + 1)):
        for xx in range(max(0, cx - r), min(nav.w, cx + r + 1)):
            if nav.cells[yy * nav.w + xx] != "#": continue
            dx, dy = nav.origin[0] + (xx + .5) * nav.res - x, nav.origin[1] + (yy + .5) * nav.res - y
            if abs(dx * fx + dy * fy) < half and abs(-dx * fy + dy * fx) < half: return True
    return False

OBSTACLE_STOP_M = float(os.environ.get("SLAM_OBSTACLE_STOP", 0.20))   # stop for a live obstacle this far ahead of the base in the direction of travel
OBSTACLE_SIDE_M = 0.03; OBSTACLE_CLEAR_S = 1.5; OBSTACLE_WAIT_S = 30.0

PASS_UNDER = os.environ.get("SLAM_PASS_UNDER", "0") == "1"   # drive under overhangs (cells the camera reports as "over": nothing lower than the robot-side --overhang-height)

# The robot's own arms show up as a small patch beside the base's front corners. Cells there are the robot, not an obstacle:
# metres ahead of the base centre (from, to) and metres to either side (from, to). SLAM_ARM_ZONE="" switches this off.
ARM_ZONE = [float(v) for v in (os.environ.get("SLAM_ARM_ZONE", "0.0,0.2,0.48,0.66") or "0,0,0,0").split(",")]

UNDER_LEARN_S = 5.0

class Under:
    """Overhangs the base may pass under: only the ones that were already there, as overhangs, in the first seconds of the drive.
    Anything that shows up later counts as an obstacle whatever its height: a person standing close is seen from above as a body
    with the feet hidden, which looks just like an overhang."""
    def __init__(self): self.ok = set(); self.t0 = None
    def apply(self, obs, pose, cam_offset, cam_left, now):
        if not PASS_UNDER or not obs or not obs.get("ok") or not obs.get("over") or pose is None: return obs
        if self.t0 is None: self.t0 = now
        x, y, hd = pose; c, s_ = math.cos(math.radians(hd)), math.sin(math.radians(hd)); res = obs["res"]; learn = now - self.t0 <= UNDER_LEARN_S; drop = set()
        for i, j in obs["over"]:
            f, l = (i + .5) * res + cam_offset, (j + .5) * res + cam_left; k = (int(round((x + f * c - l * s_) / 0.05)), int(round((y + f * s_ + l * c) / 0.05)))
            if learn: self.ok.update((k[0] + da, k[1] + db) for da in (-1, 0, 1) for db in (-1, 0, 1))
            if k in self.ok: drop.add((i, j))
        if not drop: return obs
        out = dict(obs); out["cells"] = [c_ for c_ in obs["cells"] if (c_[0], c_[1]) not in drop]; out["under"] = len(drop); return out


def solid(obs, cam_offset=None, cam_left=None):
    """Drop obstacle cells that stand alone: one 5 cm cell with no neighbour is usually glare or depth noise, not a thing.
    OBSTACLE_MIN_CELLS = 1 keeps every cell. With PASS_UNDER, overhang cells are dropped first: the base goes under them."""
    if not obs or not obs.get("cells"): return obs
    under = set()                                  # overhangs are handled by Under (below), which knows where the robot is
    cells = {(c[0], c[1]) for c in obs["cells"]} - under; res = obs.get("res", 0.05)
    co = CAM_AHEAD if cam_offset is None else cam_offset; cl = CAM_LEFT if cam_left is None else cam_left
    cells = {(i, j) for i, j in cells if not (ARM_ZONE[0] <= (i + .5) * res + co <= ARM_ZONE[1] and ARM_ZONE[2] <= abs((j + .5) * res + cl) <= ARM_ZONE[3])}
    keep = []; left = set(cells)
    while left:                                   # group touching cells (corners count), keep groups that are big enough
        grp = [left.pop()]; i = 0
        while i < len(grp):
            a, b = grp[i]; i += 1
            for da in (-1, 0, 1):
                for db in (-1, 0, 1):
                    n = (a + da, b + db)
                    if n in left: left.remove(n); grp.append(n)
        if len(grp) >= OBSTACLE_MIN_CELLS: keep += grp
    out = dict(obs); out["cells"] = [list(k) for k in keep]; out["dropped"] = len(cells) - len(keep); out["under"] = len(under); return out


def live_blocked(obs, status, fwd, left, rem, cam_offset, cam_left, half, reach_max=None):
    """Is something the camera sees right now in the way of this move? Returns None, or a short description.
    obs is meta.json's "obs" (cells in a level frame centred on the camera). Only what the forward camera sees counts."""
    if not obs or not obs.get("ok") or not (obs.get("cells") or obs.get("extra")): return None
    res = obs["res"]; pts = [((i + .5) * res + cam_offset, (j + .5) * res + cam_left) for i, j in obs.get("cells") or []]   # into the base's frame
    pts += obs.get("extra") or []                                 # remembered fixed things out of view, already in the base's frame
    if status == "TURN":
        r = half * math.sqrt(2) + OBSTACLE_SIDE_M; hit = [p for p in pts if math.hypot(*p) < r]
        return f"{min(math.hypot(*p) for p in hit) - half:.2f} m from the base, inside its turning circle" if hit else None
    v = math.hypot(fwd, left)
    if v < 1e-6: return None
    ux, uy = fwd / v, left / v; reach = OBSTACLE_STOP_M if rem is None else min(OBSTACLE_STOP_M, rem + 0.02); best = None
    if reach_max is not None: reach = min(reach, reach_max)
    pad = half + OBSTACLE_SIDE_M; steps = max(1, int(round(reach / 0.01)))
    for pf, pl in pts:
        if max(abs(pf), abs(pl)) < half: continue                 # inside the base's own outline: its body, not an obstacle
        if abs(-pf * uy + pl * ux) > pad * 1.4143 or not -pad < pf * ux + pl * uy < pad * 1.4143 + reach: continue   # nowhere near the path
        for k in range(steps + 1):                                # slide the square base along the move, 1 cm at a time
            sft = k * 0.01
            if abs(pf - sft * ux) < pad and abs(pl - sft * uy) < pad:
                best = sft if best is None else min(best, sft); break
    return None if best is None else (f"touching the base's {OBSTACLE_SIDE_M*100:.0f} cm safety band" if best == 0 else f"{best:.2f} m ahead in the direction of travel")

class Seen:
    """Remembers where in the room the camera keeps seeing obstacles, so that things which stay put can be driven round.
    Kept on a 2.5 cm grid (finer than the camera's 5 cm cells) so that a thing's edge does not grow as the robot moves past it."""
    FINE = 0.025
    def __init__(self): self.hits = {}; self.first = {}; self.nav = None; self.now_pts = []; self.clear_n = {}
    def points(self, now):
        """every obstacle point known now, in room coordinates: what the camera sees at present plus the fixed things remembered"""
        return list({(round(px, 3), round(py, 3)) for px, py in self.now_pts + [self.at(k) for k in self.static(now)]})
    def was_clear(self, wx, wy):
        """has the camera looked at this bit of floor before, several times, and found it empty? Then whatever is there now has arrived since."""
        return self.clear_n.get((int(round(wx / 0.05)), int(round(wy / 0.05))), 0) >= 3
    def at(self, k): return (k[0] + .5) * self.FINE, (k[1] + .5) * self.FINE
    @staticmethod
    def in_view(f, l, cam_offset): return 0.42 < f < 1.5 and abs(l) < 0.6 * (f - cam_offset) + 0.2
    def add(self, obs, pose, nav, cam_offset, cam_left, now):
        self.nav = nav
        if not obs or not obs.get("ok") or pose is None: return
        x, y, hd = pose; c, s_ = math.cos(math.radians(hd)), math.sin(math.radians(hd)); res = obs["res"]; half = getattr(nav, "robot", sd.BASE) / 2; cur = set()
        for i, j in obs.get("cells") or []:
            f, l = (i + .5) * res + cam_offset, (j + .5) * res + cam_left
            if max(abs(f), abs(l)) < half or math.hypot(f, l) > SEEN_RANGE_M: continue      # the robot's own body, or too far to trust
            cur.add((math.floor((x + f * c - l * s_) / self.FINE), math.floor((y + f * s_ + l * c) / self.FINE)))
        self.now_pts = [self.at(k) for k in cur]
        occ = {(int(round(wx / 0.05)) + da, int(round(wy / 0.05)) + db) for wx, wy in self.now_pts for da in (-1, 0, 1) for db in (-1, 0, 1)}
        f = 0.45
        while f < 1.5:                                 # floor squarely in view with nothing on it: remember that it was empty
            w = 0.6 * (f - cam_offset) + 0.2; l = -w + 0.025
            while l < w:
                k = (int(round((x + f * c - l * s_) / 0.05)), int(round((y + f * s_ + l * c) / 0.05)))
                if k not in occ: self.clear_n[k] = self.clear_n.get(k, 0) + 1
                l += 0.05
            f += 0.05
        for k in cur: self.hits[k] = min(self.hits.get(k, 0) + 1, SEEN_CAP); self.first.setdefault(k, now)
        for k in [k for k in self.hits if k not in cur]:
            # forget, bit by bit, points that are squarely in view now and show nothing
            wx, wy = self.at(k); dx, dy = wx - x, wy - y; f, l = dx * c + dy * s_, -dx * s_ + dy * c
            if self.in_view(f, l, cam_offset):
                self.hits[k] -= 1
                if self.hits[k] <= 0: del self.hits[k]; self.first.pop(k, None)
    def with_memory(self, obs, pose, cam_offset, cam_left, now):
        """the camera's report plus the fixed obstacles it saw earlier and no longer has in view (beside or behind the base).
        Where the camera is looking now, its present picture is what counts. The remembered ones are added as exact points ("extra")."""
        fixed = self.static(now)
        if not obs or not obs.get("ok") or pose is None or not fixed: return obs
        x, y, hd = pose; c, s_ = math.cos(math.radians(hd)), math.sin(math.radians(hd)); extra = []
        for k in fixed:
            wx, wy = self.at(k); dx, dy = wx - x, wy - y; f, l = dx * c + dy * s_, -dx * s_ + dy * c
            if not self.in_view(f, l, cam_offset): extra.append((f, l))
        out = dict(obs); out["extra"] = extra; return out
    def static(self, now):
        """points seen again and again for a while: not a person walking past"""
        return {k for k, n in self.hits.items() if n >= SEEN_HITS and now - self.first[k] >= SEEN_S}
    def static_cells(self, now):
        """the same, as cells of the planning grid"""
        return {self.nav.cell(*self.at(k)) for k in self.static(now)} if self.nav else set()


TIGHT_STOP_EXTRA_M = 0.03; HOLD_HEADING_DEG = 35.0; HOLD_ROUTE_DEG = 60.0; SKIP_FACE_DEG = 10.0   # after a re-route: when to slide instead of turning; the heading error accepted if the last turn has no room
REROUTE_TIERS = [(False, None, 0.14), (True, 0.12, 0.10)]   # (slide without turning?, clearance from the saved map, clearance from what the camera sees), tried in turn; None = the plan's own
# Tight passes: when no roomy route exists, a path is planned on a 2 cm grid against the exact obstacle points, for the base sliding at the
# heading it has, and followed slowly. Clearances are measured from the base's outline to the centre of a 5 cm obstacle cell.
TIGHT = os.environ.get("SLAM_TIGHT", "1") != "0"; TIGHT_RES = 0.02; TIGHT_REACH_M = 2.6; TIGHT_SPEED = 0.04; TIGHT_TRIES = 4; TIGHT_MAP_BEYOND_M = 1.2; ARRIVED_CLEAR_M = 0.14; ARRIVED_WAIT_S = 8.0
TIGHT_CLEAR_M = [0.12, 0.09, 0.07, 0.055, 0.045]     # tried widest first; the stop rule's side band is 3 cm, so the last leaves 1.5 cm of slack
# Last resort, when even the tightest pass does not exist at the base's real size: plan as if the base were this much narrower on each
# side, a centimetre at a time. Obstacle cells are 5 cm and their centres sit a little inside the real thing, so this can pass where the
# cells say it cannot, but with more than about 2 cm the base may really touch. SLAM_THIN_MAX=0 switches it off.
THIN_MAX_M = float(os.environ.get("SLAM_THIN_MAX") or 0.03) if os.environ.get("SLAM_THIN_MAX") != "0" else 0.0; THIN_SPEED = 0.03
TIGHT_STOP_M = 0.05                                  # stop this far ahead of something while on a tight path (the usual is 20 cm)


def reroute(nav, blocked, map_margin=None, live_margin=None, held=None):
    """Plan again with a keep-out round the `blocked` cells (things the camera keeps seeing). Returns the reachable floor in m2, or None.
    For a picked pose it also re-chooses the straight way in, so that line is clear of those things too."""
    W, H, res = nav.w, nav.h, nav.res; half = getattr(nav, "robot", sd.BASE) / 2
    live_margin = LIVE_MARGIN_M if live_margin is None else live_margin
    if not hasattr(nav, "ap0"): nav.ap0 = getattr(nav, "approach_from", None); nav.goal0 = list(nav.goal); nav.freecache = {}
    mm = getattr(nav, "margin", 0.2) if map_margin is None else map_margin
    # keep-out shape: a circle (the base may turn anywhere on the route), or, when the base slides without turning at the heading
    # `held`, the base's own square at that heading, which needs much less room in a narrow gap
    def shape(margin):
        R = (half + margin) / res
        if held is None: r = int(math.ceil(R)); return [(dx, dy) for dx in range(-r, r + 1) for dy in range(-r, r + 1) if dx * dx + dy * dy <= R * R]
        c, s_ = math.cos(math.radians(held)), math.sin(math.radians(held)); r = int(math.ceil(R * 1.4143))
        return [(dx, dy) for dx in range(-r, r + 1) for dy in range(-r, r + 1) if abs(dx * c + dy * s_) <= R and abs(-dx * s_ + dy * c) <= R]
    key = (mm, None if held is None else round(held))
    if key not in nav.freecache:                     # floor further than the base + the clearance from everything in the saved map
        disk = shape(mm)
        f = [ch in ".x" for ch in nav.cells]
        for c, ch in enumerate(nav.cells):
            if ch != "#": continue
            cx, cy = c % W, c // W
            for dx, dy in disk:
                px, py = cx + dx, cy + dy
                if 0 <= px < W and 0 <= py < H: f[py * W + px] = False
        nav.freecache[key] = f
    free = list(nav.freecache[key]); disk = shape(live_margin)
    for bx, by in blocked:
        for dx, dy in disk:
            px, py = bx + dx, by + dy
            if 0 <= px < W and 0 <= py < H: free[py * W + px] = False
    def near_free(x, y, maxr):
        cx, cy = nav.cell(x, y); best = None; bd = 1e9; k = int(maxr / res) + 1
        for dy in range(-k, k + 1):
            for dx in range(-k, k + 1):
                px, py = cx + dx, cy + dy
                if 0 <= px < W and 0 <= py < H and free[py * W + px] and dx * dx + dy * dy < bd: bd = dx * dx + dy * dy; best = (px, py)
        return best if best is not None and math.sqrt(bd) * res <= maxr else None
    exact = getattr(nav, "goal_exact", None); want = getattr(nav, "goal_heading", None); goal = None; ap = None
    if exact and want is not None and nav.ap0:
        hx, hy = math.cos(math.radians(want)), math.sin(math.radians(want)); pts = [(nav.origin[0] + (bx + .5) * res, nav.origin[1] + (by + .5) * res) for bx, by in blocked]
        for back in (0.8, 0.7, 0.6, 0.5, 0.4, 0.3):
            if any(-back - half - 0.03 < (px - exact[0]) * hx + (py - exact[1]) * hy < half + 0.03 and abs(-(px - exact[0]) * hy + (py - exact[1]) * hx) < half + 0.05 for px, py in pts): continue
            g = near_free(exact[0] - back * hx, exact[1] - back * hy, 0.5)
            if g is not None: goal = g; ap = [round(exact[0] - back * hx, 3), round(exact[1] - back * hy, 3)]; break
    if goal is None: goal = near_free(exact[0], exact[1], 0.8) if exact else near_free(nav.goal0[0], nav.goal0[1], 0.5)
    if goal is None: return None
    INF = float("inf"); dist = [INF] * (W * H); g = goal[1] * W + goal[0]; dist[g] = 0.0; pq = [(0.0, g)]
    nb = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
    while pq:
        dcur, cc = heapq.heappop(pq)
        if dcur > dist[cc]: continue
        cx, cy = cc % W, cc // W
        for dx, dy, w in nb:
            px, py = cx + dx, cy + dy
            if not (0 <= px < W and 0 <= py < H): continue
            q = py * W + px
            if not free[q] or (dx and dy and (not free[cy * W + px] or not free[py * W + cx])): continue
            nd = dcur + w * res
            if nd < dist[q]: dist[q] = nd; heapq.heappush(pq, (nd, q))
    nav.dist = [(-1 if v == INF else round(v, 2)) for v in dist]; nav.goal = [nav.origin[0] + (goal[0] + .5) * res, nav.origin[1] + (goal[1] + .5) * res]
    if nav.ap0: nav.approach_from = ap
    return sum(1 for v in dist if v < INF) * res * res


def slide_instead(nav, obs, x, y, hd, speed, cam_offset, cam_left):
    """When there is no room to turn on the spot: follow the route by sliding, without turning. The base can move in any
    direction, so a narrow gap is passed facing the way it already faces. Returns a command, or None if that way is blocked too."""
    r = nav.route(x, y, 0.4)
    if r is None: return None
    (tx, ty), rem, _ = r; dx, dy = tx - x, ty - y; n = math.hypot(dx, dy)
    if n < 0.03: return None
    c, s_ = math.cos(math.radians(hd)), math.sin(math.radians(hd)); v = min(0.6 * speed, 0.02 + 0.5 * rem); fwd, left = v * (dx * c + dy * s_) / n, v * (-dx * s_ + dy * c) / n
    if live_blocked(obs, "SLIDE", fwd, left, rem, cam_offset, cam_left, getattr(nav, "robot", sd.BASE) / 2): return None
    return ("SLIDE", fwd, left, 0.0, rem, "no room to turn here: sliding along the route without turning", x, y, hd)


def plan_tight(pts, x, y, hd, gx, gy, half, clears=None):
    """A path for the square base, sliding at heading hd, from (x, y) to (gx, gy) between the obstacle points `pts` (room coordinates).
    Tries the widest clearance first. Returns (clearance m, [(x, y), ...]) or None. Pure Python: about a second on a laptop."""
    c, s_ = math.cos(math.radians(hd)), math.sin(math.radians(hd)); r = TIGHT_RES
    loc = lambda px, py: ((px - x) * c + (py - y) * s_, -(px - x) * s_ + (py - y) * c)             # room -> the base's own axes at the start
    gf, gl = loc(gx, gy); f0, f1 = min(0.0, gf) - 0.8, max(0.0, gf) + 0.8; l0, l1 = min(0.0, gl) - 0.9, max(0.0, gl) + 0.9
    nf, nl = int((f1 - f0) / r) + 1, int((l1 - l0) / r) + 1; P = [loc(p_[0], p_[1]) + ((p_[2] if len(p_) > 2 else 0.0),) for p_ in pts]
    P = [(pf, pl, ex) for pf, pl, ex in P if f0 - 0.5 < pf < f1 + 0.5 and l0 - 0.5 < pl < l1 + 0.5]
    cell = lambda f, l: (int(round((f - f0) / r)), int(round((l - l0) / r))); sc, gc = cell(0.0, 0.0), cell(gf, gl)
    for clear in clears or TIGHT_CLEAR_M:
        blocked = bytearray(nf * nl)
        for pf, pl, ex in P:
            R = half + max(clear, ex)
            a0, b0 = int(math.ceil((pf - R - f0) / r)), int(math.ceil((pl - R - l0) / r)); a1, b1 = int(math.floor((pf + R - f0) / r)), int(math.floor((pl + R - l0) / r))
            for a_ in range(max(0, a0), min(nf - 1, a1) + 1):
                row = a_ * nl; lo, hi = max(0, b0), min(nl - 1, b1)
                if hi >= lo: blocked[row + lo: row + hi + 1] = b"\x01" * (hi - lo + 1)
        # where it stands now may already be closer than `clear` to something: let it leave, never get nearer than the stop band
        if blocked[gc[0] * nl + gc[1]]:
            best = None
            for da in range(-10, 11):
                for db in range(-10, 11):
                    a_, b_ = gc[0] + da, gc[1] + db
                    if 0 <= a_ < nf and 0 <= b_ < nl and not blocked[a_ * nl + b_] and (best is None or da * da + db * db < best[0]): best = (da * da + db * db, a_, b_)
            if best is None: continue
            g2 = (best[1], best[2])
        else: g2 = gc
        INF = 1e9; dist = [INF] * (nf * nl); prev = {}; g = g2[0] * nl + g2[1]; s0 = sc[0] * nl + sc[1]; dist[s0] = 0.0; pq = [(0.0, s0)]
        hard = half + OBSTACLE_SIDE_M + 0.005
        def leaving_ok(a_, b_):                       # a blocked cell may be used only while still inside the start's own tight spot, and only if outside the stop band
            ff, ll = f0 + a_ * r, l0 + b_ * r
            return math.hypot(ff, ll) < 0.25 and all(max(abs(pf - ff), abs(pl - ll)) >= hard for pf, pl, ex in P)
        while pq:
            d, q = heapq.heappop(pq)
            if d > dist[q]: continue
            if q == g: break
            a_, b_ = divmod(q, nl)
            for da, db, w in ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)):
                na, nb = a_ + da, b_ + db
                if not (0 <= na < nf and 0 <= nb < nl): continue
                n = na * nl + nb
                if blocked[n] and not leaving_ok(na, nb): continue
                if da and db and ((blocked[a_ * nl + nb] and not leaving_ok(a_, nb)) or (blocked[na * nl + b_] and not leaving_ok(na, b_))): continue
                nd = d + w * r
                if nd < dist[n]: dist[n] = nd; prev[n] = q; heapq.heappush(pq, (nd, n))
        if dist[g] >= INF: continue
        path = [g]
        while path[-1] != s0: path.append(prev[path[-1]])
        path.reverse(); cells = [divmod(q, nl) for q in path]
        def clear_line(u, v):                         # straight between two path cells without touching a blocked one
            n = max(abs(v[0] - u[0]), abs(v[1] - u[1])) * 2 or 1
            for t in range(n + 1):
                a_, b_ = int(round(u[0] + (v[0] - u[0]) * t / n)), int(round(u[1] + (v[1] - u[1]) * t / n))
                if blocked[a_ * nl + b_] and not leaving_ok(a_, b_): return False
            return True
        out = [cells[0]]; i = 0
        while i < len(cells) - 1:                     # pull the staircase straight
            j = len(cells) - 1
            while j > i + 1 and not clear_line(cells[i], cells[j]): j -= 1
            out.append(cells[j]); i = j
        way = [(x + (f0 + a_ * r) * c - (l0 + b_ * r) * s_, y + (f0 + a_ * r) * s_ + (l0 + b_ * r) * c) for a_, b_ in out]
        return clear, way
    return None


def start_tight(nav, st, seen, x, y, hd, now):
    """Plan a tight pass from here to the picked spot (or to the route further on, when the spot is far). Returns a message or None."""
    exact = getattr(nav, "goal_exact", None); goal = exact or nav.goal0 if hasattr(nav, "goal0") else exact or nav.goal; end = "goal"
    if math.hypot(goal[0] - x, goal[1] - y) > TIGHT_REACH_M:
        r = nav.route(x, y, 1.5)
        if r is None: return None
        goal = r[0]; end = "route"
    half = getattr(nav, "robot", sd.BASE) / 2; pts = seen.points(now); got = None; thin = 0.0
    # further off than the camera has covered, the saved map is all there is to go by
    for q_, ch in enumerate(nav.cells):
        if ch != "#": continue
        mx, my = nav.origin[0] + (q_ % nav.w + .5) * nav.res, nav.origin[1] + (q_ // nav.w + .5) * nav.res
        if math.hypot(mx - x, my - y) > TIGHT_MAP_BEYOND_M and math.hypot(mx - x, my - y) < TIGHT_REACH_M + 1.5 and not seen.was_clear(mx, my): pts.append((mx, my))
    pts = [(p_[0], p_[1], ARRIVED_CLEAR_M) if seen.was_clear(p_[0], p_[1]) else p_ for p_ in pts]; wide = [p_ for p_ in pts if len(p_) > 2]
    again = st.get("tight_tries", 0) > 1
    while got is None:
        got = plan_tight(pts, x, y, hd, goal[0], goal[1], half - thin, TIGHT_CLEAR_M[:3] if again else TIGHT_CLEAR_M)
        if got is None:
            thin = round(thin + 0.01, 2)
            if again or thin > THIN_MAX_M + 1e-9: return None
    known = {(int(round(p_[0] / 0.05)) + da, int(round(p_[1] / 0.05)) + db) for p_ in pts if len(p_) == 2 for da in (-1, 0, 1) for db in (-1, 0, 1)}
    known -= {(int(round(p_[0] / 0.05)), int(round(p_[1] / 0.05))) for p_ in wide}
    clear, way = got; st["squeeze"] = {"way": way, "i": 1, "hd": hd, "end": end, "clear": clear, "thin": thin, "known": known}; st["phase"] = None
    if thin: return (f"NO PASS AT THE BASE'S REAL SIZE. Tight pass planned as if the base were {thin*100:.0f} cm narrower on each side: "
                     f"{len(way)-1} straight moves, {(clear-thin)*100:.1f} cm between the real base and the centre of the nearest obstacle cell. IT MAY TOUCH. Hand on the E-stop.")
    return (f"tight pass planned: {sum(math.hypot(way[i+1][0]-way[i][0], way[i+1][1]-way[i][1]) for i in range(len(way)-1)):.2f} m in {len(way)-1} straight moves, sliding without turning, "
            f"at least {clear*100:.0f} cm from everything the camera sees")


def follow_tight(st, nav, x, y, hd, speed, turn_max):
    """One step along the tight path. Returns a command, or None when the path is finished."""
    q = st["squeeze"]; way = q["way"]
    while q["i"] < len(way) and math.hypot(way[q["i"]][0] - x, way[q["i"]][1] - y) < (0.015 if q["i"] == len(way) - 1 else 0.025): q["i"] += 1
    if q["i"] >= len(way):
        st.pop("squeeze")
        if q["end"] == "goal": st["phase"] = "face"; st["curved"] = True          # at the spot: turn to the heading if there is room, then settle
        else: st["on_floor_once"] = False
        return None
    tx, ty = way[q["i"]]; ax, ay = way[q["i"] - 1]; dx, dy = tx - x, ty - y; n = math.hypot(dx, dy)
    # pull back onto the straight line between the two points as well as along it
    ux, uy = (tx - ax, ty - ay); un = math.hypot(ux, uy) or 1.0; ux /= un; uy /= un; off = -(x - ax) * uy + (y - ay) * ux
    vx, vy = dx / n * 1.0 - (-uy) * off * 3.0, dy / n * 1.0 - ux * off * 3.0; vn = math.hypot(vx, vy) or 1.0
    rem = n + sum(math.hypot(way[i + 1][0] - way[i][0], way[i + 1][1] - way[i][1]) for i in range(q["i"], len(way) - 1))
    v = min(speed, THIN_SPEED if q.get("thin") else TIGHT_SPEED, 0.015 + 0.6 * rem); c, s_ = math.cos(math.radians(hd)), math.sin(math.radians(hd)); vx, vy = vx / vn * v, vy / vn * v
    herr = (q["hd"] - hd + 180) % 360 - 180
    return ("SLIDE", vx * c + vy * s_, -vx * s_ + vy * c, max(-0.3 * turn_max, min(0.3 * turn_max, herr * 0.5)), rem, f"tight pass, move {q['i']} of {len(way)-1}", x, y, hd)


def live_half(nav, st):
    """half the base's width as the stop rule should see it: the real one, or the narrower one a last-resort tight pass was planned with"""
    return getattr(nav, "robot", sd.BASE) / 2 - (st.get("squeeze") or {}).get("thin", 0.0)


NEW_BAND_M = 0.10

def blocked_now(obs, status, fwd, left, rem, cam_offset, cam_left, nav, st, x, y, hd):
    """The stop rule. Normally: anything in the way within 20 cm. On a tight pass the things it was planned against may come as
    close as the plan allows, but anything else (a person stepping in, something dropped) stops the robot at the usual 20 cm in the
    direction of travel, and at 10 cm on any side."""
    q = st.get("squeeze"); half = getattr(nav, "robot", sd.BASE) / 2
    if not q or not obs or not obs.get("ok"): return live_blocked(obs, status, fwd, left, rem, cam_offset, cam_left, live_half(nav, st), tight_reach(st))
    c, s_ = math.cos(math.radians(hd)), math.sin(math.radians(hd)); res = obs["res"]; kn = q.get("known") or set()
    def is_known(f, l): return (int(round((x + f * c - l * s_) / 0.05)), int(round((y + f * s_ + l * c) / 0.05))) in kn
    old, new = [], []
    for i, j in obs.get("cells") or []: (old if is_known((i + .5) * res + cam_offset, (j + .5) * res + cam_left) else new).append([i, j])
    oldx, newx = [], []
    for f, l in obs.get("extra") or []: (oldx if is_known(f, l) else newx).append((f, l))
    st["new_pts"] = [(x + f * c - l * s_, y + f * s_ + l * c) for f, l in [((i + .5) * res + cam_offset, (j + .5) * res + cam_left) for i, j in new] + newx if math.hypot(f, l) < 0.9]
    if new or newx:
        o2 = dict(obs); o2["cells"] = new; o2["extra"] = newx
        hit = live_blocked(o2, status, fwd, left, rem, cam_offset, cam_left, half)
        if hit: return hit + " (something that was not there when the tight pass was planned)"
        for f, l in [((i + .5) * res + cam_offset, (j + .5) * res + cam_left) for i, j in new] + newx:
            m = max(abs(f), abs(l))
            if half <= m < half + NEW_BAND_M and fwd * f + left * l > 0: return f"something new {max(0.0, m - half)*100:.0f} cm from the base"
    o1 = dict(obs); o1["cells"] = old; o1["extra"] = oldx
    return live_blocked(o1, status, fwd, left, rem, cam_offset, cam_left, live_half(nav, st), TIGHT_STOP_M)


def tight_reach(st):
    """On a tight path the base slides slowly between things: the usual 20 cm stop distance would halt it before it could
    sidestep, so it stops this far ahead of something instead (None = the usual distance)."""
    if st.get("squeeze"): return TIGHT_STOP_M
    return REROUTE_TIERS[st["tier"]][2] + TIGHT_STOP_EXTRA_M if st.get("hold") and st.get("tier", 0) < len(REROUTE_TIERS) else None


def way_round(nav, st, fixed, x, y, hd, first=0):
    """Find a route round the fixed obstacles. First a roomy one the base can turn on; if there is none, one it slides along
    without turning (a square base needs far less room that way), with less and less clearance.
    Returns a message, or None if there is no way even with the smallest clearance."""
    for i in range(first, len(REROUTE_TIERS)):
        hold, mm, lm = REROUTE_TIERS[i]; area = reroute(nav, fixed, mm, lm, hd if hold else None)
        if area is None: continue
        cx, cy = nav.cell(x, y); near = nearest_floor(nav, cx, cy)
        if near is None or near[0] > ESCAPE_MAX_M: continue                # that floor cannot be reached from here
        st["on_floor_once"] = False; st.pop("escape", None); st["phase"] = None; st.pop("curved", None); st["rerouted"] = st.get("rerouted", 0) + 1; st["tier"] = i; st["hold"] = hold
        mmv = getattr(nav, "margin", 0.2) if mm is None else mm
        return (f"{len(fixed)} obstacle cells have stayed put; new route round them" + (", sliding without turning" if hold else "") + f", keeping {mmv*100:.0f} cm from the saved map and {lm*100:.0f} cm from what the camera sees"
                + ("" if not nav.ap0 else (f", straight way in {math.hypot(nav.goal_exact[0]-nav.approach_from[0], nav.goal_exact[1]-nav.approach_from[1]):.1f} m" if nav.approach_from else ", no clear straight way in: it will slide onto the spot at the end")))
    return None


def try_way_round(nav, st, seen, x, y, hd, now):
    """Called while the robot waits on an obstacle. Returns None (nothing to do yet), ("ok", note) or ("stop", reason)."""
    if st.get("phase") not in (None, "curve") or now - st["wait_from"] <= REPLAN_AFTER_S: return None
    if st.get("tight_tries"):
        # A tight pass is already planned and something not in it is in the way. If the camera had seen that floor empty before, the thing
        # has arrived since (it may be a person): wait 8 s for it to leave, then plan round it keeping 14 cm away, and it stays under the
        # normal stop rule. If the camera is seeing that floor for the first time, it was always there: plan again straight away.
        arrived = [p_ for p_ in st.get("new_pts") or [] if seen.was_clear(*p_)]
        if st["tight_tries"] >= TIGHT_TRIES: return None
        if arrived and now - st["wait_from"] <= ARRIVED_WAIT_S: return None       # give a person time to step away before planning round them
        st["tight_tries"] += 1; keep = st.get("squeeze")
        note = start_tight(nav, st, seen, x, y, hd, now)
        if note: st["wait_from"] = now; return ("ok", ("something has arrived and stayed put: planning round it with a wide berth. " if arrived else "found something that was beyond the camera's view when the pass was planned. ") + note)
        if keep: st["squeeze"] = keep            # no other way: stay on the planned pass and keep waiting (the drive stops after 30 s)
        return None
    fixed = seen.static_cells(now)
    if not fixed: return None
    new = bool(fixed - st.get("planned_round", set())); st["planned_round"] = set(fixed)
    if not st.get("squeeze") and not st.get("tight_tries"):
        first = 0 if new else st.get("tier", -1) + 1
        if first < len(REROUTE_TIERS):
            note = way_round(nav, st, fixed, x, y, hd, first)
            if note: st["wait_from"] = now; return ("ok", note)
            st["tier"] = len(REROUTE_TIERS)
    if TIGHT and st.get("tight_tries", 0) < TIGHT_TRIES:
        st["tight_tries"] = st.get("tight_tries", 0) + 1; st.pop("squeeze", None); st["hold"] = False
        note = start_tight(nav, st, seen, x, y, hd, now)
        if note: st["wait_from"] = now; return ("ok", note)
        if st["tight_tries"] == 1: return ("stop", "something is standing in the way and there is no way round it, even through the tightest gap")
    return None


def base_pose(meta, cam_offset, cam_left):
    """the base centre (x, y, heading in degrees) from the camera's pose, or None"""
    T = (meta or {}).get("T")
    if not T or meta.get("state") != "OK" or meta.get("waiting_for_map"): return None
    fx, fy = T[0] + T[2], T[4] + T[6]; l = math.hypot(fx, fy) or 1.0; fx /= l; fy /= l
    return T[3] - fx * cam_offset + fy * cam_left, T[7] - fy * cam_offset - fx * cam_left, math.degrees(math.atan2(fy, fx))


class Odometry:
    """A small Kalman filter for the base's position on the floor (x, y, heading).

    Between the camera's positions (a few a second, each a moment old) it moves the estimate with the wheels' own
    measured speed, 20 times a second. Each camera position then pulls the estimate back by an amount that depends
    on how much the wheels may have drifted since the last one against how exact that camera position is."""
    def __init__(self, cam_offset, cam_left):
        self.A, self.L = cam_offset, cam_left; self.p = None; self.Pxy = self.Ph = 0.0; self.t = None; self.hist = []; self.used = False
    def predict(self, v, now):
        if self.p is None: self.t = now; return
        dt = min(0.5, now - (self.t or now)); self.t = now
        vx, vy, w = v[0] * ODO_LINEAR, v[1] * ODO_LINEAR, v[2] * ODO_TURN; x, y, h = self.p; c, s_ = math.cos(h), math.sin(h)
        d = math.hypot(vx, vy) * dt; dth = abs(w) * dt
        self.p = (x + (vx * c - vy * s_) * dt, y + (vx * s_ + vy * c) * dt, h + w * dt)
        self.Pxy += (0.15 * d) ** 2 + (0.02 * dth) ** 2 + 0.003 ** 2 * dt; self.Ph += (0.08 * dth) ** 2 + math.radians(0.3) ** 2 * dt
        if d or dth: self.used = True
        self.hist.append((now, self.p)); self.hist = self.hist[-60:]
    def update(self, meta, now):
        """take in a camera position; returns how far it was from what the wheels predicted (m), or None"""
        z = base_pose(meta, self.A, self.L)
        if z is None: return None
        zx, zy, zh = z[0], z[1], math.radians(z[2]); pictures = meta.get("source") == "pictures"
        Rxy = (0.03 if pictures else 0.012) ** 2; Rh = math.radians(1.2 if pictures else 0.5) ** 2
        if self.p is None: self.p = (zx, zy, zh); self.Pxy, self.Ph = Rxy, Rh; self.hist = [(now, self.p)]; return 0.0
        # the camera's position is a moment old: compare it with where the estimate was then
        then = now - ODO_CAMERA_AGE_S; past = self.p
        for t, q in self.hist:
            if t >= then: past = q; break
        ix, iy = zx - past[0], zy - past[1]; ih = (zh - past[2] + math.pi) % (2 * math.pi) - math.pi
        k = self.Pxy / (self.Pxy + Rxy); kh = self.Ph / (self.Ph + Rh); x, y, h = self.p
        self.p = (x + k * ix, y + k * iy, h + kh * ih); self.Pxy *= 1 - k; self.Ph *= 1 - kh
        self.hist = [(t, (q[0] + k * ix, q[1] + k * iy, q[2] + kh * ih)) for t, q in self.hist]
        return math.hypot(ix, iy)
    def meta(self, meta):
        """the camera's report with its position replaced by the filter's"""
        if self.p is None or not self.used: return meta
        x, y, h = self.p; c, s_ = math.cos(h), math.sin(h); m = dict(meta)
        m["T"] = [c, 0, 0, x + self.A * c - self.L * s_, s_, 0, 0, y + self.A * s_ + self.L * c, 0, 0, 0, 0, 0, 0, 0, 1]; return m


def decide(meta, nav, st, speed, turn_max, cam_offset, cam_left=0.0):
    """returns (status, forward m/s, left m/s, turn deg/s, remaining m, reason, x, y, heading deg). status STOP/ARRIVED end the run."""
    Z = (None, None, None)
    if meta.get("waiting_for_map"): return ("STOP", 0, 0, 0, None, "position lost: no picture match recently and the ZED map is not recognised") + Z
    if meta.get("state") != "OK" or not meta.get("T"): return ("STOP", 0, 0, 0, None, f"tracking {meta.get('state')}") + Z
    T = meta["T"]; fx, fy = T[0] + T[2], T[4] + T[6]; l = math.hypot(fx, fy) or 1.0; fx /= l; fy /= l
    x, y = T[3] - fx * cam_offset + fy * cam_left, T[7] - fy * cam_offset - fx * cam_left; P = (x, y, math.degrees(math.atan2(fy, fx)))
    if footprint_blocked(nav, x, y, fx, fy): return ("STOP", 0, 0, 0, None, "a mapped obstacle is inside the robot's footprint") + P
    if st.get("squeeze"):
        cmd = follow_tight(st, nav, x, y, P[2], speed, turn_max)
        if cmd: return cmd
    cx, cy = nav.cell(x, y)
    exact = getattr(nav, "goal_exact", None); want_h = getattr(nav, "goal_heading", None)
    ap = getattr(nav, "approach_from", None)
    if ap and exact and want_h is not None and st.get("phase") in (None, "curve") and st["on_floor_once"]:
        # the way in: a straight line that ends on the spot, pointing the way the robot must face. Steer onto it early and
        # drive along it nose first, so the turn happens out in the open, the camera sees where it is going, and it arrives aligned.
        hx, hy = math.cos(math.radians(want_h)), math.sin(math.radians(want_h)); rx, ry = x - exact[0], y - exact[1]
        along = rx * hx + ry * hy; across = -rx * hy + ry * hx; run = math.hypot(exact[0] - ap[0], exact[1] - ap[1])       # along < 0: still behind the spot
        # start the curve only from behind the spot with room to straighten out; from anywhere else, follow the route to the line's far end first
        left_m = nav.route(x, y, 0.4)[1]
        if st.get("phase") is None and (left_m < 0.15 or (-run - 0.2 < along < -CURVE_MIN_RUN_M and (left_m < CURVE_START_M or abs(across) < 0.25))): st["phase"] = "curve"
        if st.get("phase") == "curve":
            if along > -CURVE_END_M or math.hypot(rx, ry) < CURVE_END_M: st["phase"] = "face"; st["curved"] = True
            else:
                aim = min(0.0, max(-run, along) + CURVE_LOOK_M); tx, ty = exact[0] + aim * hx, exact[1] + aim * hy
                ang = math.degrees(math.atan2(fx * (ty - y) - fy * (tx - x), fx * (tx - x) + fy * (ty - y))); dist = math.hypot(rx, ry)
                if abs(ang) > CURVE_TURN_DEG:
                    return ("TURN", 0.0, 0.0, math.copysign(min(turn_max, max(0.5 * turn_max, abs(ang) * 0.3)), ang), dist, f"turning onto the way in ({abs(ang):.0f} deg)") + P
                return ("GO", min(speed, 0.02 + 0.5 * dist) * math.cos(math.radians(ang)), 0.0, max(-turn_max, min(turn_max, ang * 0.8)), dist, f"on the way in, {abs(across)*100:.0f} cm off the line, {-along:.2f} m to go") + P
    if st.get("phase"):
        # the route is done: face the chosen direction on the clear floor, then slide straight to the exact spot without turning
        herr = 0.0 if want_h is None else (want_h - P[2] + 180) % 360 - 180          # + = turn left
        ex, ey = exact if exact else (x, y); dx, dy = ex - x, ey - y; dl = math.hypot(dx, dy)
        if st["phase"] == "face":
            if abs(herr) > FACE_TOL_DEG and not st.get("skip_face"):
                return ("TURN", 0.0, 0.0, math.copysign(min(turn_max, max(0.4 * turn_max, abs(herr) * 0.4)), herr), dl, f"turning to face {want_h:.0f} deg ({abs(herr):.0f} deg to go)") + P
            st["phase"] = "align" if getattr(nav, "approach_from", None) and not st.get("curved") else "approach"
        if st["phase"] == "align":
            # line up straight behind the spot (same place every time), so the last stretch is a short drive forward
            ax, ay = nav.approach_from; adx, ady = ax - x, ay - y; al = math.hypot(adx, ady)
            if al > APPROACH_MAX_M: return ("STOP", 0, 0, 0, al, "the line-up point is too far from the end of the route") + P
            if al > LINEUP_TOL_M:
                s = min(speed, 0.02 + 0.5 * al); trim = max(-0.4 * turn_max, min(0.4 * turn_max, herr * 0.5))
                return ("SLIDE", s * (adx * fx + ady * fy) / al, s * (-adx * fy + ady * fx) / al, trim, al + math.hypot(ex - ax, ey - ay), f"lining up behind the spot ({al:.2f} m)") + P
            st["phase"] = "approach"
        if dl > APPROACH_MAX_M: return ("STOP", 0, 0, 0, dl, "the exact spot is too far from the end of the route") + P
        if dl <= EXACT_TOL_M or not exact: return ("ARRIVED", 0, 0, 0, dl, f"at {nav.goal_name}, {dl*100:.0f} cm from the spot" + ("" if want_h is None else f", {abs(herr):.0f} deg off the heading")) + P
        s = min(speed, 0.02 + 0.5 * dl); trim = 0.0 if want_h is None else max(-0.4 * turn_max, min(0.4 * turn_max, herr * 0.5))
        return ("SLIDE", s * (dx * fx + dy * fy) / dl, s * (-dx * fy + dy * fx) / dl, trim, dl, (f"driving {dl:.2f} m forward onto the spot" if getattr(nav, "approach_from", None) else f"sliding {dl:.2f} m to the exact spot")) + P
    if not st["on_floor_once"]:
        if deep(nav, cx, cy) or (st.get("rerouted") and nav.d(cx, cy) >= 0): st["on_floor_once"] = True
        else:
            # start-up only: slide straight (no turning, so the corners do not swing) to floor that is clear all round
            # (after a re-route round an obstacle the passage may be narrow: then any planned floor will do)
            near = nearest_floor(nav, cx, cy, want_deep=True)
            if st.get("rerouted") and (near is None or near[0] > ESCAPE_MAX_M): near = nearest_floor(nav, cx, cy)
            if near is None or near[0] > ESCAPE_MAX_M: return ("STOP", 0, 0, 0, None, "no clear planned floor within reach of the start") + P
            # if the camera sees something in the way of the shortest slide, take the nearest clear floor in a direction that is free
            half = getattr(nav, "robot", sd.BASE) / 2; obs = meta.get("obs")
            def free(c):
                ddx, ddy = nav.origin[0] + (c[1] + .5) * nav.res - x, nav.origin[1] + (c[2] + .5) * nav.res - y; n = math.hypot(ddx, ddy)
                return n < 1e-6 or live_blocked(obs, "SLIDE", (ddx * fx + ddy * fy) / n, (-ddx * fy + ddy * fx) / n, n, cam_offset, cam_left, half) is None
            keep = st.get("escape")
            if keep and deep(nav, keep[0], keep[1]) and free((0, keep[0], keep[1])): near = (math.hypot(keep[0] - cx, keep[1] - cy) * nav.res, keep[0], keep[1])
            elif not free(near):
                reach = int(ESCAPE_MAX_M / nav.res); alt = sorted((math.hypot(dx_, dy_) * nav.res, cx + dx_, cy + dy_) for dy_ in range(-reach, reach + 1) for dx_ in range(-reach, reach + 1)
                                                               if math.hypot(dx_, dy_) * nav.res <= ESCAPE_MAX_M and deep(nav, cx + dx_, cy + dy_))
                near = next((c for c in alt if free(c)), near)
            st["escape"] = (near[1], near[2])
            tx, ty = nav.origin[0] + (near[1] + .5) * nav.res, nav.origin[1] + (near[2] + .5) * nav.res
            dx, dy = tx - x, ty - y; dl = math.hypot(dx, dy) or 1.0; s = min(speed, 0.03 + 0.5 * dl)
            return ("SLIDE", s * (dx * fx + dy * fy) / dl, s * (-dx * fy + dy * fx) / dl, 0.0, nav.d(near[1], near[2]) + near[0], f"sliding {near[0]:.2f} m onto clear floor") + P
    if nav.d(cx, cy) < 0 and nearest_floor(nav, cx, cy, reach=OFF_TOL_CELLS) is None: return ("STOP", 0, 0, 0, None, "robot is outside the planned floor") + P
    (tx, ty), remaining, _ = nav.route(x, y, 0.4)
    if remaining < ARRIVE_M:
        if exact is None and want_h is None: return ("ARRIVED", 0, 0, 0, remaining, f"at {nav.goal_name}") + P
        st["phase"] = "face"; return decide(meta, nav, st, speed, turn_max, cam_offset, cam_left)
    ang = math.degrees(math.atan2(fx * (ty - y) - fy * (tx - x), fx * (tx - x) + fy * (ty - y)))   # + = left
    if st.get("hold") and abs(ang) < HOLD_ROUTE_DEG:
        # a tight way round an obstacle, planned for the base sliding at the heading it has now: follow it without turning.
        # The direction of travel stays within the camera's view (less than 60 deg off straight ahead).
        v = min(speed, 0.02 + 0.5 * remaining); n = math.hypot(tx - x, ty - y) or 1.0
        return ("SLIDE", v * ((tx - x) * fx + (ty - y) * fy) / n, v * (-(tx - x) * fy + (ty - y) * fx) / n, 0.0, remaining, "going round the obstacle without turning") + P
    if abs(ang) > ALIGN_DEG:
        w = math.copysign(min(turn_max, max(0.5 * turn_max, abs(ang) * 0.3)), ang)
        return ("TURN", 0.0, 0.0, w, remaining, f"route is {abs(ang):.0f} deg to the {'left' if ang > 0 else 'right'}") + P
    return ("GO", min(speed, 0.5 * remaining) * math.cos(math.radians(ang)), 0.0, max(-turn_max, min(turn_max, ang * 0.5)), remaining, "following route") + P

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--go", action="store_true", help="actually drive"); ap.add_argument("--zero", action="store_true", help="connect and send zeros only")
    ap.add_argument("--url", default="http://localhost:8088"); ap.add_argument("--robot", help="robot address (default: from the SSH config for $SLAM_ROBOT)")
    ap.add_argument("--speed", type=float, default=0.05, help="max m/s (hard limit 0.10)"); ap.add_argument("--turn", type=float, default=8.0, help="max deg/s (hard limit 15)")
    ap.add_argument("--camera-ahead", type=float, default=CAM_AHEAD, help="metres the camera sits ahead of the base centre"); ap.add_argument("--camera-left", type=float, default=CAM_LEFT); ap.add_argument("--max-seconds", type=float, default=300.0)
    a = ap.parse_args(); speed = max(0.02, min(HARD_SPEED, a.speed)); turn_max = max(3.0, min(HARD_TURN, a.turn)); live = a.go or a.zero
    try: nav = sd.Nav(json.loads(sd.fetch(a.url, "nav.json")))
    except Exception as e: sys.exit(f"Could not read the live session at {a.url} ({e}). Start ./navigate.sh first.")
    pose = Pose(a.url); pose.cam = (a.camera_ahead, a.camera_left); pose.start(); time.sleep(0.6)
    if pose.meta is None: sys.exit("No position from the live session.")
    ws = None
    if live:
        host = a.robot or next((l.split()[1] for l in subprocess.run(["ssh", "-G", os.environ.get("SLAM_ROBOT") or "axol"], capture_output=True, text=True).stdout.splitlines() if l.startswith("hostname ")), None)
        try: ws = JogSocket(host)
        except Exception as e: sys.exit(f"Could not open Jog's command channel on {host} ({e}).")
        ws.send({"type": "hold", "drive": [0.0, 0.0, 0.0], "lift": 0}); time.sleep(0.5)
        if ws.state is None or not ws.state.get("running", True) or ws.state.get("base") is None:
            ws.close(); sys.exit("Jog is not running with the base attached. Stop Teleoperation and start Jog in the control panel, then run again. Jog said: " + json.dumps(ws.state)[:300])
    stop = {"why": None}
    def on_signal(sig, _): stop["why"] = stop["why"] or ("Ctrl+C" if sig == signal.SIGINT else f"signal {sig}")
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP): signal.signal(s, on_signal)
    mode = "DRIVING" if a.go else ("ZERO TEST - sends zeros only" if a.zero else "DRY RUN - nothing is sent")
    print(f"{mode}. Goal: {nav.goal_name} at {nav.goal}. Limits: {speed:.2f} m/s, {turn_max:.0f} deg/s. Ctrl+C stops.", flush=True)
    logname = "drive_log.csv" if a.go else "drive_log_dry.csv"      # a dry run must not overwrite the log of a real drive
    log = csv.writer(open(logname, "w", newline="")); log.writerow(["time", "status", "fwd_m_s", "left_m_s", "turn_deg_s", "remaining_m", "reason", "x", "y", "heading_deg", "jog_velocity", "cam_x", "cam_y"])
    under = Under(); st = {"on_floor_once": False}; t0 = time.time(); last_seq = -1; prev = None; odo = Odometry(a.camera_ahead, a.camera_left); last_decide = 0.0; seen = Seen(); last_print = 0; cmd = ("STOP", 0, 0, 0, None, "starting", None, None, None)
    win = None; final = None
    try:
        while final is None:
            tick = time.time()
            if stop["why"]: final = ("STOP", stop["why"]); break
            if tick - t0 > a.max_seconds: final = ("STOP", "time limit reached"); break
            if tick - pose.changed > STALE_S: final = ("STOP", "position is stale (localization not updating)"); break
            if ws is not None:
                if not ws.alive or tick - ws.state_at > 1.0: final = ("STOP", "lost Jog's command channel"); break
                base = (ws.state or {}).get("base") or {}
                if base.get("fault"): final = ("STOP", "Jog reports a wheel fault"); break
                v = base.get("velocity") or [0, 0, 0]
                if math.hypot(v[0], v[1]) > 2 * speed + 0.02 or abs(math.degrees(v[2])) > 2 * turn_max + 2: final = ("STOP", f"base reports {v}, faster than commanded"); break
                if ws.error: final = ("STOP", f"Jog refused a command: {ws.error}"); break
                if USE_ODO: odo.predict(v, tick)
            new = pose.seq != last_seq
            if new and USE_ODO:
                gap = odo.update(pose.meta, tick)
                if gap is not None and gap > JUMP_M and odo.used: final = ("STOP", f"the camera's position is {gap*100:.0f} cm from where the wheels say (map correction, tracking slip or wheel slip)"); break
            if new or (odo.used and tick - last_decide >= DECIDE_S):
                last_seq = pose.seq; last_decide = tick; cmd = decide(odo.meta(pose.meta), nav, st, speed, turn_max, a.camera_ahead, a.camera_left); status, fwd, left, turn, rem, why, x, y, hd = cmd
                if status in ("STOP", "ARRIVED"): final = (status, why); break
                # live obstacles: hold still while something the camera sees is in the way; carry on once it has been clear for a moment
                obs = under.apply(pose.meta.get("obs"), base_pose(pose.meta, a.camera_ahead, a.camera_left), a.camera_ahead, a.camera_left, tick)
                if new: seen.add(obs, base_pose(pose.meta, a.camera_ahead, a.camera_left), nav, a.camera_ahead, a.camera_left, tick)
                if obs is None and not st.get("told_no_obs"): st["told_no_obs"] = True; print("NOTE: this live session reports no live obstacles (start it with the current ./localize.sh). Driving on the saved map only.", flush=True)
                if obs is not None and not obs.get("ok") and status in ("GO", "SLIDE", "TURN"): hit = "the camera's depth is not available (" + str(obs.get("why")) + ")"
                else: hit = blocked_now(seen.with_memory(obs, (x, y, hd), a.camera_ahead, a.camera_left, tick), status, fwd, left, rem, a.camera_ahead, a.camera_left, nav, st, x, y, hd)
                if hit and status == "TURN" and st.get("phase") == "face" and st.get("wait_from") is not None and tick - st["wait_from"] > REPLAN_AFTER_S:
                    st["skip_face"] = True; print(f"{time.strftime('%H:%M:%S')} | NOTE: no room to turn to the final heading here; finishing {abs((nav.goal_heading - hd + 180) % 360 - 180):.0f} deg off the heading", flush=True)
                if hit and status == "TURN" and st.get("phase") is None:
                    alt = slide_instead(nav, seen.with_memory(obs, (x, y, hd), a.camera_ahead, a.camera_left, tick), x, y, hd, speed, a.camera_ahead, a.camera_left)
                    if alt: cmd = alt; status, fwd, left, turn, rem, why, x, y, hd = cmd; hit = None
                if hit:
                    st["clear_at"] = None
                    if st.get("wait_from") is None: st["wait_from"] = tick      # (setdefault would not restart a wait that has been cleared once)
                elif st.get("wait_from") is not None:
                    st["clear_at"] = st.get("clear_at") or tick
                    if tick - st["clear_at"] >= OBSTACLE_CLEAR_S: st["wait_from"] = None; st["clear_at"] = None; win = None
                if st.get("wait_from") is not None and hit:
                    # it has not moved away: if it has been there long enough to count as fixed, plan a way round it
                    got = try_way_round(nav, st, seen, x, y, hd, tick)
                    if got and got[0] == "stop": final = ("STOP", got[1]); break
                    if got: win = None; print(f"{time.strftime('%H:%M:%S')} | NOTE: {got[1]}", flush=True)
                if st.get("wait_from") is not None:
                    if tick - st["wait_from"] > OBSTACLE_WAIT_S: final = ("STOP", "an obstacle stayed in the way for 30 s: " + (hit or "just cleared")); break
                    cmd = ("WAIT", 0.0, 0.0, 0.0, rem, "obstacle " + hit if hit else "path clear again, resuming", x, y, hd); status, fwd, left, turn, rem, why, x, y, hd = cmd
                    prev = (x, y); win = None; continue_wait = True
                else: continue_wait = False
                if continue_wait: pass
                elif prev and math.hypot(x - prev[0], y - prev[1]) > JUMP_M: final = ("STOP", "position jumped (map correction or tracking slip)"); break
                prev = (x, y)
                # is it doing what it is told? compare movement with the command over a few seconds
                key = status + str(st.get("phase"))
                if status == "WAIT": pass
                elif win is None or win["key"] != key: win = {"key": key, "t": tick, "x": x, "y": y, "hd": hd, "ux": 0, "uy": 0}
                if status == "WAIT": pass
                elif status in ("GO", "SLIDE"):
                    c, s_ = math.cos(math.radians(hd)), math.sin(math.radians(hd)); wx, wy = fwd * c - left * s_, fwd * s_ + left * c; wl = math.hypot(wx, wy) or 1.0
                    along = (x - win["x"]) * wx / wl + (y - win["y"]) * wy / wl
                    if along < -0.05 and a.go: final = ("STOP", "moving the wrong way"); break
                    if tick - win["t"] > 8 and a.go:
                        if along < 0.02: final = ("STOP", "commanded to move but the position is not changing"); break
                        win = None
                elif status == "TURN":
                    dh = (hd - win["hd"] + 180) % 360 - 180; want = 1 if turn > 0 else -1
                    if dh * want < -8 and a.go: final = ("STOP", "turning the wrong way"); break
                    if tick - win["t"] > 8 and a.go:
                        if dh * want < 3: final = ("STOP", "commanded to turn but the heading is not changing"); break
                        win = None
            status, fwd, left, turn, rem, why, x, y, hd = cmd
            drive = [fwd / FULL_LINEAR, left / FULL_LINEAR, turn / FULL_TURN] if a.go else [0.0, 0.0, 0.0]
            if ws is not None: ws.send({"type": "hold", "drive": drive, "lift": 0})
            if tick - last_print > 0.5:
                last_print = tick; jv = ((ws.state or {}).get("base") or {}).get("velocity") if ws else None
                print(f"{time.strftime('%H:%M:%S')} | {status:5s} | fwd {fwd:+.3f} left {left:+.3f} m/s, turn {turn:+5.1f} deg/s | {('%.2f m' % rem) if rem is not None else '  -  '} | {why}", flush=True)
                Tm = (pose.meta or {}).get("T") or [None] * 8; log.writerow([round(tick, 2), status, round(fwd, 3), round(left, 3), round(turn, 1), rem, why, x, y, hd, jv, Tm[3], Tm[7]])
            time.sleep(max(0.0, 0.05 - (time.time() - tick)))
    except Exception as e:
        final = ("STOP", f"program error: {e!r}")
    finally:
        if ws is not None:
            for _ in range(4):
                try: ws.send({"type": "hold", "drive": [0.0, 0.0, 0.0], "lift": 0})
                except Exception: break
                time.sleep(0.05)
            try: ws.send({"type": "release"})
            except Exception: pass
            ws.close()
    print(f"{time.strftime('%H:%M:%S')} | {final[0]} | zero sent, channel closed | {final[1]}", flush=True)
    log.writerow([round(time.time(), 2), final[0], 0, 0, 0, "", final[1], "", "", "", ""])
    print(f"log written to {logname}")

if __name__ == "__main__":
    main()
