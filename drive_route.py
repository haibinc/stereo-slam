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
import argparse, base64, csv, json, math, os, signal, socket, ssl, struct, subprocess, sys, threading, time
import shadow_drive as sd

FULL_LINEAR = 20.0 * 0.06335 * math.sqrt(2.0)                       # m/s at a normalized command of 1 (max_speed 20 rad/s)
FULL_TURN = math.degrees(20.0 * 0.06335 / math.hypot(0.215834, 0.215832))   # deg/s at 1
ALIGN_DEG = 12.0; ARRIVE_M = 0.15; STALE_S = 0.8; JUMP_M = 0.15; ESCAPE_MAX_M = 0.60; FOOT_PAD = 0.03
FACE_TOL_DEG = 4.0; EXACT_TOL_M = 0.03; APPROACH_MAX_M = 0.9   # final pose: heading tolerance, position tolerance, longest final slide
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
                if m.get("frames") != self.frames: self.frames = m.get("frames"); self.meta = m; self.changed = time.time(); self.seq += 1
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
    """True if a mapped obstacle cell lies inside the base's square footprint (+3 cm)"""
    half = getattr(nav, "robot", sd.BASE) / 2 + FOOT_PAD; cx, cy = nav.cell(x, y); r = int(half * 1.5 / nav.res) + 1
    for yy in range(max(0, cy - r), min(nav.h, cy + r + 1)):
        for xx in range(max(0, cx - r), min(nav.w, cx + r + 1)):
            if nav.cells[yy * nav.w + xx] != "#": continue
            dx, dy = nav.origin[0] + (xx + .5) * nav.res - x, nav.origin[1] + (yy + .5) * nav.res - y
            if abs(dx * fx + dy * fy) < half and abs(-dx * fy + dy * fx) < half: return True
    return False

def decide(meta, nav, st, speed, turn_max, cam_offset, cam_left=0.0):
    """returns (status, forward m/s, left m/s, turn deg/s, remaining m, reason, x, y, heading deg). status STOP/ARRIVED end the run."""
    Z = (None, None, None)
    if meta.get("waiting_for_map"): return ("STOP", 0, 0, 0, None, "saved map not recognised") + Z
    if meta.get("state") != "OK" or not meta.get("T"): return ("STOP", 0, 0, 0, None, f"tracking {meta.get('state')}") + Z
    T = meta["T"]; fx, fy = T[0] + T[2], T[4] + T[6]; l = math.hypot(fx, fy) or 1.0; fx /= l; fy /= l
    x, y = T[3] - fx * cam_offset + fy * cam_left, T[7] - fy * cam_offset - fx * cam_left; P = (x, y, math.degrees(math.atan2(fy, fx)))
    if footprint_blocked(nav, x, y, fx, fy): return ("STOP", 0, 0, 0, None, "a mapped obstacle is inside the robot's footprint") + P
    cx, cy = nav.cell(x, y)
    exact = getattr(nav, "goal_exact", None); want_h = getattr(nav, "goal_heading", None)
    if st.get("phase"):
        # the route is done: face the chosen direction on the clear floor, then slide straight to the exact spot without turning
        herr = 0.0 if want_h is None else (want_h - P[2] + 180) % 360 - 180          # + = turn left
        ex, ey = exact if exact else (x, y); dx, dy = ex - x, ey - y; dl = math.hypot(dx, dy)
        if st["phase"] == "face":
            if abs(herr) > FACE_TOL_DEG:
                return ("TURN", 0.0, 0.0, math.copysign(min(turn_max, max(0.4 * turn_max, abs(herr) * 0.4)), herr), dl, f"turning to face {want_h:.0f} deg ({abs(herr):.0f} deg to go)") + P
            st["phase"] = "approach"
        if dl > APPROACH_MAX_M: return ("STOP", 0, 0, 0, dl, "the exact spot is too far from the end of the route") + P
        if dl <= EXACT_TOL_M or not exact: return ("ARRIVED", 0, 0, 0, dl, f"at {nav.goal_name}, {dl*100:.0f} cm from the spot" + ("" if want_h is None else f", {abs(herr):.0f} deg off the heading")) + P
        s = min(speed, 0.02 + 0.5 * dl); trim = 0.0 if want_h is None else max(-0.4 * turn_max, min(0.4 * turn_max, herr * 0.5))
        return ("SLIDE", s * (dx * fx + dy * fy) / dl, s * (-dx * fy + dy * fx) / dl, trim, dl, f"sliding {dl:.2f} m to the exact spot") + P
    if not st["on_floor_once"]:
        if deep(nav, cx, cy): st["on_floor_once"] = True
        else:
            # start-up only: slide straight (no turning, so the corners do not swing) to floor that is clear all round
            near = nearest_floor(nav, cx, cy, want_deep=True)
            if near is None or near[0] > ESCAPE_MAX_M: return ("STOP", 0, 0, 0, None, "no clear planned floor within reach of the start") + P
            tx, ty = nav.origin[0] + (near[1] + .5) * nav.res, nav.origin[1] + (near[2] + .5) * nav.res
            dx, dy = tx - x, ty - y; dl = math.hypot(dx, dy) or 1.0; s = min(speed, 0.03 + 0.5 * dl)
            return ("SLIDE", s * (dx * fx + dy * fy) / dl, s * (-dx * fy + dy * fx) / dl, 0.0, nav.d(near[1], near[2]) + near[0], f"sliding {near[0]:.2f} m onto clear floor") + P
    if nav.d(cx, cy) < 0 and nearest_floor(nav, cx, cy, reach=OFF_TOL_CELLS) is None: return ("STOP", 0, 0, 0, None, "robot is outside the planned floor") + P
    (tx, ty), remaining, _ = nav.route(x, y, 0.4)
    if remaining < ARRIVE_M:
        if exact is None and want_h is None: return ("ARRIVED", 0, 0, 0, remaining, f"at {nav.goal_name}") + P
        st["phase"] = "face"; return decide(meta, nav, st, speed, turn_max, cam_offset, cam_left)
    ang = math.degrees(math.atan2(fx * (ty - y) - fy * (tx - x), fx * (tx - x) + fy * (ty - y)))   # + = left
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
    pose = Pose(a.url); pose.start(); time.sleep(0.6)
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
    log = csv.writer(open("drive_log.csv", "w", newline="")); log.writerow(["time", "status", "fwd_m_s", "left_m_s", "turn_deg_s", "remaining_m", "reason", "x", "y", "heading_deg", "jog_velocity", "cam_x", "cam_y"])
    st = {"on_floor_once": False}; t0 = time.time(); last_seq = -1; prev = None; last_print = 0; cmd = ("STOP", 0, 0, 0, None, "starting", None, None, None)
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
            if pose.seq != last_seq:
                last_seq = pose.seq; cmd = decide(pose.meta, nav, st, speed, turn_max, a.camera_ahead, a.camera_left); status, fwd, left, turn, rem, why, x, y, hd = cmd
                if status in ("STOP", "ARRIVED"): final = (status, why); break
                if prev and math.hypot(x - prev[0], y - prev[1]) > JUMP_M: final = ("STOP", "position jumped (map correction or tracking slip)"); break
                prev = (x, y)
                # is it doing what it is told? compare movement with the command over a few seconds
                key = status + str(st.get("phase"))
                if win is None or win["key"] != key: win = {"key": key, "t": tick, "x": x, "y": y, "hd": hd, "ux": 0, "uy": 0}
                if status in ("GO", "SLIDE"):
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
    print("log written to drive_log.csv")

if __name__ == "__main__":
    main()
