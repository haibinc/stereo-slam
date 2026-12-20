#!/usr/bin/env python3
"""
calibrate_camera_offset.py - work out where the camera sits relative to the base's turning centre.

When the base turns on the spot, a camera that is not over the turning centre moves in a circle.
This reads the last drive's log, takes the longest continuous turn on the spot, and fits that circle.
Put the two numbers it prints into config.local as SLAM_CAM_AHEAD and SLAM_CAM_LEFT.

  python3 calibrate_camera_offset.py [drive_log.csv]

Needs a drive that included a turn of 60 degrees or more (any goto that has to turn around will do).
"""
import csv, math, sys

def fit(P):
    """least squares for x = cx + a cos(t) - b sin(t), y = cy + a sin(t) + b cos(t); returns a, b, rms, max error"""
    A, B = [], []
    for x, y, t in P:
        A.append([1, 0, math.cos(t), -math.sin(t)]); B.append(x); A.append([0, 1, math.sin(t), math.cos(t)]); B.append(y)
    n = 4; M = [[sum(r[i] * r[j] for r in A) for j in range(n)] for i in range(n)]; V = [sum(r[i] * b for r, b in zip(A, B)) for i in range(n)]
    for i in range(n):
        p = max(range(i, n), key=lambda k: abs(M[k][i])); M[i], M[p] = M[p], M[i]; V[i], V[p] = V[p], V[i]
        for k in range(i + 1, n):
            f = M[k][i] / M[i][i]; V[k] -= f * V[i]
            for j in range(i, n): M[k][j] -= f * M[i][j]
    S = [0.0] * n
    for i in reversed(range(n)): S[i] = (V[i] - sum(M[i][j] * S[j] for j in range(i + 1, n))) / M[i][i]
    cx, cy, a, b = S
    res = [math.hypot(cx + a * math.cos(t) - b * math.sin(t) - x, cy + a * math.sin(t) + b * math.cos(t) - y) for x, y, t in P]
    return a, b, math.sqrt(sum(r * r for r in res) / len(res)), max(res)

def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "drive_log.csv"
    try: rows = list(csv.DictReader(open(path)))
    except OSError as e: sys.exit(f"Cannot read {path} ({e}). Run a drive first.")
    if not rows or "cam_x" not in rows[0]: sys.exit(f"{path} has no camera position columns (it was written by an older drive_route.py). Run a drive again.")
    blocks, cur = [], []
    for r in rows:
        if r["status"] == "TURN" and r["cam_x"] and r["heading_deg"]: cur.append((float(r["cam_x"]), float(r["cam_y"]), math.radians(float(r["heading_deg"]))))
        else:
            if cur: blocks.append(cur)
            cur = []
    if cur: blocks.append(cur)
    def span(P): return abs(sum(((b[2] - a[2] + math.pi) % (2 * math.pi)) - math.pi for a, b in zip(P, P[1:])))
    blocks = [P for P in blocks if len(P) >= 10 and span(P) >= math.radians(60)]
    if not blocks: sys.exit("No turn on the spot of 60 degrees or more in this log. Drive to a spot behind the robot so it has to turn around, then run this again.")
    P = max(blocks, key=span); a, b, rms, mx = fit(P)
    print(f"Used a turn of {math.degrees(span(P)):.0f} degrees ({len(P)} samples). Fit error: {rms*100:.1f} cm rms, {mx*100:.1f} cm max.")
    if rms > 0.03: print("That fit is poor (over 3 cm): the position may have jumped during the turn. Try another drive before trusting it.")
    print(f"\nSLAM_CAM_AHEAD={a:.3f}\nSLAM_CAM_LEFT={b:.3f}")

if __name__ == "__main__":
    main()
