#!/usr/bin/env python3
"""
plan.py - make a floor map from a scan and plan routes to a goal on it.

  python3 plan.py <scan> --to "black table"          # goal = a label in scans/<scan>/labels.json
  python3 plan.py <scan> --to 1.2,-0.4               # goal = map coordinates (metres)
  python3 plan.py <scan> --to "black table" --from couch   # also report the route from a label

Writes scans/<scan>/nav.json, which the viewer uses to draw the route from wherever the robot is
and to show steering guidance. Nothing here moves the robot.

How it works (5 cm grid):
  floor      = cells that hold floor-height points and nothing taller
  obstacle   = cells with anything 8 cm - 1.7 m above the floor
  unknown    = cells the scan never saw (not driveable)
  keep-out   = floor cells closer to an obstacle than the robot's half-width + safety margin
A shortest-distance field is then spread out from the goal over the remaining floor (Dijkstra),
so a route exists from every reachable spot, not just one start point.
"""
import argparse, array, heapq, json, math, os, sys, time

BASE = float(os.environ.get("SLAM_BASE_SIZE") or 0.606)   # width of the square base in metres (config.sh)
RES = 0.05

def load_cloud(path):
    b = open(path, "rb").read(); n = len(b) // 15
    a = array.array("f"); a.frombytes(b[: n * 12]); return a, n

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scan"); ap.add_argument("--to"); ap.add_argument("--from", dest="start")
    ap.add_argument("--at", help="exact stopping point x,y for the centre of the base (metres); the route ends on the nearest driveable floor and the driver slides the rest")
    ap.add_argument("--heading", type=float, help="direction to face at the end, degrees in the map (0 = +x, 90 = +y)")
    ap.add_argument("--margin", type=float, default=0.2, help="clearance beyond the robot's own half-width (m)")
    args = ap.parse_args()
    here = os.path.dirname(os.path.abspath(__file__)); d = os.path.join(here, "scans", args.scan)
    if not os.path.isfile(os.path.join(d, "cloud.bin")): sys.exit(f"No scans/{args.scan}/cloud.bin")
    pts, n = load_cloud(os.path.join(d, "cloud.bin"))
    labels = []
    try: labels = json.load(open(os.path.join(d, "labels.json")))["labels"]
    except Exception: pass

    # floor height = most common height
    hist = {}
    for i in range(2, n * 3, 3):
        k = int(math.floor(pts[i] / 0.02)); hist[k] = hist.get(k, 0) + 1
    floor = (max(hist, key=hist.get) + 0.5) * 0.02

    xs = sorted(pts[i] for i in range(0, n * 3, 3 * max(1, n // 20000))); ys = sorted(pts[i] for i in range(1, n * 3, 3 * max(1, n // 20000)))
    x0, x1 = xs[int(len(xs) * 0.002)] - 0.5, xs[int(len(xs) * 0.998)] + 0.5
    y0, y1 = ys[int(len(ys) * 0.002)] - 0.5, ys[int(len(ys) * 0.998)] + 0.5
    W, H = int((x1 - x0) / RES) + 1, int((y1 - y0) / RES) + 1
    fl = bytearray(W * H); ob = bytearray(W * H)
    for i in range(n):
        x, y, h = pts[i * 3], pts[i * 3 + 1], pts[i * 3 + 2] - floor
        cx, cy = int((x - x0) / RES), int((y - y0) / RES)
        if not (0 <= cx < W and 0 <= cy < H): continue
        c = cy * W + cx
        if 0.08 < h < 1.7: ob[c] = min(255, ob[c] + 1)
        elif abs(h) <= 0.08: fl[c] = 1
    obstacle = [ob[c] >= 2 for c in range(W * H)]            # 2+ points: ignore single stray points
    # close pinholes in the floor (cells with floor on both sides count as floor)
    floorc = [bool(fl[c]) and not obstacle[c] for c in range(W * H)]
    for cy in range(1, H - 1):
        for cx in range(1, W - 1):
            c = cy * W + cx
            if not floorc[c] and not obstacle[c] and ((fl[c - 1] and fl[c + 1]) or (fl[c - W] and fl[c + W])): floorc[c] = True
    # keep-out: distance to nearest obstacle (multi-source BFS in cells)
    R = (BASE / 2 + args.margin) / RES
    r = int(math.ceil(R)); disk = [(dx, dy) for dx in range(-r, r + 1) for dy in range(-r, r + 1) if dx * dx + dy * dy <= R * R]
    blocked = bytearray(W * H)
    for cy in range(H):
        for cx in range(W):
            if obstacle[cy * W + cx]:
                for dx, dy in disk:
                    px, py = cx + dx, cy + dy
                    if 0 <= px < W and 0 <= py < H: blocked[py * W + px] = 1
    free = [floorc[c] and not blocked[c] for c in range(W * H)]

    def cell(x, y): return int((x - x0) / RES), int((y - y0) / RES)
    def world(cx, cy): return [round(x0 + (cx + 0.5) * RES, 3), round(y0 + (cy + 0.5) * RES, 3)]
    def find_label(name):
        for L in labels:
            if L["name"].lower() == name.lower(): return L
        return None
    def nearest_free(x, y, box=None, maxr=2.5):
        """nearest driveable cell to a point, or to the edge of a label's box"""
        best = None; bd = 1e9
        for cy in range(H):
            for cx in range(W):
                if not free[cy * W + cx]: continue
                wx, wy = x0 + (cx + 0.5) * RES, y0 + (cy + 0.5) * RES
                if box: dx = max(box["min"][0] - wx, 0, wx - box["max"][0]); dy = max(box["min"][1] - wy, 0, wy - box["max"][1])
                else: dx, dy = wx - x, wy - y
                dd = dx * dx + dy * dy
                if dd < bd: bd = dd; best = (cx, cy)
        return best if best and bd <= maxr * maxr else None
    def resolve(spec):
        L = find_label(spec)
        if L: return nearest_free((L["min"][0] + L["max"][0]) / 2, (L["min"][1] + L["max"][1]) / 2, box=L), L["name"]
        try: x, y = [float(v) for v in spec.split(",")]
        except Exception: sys.exit(f"'{spec}' is not a label in this scan ({', '.join(l['name'] for l in labels) or 'no labels yet'}) and not x,y coordinates.")
        return nearest_free(x, y), spec

    exact = None; approach_from = None
    if args.at:
        try: ex, ey = [float(v) for v in args.at.split(",")]
        except Exception: sys.exit("--at needs x,y in metres, e.g. --at 0.4,1.1")
        # the base itself must not overlap anything in the map at the target pose (no extra margin: the live obstacle stop guards the last centimetres)
        hd = math.radians(args.heading or 0.0); fx, fy = math.cos(hd), math.sin(hd); half = BASE / 2; ecx, ecy = cell(ex, ey); r = int(half * 1.5 / RES) + 1
        for cy in range(max(0, ecy - r), min(H, ecy + r + 1)):
            for cx in range(max(0, ecx - r), min(W, ecx + r + 1)):
                if not obstacle[cy * W + cx]: continue
                dx, dy = x0 + (cx + .5) * RES - ex, y0 + (cy + .5) * RES - ey
                if abs(dx * fx + dy * fy) < half and abs(-dx * fy + dy * fx) < half: sys.exit(f"The robot would overlap something in the map at {ex:.2f},{ey:.2f} facing {args.heading or 0:.0f} deg. Pick a spot a little further away.")
        goal, goal_name = nearest_free(ex, ey, maxr=0.8), "picked spot"; exact = [round(ex, 3), round(ey, 3)]
        if goal is None: sys.exit(f"No driveable floor within 0.8 m of {ex:.2f},{ey:.2f}: the robot cannot get close enough to slide there.")
        # a fixed way in: end the route straight behind the spot (along the heading it must face), so the robot lines up there
        # and drives the last stretch forward. The same pick then always ends the same way, with the camera looking where it goes.
        def clear_at(px, py):
            pcx, pcy = cell(px, py)
            for cy in range(max(0, pcy - r), min(H, pcy + r + 1)):
                for cx in range(max(0, pcx - r), min(W, pcx + r + 1)):
                    if not obstacle[cy * W + cx]: continue
                    dx, dy = x0 + (cx + .5) * RES - px, y0 + (cy + .5) * RES - py
                    if abs(dx * fx + dy * fy) < half and abs(-dx * fy + dy * fx) < half: return False
            return True
        if args.heading is not None:
            for back in (0.8, 0.7, 0.6, 0.5, 0.4, 0.3):      # the longer the straight run in, the gentler the curve onto it
                ax, ay = ex - back * fx, ey - back * fy; acx, acy = cell(ax, ay)
                if not (0 <= acx < W and 0 <= acy < H): continue
                # the route ends at the line-up point if the planner may drive there, else at the nearest floor it may (a short slide away)
                end = (acx, acy) if free[acy * W + acx] else nearest_free(ax, ay, maxr=0.5)
                if end is None: continue
                if all(clear_at(ex - t * 0.05 * fx, ey - t * 0.05 * fy) for t in range(int(back / 0.05) + 2)):
                    approach_from = [round(ax, 3), round(ay, 3)]; goal = end; break
    elif args.to:
        goal, goal_name = resolve(args.to)
        if goal is None: sys.exit(f"No driveable floor within 2.5 m of '{args.to}'. Try a smaller --margin.")
    else: sys.exit("Give --to <label or x,y> or --at x,y")
    # distance field from the goal (Dijkstra, 8-connected, no cutting corners)
    INF = float("inf"); dist = [INF] * (W * H); g = goal[1] * W + goal[0]; dist[g] = 0.0; pq = [(0.0, g)]
    nb = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
    while pq:
        dcur, c = heapq.heappop(pq)
        if dcur > dist[c]: continue
        cx, cy = c % W, c // W
        for dx, dy, w in nb:
            px, py = cx + dx, cy + dy
            if not (0 <= px < W and 0 <= py < H): continue
            q = py * W + px
            if not free[q]: continue
            if dx and dy and (not free[cy * W + px] or not free[py * W + cx]): continue
            nd = dcur + w * RES
            if nd < dist[q]: dist[q] = nd; heapq.heappush(pq, (nd, q))
    reach = sum(1 for v in dist if v < INF)
    nav = {"scan": args.scan, "made": time.strftime("%Y-%m-%d %H:%M"), "goal": world(*goal), "goal_name": goal_name,
           "origin": [round(x0, 3), round(y0, 3)], "res": RES, "w": W, "h": H, "floor_z": round(floor, 3),
           "margin": args.margin, "robot": BASE, "goal_exact": exact, "goal_heading": args.heading, "approach_from": approach_from,
           "dist": [(-1 if v == INF else round(v, 2)) for v in dist],
           "cells": "".join("#" if obstacle[c] else ("." if free[c] else ("x" if floorc[c] else " ")) for c in range(W * H))}
    print(f"floor map {W}x{H} cells ({W*RES:.1f} x {H*RES:.1f} m): floor {sum(floorc)*RES*RES:.1f} m2, driveable after keep-out {sum(free)*RES*RES:.1f} m2, reachable from goal {reach*RES*RES:.1f} m2")
    print(f"goal '{goal_name}' -> driveable spot at {nav['goal']}" + (f", then slide {math.hypot(exact[0]-nav['goal'][0], exact[1]-nav['goal'][1]):.2f} m to {exact}" if exact else "") + (f", facing {args.heading:.0f} deg" if args.heading is not None else ""))
    if exact: print("approach: " + (f"curves onto a straight line that starts {math.hypot(exact[0]-approach_from[0], exact[1]-approach_from[1]):.2f} m behind the spot, and drives forward along it, already facing the right way" if approach_from else "no clear straight way in from behind the spot: it will slide in from the end of the route (less repeatable)"))
    if args.start:
        s, sname = resolve(args.start)
        if s is None or dist[s[1] * W + s[0]] == INF: print(f"NO ROUTE from '{args.start}' to '{goal_name}' with a {args.margin} m margin.")
        else:
            route = [s]; c = s[1] * W + s[0]
            while dist[c] > 0:
                cx, cy = c % W, c // W; best = c
                for dx, dy, w in nb:
                    q = (cy + dy) * W + cx + dx
                    if 0 <= cx + dx < W and 0 <= cy + dy < H and dist[q] < dist[best]: best = q
                if best == c: break
                c = best; route.append((c % W, c // W))
            nav["example_route"] = [world(*p) for p in route[::2]]; nav["example_from"] = sname
            print(f"route from '{sname}' {world(*s)} to '{goal_name}': {dist[s[1]*W+s[0]]:.1f} m")
    json.dump(nav, open(os.path.join(d, "nav.json"), "w"))
    print(f"wrote scans/{args.scan}/nav.json")

if __name__ == "__main__":
    main()
