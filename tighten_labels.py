#!/usr/bin/env python3
"""Shrink each label's box to the object it was drawn round.

  .venv/bin/python tighten_labels.py <scan>            # show what would change
  .venv/bin/python tighten_labels.py <scan> --write    # save it (the old file is kept as labels.before_tighten.json)

A box drawn by hand is straight along the map's axes and usually loose, so a sofa standing at an angle gets a box much
bigger than itself. For each label this takes the map points inside its box that stand above the floor, drops walls and smaller labeled
objects that overlap the box, keeps the biggest connected clump, and fits the smallest rectangle at any angle round it.
Each label gains "poly": the 4 floor corners of that rectangle; "min"/"max" become the straight box round it.
"""
import argparse, json, shutil, sys
from pathlib import Path
import numpy as np, cv2

ROOT = Path(__file__).resolve().parent; CELL = 0.04

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("scan"); ap.add_argument("--write", action="store_true")
    ap.add_argument("--above", type=float, default=0.10, help="metres above the floor a point must be to count as the object")
    ap.add_argument("--wall", type=float, default=1.1, help="anything reaching higher than this above the floor is a wall or tall furniture, not the object")
    a = ap.parse_args(); d = ROOT / "scans" / a.scan
    raw = np.fromfile(d / "cloud.bin", np.uint8); n = len(raw) // 15; P = raw[: n * 12].view(np.float32).reshape(n, 3).astype(float)
    doc = json.loads((d / "labels.json").read_text()); labels = doc["labels"]
    try: floor = float(json.loads((d / "nav.json").read_text())["floor_z"])
    except Exception: floor = float(np.percentile(P[:, 2], 5))
    for b in labels:
        mn, mx = np.array(b.get("drawn_min", b["min"]), float), np.array(b.get("drawn_max", b["max"]), float)   # always start from the box as drawn
        inside = np.all((P[:, :2] >= mn[:2]) & (P[:, :2] <= mx[:2]), axis=1) & (P[:, 2] > floor + a.above) & (P[:, 2] < mx[2] + 0.15)
        Q = P[inside]
        if len(Q) < 30: print(f"{b['name']:<16} too few map points in its box ({len(Q)}): left as drawn"); continue
        # occupied cells, without walls (anything reaching above --wall) and without smaller labels' objects that overlap this box
        ij = np.floor((Q[:, :2] - mn[:2]) / CELL).astype(int); w, h = ij.max(0) + 1
        cnt = np.zeros((h, w), np.int32); np.add.at(cnt, (ij[:, 1], ij[:, 0]), 1)
        hi = np.full((h, w), -9.0); np.maximum.at(hi, (ij[:, 1], ij[:, 0]), Q[:, 2])
        allp = np.all((P[:, :2] >= mn[:2]) & (P[:, :2] <= mx[:2]), axis=1); aj = np.floor((P[allp, :2] - mn[:2]) / CELL).astype(int)
        tall = np.zeros((h, w), bool); t = P[allp, 2] > floor + a.wall; tall[np.clip(aj[t, 1], 0, h - 1), np.clip(aj[t, 0], 0, w - 1)] = True
        tall = cv2.dilate(tall.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        occ = (cnt >= 2) & ~tall
        area = lambda L: np.prod(np.array(L.get("drawn_max", L["max"]))[:2] - np.array(L.get("drawn_min", L["min"]))[:2])
        yy, xx = np.mgrid[0:h, 0:w]; wx = mn[0] + (xx + .5) * CELL; wy = mn[1] + (yy + .5) * CELL
        for o in labels:
            if o is b or area(o) >= area(b): continue
            omn, omx = o.get("drawn_min", o["min"]), o.get("drawn_max", o["max"])
            occ &= ~((wx >= omn[0]) & (wx <= omx[0]) & (wy >= omn[1]) & (wy <= omx[1]))
        occ = cv2.morphologyEx(occ.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))      # cut thin bridges to neighbours
        k, lab, stats, _ = cv2.connectedComponentsWithStats(occ, connectivity=4)
        if k < 2: print(f"{b['name']:<16} no solid object found in its box: left as drawn"); continue
        big = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA])); grown = cv2.dilate((lab == big).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        keep = grown[ij[:, 1], ij[:, 0]] & ~tall[ij[:, 1], ij[:, 0]]; O = Q[keep]
        if len(O) < 30: print(f"{b['name']:<16} too little left after removing walls and neighbours: left as drawn"); continue
        (cx, cy), (rw, rh), ang = cv2.minAreaRect(O[:, :2].astype(np.float32))
        poly = cv2.boxPoints(((cx, cy), (rw + CELL, rh + CELL), ang)); top = float(np.percentile(O[:, 2], 99))
        was = (mx[0] - mn[0]) * (mx[1] - mn[1]); now = (rw + CELL) * (rh + CELL)
        print(f"{b['name']:<16} drawn {mx[0]-mn[0]:.2f} x {mx[1]-mn[1]:.2f} m -> fitted {max(rw,rh)+CELL:.2f} x {min(rw,rh)+CELL:.2f} m, turned {ang % 90:.0f} deg, {top-floor:.2f} m tall  (floor area {now/was*100:.0f}% of the drawn box)")
        # only take a fit that is clearly smaller and stays inside the box as drawn; otherwise the clump was not just the object
        out = max(0.0, float((mn[:2] - poly.min(0)).max()), float((poly.max(0) - mx[:2]).max()))
        if now > 0.9 * was or out > 0.25: print(f"{'':<16} not used ({'no smaller than the drawn box' if now > 0.9 * was else f'it sticks {out*100:.0f} cm out of the drawn box'}): redraw this one in ./label.sh, clicking its corners"); continue
        b.setdefault("drawn_min", b["min"]); b.setdefault("drawn_max", b["max"])
        b["poly"] = [[round(float(x), 3), round(float(y), 3)] for x, y in poly]
        b["min"] = [round(float(poly[:, 0].min()), 3), round(float(poly[:, 1].min()), 3), round(float(mn[2]), 3)]
        b["max"] = [round(float(poly[:, 0].max()), 3), round(float(poly[:, 1].max()), 3), round(top, 3)]
    if a.write:
        bak = d / "labels.before_tighten.json"
        if not bak.exists(): shutil.copy(d / "labels.json", bak)
        (d / "labels.json").write_text(json.dumps(doc, indent=1)); print("saved", d / "labels.json", "(the boxes as drawn are kept in", bak.name + ")")
    else: print("nothing saved; add --write to save")

if __name__ == "__main__": main()
