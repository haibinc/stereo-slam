#!/usr/bin/env python3
"""Offline test: find the camera's position on a saved map from ONE picture, by matching what the
picture shows against the pictures saved during the scan. Nothing here talks to the robot's wheels.

  .venv/bin/python relocalize_test.py <scan> --image frame.jpg     # locate one picture
  .venv/bin/python relocalize_test.py <scan> --live                # fetch the live picture (localize.sh running)
  .venv/bin/python relocalize_test.py <scan> --watch               # keep doing that, shown live in a browser
  .venv/bin/python relocalize_test.py <scan> --validate            # score it on the scan's own pictures

How: every scan picture has a known camera position, and the saved 3D map gives the 3D position of
what each pixel shows. Points matched between the new picture and the scan pictures therefore give
"this pixel is that 3D map point"; enough of those fix the camera's position (PnP + RANSAC). Each
3D point also falls inside (or outside) a labeled box, which says which labeled objects were
recognised, and which matched but disagree with the rest (probably moved).

Needs: numpy, opencv-python-headless (python3 -m venv .venv && .venv/bin/pip install numpy opencv-python-headless)
"""
import argparse, json, math, os, sys, urllib.request, webbrowser
from pathlib import Path
import numpy as np, cv2

ROOT = Path(__file__).resolve().parent
CELL = 8            # pixels per depth cell when working out what 3D point a pixel shows
BODY = 0.74         # ignore the picture below this fraction of its height: the robot's own body
RATIO = 0.75        # SIFT ratio test
REPROJ = 6.0        # pixels; a match agrees with the position if it lands this close
MIN_INLIERS = 25    # below this the answer is not trusted


def load_scan(scan):
    d = ROOT / "scans" / scan
    raw = np.fromfile(d / "cloud.bin", np.uint8); n = len(raw) // 15
    cloud = raw[: n * 12].view(np.float32).reshape(n, 3).astype(np.float64)
    labels = json.loads((d / "labels.json").read_text()).get("labels", []) if (d / "labels.json").exists() else []
    kf = json.loads((d / "keyframes" / "keyframes.json").read_text())
    return d, cloud, labels, kf["cam"], kf["keyframes"]


def cam_axes(T):
    T = np.asarray(T, float).reshape(4, 4); return T[:3, :3], T[:3, 3]      # world-from-camera (x fwd, y left, z up)


def depth_grid(cloud, T, cam):
    """Distance along the camera's forward axis to the nearest map surface, per CELL x CELL block of pixels."""
    fx, fy, cx, cy, w, h = cam; R, t = cam_axes(T)
    p = (cloud - t) @ R                                    # into camera axes
    ok = p[:, 0] > 0.3; p = p[ok]
    u = cx - fx * p[:, 1] / p[:, 0]; v = cy - fy * p[:, 2] / p[:, 0]
    ok = (u >= 0) & (u < w) & (v >= 0) & (v < h); p, u, v = p[ok], u[ok], v[ok]
    gw, gh = int(w) // CELL + 1, int(h) // CELL + 1
    idx = (v // CELL).astype(int) * gw + (u // CELL).astype(int)
    near = np.full(gw * gh, np.inf); np.minimum.at(near, idx, p[:, 0])
    front = p[:, 0] < near[idx] + 0.08                     # points on the visible surface, not behind it
    s = np.zeros(gw * gh); c = np.zeros(gw * gh)
    np.add.at(s, idx[front], p[front, 0]); np.add.at(c, idx[front], 1)
    g = np.where(c > 0, s / np.maximum(c, 1), np.nan).reshape(gh, gw)
    return g


def pixel_to_world(pts, grid, T, cam):
    """3D map point shown at each pixel, or NaN where the map has nothing there."""
    fx, fy, cx, cy, w, h = cam; R, t = cam_axes(T); gh, gw = grid.shape
    out = np.full((len(pts), 3), np.nan)
    for i, (u, v) in enumerate(pts):
        gx, gy = int(u) // CELL, int(v) // CELL; best = np.nan
        for r in (0, 1):                                   # the cell itself, else the nearest filled neighbour
            y0, y1, x0, x1 = max(0, gy - r), min(gh, gy + r + 1), max(0, gx - r), min(gw, gx + r + 1)
            win = grid[y0:y1, x0:x1]
            if np.isfinite(win).any(): best = np.nanmin(win) if r else win[0, 0]; break
        if np.isfinite(best):
            out[i] = t + R @ (best * np.array([1.0, -(u - cx) / fx, -(v - cy) / fy]))
    return out


def features(img, sift):
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    g = cv2.createCLAHE(2.0, (8, 8)).apply(g)              # evens out lighting differences a little
    mask = np.zeros(g.shape, np.uint8); mask[: int(g.shape[0] * BODY)] = 255
    kp, des = sift.detectAndCompute(g, mask)
    if des is None: return np.zeros((0, 2)), np.zeros((0, 128), np.float32)
    des = des / (des.sum(1, keepdims=True) + 1e-7); des = np.sqrt(des).astype(np.float32)   # RootSIFT
    return np.array([k.pt for k in kp]), des


def label_of(P, labels, pad=0.05):
    out = np.full(len(P), -1)
    for i, b in enumerate(labels):
        mn, mx = np.array(b["min"]) - pad, np.array(b["max"]) + pad
        inside = np.all((P >= mn) & (P <= mx), axis=1)
        out[inside & (out < 0)] = i
    return out


def build_db(scan):
    d, cloud, labels, cam, kfs = load_scan(scan)
    sift = cv2.SIFT_create(nfeatures=6000)
    db = []
    for k in kfs:
        img = cv2.imread(str(d / "keyframes" / k["file"]))
        if img is None: continue
        pts, des = features(img, sift)
        P = pixel_to_world(pts, depth_grid(cloud, k["T"], cam), k["T"], cam)
        ok = np.isfinite(P[:, 0])
        db.append({"file": k["file"], "frame": k["frame"], "T": k["T"], "P": P[ok], "des": des[ok], "lab": label_of(P[ok], labels)})
    return d, labels, cam, db, sift


def locate(img, db, cam, sift, skip=(), fixed=None):
    """Returns a dict with the camera pose (or ok=False) and the matches behind it."""
    fx, fy, cx, cy, w, h = cam
    pts, des = features(img, sift)
    bf = cv2.BFMatcher(cv2.NORM_L2)
    px, P, lab, src = [], [], [], []
    for i, k in enumerate(db):
        if i in skip or len(k["des"]) < 2 or len(des) < 2: continue
        for m, n in bf.knnMatch(des, k["des"], k=2):
            if m.distance < RATIO * n.distance:
                px.append(pts[m.queryIdx]); P.append(k["P"][m.trainIdx]); lab.append(k["lab"][m.trainIdx]); src.append(i)
    res = {"ok": False, "features": len(pts), "matches": len(px), "inliers": 0}
    if len(px) < 8: return res
    px, P, lab, src = np.array(px), np.array(P), np.array(lab), np.array(src)
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
    try: good, rvec, tvec, inl = cv2.solvePnPRansac(P, px, K, None, iterationsCount=20000, reprojectionError=REPROJ, confidence=0.9999, flags=cv2.SOLVEPNP_SQPNP)
    except cv2.error: good, rvec, tvec, inl = False, None, None, None     # too few or badly placed matches: counts as not found
    if not good or inl is None or len(inl) < 6: return res
    inl = inl.ravel()
    good, rvec, tvec = cv2.solvePnP(P[inl], px[inl], K, None, rvec, tvec, True, cv2.SOLVEPNP_ITERATIVE)
    proj, _ = cv2.projectPoints(P, rvec, tvec, K, None); err = np.linalg.norm(proj.reshape(-1, 2) - px, axis=1)
    inmask = err < REPROJ
    Rcv, _ = cv2.Rodrigues(rvec)                           # OpenCV camera (x right, y down, z forward) from world
    R = Rcv.T @ np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0.0]])
    t = (-Rcv.T @ tvec).ravel()
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t
    res["free"] = (float(t[0]), float(t[1]), float(t[2]), heading_deg(T))     # before fixing height and tilt
    if fixed:
        T, err = flat_refine(T, px, P, cam, *fixed); inmask = err < REPROJ
    # how spread out the agreeing points are in the picture: a small clump gives a poor position
    spread = float(np.sqrt(np.prod(px[inmask].std(0)))) if inmask.sum() > 2 else 0.0
    res.update(ok=bool(inmask.sum() >= MIN_INLIERS), inliers=int(inmask.sum()), T=T, px=px, P=P, lab=lab, src=src, inmask=inmask,
               err=float(np.median(err[inmask])) if inmask.any() else None, spread=spread, frames_used=int(len(set(src[inmask]))))
    return res


def rz(a):
    c, s_ = math.cos(a), math.sin(a); return np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1.0]])


def mount(db):
    """The camera is bolted to the robot, so its height and tilt never change: read them from the scan pictures."""
    Ts = [np.array(k["T"]).reshape(4, 4) for k in db]
    M = sum(rz(-math.radians(heading_deg(T))) @ T[:3, :3] for T in Ts)
    U, _, Vt = np.linalg.svd(M); R0 = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    z = np.array([T[2, 3] for T in Ts])
    return R0, float(np.median(z)), float(z.max() - z.min())


def flat_refine(T, px, P, cam, R0, z0):
    """Re-solve with only x, y and heading free (height and tilt fixed). Returns the pose and per-match error."""
    fx, fy, cx, cy, w, h = cam
    def errs(q):
        R = rz(q[2]) @ R0; c = (P - np.array([q[0], q[1], z0])) @ R
        x = np.maximum(c[:, 0], 1e-3)
        return np.stack([cx - fx * c[:, 1] / x - px[:, 0], cy - fy * c[:, 2] / x - px[:, 1]], 1), c[:, 0] > 0.15
    q = np.array([T[0, 3], T[1, 3], math.radians(heading_deg(T))])
    for it in range(12):
        e, front = errs(q); d = np.linalg.norm(e, axis=1)
        use = front & (d < (40 if it < 3 else 12 if it < 6 else REPROJ))
        if use.sum() < 6: break
        J = np.zeros((use.sum() * 2, 3))
        for j, h_ in enumerate((1e-4, 1e-4, 1e-5)):
            dq = q.copy(); dq[j] += h_; J[:, j] = ((errs(dq)[0][use] - e[use]) / h_).ravel()
        step, *_ = np.linalg.lstsq(J, -e[use].ravel(), rcond=None); q = q + step
    e, front = errs(q); d = np.where(front, np.linalg.norm(e, axis=1), 1e9)
    out = np.eye(4); out[:3, :3] = rz(q[2]) @ R0; out[:3, 3] = [q[0], q[1], z0]
    return out, d


def heading_deg(T):
    f = T[:3, 0] + T[:3, 2]                                # forward + image-up, as the driver does
    return math.degrees(math.atan2(f[1], f[0]))


def report(res, labels):
    print(f"features {res['features']}, matches to the scan {res['matches']}, agreeing on one position {res['inliers']}")
    if "T" not in res: print("RESULT: no position found."); return
    T = res["T"]; print(f"camera at x {T[0,3]:+.2f}  y {T[1,3]:+.2f}  z {T[2,3]:+.2f} m, heading {heading_deg(T):+.0f} deg; "
                        f"median error {res['err']:.1f} px, spread {res['spread']:.0f} px, from {res['frames_used']} scan pictures")
    for i, b in enumerate(labels):
        a = int((res["inmask"] & (res["lab"] == i)).sum()); o = int((~res["inmask"] & (res["lab"] == i)).sum())
        if a or o:
            note = "recognised" if a >= 8 else "not recognised"
            print(f"   {b['name']:<16} {a:4d} agreeing, {o:4d} stray   {note}")
    a = int((res["inmask"] & (res["lab"] < 0)).sum()); print(f"   {'(unlabeled)':<16} {a:4d} agreeing")
    print("RESULT:", "position found." if res["ok"] else f"NOT trusted (fewer than {MIN_INLIERS} agreeing matches).")


def seen_counts(res, labels):
    return [int((res["inmask"] & (res["lab"] == i)).sum()) if "T" in res else 0 for i in range(len(labels))]


def draw_obstacles(im, meta, cam):
    """Red patches where the robot's camera reports something standing on the floor (meta.json "obs")."""
    obs = (meta or {}).get("obs")
    if not obs or not obs.get("ok") or not meta.get("T"): return
    fx, fy, cx, cy, w, h = cam; R = np.array(meta["T"], float).reshape(4, 4)[:3, :3]; r = obs["res"]
    hd = R[:2, 0] + R[:2, 2]; hd = hd / (np.linalg.norm(hd) or 1.0); fwd = np.array([hd[0], hd[1], 0]); left = np.array([-hd[1], hd[0], 0]); up = np.array([0, 0, 1.0])
    over = im.copy(); small = {tuple(c) for c in obs.get("small") or []}; hang = {tuple(c) for c in obs.get("over") or []}
    for i, j in obs["cells"]:
        quad = []
        for a, b in ((0, 0), (1, 0), (1, 1), (0, 1)):
            q = ((i + a) * r * fwd + (j + b) * r * left - obs["floor"] * up) @ R            # into the camera's axes
            if q[0] < 0.1: quad = None; break
            quad.append((int(cx - fx * q[1] / q[0]), int(cy - fy * q[2] / q[0])))
        if quad: cv2.fillPoly(over, [np.array(quad, np.int32)], (255, 0, 255) if (i, j) in small else (0, 200, 255) if (i, j) in hang else (40, 40, 255))
    cv2.addWeighted(over, 0.45, im, 0.55, 0, im)


def footprint(b):
    """A label's outline on the floor, 4 corners: its fitted rectangle if it has one, else its straight box."""
    if b.get("poly"): return np.array(b["poly"], float)
    mn, mx = b["min"], b["max"]; return np.array([[mn[0], mn[1]], [mx[0], mn[1]], [mx[0], mx[1]], [mn[0], mx[1]]], float)


def in_footprint(b, xy, grow):
    q = footprint(b); u = q[1] - q[0]; v = q[3] - q[0]; lu, lv = np.linalg.norm(u), np.linalg.norm(v); d = xy - q[0]
    a = d @ u / lu; c = d @ v / lv; return (a >= -grow) & (a <= lu + grow) & (c >= -grow) & (c <= lv + grow)


def snap_labels(T, labels, meta, reach=0.12, least=4):
    """Which of the live obstacle cells belong to each label. The cells are exact relative to the camera; the position T only
    decides which label they go to: the cells inside the label's footprint, plus the cells touching them up to `reach` outside it.
    Returns ({label index: Nx2 cell centres in map axes}, floor height in map axes, cell size)."""
    obs = (meta or {}).get("obs")
    if not obs or not obs.get("ok") or not obs.get("cells"): return {}, None, None
    r = obs["res"]; hd = math.radians(heading_deg(T)); c, s_ = math.cos(hd), math.sin(hd)
    cells = np.array(obs["cells"], float); f = (cells[:, 0] + .5) * r; l = (cells[:, 1] + .5) * r
    xy = np.stack([T[0, 3] + f * c - l * s_, T[1, 3] + f * s_ + l * c], 1)
    index = {tuple(k): n for n, k in enumerate(obs["cells"])}; out = {}
    for bi, b in enumerate(labels):
        core = in_footprint(b, xy, 0.0); near = in_footprint(b, xy, reach)
        if core.sum() < least: continue
        got = core.copy(); stack = list(np.flatnonzero(core))
        while stack:
            i, j = obs["cells"][stack.pop()]
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    m = index.get((i + di, j + dj))
                    if m is not None and near[m] and not got[m]: got[m] = True; stack.append(m)
        out[bi] = xy[got]
    return out, T[2, 3] - obs["floor"], r


def draw(img, res, labels, cam, out, quiet=False, meta=None):
    fx, fy, cx, cy, w, h = cam; im = img.copy(); seen = seen_counts(res, labels); draw_obstacles(im, meta, cam)
    if "T" in res:
        R, t = res["T"][:3, :3], res["T"][:3, 3]
        def pix(p):
            q = (np.asarray(p) - t) @ R
            return None if q[0] < 0.15 else (int(cx - fx * q[1] / q[0]), int(cy - fy * q[2] / q[0]))
        fitted, floor_z, cell = snap_labels(res["T"], labels, meta)
        def name_at(txt, org, col):
            org = (max(5, min(int(w) - 20 * len(txt), int(org[0]))), max(28, int(org[1])))
            cv2.putText(im, txt, org, cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 6); cv2.putText(im, txt, org, cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2)
        for bi, b in enumerate(labels):
            note = f" - {seen[bi]} pts matched" if seen[bi] >= 8 else ""
            if bi in fitted:
                # outline on the floor round the part of the object the camera sees now
                pts = [pix([x + dx, y + dy, floor_z]) for x, y in fitted[bi] for dx in (-cell / 2, cell / 2) for dy in (-cell / 2, cell / 2)]
                pts = np.array([p for p in pts if p is not None], np.int32)
                if len(pts) >= 3:
                    hull = cv2.convexHull(pts); cv2.polylines(im, [hull], True, (0, 230, 0), 3); m = hull.reshape(-1, 2).mean(0)
                    name_at(b["name"] + note, (m[0] - 9 * len(b["name"]), m[1]), (0, 230, 0)); continue
            # nothing seen there: the map's box, on the floor, thin
            c = [pix([x, y, b["min"][2]]) for x, y in footprint(b)]
            if any(p is None for p in c) or not any(0 <= p[0] < w and 0 <= p[1] < h for p in c): continue
            cv2.polylines(im, [np.array(c, np.int32)], True, (0, 216, 255), 1); m = np.mean(c, 0)
            name_at(b["name"] + " (expected here)" + note, (m[0] - 9 * len(b["name"]), m[1]), (0, 216, 255))
        for p, ok, lb in zip(res["px"], res["inmask"], res["lab"]):
            if ok: cv2.circle(im, (int(p[0]), int(p[1])), 5, (0, 230, 0) if lb >= 0 else (255, 160, 0), -1)   # green on a labeled object, blue elsewhere
    cv2.putText(im, f"{res['inliers']} agreeing matches" + ("" if res["ok"] else "  NOT TRUSTED"), (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.1, (255, 255, 255), 3)
    out = Path(out); tmp = out.with_name(out.stem + ".tmp.jpg"); cv2.imwrite(str(tmp), im, [cv2.IMWRITE_JPEG_QUALITY, 80]); tmp.replace(out)
    if not quiet: print("picture with the labels drawn from this position:", out)


def validate(db, cam, sift, labels, gap, step):
    """Locate each scan picture using only scan pictures taken at a different time; compare with its known position."""
    rows = []
    d = ROOT / "scans" / args.scan / "keyframes"
    for i in range(0, len(db), step):
        skip = {j for j in range(len(db)) if abs(db[j]["frame"] - db[i]["frame"]) <= gap}
        res = locate(cv2.imread(str(d / db[i]["file"])), db, cam, sift, skip, FIXED if args.flat else None)
        Tt = np.array(db[i]["T"]).reshape(4, 4)
        if "T" in res:
            dp = float(np.linalg.norm(res["T"][:2, 3] - Tt[:2, 3])); dh = abs((heading_deg(res["T"]) - heading_deg(Tt) + 180) % 360 - 180)
        else: dp = dh = float("nan")
        rows.append((db[i]["file"], res["inliers"], res["ok"], dp, dh))
        print(f"{db[i]['file']}  agreeing {res['inliers']:5d}  {'ok ' if res['ok'] else 'NO '} position off {dp*100:6.1f} cm  heading off {dh:5.1f} deg")
    ok = [r for r in rows if r[2]]
    print(f"\nlocated {len(ok)} of {len(rows)}")
    if ok:
        e = np.array([r[3] for r in ok]) * 100; a = np.array([r[4] for r in ok])
        print(f"position off: median {np.median(e):.1f} cm, 90% within {np.percentile(e, 90):.1f} cm, worst {e.max():.1f} cm")
        print(f"heading off:  median {np.median(a):.1f} deg, 90% within {np.percentile(a, 90):.1f} deg, worst {a.max():.1f} deg")


PAGE = """<!doctype html><meta charset=utf-8><title>Robot localization</title>
<style>body{margin:0;background:#111;color:#ddd;font:15px -apple-system,sans-serif}img{width:100%;display:block}
#b{padding:10px 14px;font-size:26px;font-weight:700;color:#fff}#b small{font-size:15px;font-weight:500;margin-left:10px}
.ok{background:#1a7f37}.no{background:#b42318}.off{background:#555}
#s{padding:6px 14px;line-height:1.5}.chip{display:inline-block;border-radius:10px;padding:1px 9px;margin-right:6px;color:#fff}
b.g{color:#3e3}b.y{color:#fd4}b.b{color:#4af}</style>
<div id=b class=off>WAITING FOR THE CAMERA</div><div id=s></div><img id=i>
<script>let v=-1;const $=id=>document.getElementById(id);
function chip(ok,t){return '<span class="chip '+(ok===null?'off':(ok?'ok':'no'))+'">'+t+'</span>';}
async function t(){let r;try{r=await(await fetch('status.json?_='+Date.now())).json();}catch(e){return;}
const age=Date.now()/1000-r.time,b=$('b');
if(age>6){b.className='off';b.innerHTML='NO CAMERA PICTURE <small>last one '+age.toFixed(0)+' s ago: the localize session is not running or the link is down</small>';return;}
if(r.n!==v){v=r.n;$('i').src='view.jpg?_='+r.n;}
const zed=r.zed==='recognised',loc=r.source==='pictures'||r.source==='zed';
b.className=loc?'ok':'no';
b.innerHTML=(loc?'LOCALIZED':'NOT LOCALIZED')+'<small>'+(loc?'x '+r.fx+' m, y '+r.fy+' m, heading '+r.fh+'° · from '+(r.source==='zed'?'the ZED map':'picture matching'+(r.ok?'':', carried '+r.carried_m+' m by motion tracking since the last match')):(r.ok?'confirming the position…':'move slowly so the camera sees floor and objects from the scan'))+'</small>';
$('s').innerHTML=chip(r.ok,'Picture matching: '+(r.ok?'found, ':'not found, ')+r.inliers+' points')+chip(zed?true:null,'ZED map match (backup): '+(zed?'found':(loc?'not found, not needed':'not found')))
+' Seen by sight: '+(r.seen.length?r.seen.map(s=>'<b class=g>'+s+'</b>').join(', '):'no labeled object')+' · '+r.secs+' s per update'
+'<br><b class=y>yellow patches</b> = overhangs the base passes under (a table top) · <b class=g>green outline</b> = a labeled object, drawn round what the camera sees of it now · <b class=y>thin yellow outline</b> = where the map expects it, nothing seen there · <b class=b>blue dots</b> = matched floor or other points · <b style="color:#f55">red patches</b> = live obstacles (by height) · <b style="color:#f5f">pink patches</b> = small or thin things (by how they look)';}
setInterval(t,400);t();</script>"""


def planar(T):
    return np.array([T[0, 3], T[1, 3], math.radians(heading_deg(T))])


def offset_from(pose_map, Tz):
    """The flat (x, y, turn) correction D with  map position = D x ZED's own position, from one matched pair."""
    yaw = pose_map[2] - math.radians(heading_deg(Tz)); R = rz(yaw); t = pose_map[:2] - R[:2, :2] @ Tz[:2, 3]
    D = np.eye(4); D[:3, :3] = R; D[:2, 3] = t; return D


def pose_gap(a, b):
    return float(np.hypot(*(a[:2] - b[:2]))), abs(math.degrees((a[2] - b[2] + math.pi) % (2 * math.pi) - math.pi))


class Fuser:
    """Turns single picture matches into a steady correction for ZED's motion tracking.
    A first fix needs 3 matches in a row that agree; later matches nudge it; a different answer has to
    repeat 4 times before it replaces the current one (which shows up as a position jump)."""
    NEAR_M, NEAR_DEG = 0.10, 3.0
    # Between matches the position is carried by ZED's own motion tracking, which drifts slowly. It is trusted until the robot
    # has moved CARRY_M or turned CARRY_DEG since the last agreeing match, or CARRY_S has passed, or the tracking jumps.
    CARRY_M = float(os.environ.get("SLAM_CARRY_M") or 2.5); CARRY_DEG = float(os.environ.get("SLAM_CARRY_DEG") or 540); CARRY_S = float(os.environ.get("SLAM_CARRY_S") or 180); STEP_JUMP_M = 0.30
    def __init__(self): self.D = None; self.pending = []; self.confirmed = 0.0; self.jumps = 0; self.last = None; self.moved_m = 0.0; self.turned = 0.0
    def track(self, Tz):
        """Call with each new ZED pose: adds up how far the robot has moved since the last agreeing match."""
        p = planar(Tz)
        if self.last is not None:
            d = math.hypot(p[0] - self.last[0], p[1] - self.last[1]); a = abs((p[2] - self.last[2] + math.pi) % (2 * math.pi) - math.pi)
            if d > self.STEP_JUMP_M: self.D = None; self.pending = []          # the tracking itself jumped: the correction no longer applies
            self.moved_m += d; self.turned += math.degrees(a)
        self.last = p
    def add(self, Tm, Tz, now):
        cand = offset_from(planar(Tm), Tz)
        here = lambda D: planar(D @ Tz)
        if self.D is not None and max(np.array(pose_gap(here(self.D), here(cand))) / (self.NEAR_M, self.NEAR_DEG)) < 1:
            cur, new = here(self.D), here(cand); mix = cur + 0.2 * np.array([new[0] - cur[0], new[1] - cur[1], (new[2] - cur[2] + math.pi) % (2 * math.pi) - math.pi])
            self.D = offset_from(mix, Tz); self.confirmed = now; self.pending = []; self.moved_m = self.turned = 0.0; return
        self.pending = [c for c in self.pending if max(np.array(pose_gap(here(c), here(cand))) / (self.NEAR_M, self.NEAR_DEG)) < 1] + [cand]
        if len(self.pending) >= (3 if self.D is None else 4):
            if self.D is not None: self.jumps += 1
            self.D = cand; self.confirmed = now; self.pending = []; self.moved_m = self.turned = 0.0
    def fresh(self, now): return self.D is not None and now - self.confirmed < self.CARRY_S and self.moved_m < self.CARRY_M and self.turned < self.CARRY_DEG


def watch(args, db, labels, cam, sift):
    """Keep locating the live picture. Serves a status page on --port, and on --feed-port a copy of the live
    session (viewer, meta.json, ...) whose position comes from picture matching while ZED has not recognised its map."""
    import functools, http.server, threading, time
    out = ROOT / ".reloc_live"; out.mkdir(exist_ok=True); (out / "index.html").write_text(PAGE)
    def get(path, t=3):
        return urllib.request.urlopen(args.url + path, timeout=t).read()
    lock = threading.Lock(); S = {"meta": None, "frame": None, "pair": None}; fuse = Fuser()

    def poll():                                # newest meta.json always; a picture only with the meta.json written with it
        seen = None
        while True:
            try:
                m = json.loads(get("/meta.json", 2))
                with lock:
                    S["meta"] = m
                    if m.get("T") and m.get("state") == "OK": fuse.track(np.array(m["T"], float).reshape(4, 4))
                    else: fuse.last = None
                if m.get("frames") != seen:
                    raw = get("/frame.jpg"); m2 = json.loads(get("/meta.json", 2))
                    with lock:
                        S["meta"] = m2; S["frame"] = raw
                        if m2.get("frames") == m.get("frames"): S["pair"] = (raw, m)
                    seen = m.get("frames")
            except Exception: time.sleep(0.2)
            time.sleep(0.1)

    def corrected():
        """meta.json as consumers should see it"""
        with lock: m = dict(S["meta"]) if S["meta"] else None; D = fuse.D; ok = fuse.fresh(time.time())
        if m is None: return None
        if not m.get("T") or m.get("state") != "OK": m["source"] = "none"; return m      # no tracking, or the session has ended
        if not m.get("waiting_for_map"): m["source"] = "zed"; return m
        m["source"] = "none"
        if ok and m.get("T") and m.get("state") == "OK":
            T = D @ np.array(m["T"], float).reshape(4, 4)
            m.update(T=[round(float(v), 5) for v in T.ravel()], pos=[round(float(v), 3) for v in T[:3, 3]], waiting_for_map=False, memory="PICTURES", source="pictures")
        return m

    class Status(http.server.SimpleHTTPRequestHandler):
        def log_message(self, *a): pass
    class Feed(http.server.BaseHTTPRequestHandler):
        def log_message(self, *a): pass
        def do_GET(self):
            path = self.path.split("?")[0]
            try:
                if path == "/meta.json":
                    m = corrected()
                    if m is None: raise OSError("no live session")
                    body, ctype = json.dumps(m).encode(), "application/json"
                elif path == "/frame.jpg" and S["frame"]: body, ctype = S["frame"], "image/jpeg"
                else:
                    with urllib.request.urlopen(args.url + self.path, timeout=15) as r: body, ctype = r.read(), r.headers.get("Content-Type", "application/octet-stream")
            except Exception: self.send_error(502); return
            self.send_response(200); self.send_header("Content-Type", ctype); self.send_header("Cache-Control", "no-store"); self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)
    for port, handler in ((args.port, functools.partial(Status, directory=str(out))), (args.feed_port, Feed)):
        threading.Thread(target=http.server.ThreadingHTTPServer(("127.0.0.1", port), handler).serve_forever, daemon=True).start()
    threading.Thread(target=poll, daemon=True).start()
    print(f"status page: http://localhost:{args.port}/   corrected live session: http://localhost:{args.feed_port}/viewer.html   (Ctrl+C to stop)", flush=True)
    n = 0; last = None; near = None; opened = bool(os.environ.get("NO_OPEN"))
    while True:
        t0 = time.time()
        with lock: pair = S["pair"]
        if pair is None or pair[1].get("frames") == last: time.sleep(0.05); continue
        raw, meta = pair; last = meta.get("frames"); img = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
        if img is None: continue
        if not opened: opened = True; webbrowser.open(f"http://localhost:{args.port}/")
        res = locate(img, db, cam, sift, skip=set(range(len(db))) - near if near else ())
        if not res["ok"] and near: res = locate(img, db, cam, sift)       # lost it: search the whole scan again
        if res["ok"]:
            T = res["T"]; hd = heading_deg(T)                              # next time, only the scan pictures taken near here
            cost = [np.linalg.norm(np.array(k["T"]).reshape(4, 4)[:2, 3] - T[:2, 3]) + abs((heading_deg(np.array(k["T"]).reshape(4, 4)) - hd + 180) % 360 - 180) / 60 for k in db]
            near = set(np.argsort(cost)[:16].tolist())
            if meta.get("T") and meta.get("state") == "OK" and meta.get("waiting_for_map") and res["inliers"] >= 40:
                with lock: fuse.add(T, np.array(meta["T"], float).reshape(4, 4), time.time())
        else: near = None
        draw(img, res, labels, cam, out / "view.jpg", quiet=True, meta=meta)
        obs = meta.get("obs"); ocells = (obs or {}).get("cells") or []
        nearest = min((math.hypot((i + .5) * obs["res"], (j + .5) * obs["res"]) for i, j in ocells), default=None)
        zed = "searching" if meta.get("waiting_for_map") else "recognised"
        seen = [b["name"] for b, c in zip(labels, seen_counts(res, labels)) if c >= 8]
        c = corrected() or {}
        n += 1; st = {"n": n, "time": time.time(), "ok": res["ok"], "inliers": res["inliers"], "seen": seen, "zed": zed, "secs": round(time.time() - t0, 1),
                      "source": c.get("source", "none"), "jumps": fuse.jumps, "carried_m": round(fuse.moved_m, 2), "carried_s": round(time.time() - fuse.confirmed),
                      "obs": None if obs is None else ("off: " + str(obs.get("why")) if not obs.get("ok") else len(ocells)), "nearest": None if nearest is None else round(nearest, 2)}
        if "T" in res: st.update(x=round(float(res["T"][0, 3]), 2), y=round(float(res["T"][1, 3]), 2), heading=round(heading_deg(res["T"])))
        if c.get("source") in ("pictures", "zed"): Tc = np.array(c["T"], float).reshape(4, 4); st.update(fx=round(float(Tc[0, 3]), 2), fy=round(float(Tc[1, 3]), 2), fh=round(heading_deg(Tc)))
        tmp = out / "status.tmp"; tmp.write_text(json.dumps(st)); tmp.replace(out / "status.json")
        print(f"{'found' if res['ok'] else 'NOT found'}  pts {res['inliers']:4d}  seen {seen}  feed {st['source']} {st.get('fx')} {st.get('fy')} {st.get('fh')}  match {st.get('x')} {st.get('y')} {st.get('heading')}  {st['secs']} s", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scan"); ap.add_argument("--image"); ap.add_argument("--live", action="store_true")
    ap.add_argument("--url", default="http://localhost:8088"); ap.add_argument("--out", default="relocalize_test.jpg")
    ap.add_argument("--validate", action="store_true"); ap.add_argument("--gap", type=int, default=450, help="validate: leave out scan pictures within this many frames")
    ap.add_argument("--step", type=int, default=1)
    ap.add_argument("--watch", action="store_true", help="keep locating the live picture and show it in a browser"); ap.add_argument("--port", type=int, default=8094); ap.add_argument("--feed-port", type=int, default=8089)
    ap.add_argument("--flat", action="store_true", help="hold the camera's height and tilt at the scan's values and solve only x, y, heading (scored worse on the scan's own pictures)")
    args = ap.parse_args()
    d, labels, cam, db, sift = build_db(args.scan)
    print(f"scan '{args.scan}': {len(db)} pictures, {sum(len(k['P']) for k in db)} reference points, {len(labels)} labels")
    R0, z0, zr = mount(db); FIXED = (R0, z0)
    print(f"camera mount from the scan: height z {z0:+.3f} m (varied {zr*100:.1f} cm over the scan)")
    if args.validate: validate(db, cam, sift, labels, args.gap, args.step); sys.exit(0)
    if args.watch: watch(args, db, labels, cam, sift); sys.exit(0)
    if args.live: img = cv2.imdecode(np.frombuffer(urllib.request.urlopen(args.url + "/frame.jpg", timeout=5).read(), np.uint8), cv2.IMREAD_COLOR)
    elif args.image: img = cv2.imread(args.image)
    else: sys.exit("give --image <file>, --live or --validate")
    if img is None: sys.exit("could not read the picture")
    res = locate(img, db, cam, sift, fixed=FIXED if args.flat else None); report(res, labels); draw(img, res, labels, cam, args.out)
