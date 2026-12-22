#!/usr/bin/env python3
"""Compare ways of matching a live picture to the scan's pictures: the current one (SIFT) against a learned one (XFeat),
each with and without spreading the matches across the picture.

  .venv/bin/python compare_matchers.py <scan> --xfeat <folder with the XFeat code> [--live pictures...] [--step 3]

Tests: each scan picture located from scan pictures taken at a different time (the true position is known), the same
pictures dimmed and blurred, and any live pictures given (no true position: the methods are compared with each other).
"""
import argparse, sys, time, json
from pathlib import Path
import numpy as np, cv2
import relocalize_test as rt

GRID = 120; PER_CELL = 30      # spreading: at most this many matches from each 120-pixel square of the picture


def sift_maker():
    sift = cv2.SIFT_create(nfeatures=6000)
    return lambda img: rt.features(img, sift)


def xfeat_maker(folder, scale=0.5, top_k=4096):
    import torch
    sys.path.insert(0, str(folder)); from modules.xfeat import XFeat
    xf = XFeat(top_k=top_k); torch.set_grad_enabled(False)
    def feat(img):
        small = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale != 1 else img
        x = torch.from_numpy(np.ascontiguousarray(small[..., ::-1])).permute(2, 0, 1)[None].float()
        o = xf.detectAndCompute(x, top_k=top_k)[0]; pts = o["keypoints"].cpu().numpy() / scale; des = o["descriptors"].cpu().numpy()
        keep = pts[:, 1] < img.shape[0] * rt.BODY                      # not the robot's own body
        return pts[keep], des[keep].astype(np.float32)
    return feat


def match_ratio(des, kdes):          # SIFT: the best match must clearly beat the second best
    out = []
    for m, n in cv2.BFMatcher(cv2.NORM_L2).knnMatch(des, kdes, k=2):
        if m.distance < rt.RATIO * n.distance: out.append((m.queryIdx, m.trainIdx, 1 - m.distance / (n.distance + 1e-9)))
    return out


def match_mutual(des, kdes, least=0.82):      # XFeat: each must be the other's best match, and similar enough
    c = des @ kdes.T; a = c.argmax(1); b = c.argmax(0); i = np.arange(len(des)); ok = (b[a] == i) & (c[i, a] > least)
    return [(int(q), int(a[q]), float(c[q, a[q]])) for q in i[ok]]


def build(scan, feat):
    d, cloud, labels, cam, kfs = rt.load_scan(scan); db = []
    for k in kfs:
        img = cv2.imread(str(d / "keyframes" / k["file"]))
        if img is None: continue
        pts, des = feat(img); P = rt.pixel_to_world(pts, rt.depth_grid(cloud, k["T"], cam), k["T"], cam); ok = np.isfinite(P[:, 0])
        db.append({"file": k["file"], "frame": k["frame"], "T": k["T"], "P": P[ok], "des": des[ok], "lab": rt.label_of(P[ok], labels)})
    return d, labels, cam, db


def locate(img, db, cam, feat, matcher, spread, skip=()):
    fx, fy, cx, cy, w, h = cam; pts, des = feat(img); px, P, lab, sc = [], [], [], []
    for i, k in enumerate(db):
        if i in skip or len(k["des"]) < 2 or len(des) < 2: continue
        for q, t, s in matcher(des, k["des"]): px.append(pts[q]); P.append(k["P"][t]); lab.append(k["lab"][t]); sc.append(s)
    res = {"ok": False, "inliers": 0, "matches": len(px)}
    if len(px) < 8: return res
    px, P, lab, sc = np.array(px), np.array(P), np.array(lab), np.array(sc)
    if spread:                        # keep only the best few matches in each square, so one textured patch cannot outvote the rest
        cell = (px[:, 1] // GRID).astype(int) * 100 + (px[:, 0] // GRID).astype(int); keep = np.zeros(len(px), bool)
        for c in np.unique(cell):
            idx = np.where(cell == c)[0]; keep[idx[np.argsort(-sc[idx])[:PER_CELL]]] = True
        px, P, lab = px[keep], P[keep], lab[keep]
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
    good, rvec, tvec, inl = cv2.solvePnPRansac(P, px, K, None, iterationsCount=20000, reprojectionError=rt.REPROJ, confidence=0.9999, flags=cv2.SOLVEPNP_SQPNP)
    if not good or inl is None or len(inl) < 6: return res
    good, rvec, tvec = cv2.solvePnP(P[inl.ravel()], px[inl.ravel()], K, None, rvec, tvec, True, cv2.SOLVEPNP_ITERATIVE)
    proj, _ = cv2.projectPoints(P, rvec, tvec, K, None); ok = np.linalg.norm(proj.reshape(-1, 2) - px, axis=1) < rt.REPROJ
    Rcv, _ = cv2.Rodrigues(rvec); T = np.eye(4); T[:3, :3] = Rcv.T @ np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0.0]]); T[:3, 3] = (-Rcv.T @ tvec).ravel()
    cells = {(int(p[1] // GRID), int(p[0] // GRID)) for p in px[ok]}; total = int(np.ceil(h * rt.BODY / GRID)) * int(np.ceil(w / GRID))
    res.update(ok=bool(ok.sum() >= rt.MIN_INLIERS), inliers=int(ok.sum()), T=T, furniture=float((lab[ok] >= 0).mean()) if ok.any() else 0.0, cover=len(cells) / total)
    return res


def dim(img):                         # a darker room and a slightly blurred picture
    return cv2.GaussianBlur((255 * (img / 255.0) ** 1.8 * 0.75).astype(np.uint8), (0, 0), 1.5)


def dark(img):                        # a much darker room and a picture smeared by motion
    return cv2.GaussianBlur((255 * (img / 255.0) ** 2.5 * 0.5).astype(np.uint8), (0, 0), 3.0)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("scan"); ap.add_argument("--xfeat"); ap.add_argument("--live", nargs="*", default=[])
    ap.add_argument("--step", type=int, default=3); ap.add_argument("--gap", type=int, default=450); ap.add_argument("--out", default="")
    a = ap.parse_args(); methods = [("SIFT (current)", sift_maker(), match_ratio)]
    if a.xfeat: methods.append(("XFeat (learned)", xfeat_maker(Path(a.xfeat)), match_mutual))
    rows = []; poses = {}
    for name, feat, matcher in methods:
        t0 = time.time(); d, labels, cam, db = build(a.scan, feat); tb = time.time() - t0
        for spread in (False, True):
            label = name + (" + spread" if spread else "")
            for test, change in (("scan pictures", None), ("dimmed + blurred", dim), ("dark + heavy blur", dark)):
                r = []; t0 = time.time()
                for i in range(0, len(db), a.step):
                    skip = {j for j in range(len(db)) if abs(db[j]["frame"] - db[i]["frame"]) <= a.gap}; img = cv2.imread(str(d / "keyframes" / db[i]["file"]))
                    res = locate(change(img) if change else img, db, cam, feat, matcher, spread, skip); Tt = np.array(db[i]["T"]).reshape(4, 4)
                    e = float(np.linalg.norm(res["T"][:2, 3] - Tt[:2, 3])) * 100 if "T" in res else float("nan")
                    hd = abs((rt.heading_deg(res["T"]) - rt.heading_deg(Tt) + 180) % 360 - 180) if "T" in res else float("nan")
                    r.append((res["ok"] and e < 10, res["inliers"], e, hd, res.get("furniture", 0), res.get("cover", 0)))
                good = [x for x in r if x[0]]; n = len(r)
                rows.append({"method": label, "test": test, "pictures": n, "located_within_10cm": len(good),
                             "median_cm": round(float(np.median([x[2] for x in good])), 1) if good else None, "worst_cm": round(max(x[2] for x in good), 1) if good else None,
                             "median_deg": round(float(np.median([x[3] for x in good])), 2) if good else None,
                             "median_agreeing": int(np.median([x[1] for x in r])), "on_furniture_pct": round(100 * float(np.mean([x[4] for x in r]))), "picture_covered_pct": round(100 * float(np.mean([x[5] for x in r]))),
                             "sec_per_picture": round((time.time() - t0) / n, 2)})
                print(json.dumps(rows[-1]), flush=True)
            for f in a.live:
                img = cv2.imread(f)
                if img is None: continue
                t0 = time.time(); res = locate(img, db, cam, feat, matcher, spread)
                if "T" in res: poses.setdefault(Path(f).name, {})[label] = (res["T"][0, 3], res["T"][1, 3], rt.heading_deg(res["T"]))
                print(json.dumps({"method": label, "test": "live " + Path(f).name, "ok": res["ok"], "agreeing": res["inliers"], "on_furniture_pct": round(100 * res.get("furniture", 0)), "picture_covered_pct": round(100 * res.get("cover", 0)),
                                  "pose": [round(float(v), 3) for v in poses.get(Path(f).name, {}).get(label, [])], "sec": round(time.time() - t0, 2)}), flush=True)
        print(f"# {name}: building the reference set took {tb:.0f} s", flush=True)
    if a.out: Path(a.out).write_text(json.dumps(rows, indent=1))


if __name__ == "__main__": main()
