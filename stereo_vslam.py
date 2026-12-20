#!/usr/bin/env python3
"""
stereo_vslam.py - stereo visual SLAM (odometry + mapping) for Almond's overhead
ZED X Mini, run OFFLINE from a recorded left/right pair on any machine.

Pipeline (libviso2 / ORB-stereo-PnP family, like the references):
  1. Rectify each left/right frame with the camera's factory calibration.
  2. Stereo match (SGBM) -> disparity -> metric depth (Z = fx*baseline/disp).
  3. Detect ORB features in the left image; give each a 3D point from its depth.
  4. Match features to the previous keyframe and estimate camera motion with
     solvePnPRansac (3D from the previous frame -> 2D in the current frame).
  5. Chain the motions into a world trajectory.
  6. At each keyframe, back-project the depth to a colored point cloud, move it
     into world coordinates, and fuse it into a global map (voxel-downsampled).

Outputs (into --out):
  trajectory_tum.txt   camera poses (TUM: t x y z qx qy qz qw), metres
  map.ply              fused colored point cloud of the surroundings
  trajectory_topdown.png   quick X-Z plot of the path
  run.json             parameters + counts

This is scale-correct because the baseline (49.68 mm) comes from calibration.
It is visual odometry + mapping; it has no loop closure, so over long runs the
path drifts. Good for mapping a room-sized area in one pass.

Usage:
  python3 stereo_vslam.py --left overhead_left.mp4 --right overhead_right.mp4 \
      --calib SN59302748.conf --out runs/area1 [--start 0 --count 1500 --step 1]
"""
from __future__ import annotations
import argparse, json, configparser
from pathlib import Path
import numpy as np, cv2


# ---------- calibration ----------
def load_zed_conf(path, res="SVGA", size=(960, 600)):
    """Parse a Stereolabs .conf and build OpenCV rectification for one resolution."""
    cp = configparser.ConfigParser()
    cp.read(path)
    W, H = size
    def K(sec):
        s = cp[sec]
        return np.array([[float(s["fx"]), 0, float(s["cx"])],
                         [0, float(s["fy"]), float(s["cy"])], [0, 0, 1]], np.float64)
    def D(sec):
        s = cp[sec]  # OpenCV order: k1,k2,p1,p2,k3,k4,k5,k6
        return np.array([[float(s["k1"]), float(s["k2"]), float(s["p1"]), float(s["p2"]),
                          float(s["k3"]), float(s["k4"]), float(s["k5"]), float(s["k6"])]], np.float64)
    KL, KR = K(f"LEFT_CAM_{res}"), K(f"RIGHT_CAM_{res}")
    DL, DR = D("LEFT_DISTO"), D("RIGHT_DISTO")
    st = cp["STEREO"]
    B = float(st["Baseline"]); TY = float(st.get("TY", 0)); TZ = float(st.get("TZ", 0))
    RX = float(st.get(f"RX_{res}", 0)); RY = float(st.get(f"CV_{res}", 0)); RZ = float(st.get(f"RZ_{res}", 0))
    R = cv2.Rodrigues(np.array([RX, RY, RZ], np.float64))[0]
    T = np.array([[-B], [TY], [TZ]], np.float64)
    R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(KL, DL, KR, DR, (W, H), R, T,
                                                flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
    mLx, mLy = cv2.initUndistortRectifyMap(KL, DL, R1, P1, (W, H), cv2.CV_16SC2)
    mRx, mRy = cv2.initUndistortRectifyMap(KR, DR, R2, P2, (W, H), cv2.CV_16SC2)
    return dict(mLx=mLx, mLy=mLy, mRx=mRx, mRy=mRy, Q=Q,
                fx=float(P1[0, 0]), fy=float(P1[1, 1]), cx=float(P1[0, 2]), cy=float(P1[1, 2]),
                baseline=B / 1000.0, size=(W, H))


# ---------- geometry helpers ----------
def make_sgbm(nd=96, bs=7):
    return cv2.StereoSGBM_create(
        minDisparity=0, numDisparities=nd, blockSize=bs,
        P1=8 * 3 * bs * bs, P2=32 * 3 * bs * bs, disp12MaxDiff=1,
        uniquenessRatio=12, speckleWindowSize=100, speckleRange=2,
        mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)

def depth_from_disp(disp, fx, baseline, dmin=1.0, zmax=12.0):
    z = np.full_like(disp, np.nan, np.float32)
    ok = disp > dmin
    z[ok] = fx * baseline / disp[ok]
    z[z > zmax] = np.nan
    return z

def px_to_cam(u, v, z, fx, fy, cx, cy):
    return np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], -1)

def rt_to_T(R, t):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t.ravel(); return T

def R_to_quat(R):
    q = np.empty(4); tr = np.trace(R)
    if tr > 0:
        s = np.sqrt(tr + 1) * 2; q = np.array([(R[2,1]-R[1,2])/s,(R[0,2]-R[2,0])/s,(R[1,0]-R[0,1])/s,0.25*s])
    else:
        i = np.argmax([R[0,0],R[1,1],R[2,2]]);
        if i==0: s=np.sqrt(1+R[0,0]-R[1,1]-R[2,2])*2; q=np.array([0.25*s,(R[0,1]+R[1,0])/s,(R[0,2]+R[2,0])/s,(R[2,1]-R[1,2])/s])
        elif i==1: s=np.sqrt(1-R[0,0]+R[1,1]-R[2,2])*2; q=np.array([(R[0,1]+R[1,0])/s,0.25*s,(R[1,2]+R[2,1])/s,(R[0,2]-R[2,0])/s])
        else: s=np.sqrt(1-R[0,0]-R[1,1]+R[2,2])*2; q=np.array([(R[0,2]+R[2,0])/s,(R[1,2]+R[2,1])/s,0.25*s,(R[1,0]-R[0,1])/s])
    return q / np.linalg.norm(q)


class VoxelCloud:
    """Accumulate colored points, keeping one per voxel to bound memory."""
    def __init__(self, voxel=0.03): self.v = voxel; self.d = {}
    def add(self, pts, cols):
        if len(pts) == 0: return
        keys = np.floor(pts / self.v).astype(np.int64)
        for k, p, c in zip(map(tuple, keys), pts, cols):
            if k not in self.d: self.d[k] = (p, c)
    def arrays(self):
        if not self.d: return np.zeros((0, 3)), np.zeros((0, 3))
        P = np.array([p for p, _ in self.d.values()]); C = np.array([c for _, c in self.d.values()])
        return P, C
    def save_ply(self, path):
        P, C = self.arrays()
        with open(path, "w") as f:
            f.write(f"ply\nformat ascii 1.0\nelement vertex {len(P)}\n")
            f.write("property float x\nproperty float y\nproperty float z\n")
            f.write("property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
            for (x, y, z), (b, g, r) in zip(P, C):
                f.write(f"{x:.4f} {y:.4f} {z:.4f} {int(r)} {int(g)} {int(b)}\n")
        return len(P)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--left", required=True); ap.add_argument("--right", required=True)
    ap.add_argument("--calib", required=True)
    ap.add_argument("--res", default="SVGA"); ap.add_argument("--out", default="runs/area")
    ap.add_argument("--start", type=int, default=0); ap.add_argument("--count", type=int, default=0)
    ap.add_argument("--step", type=int, default=1)
    ap.add_argument("--keyframe-every", type=int, default=3, help="fuse a cloud every N processed frames")
    ap.add_argument("--voxel", type=float, default=0.03)
    ap.add_argument("--max-depth", type=float, default=8.0)
    ap.add_argument("--min-inliers", type=int, default=25)
    args = ap.parse_args()

    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    rc = load_zed_conf(args.calib, args.res)
    W, H = rc["size"]; fx, fy, cx, cy = rc["fx"], rc["fy"], rc["cx"], rc["cy"]; B = rc["baseline"]
    print(f"[calib] fx={fx:.1f} baseline={B*1000:.1f}mm  {W}x{H}")
    sgbm = make_sgbm()
    orb = cv2.ORB_create(2500)
    bf = cv2.BFMatcher(cv2.NORM_HAMMING)
    cloud = VoxelCloud(args.voxel)

    capL, capR = cv2.VideoCapture(args.left), cv2.VideoCapture(args.right)
    for _ in range(args.start): capL.grab(); capR.grab()

    pose = np.eye(4)          # world <- current camera
    traj = []                 # (frame_idx, pose)
    prev = None               # dict: kp2d, des, p3d (in prev camera frame)
    n = 0; used = 0; kept = 0; idx = args.start
    uu, vv = np.meshgrid(np.arange(W), np.arange(H))

    while True:
        if args.count and n >= args.count: break
        okL, L = capL.read(); okR, R = capR.read()
        if not okL or not okR: break
        if (n % args.step) != 0:
            n += 1; idx += 1; continue
        Lr = cv2.remap(L, rc["mLx"], rc["mLy"], cv2.INTER_LINEAR)
        Rr = cv2.remap(R, rc["mRx"], rc["mRy"], cv2.INTER_LINEAR)
        gL = cv2.cvtColor(Lr, cv2.COLOR_BGR2GRAY); gR = cv2.cvtColor(Rr, cv2.COLOR_BGR2GRAY)
        disp = sgbm.compute(gL, gR).astype(np.float32) / 16.0
        Z = depth_from_disp(disp, fx, B, zmax=args.max_depth)

        kp, des = orb.detectAndCompute(gL, None)
        if des is None or len(kp) < 50:
            n += 1; idx += 1; continue
        pts2d = np.array([k.pt for k in kp])
        zi = Z[pts2d[:, 1].astype(int), pts2d[:, 0].astype(int)]
        valid = np.isfinite(zi)
        kp2d = pts2d[valid]; des = des[valid]; zi = zi[valid]
        p3d_cam = px_to_cam(kp2d[:, 0], kp2d[:, 1], zi, fx, fy, cx, cy)

        if prev is not None:
            m = bf.knnMatch(prev["des"], des, k=2)
            good = [a for a, b in m if len([a, b]) == 2 and a.distance < 0.75 * b.distance]
            if len(good) >= args.min_inliers:
                obj = np.float32([prev["p3d"][x.queryIdx] for x in good])
                img = np.float32([kp2d[x.trainIdx] for x in good])
                Kp = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])
                ok, rvec, tvec, inl = cv2.solvePnPRansac(
                    obj, img, Kp, None, iterationsCount=200,
                    reprojectionError=2.0, flags=cv2.SOLVEPNP_ITERATIVE)
                if ok and inl is not None and len(inl) >= args.min_inliers:
                    Rm = cv2.Rodrigues(rvec)[0]
                    T_curprev = rt_to_T(Rm, tvec)         # prev-cam <- cur-cam... (solvePnP gives cur<-prev)
                    pose = pose @ np.linalg.inv(T_curprev)  # world <- cur
                    used += 1
        traj.append((idx, pose.copy()))

        # fuse a downsampled cloud at keyframes
        if n % args.keyframe_every == 0:
            step = 3  # subsample pixels
            zc = Z[::step, ::step]; mask = np.isfinite(zc)
            if mask.sum() > 0:
                u = uu[::step, ::step][mask]; v = vv[::step, ::step][mask]; z = zc[mask]
                pc = px_to_cam(u, v, z, fx, fy, cx, cy)                 # camera frame
                pw = (pose[:3, :3] @ pc.T + pose[:3, 3:4]).T            # world frame
                col = Lr[::step, ::step][mask]
                cloud.add(pw, col); kept += 1

        prev = dict(des=des, p3d=p3d_cam, kp2d=kp2d)
        n += 1; idx += 1
        if n % 100 == 0:
            p = pose[:3, 3]; print(f"[{n}] pos=({p[0]:+.2f},{p[1]:+.2f},{p[2]:+.2f})m  vo_ok={used} kf={kept}")

    capL.release(); capR.release()

    # save trajectory
    with open(out / "trajectory_tum.txt", "w") as f:
        f.write("# t x y z qx qy qz qw (metres)\n")
        for i, Tw in traj:
            t = Tw[:3, 3]; q = R_to_quat(Tw[:3, :3])
            f.write(f"{i/30.0:.4f} {t[0]:.5f} {t[1]:.5f} {t[2]:.5f} {q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}\n")
    npts = cloud.save_ply(out / "map.ply")

    # top-down plot (X right, Z forward)
    try:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        P, C = cloud.arrays()
        fig, ax = plt.subplots(figsize=(8, 8))
        if len(P): ax.scatter(P[:, 0], P[:, 2], s=0.4, c=C[:, ::-1] / 255.0, marker=".")
        xs = [Tw[0, 3] for _, Tw in traj]; zs = [Tw[2, 3] for _, Tw in traj]
        ax.plot(xs, zs, "-", color="red", lw=1.5, label="camera path")
        ax.scatter([xs[0]], [zs[0]], c="lime", s=40, label="start")
        ax.set_aspect("equal"); ax.set_xlabel("X (m)"); ax.set_ylabel("Z (m)")
        ax.set_title("Top-down map + trajectory"); ax.legend()
        fig.savefig(out / "trajectory_topdown.png", dpi=130, bbox_inches="tight")
    except Exception as e:
        print("plot skipped:", e)

    path_len = sum(np.linalg.norm(traj[i][1][:3,3]-traj[i-1][1][:3,3]) for i in range(1,len(traj))) if len(traj)>1 else 0
    json.dump(dict(frames=n, processed=len(traj), vo_ok=used, keyframes=kept,
                   map_points=npts, path_length_m=round(float(path_len),2),
                   fx=fx, baseline_m=B, calib=str(args.calib)),
              open(out / "run.json", "w"), indent=2)
    print(f"[done] processed={len(traj)} vo_ok={used} keyframes={kept} map_points={npts} path={path_len:.2f}m -> {out}")


if __name__ == "__main__":
    main()
