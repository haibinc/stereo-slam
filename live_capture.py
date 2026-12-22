#!/usr/bin/env python3
"""
live_capture.py - handheld ZED X Mini capture on Almond, with a live 3D browser view.

Runs ON THE ROBOT. Does ZED SDK positional tracking + spatial mapping + SVO
recording. While it runs it writes into <out>/<name>/live/ :
  frame.jpg    the camera's current left image          (every --live-every frames)
  meta.json    tracking state, fps, position, path walked
  cloud.bin    the 3D map built so far                   (every --cloud-every seconds)
viewer.html (served from that folder) shows all three, so you watch the room
fill in as you scan. On Ctrl+C / --duration it saves map.ply, map.area, run.json.

  python3 live_capture.py --name livingroom2
  python3 live_capture.py --name test --svo-input recording.svo2   # replay a recording
"""
from __future__ import annotations
import argparse, json, os, signal, time
from pathlib import Path
import numpy as np
import pyzed.sl as sl

_stop = False
def _sig(s, f):
    global _stop
    if not _stop: print(f"\n[live] signal {s}: saving...", flush=True)
    _stop = True

def write_cloud(fpc, path: Path, max_points: int, walked=None, carve: float = 0.0) -> int:
    """Dump the fused cloud as N*3 float32 xyz + N*3 uint8 rgb (the viewer's format)."""
    v = np.asarray(fpc.vertices)
    if v is None or v.size == 0: return 0
    v = v.reshape(-1, 4)
    v = v[np.isfinite(v[:, :3]).all(axis=1)]
    if len(v) > max_points: v = v[:: int(np.ceil(len(v) / max_points))]
    if carve > 0 and walked is not None and len(walked) > 1 and len(v):
        w = np.asarray(walked, np.float32)[:: max(1, len(walked) // 400)]
        keep = np.ones(len(v), bool)
        # the floor is the most common height; keep it, so the driven area shows floor and not a hole
        hist, edges = np.histogram(v[:, 2], bins=np.arange(float(v[:, 2].min()), float(v[:, 2].max()) + 0.04, 0.02))
        floor_top = float(edges[hist.argmax()]) + 0.01 + 0.06
        for i in range(0, len(v), 50000):   # chunked nearest-path-point distance in the floor plane
            c = v[i:i + 50000]
            d2 = ((c[:, None, :2] - w[None, :, :2]) ** 2).sum(-1)
            j = d2.argmin(1)
            keep[i:i + 50000] = ~((d2[np.arange(len(c)), j] < carve * carve) & (c[:, 2] > floor_top) & (c[:, 2] < w[j, 2] + 0.1))
        v = v[keep]
    packed = np.ascontiguousarray(v[:, 3]).view(np.uint32)   # colour is 4 bytes packed in a float
    rgb = np.stack([packed & 255, (packed >> 8) & 255, (packed >> 16) & 255], axis=1).astype(np.uint8)
    tmp = path.with_suffix(".tmp")
    with open(tmp, "wb") as f:
        f.write(np.ascontiguousarray(v[:, :3], np.float32).tobytes()); f.write(rgb.tobytes())
    os.replace(tmp, path)
    return len(v)

OBS_RES = 0.05

def _odd_looking(img, low, blk):
    """Per pixel: how unlike the nearby floor it looks, in units of the floor's own variation (numpy only).
    img HxWx3 (B, G, R), low = pixels that depth puts at floor level. The floor's look is the median of each blk x blk block."""
    B, G, Rr = (img[..., i].astype(np.float32) for i in range(3))
    F = np.stack([(B + G + Rr) / 3, Rr - G, (Rr + G) / 2 - B], -1)                      # brightness, red-green, yellow-blue
    Fp = np.pad(F, ((1, 1), (1, 1), (0, 0)), mode="edge"); H, W = low.shape
    F = sum(Fp[i:i + H, j:j + W] for i in range(3) for j in range(3)) / 9               # 3x3 blur: hides wood grain and plank seams
    gh, gw = H // blk, W // blk
    Fb = F[:gh * blk, :gw * blk].reshape(gh, blk, gw, blk, 3).transpose(0, 2, 1, 3, 4).reshape(gh, gw, blk * blk, 3)
    Lb = low[:gh * blk, :gw * blk].reshape(gh, blk, gw, blk).transpose(0, 2, 1, 3).reshape(gh, gw, blk * blk)
    with np.errstate(all="ignore"):
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter("ignore"); med = np.nanmedian(np.where(Lb[..., None], Fb, np.nan), axis=2)
            med[Lb.sum(2) < blk * blk * 0.15] = np.nan; g = np.nanmedian(med.reshape(-1, 3), axis=0)
    if not np.isfinite(g).all(): return None
    med = np.where(np.isnan(med), g, med)
    pad = np.pad(med, ((1, 1), (1, 1), (0, 0)), mode="edge"); med = sum(pad[i:i + gh, j:j + gw] for i in range(3) for j in range(3)) / 9
    full = np.pad(np.repeat(np.repeat(med, blk, 0), blk, 1), ((0, H - gh * blk), (0, W - gw * blk), (0, 0)), mode="edge")
    dev = np.abs(F - full); mad = np.median(dev[low], axis=0) * 1.4826
    return np.max(dev / np.maximum(mad, [6, 2.5, 2.5]), -1)


def find_obstacles(P, R, state, args, img=None):
    """What stands on the floor round the camera, from one depth picture (and, for small things, the colour picture).
    P: HxWx3 points in the camera's axes (x forward, y left, z up), R: world-from-camera rotation, img: HxWx3+ picture of the
    same pixels or None. Works in a level frame centred on the camera: f = metres ahead along the robot's heading,
    l = metres to the left. Needs no map and no localization. Two cues:
      height: points more than --obstacle-height above the floor plane fitted to this picture;
      look:   points at floor level that do not look like the floor round them (cables, thin legs, flat or small things).
    Returns {"ok", "res", "cells": [[i, j], ...] (cell centre = (i + 0.5) * res ahead, (j + 0.5) * res left),
             "small": the cells found by look only, "floor": camera height}."""
    ok = np.isfinite(P).all(-1)
    if ok.sum() < 2000: return {"ok": False, "why": "no depth"}
    W = np.where(ok[..., None], P, 0.0).astype(np.float64) @ R.T                         # level axes, still centred on the camera
    h = R[:2, 0] + R[:2, 2]; h = h / (np.linalg.norm(h) or 1.0)
    f = W[..., 0] * h[0] + W[..., 1] * h[1]; l = -W[..., 0] * h[1] + W[..., 1] * h[0]; z = W[..., 2]
    # the floor: the strongest 2 cm layer below the camera, then a plane fitted to it (the camera's idea of "level" is ~1 deg off)
    hist, edges = np.histogram(z[ok], bins=90, range=(-2.2, -0.4)); k = int(hist.argmax())
    if hist[k] < 0.03 * ok.sum():
        if "plane" not in state: return {"ok": False, "why": "floor not found"}
        c = state["plane"]
    else:
        z0 = edges[k] + 0.01; m = ok & (np.abs(z - z0) < 0.06); c = None
        for _ in range(3):
            if m.sum() < 500: break
            sub = np.flatnonzero(m)[:: max(1, int(m.sum()) // 20000)]
            c, *_ = np.linalg.lstsq(np.c_[f.flat[sub], l.flat[sub], np.ones(len(sub))], z.flat[sub], rcond=None)
            m = ok & (np.abs(z - (c[0] * f + c[1] * l + c[2])) < 0.025)
        if c is None or abs(c[0]) > 0.1 or abs(c[1]) > 0.1: c = state.get("plane")
        if c is None: return {"ok": False, "why": "floor not found"}
        state["plane"] = c if "plane" not in state else 0.7 * np.asarray(state["plane"]) + 0.3 * np.asarray(c)
        c = state["plane"]
    up = z - (c[0] * f + c[1] * l + c[2])
    # the robot's own body: the base under the camera, and the arms beside it
    # (the arms overhang the base's sides, but high up: low things beside the base are still seen)
    body = ((f < args.body_front) & (np.abs(l) < args.body_half)) | ((f < args.body_front) & (np.abs(l) < args.body_half + 0.14) & (up > 0.25))
    area = ok & (f > -0.6) & (f < 2.5) & (np.abs(l) < 1.5) & ~body
    def cells_of(mask, least):
        ij = np.floor(np.stack([f[mask], l[mask]], 1) / OBS_RES).astype(int)
        if len(ij) == 0: return set()
        cc, n = np.unique(ij, axis=0, return_counts=True); return {(int(a), int(b)) for (a, b), k_ in zip(cc, n) if k_ >= least}
    scale = (P.shape[1] / 480.0) ** 2                                                    # pixels per cell grow with the picture's size
    tall = cells_of(area & (up > args.obstacle_height) & (up < 1.7), max(4, int(6 * scale)))   # a few stray depth pixels are not an obstacle
    # overhangs: cells where nothing is lower than --overhang-height (a table top sticking out past its legs). They stay in
    # "cells"; "over" lists them so a low base can choose to pass under. The 10th-percentile height is used, not the lowest
    # point, because depth smears a few points down from an edge.
    over = set(); oh = getattr(args, "overhang_height", 0) or 0
    if oh > 0 and tall:
        mk = area & (up > args.obstacle_height) & (up < 1.7); ij = np.floor(np.stack([f[mk], l[mk]], 1) / OBS_RES).astype(np.int64); u = up[mk]
        key = ij[:, 0] * 100000 + ij[:, 1]; order = np.lexsort((u, key)); key = key[order]; u = u[order]
        starts = np.flatnonzero(np.r_[True, key[1:] != key[:-1]]); counts = np.diff(np.r_[starts, len(key)]); lowq = u[starts + (counts * 0.1).astype(int)]
        ij = ij[order][starts]; over = {(int(a), int(b)) for (a, b), q in zip(ij, lowq) if q > oh} & tall
    small = set()
    if img is not None and not args.no_look:
        low = area & (up <= args.obstacle_height) & (up > -0.04) & (f > 0.05)
        if low.sum() > 2000:
            score = _odd_looking(img[..., :3], low, max(8, P.shape[1] // 24))
            if score is not None: small = cells_of(low & (score > args.look_threshold), max(6, int(6 * scale))) - tall
    return {"ok": True, "res": OBS_RES, "cells": sorted(tall | small), "small": sorted(small), "over": sorted(over), "floor": round(float(-c[2]), 3)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-dir", default=str(Path.home()/"almond_slam_runs"))
    ap.add_argument("--name", default="scan")
    ap.add_argument("--serial", type=int, default=0, help="ZED serial number to open (default: the first camera found)")
    ap.add_argument("--duration", type=float, default=1200)
    ap.add_argument("--svo-input", help="replay a recording instead of the live camera")
    ap.add_argument("--resolution", default="HD1200")
    ap.add_argument("--map-resolution", type=float, default=0.03)
    ap.add_argument("--max-depth", type=float, default=4.0, help="ignore depth past this (far depth is noisy)")
    ap.add_argument("--min-depth", type=float, default=0.3, help="ignore depth nearer than this; ~1.2 hides the robot's own arms and base when the camera is on its mount")
    ap.add_argument("--carve", type=float, default=0.0, help="drop map points within this many metres (sideways) of the camera's path: the robot stood there, so nothing else can")
    ap.add_argument("--max-turn", type=float, default=50.0, help="deg/s; faster turning pauses mapping (blurred frames smear the map). 0 = never pause")
    ap.add_argument("--max-speed", type=float, default=0.8, help="m/s; faster movement pauses mapping. 0 = never pause")
    ap.add_argument("--keyframes", type=int, default=0, help="save a camera picture with its position every N frames into <run>/keyframes/ (for labeling)")
    ap.add_argument("--svo-start", type=int, default=0, help="with --svo-input: start at this frame")
    ap.add_argument("--confidence", type=int, default=50, help="depth confidence 1-100; lower = stricter")
    ap.add_argument("--no-svo", action="store_true")
    ap.add_argument("--area-in", help="saved map.area to relocalize into")
    ap.add_argument("--extends", default="", help="name of the scan whose map.area was given with --area-in; this scan then continues that map (same coordinates), so the two can be merged")
    ap.add_argument("--localize", action="store_true", help="localization only: no new map, no recording; needs --area-in")
    ap.add_argument("--depth", default="neural-light", choices=["neural-light","neural"], help="neural = sharper but slower (use when replaying)")
    ap.add_argument("--live-every", type=int, default=10, help="write frame.jpg/meta.json every N frames")
    ap.add_argument("--cloud-every", type=float, default=3.0, help="seconds between live 3D map updates")
    ap.add_argument("--max-live-points", type=int, default=400000)
    ap.add_argument("--obstacles", action="store_true", help="report what stands on the floor around the camera, from the live depth picture, in meta.json")
    ap.add_argument("--body-front", type=float, default=0.15, help="obstacles: ignore depth nearer than this many metres ahead of the camera, within --body-half of its centre line: the robot's own body")
    ap.add_argument("--body-half", type=float, default=0.36)
    ap.add_argument("--obstacle-res", type=int, default=640, help="obstacles: width of the depth picture used (height follows the camera's shape)")
    ap.add_argument("--obstacle-dump", action="store_true", help="obstacles: also save the raw depth points to live/obs_dump.npz every 2 s, for tuning")
    ap.add_argument("--overhang-height", type=float, default=0.40, help="obstacles: a cell with nothing lower than this many metres is reported as an overhang (\"over\"), which a low base may pass under; 0 = off")
    ap.add_argument("--obstacle-height", type=float, default=0.03, help="obstacles: metres above the floor before depth alone counts something (depth is ~2 cm uneven on a flat floor)")
    ap.add_argument("--look-threshold", type=float, default=5.0, help="obstacles: how unlike the floor a floor-level patch must look to count; lower = more sensitive, more false stops")
    ap.add_argument("--no-look", action="store_true", help="obstacles: use depth only")
    args = ap.parse_args()

    run = Path(args.out_dir)/args.name; live = run/"live"
    live.mkdir(parents=True, exist_ok=True)
    (live/"meta.json").write_text('{"state":"starting","version":0}')

    init = sl.InitParameters()
    if args.svo_input:
        init.set_from_svo_file(args.svo_input); init.svo_real_time_mode = False
    else:
        if args.serial:
            try: init.set_from_serial_number(args.serial, sl.BUS_TYPE.GMSL)
            except Exception: init.set_from_serial_number(args.serial)
        init.camera_resolution = getattr(sl.RESOLUTION, args.resolution)
        init.camera_fps = 30
    init.depth_mode = sl.DEPTH_MODE.NEURAL if args.depth == "neural" else sl.DEPTH_MODE.NEURAL_LIGHT
    init.coordinate_units = sl.UNIT.METER
    init.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD
    init.depth_maximum_distance = args.max_depth
    init.depth_minimum_distance = args.min_depth
    zed = sl.Camera()
    if zed.open(init) != sl.ERROR_CODE.SUCCESS:
        (live/"meta.json").write_text('{"state":"camera_open_failed","version":0}'); raise SystemExit("[live] camera open failed")

    tp = sl.PositionalTrackingParameters(); tp.enable_area_memory = True
    if args.area_in:
        if not Path(args.area_in).exists(): raise SystemExit(f"[live] no area file: {args.area_in}")
        tp.area_file_path = args.area_in
    if args.localize and hasattr(tp, "enable_localization_only"): tp.enable_localization_only = True   # use the saved map, do not extend it
    zed.enable_positional_tracking(tp)
    mapping = not args.localize
    if mapping:
        mp = sl.SpatialMappingParameters()
        mp.map_type = sl.SPATIAL_MAP_TYPE.FUSED_POINT_CLOUD
        mp.resolution_meter = args.map_resolution; mp.range_meter = max(1.0, args.max_depth - 0.5)
        zed.enable_spatial_mapping(mp)
    recording = False
    if mapping and not args.no_svo and not args.svo_input:
        rec = sl.RecordingParameters(str(run/"recording.svo2"), sl.SVO_COMPRESSION_MODE.H265)
        recording = zed.enable_recording(rec) == sl.ERROR_CODE.SUCCESS

    if args.svo_input and args.svo_start: zed.set_svo_position(args.svo_start)
    signal.signal(signal.SIGINT, _sig); signal.signal(signal.SIGTERM, _sig)
    rt = sl.RuntimeParameters(); rt.confidence_threshold = args.confidence
    # lens data of the (rectified) left image, so the viewer can draw 3D labels on the camera picture
    try:
        cc = zed.get_camera_information().camera_configuration
        lc = cc.calibration_parameters.left_cam
        cam_info = [round(float(lc.fx), 2), round(float(lc.fy), 2), round(float(lc.cx), 2), round(float(lc.cy), 2),
                    int(cc.resolution.width), int(cc.resolution.height)]
    except Exception:
        cam_info = None
    pose = sl.Pose(); img = sl.Mat(); live_fpc = sl.FusedPointCloud(); xyz = sl.Mat(); oimg = sl.Mat(); obs_state = {}
    frames = tracked = 0; started = time.monotonic(); last_state = None; last_memory = None
    path: list[list[float]] = []; version = 0; live_n = 0
    # fast-motion guard: speed and turn rate from consecutive poses; mapping pauses while either is too high
    prev_t = prev_q = prev_ts = None; turn = speed = 0.0; paused = False; calm_since = 0.0
    skipped = 0; loop_closures = 0
    # when continuing an earlier map, nothing is mapped until the camera has recognised that map
    extending = bool(args.area_in) and mapping; relocalized = not bool(args.area_in)   # with a saved map loaded, positions mean nothing until it is recognised
    if extending: zed.pause_spatial_mapping(True); print("[live] continuing an earlier map: look at an area it already covers until it is recognised", flush=True)
    last_cloud = time.monotonic(); pending = False; cloud_gap = args.cloud_every
    kf_dir = run/"keyframes"; kf_list = []
    if args.keyframes: kf_dir.mkdir(exist_ok=True)
    print("[live] capturing - open the browser view; Ctrl+C to stop & save", flush=True)
    while not _stop:
        if args.duration and time.monotonic()-started >= args.duration: break
        err = zed.grab(rt)
        if err == sl.ERROR_CODE.END_OF_SVOFILE_REACHED: print("[live] end of recording", flush=True); break
        if err != sl.ERROR_CODE.SUCCESS: continue
        frames += 1
        st = zed.get_position(pose, sl.REFERENCE_FRAME.WORLD)
        state = str(st).split(".")[-1]
        if state != last_state: print(f"[live] tracking: {state}", flush=True); last_state = state
        if st == sl.POSITIONAL_TRACKING_STATE.OK: tracked += 1
        try: memory = str(zed.get_positional_tracking_status().spatial_memory_status).split(".")[-1]
        except Exception: memory = ""
        if memory != last_memory:
            if memory == "LOOP_CLOSED": loop_closures += 1
            if not relocalized and memory in ("KNOWN_MAP", "LOOP_CLOSED"):
                relocalized = True; path.clear(); print("[live] saved map recognised - position is now in that map" + (" - mapping starts now" if mapping else ""), flush=True)
            print(f"[live] map memory: {memory}", flush=True); last_memory = memory
        # --- fast-motion guard ---
        ts = pose.timestamp.get_nanoseconds() / 1e9
        tr = np.array(pose.get_translation(sl.Translation()).get(), float); q = np.array(pose.get_orientation(sl.Orientation()).get(), float)
        if prev_ts is not None and 0.001 < ts - prev_ts < 0.5:
            dt = ts - prev_ts
            ang = 2.0 * np.degrees(np.arccos(min(1.0, abs(float(np.dot(q, prev_q))))))
            turn = 0.7 * turn + 0.3 * ang / dt; speed = 0.7 * speed + 0.3 * float(np.linalg.norm(tr - prev_t)) / dt
        prev_t, prev_q, prev_ts = tr, q, ts
        waiting = not relocalized
        too_fast = waiting or (args.max_turn > 0 and turn > args.max_turn) or (args.max_speed > 0 and speed > args.max_speed) or st != sl.POSITIONAL_TRACKING_STATE.OK
        if mapping:
            now_ = time.monotonic()
            if too_fast:
                calm_since = now_
                if not paused:
                    zed.pause_spatial_mapping(True); paused = True
                    if not waiting: print(f"[live] too fast ({turn:.0f} deg/s, {speed:.2f} m/s) - mapping paused", flush=True)
            elif paused and now_ - calm_since > 0.4:
                zed.pause_spatial_mapping(False); paused = False; print("[live] steady again - mapping resumed", flush=True)
            if paused: skipped += 1

        # live 3D map: ask for the map, pick it up when the SDK has it ready
        now = time.monotonic()
        if mapping and not pending and now - last_cloud >= cloud_gap:
            zed.request_spatial_map_async(); pending = True; last_cloud = now
        if pending and zed.get_spatial_map_request_status_async() == sl.ERROR_CODE.SUCCESS:
            t_exp = time.monotonic()
            zed.retrieve_spatial_map_async(live_fpc); pending = False
            try:
                n = write_cloud(live_fpc, live/"cloud.bin", args.max_live_points, path, args.carve)
                if n: live_n = n; version += 1
                # a big map takes a while to export; never let exports eat more than ~10% of the time
                cloud_gap = max(args.cloud_every, 10.0 * (time.monotonic() - t_exp)); last_cloud = time.monotonic()
            except Exception as e:
                print(f"[live] cloud export skipped: {e}", flush=True)

        if args.keyframes and relocalized and st == sl.POSITIONAL_TRACKING_STATE.OK and frames % args.keyframes == 0:
            zed.retrieve_image(img, sl.VIEW.LEFT); name = f"kf_{frames:06d}.jpg"; img.write(str(kf_dir/name))
            kf_list.append({"file": name, "frame": frames, "T": [round(float(x), 5) for x in np.asarray(pose.pose_data(sl.Transform()).m).reshape(-1)]})
        if frames % args.live_every == 0:
            t = [round(float(x), 3) for x in pose.get_translation(sl.Translation()).get()]
            if relocalized and st == sl.POSITIONAL_TRACKING_STATE.OK and (not path or np.linalg.norm(np.subtract(t, path[-1])) > 0.03):
                path.append(t)
            if not args.svo_input or frames % (args.live_every*3) == 0:
                zed.retrieve_image(img, sl.VIEW.LEFT)
                tmp = live/"frame.tmp.jpg"; img.write(str(tmp))
                try: os.replace(tmp, live/"frame.jpg")
                except Exception: pass
            obs = None
            if args.obstacles:
                try:
                    osz = sl.Resolution(args.obstacle_res, args.obstacle_res * 5 // 8)
                    zed.retrieve_measure(xyz, sl.MEASURE.XYZ, sl.MEM.CPU, osz); zed.retrieve_image(oimg, sl.VIEW.LEFT, sl.MEM.CPU, osz)
                    pts = xyz.get_data()[:, :, :3]; pic = oimg.get_data(); Rw = np.asarray(pose.pose_data(sl.Transform()).m)[:3, :3]
                    if args.obstacle_dump and time.monotonic() - obs_state.get("dumped", 0) > 2:
                        obs_state["dumped"] = time.monotonic(); np.savez(str(live/"obs_dump.tmp.npz"), P=pts.astype(np.float32), R=Rw, img=pic[:, :, :3]); os.replace(live/"obs_dump.tmp.npz", live/"obs_dump.npz")
                    t_obs = time.monotonic(); obs = find_obstacles(pts, Rw, obs_state, args, pic); obs["ms"] = round((time.monotonic() - t_obs) * 1000)
                except Exception as e:
                    obs = {"ok": False, "why": str(e)[:80]}
            shown = path if len(path) <= 500 else path[:: len(path)//500 + 1]
            tmpm = live/"meta.tmp"
            tmpm.write_text(json.dumps({
                "state": state, "version": version, "n": live_n,
                "mapping": ("paused: too fast" if paused else str(zed.get_spatial_mapping_state()).split(".")[-1]) if mapping else "off", "memory": memory,
                "turn": round(turn), "speed": round(speed, 2), "too_fast": bool(paused and relocalized), "waiting_for_map": bool(not relocalized), "skipped": skipped, "loop_closures": loop_closures,
                "fps": round(zed.get_current_fps(), 1), "frames": frames, "tracked": tracked,
                "elapsed": round(time.monotonic()-started, 1), "pos": t, "path": shown,
                "cam": cam_info,   # fx fy cx cy width height
                "obs": obs,        # live obstacles round the camera (see find_obstacles), or null when off
                "T": [round(float(x), 5) for x in np.asarray(pose.pose_data(sl.Transform()).m).reshape(-1)]}))  # world<-camera, row-major 4x4
            os.replace(tmpm, live/"meta.json")

    ok = None; n = live_n
    if mapping:
        print("[live] extracting final map...", flush=True)
        fpc = sl.FusedPointCloud(); zed.extract_whole_spatial_map(fpc)
        ok = fpc.save(str(run/"map.ply"), sl.MESH_FILE_FORMAT.PLY)
        try:
            n = write_cloud(fpc, live/"cloud.bin", 2_000_000, path, args.carve); version += 1
        except Exception: n = live_n
        if not args.svo_input:
            zed.save_area_map(str(run/"map.area"))
            if hasattr(zed, "get_area_export_state"):
                dl = time.monotonic()+30
                while zed.get_area_export_state()==sl.AREA_EXPORTING_STATE.RUNNING and time.monotonic()<dl: time.sleep(0.1)
    if args.keyframes: (kf_dir/"keyframes.json").write_text(json.dumps({"cam": cam_info, "keyframes": kf_list}))
    if recording: zed.disable_recording()
    if mapping: zed.disable_spatial_mapping()
    zed.disable_positional_tracking(); zed.close()
    (run/"run.json").write_text(json.dumps({
        "finished": time.strftime("%Y-%m-%dT%H:%M:%S"), "frames": frames, "tracked": tracked,
        "seconds": round(time.monotonic()-started,1), "sdk": str(sl.Camera.get_sdk_version()),
        "points": n, "extends": args.extends, "relocalized": bool(relocalized), "skipped_fast_frames": skipped, "loop_closures": loop_closures, "map_saved": ok is not False, "svo": recording, "args": vars(args)}, indent=2))
    shown = path if len(path) <= 500 else path[:: len(path)//500 + 1]
    (live/"meta.json").write_text(json.dumps({"state": "stopped", "version": version if mapping else -1, "n": n,
        "frames": frames, "tracked": tracked, "path": shown, "note": "final map"}))
    print(f"[live] done: {frames} frames, {tracked} tracked, {n} points -> {run}", flush=True)

if __name__ == "__main__":
    main()
