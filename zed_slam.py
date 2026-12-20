#!/usr/bin/env python3
"""
zed_slam.py - visual SLAM on Almond's overhead ZED X Mini.

Runs ON THE ROBOT (ZED Box Orin NX, GTW-ONX1-E1GVT3VH), not on the Mac: the
cameras are GMSL2 and the ZED SDK needs the Orin's NVIDIA GPU.

What it does
  * Opens a ZED stereo camera (the first one found, or the one given with --serial).
  * Runs ZED positional tracking (visual-inertial odometry + loop closure via
    area memory) and spatial mapping.
  * On Ctrl+C / --duration / end of SVO, saves into one run folder:
      map.ply         fused point cloud (or mesh with --mesh)
      map.area        area memory, to relocalize in the same map next time
      poses_tum.txt   camera trajectory, TUM format (t x y z qx qy qz qw)
      run.json        settings, SDK version, frame / tracking counts
      recording.svo2  optional raw stereo recording (--record-svo)

The two wrist ZED XOne GS cameras are mono and move with the arms, so they are
not used for SLAM.

The camera can only be opened while no Axol operation (Teleoperation, Collect
data, Jog, ...) is holding it. The script checks the local control panel first
and refuses to start if an operation is running, unless you pass --force.

Examples (on the robot)
  python3 zed_slam.py                         # map until Ctrl+C
  python3 zed_slam.py --duration 120 --record-svo
  python3 zed_slam.py --area-in ~/almond_slam_runs/<run>/map.area   # relocalize
  python3 zed_slam.py --svo-input ~/almond_slam_runs/<run>/recording.svo2  # replay
"""

from __future__ import annotations

import argparse
import json
import signal
import ssl
import sys
import time
import urllib.request
from datetime import datetime
from pathlib import Path

try:
    import pyzed.sl as sl
except ImportError:
    sys.exit(
        "pyzed (ZED SDK Python API) is not installed for this Python.\n"
        "On the robot, install it with:  python3 /usr/local/zed/get_python_api.py"
    )

OVERHEAD_SERIAL = 0   # 0 = the first camera the SDK finds; pass --serial to choose one
AXOL_STATUS_URL = "https://127.0.0.1:8001/api/op/status"

DEPTH_MODES = {
    # CLI name -> SDK enum names to try, newest first
    "neural-light": ("NEURAL_LIGHT", "NEURAL", "PERFORMANCE"),
    "neural": ("NEURAL",),
    "neural-plus": ("NEURAL_PLUS",),
    "performance": ("PERFORMANCE",),
}

_stop = False


def _request_stop(signum, _frame):
    global _stop
    if not _stop:
        print(f"\n[slam] signal {signum}: stopping and saving...", flush=True)
    _stop = True


def pick(enum, *names):
    """Return the first enum member that exists (SDK versions rename things)."""
    for name in names:
        if hasattr(enum, name):
            return getattr(enum, name)
    raise SystemExit(f"This ZED SDK has none of {names} in {enum.__name__}.")


def check_axol_idle(url: str) -> tuple[bool | None, str]:
    """True if no Axol operation is running, False if one is, None if unknown."""
    ctx = ssl.create_default_context()
    ctx.check_hostname = False
    ctx.verify_mode = ssl.CERT_NONE  # axol serve uses a self-signed cert
    try:
        with urllib.request.urlopen(url, timeout=3, context=ctx) as resp:
            status = json.load(resp)
    except Exception as exc:  # control panel down, different port, ...
        return None, f"could not read {url}: {exc}"
    busy = bool(status.get("running")) or status.get("session") is not None
    return (not busy), json.dumps(status)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = p.add_argument_group("input")
    src.add_argument("--serial", type=int, default=OVERHEAD_SERIAL, help="camera serial (default: the first camera found)")
    src.add_argument("--svo-input", type=Path, help="replay a recorded .svo/.svo2 instead of the live camera")
    src.add_argument("--resolution", default="HD1200", choices=["HD1200", "HD1080", "SVGA"])
    src.add_argument("--fps", type=int, default=30)

    slam = p.add_argument_group("SLAM")
    slam.add_argument("--depth-mode", default="neural-light", choices=sorted(DEPTH_MODES))
    slam.add_argument("--max-depth", type=float, default=8.0, help="ignore depth beyond this many metres")
    slam.add_argument("--tracking-mode", choices=["GEN_1", "GEN_2", "GEN_3"], help="positional tracking generation (default: SDK default)")
    slam.add_argument("--area-in", type=Path, help="existing .area file to relocalize against")
    slam.add_argument("--floor-origin", action="store_true", help="put the world origin on the detected floor plane")
    slam.add_argument("--no-mapping", action="store_true", help="tracking/poses only, no map")
    slam.add_argument("--mesh", action="store_true", help="build a mesh instead of a fused point cloud")
    slam.add_argument("--map-resolution", type=float, default=0.05, help="map voxel size in metres (0.01-0.2)")
    slam.add_argument("--map-range", type=float, default=5.0, help="max depth used for mapping, metres")

    out = p.add_argument_group("output")
    out.add_argument("--out-dir", type=Path, default=Path.home() / "almond_slam_runs")
    out.add_argument("--name", help="run folder name (default: timestamp)")
    out.add_argument("--record-svo", action="store_true", help="also record raw stereo to recording.svo2 (large!)")
    out.add_argument("--duration", type=float, help="stop after this many seconds")

    p.add_argument("--force", action="store_true", help="skip the 'no Axol operation running' check")
    p.add_argument("--axol-status-url", default=AXOL_STATUS_URL)
    return p.parse_args()


def open_camera(args) -> sl.Camera:
    init = sl.InitParameters()
    if args.svo_input:
        init.set_from_svo_file(str(args.svo_input))
        init.svo_real_time_mode = False
    else:
        if args.serial:
            try:
                init.set_from_serial_number(args.serial, sl.BUS_TYPE.GMSL)
            except (AttributeError, TypeError):  # older SDKs: no bus argument
                init.set_from_serial_number(args.serial)
        init.camera_resolution = pick(sl.RESOLUTION, args.resolution)
        init.camera_fps = args.fps
    init.depth_mode = pick(sl.DEPTH_MODE, *DEPTH_MODES[args.depth_mode])
    init.coordinate_units = sl.UNIT.METER
    init.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD  # ROS convention
    init.depth_maximum_distance = args.max_depth
    init.sdk_verbose = 1

    zed = sl.Camera()
    err = zed.open(init)
    if err != sl.ERROR_CODE.SUCCESS:
        hint = ""
        if not args.svo_input:
            hint = (
                "\n  - Is an Axol operation (Teleoperation / Collect data / Jog) holding the cameras?"
                "\n  - After reseating a GMSL cable, restart the camera service:"
                "\n      curl -k -X POST https://127.0.0.1:8001/api/cameras/restart-daemon"
                f"\n  - Is serial {args.serial} correct?  List cameras:  ZED_Explorer --all"
            )
        sys.exit(f"[slam] could not open camera: {err}{hint}")
    return zed


def enable_tracking(zed, args) -> None:
    tp = sl.PositionalTrackingParameters()
    tp.enable_area_memory = True
    if args.area_in:
        if not args.area_in.exists():
            sys.exit(f"[slam] --area-in not found: {args.area_in}")
        tp.area_file_path = str(args.area_in)
    tp.set_floor_as_origin = args.floor_origin
    if args.tracking_mode:
        tp.mode = pick(sl.POSITIONAL_TRACKING_MODE, args.tracking_mode)
    err = zed.enable_positional_tracking(tp)
    if err != sl.ERROR_CODE.SUCCESS:
        zed.close()
        sys.exit(f"[slam] could not enable positional tracking: {err}")


def enable_mapping(zed, args) -> None:
    mp = sl.SpatialMappingParameters()
    mp.map_type = sl.SPATIAL_MAP_TYPE.MESH if args.mesh else sl.SPATIAL_MAP_TYPE.FUSED_POINT_CLOUD
    mp.resolution_meter = args.map_resolution
    mp.range_meter = args.map_range
    mp.save_texture = False
    err = zed.enable_spatial_mapping(mp)
    if err != sl.ERROR_CODE.SUCCESS:
        zed.disable_positional_tracking()
        zed.close()
        sys.exit(f"[slam] could not enable spatial mapping: {err}")


def save_map(zed, args, run_dir: Path) -> str | None:
    path = run_dir / "map.ply"
    print("[slam] extracting map (can take a while for big maps)...", flush=True)
    if args.mesh:
        spatial_map = sl.Mesh()
        zed.extract_whole_spatial_map(spatial_map)
        spatial_map.filter(sl.MeshFilterParameters())
    else:
        spatial_map = sl.FusedPointCloud()
        zed.extract_whole_spatial_map(spatial_map)
    ok = spatial_map.save(str(path), sl.MESH_FILE_FORMAT.PLY)
    if ok is False:
        print(f"[slam] WARNING: failed to write {path}", flush=True)
        return None
    print(f"[slam] map saved: {path}", flush=True)
    return path.name


def save_area(zed, run_dir: Path) -> str | None:
    path = run_dir / "map.area"
    saver = getattr(zed, "save_area_map", None) or getattr(zed, "save_spatial_memory_area", None)
    if saver is None:
        print("[slam] this SDK cannot export area memory; skipping map.area", flush=True)
        return None
    saver(str(path))
    if hasattr(zed, "get_area_export_state"):
        deadline = time.monotonic() + 60
        while zed.get_area_export_state() == sl.AREA_EXPORTING_STATE.RUNNING and time.monotonic() < deadline:
            time.sleep(0.1)
        state = zed.get_area_export_state()
        if state != sl.AREA_EXPORTING_STATE.SUCCESS:
            print(f"[slam] WARNING: area export ended with {state}", flush=True)
            return None
    print(f"[slam] area memory saved: {path}", flush=True)
    return path.name


def main() -> int:
    args = parse_args()

    if not args.svo_input and not args.force:
        idle, detail = check_axol_idle(args.axol_status_url)
        if idle is False:
            sys.exit(
                "[slam] an Axol operation is running and holds the cameras:\n  " + detail +
                "\nStop it in the control panel (Operations -> Stop, and close any Jog page), or pass --force."
            )
        if idle is None:
            print(f"[slam] note: {detail} - continuing without the Axol check", flush=True)

    run_dir = args.out_dir.expanduser() / (args.name or datetime.now().strftime("%Y%m%d_%H%M%S"))
    run_dir.mkdir(parents=True, exist_ok=False)
    print(f"[slam] run folder: {run_dir}", flush=True)

    signal.signal(signal.SIGINT, _request_stop)
    signal.signal(signal.SIGTERM, _request_stop)

    zed = open_camera(args)
    info = zed.get_camera_information()
    print(f"[slam] opened {info.camera_model} serial {info.serial_number}", flush=True)

    enable_tracking(zed, args)
    if not args.no_mapping:
        enable_mapping(zed, args)

    recording = False
    if args.record_svo and not args.svo_input:
        rec = sl.RecordingParameters(str(run_dir / "recording.svo2"), sl.SVO_COMPRESSION_MODE.H265)
        err = zed.enable_recording(rec)
        if err == sl.ERROR_CODE.SUCCESS:
            recording = True
        else:
            print(f"[slam] WARNING: SVO recording not started: {err}", flush=True)

    runtime = sl.RuntimeParameters()
    pose = sl.Pose()
    frames = tracked = grab_failures = 0
    last_state = None
    started = time.monotonic()
    last_print = 0.0
    outputs: dict[str, str | None] = {}

    poses_file = open(run_dir / "poses_tum.txt", "w")
    poses_file.write("# timestamp tx ty tz qx qy qz qw  (metres, RIGHT_HANDED_Z_UP_X_FWD, world frame)\n")
    try:
        print("[slam] running - move the robot slowly; Ctrl+C to stop and save", flush=True)
        while not _stop:
            if args.duration and time.monotonic() - started >= args.duration:
                print("[slam] duration reached", flush=True)
                break

            err = zed.grab(runtime)
            if err == sl.ERROR_CODE.END_OF_SVOFILE_REACHED:
                print("[slam] end of SVO reached", flush=True)
                break
            if err != sl.ERROR_CODE.SUCCESS:
                grab_failures += 1
                if grab_failures >= 100:
                    print(f"[slam] too many grab failures (last: {err}); stopping", flush=True)
                    break
                continue
            grab_failures = 0
            frames += 1

            state = zed.get_position(pose, sl.REFERENCE_FRAME.WORLD)
            if state != last_state:
                print(f"[slam] tracking state: {state}", flush=True)
                last_state = state
            if state == sl.POSITIONAL_TRACKING_STATE.OK:
                tracked += 1
                tx, ty, tz = pose.get_translation(sl.Translation()).get()
                qx, qy, qz, qw = pose.get_orientation(sl.Orientation()).get()
                ts = pose.timestamp.get_nanoseconds() / 1e9
                poses_file.write(f"{ts:.6f} {tx:.5f} {ty:.5f} {tz:.5f} {qx:.6f} {qy:.6f} {qz:.6f} {qw:.6f}\n")

            now = time.monotonic()
            if now - last_print >= 1.0:
                last_print = now
                pos = pose.get_translation(sl.Translation()).get()
                mapping = "" if args.no_mapping else f" mapping={zed.get_spatial_mapping_state()}"
                print(
                    f"[slam] t={now - started:6.1f}s frames={frames} tracked={tracked} "
                    f"fps={zed.get_current_fps():4.1f} pos=({pos[0]:+.2f},{pos[1]:+.2f},{pos[2]:+.2f}){mapping}",
                    flush=True,
                )
    finally:
        poses_file.close()
        # Save before disabling: area memory and the map live in the tracking/mapping modules.
        if not args.no_mapping and frames:
            outputs["map"] = save_map(zed, args, run_dir)
        if frames:
            outputs["area"] = save_area(zed, run_dir)
        if recording:
            zed.disable_recording()
            outputs["svo"] = "recording.svo2"
        if not args.no_mapping:
            zed.disable_spatial_mapping()
        zed.disable_positional_tracking()
        zed.close()

        meta = {
            "finished": datetime.now().isoformat(timespec="seconds"),
            "seconds": round(time.monotonic() - started, 1),
            "frames": frames,
            "tracked_frames": tracked,
            "sdk_version": str(sl.Camera.get_sdk_version()),
            "camera_serial": int(info.serial_number),
            "camera_model": str(info.camera_model),
            "outputs": {k: v for k, v in outputs.items() if v},
            "args": {k: (str(v) if isinstance(v, Path) else v) for k, v in vars(args).items()},
        }
        (run_dir / "run.json").write_text(json.dumps(meta, indent=2) + "\n")
        print(f"[slam] done: {frames} frames, {tracked} tracked -> {run_dir}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
