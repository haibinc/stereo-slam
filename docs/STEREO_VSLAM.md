# Stereo Visual SLAM — Almond overhead ZED X Mini

`stereo_vslam.py` builds a metric 3D map and camera trajectory from a recorded
**left/right stereo pair** of Almond's overhead ZED X Mini — offline, on any
machine (no ZED SDK, no GPU). It's the libviso2 / ORB-stereo-PnP approach from
the usual references.

It is the *from-the-stereo-pair* path. The other script, `zed_slam.py`, is the
*on-robot ZED SDK* path and gives better depth, but must run on the robot.

## Pipeline
1. **Rectify** each frame with the camera's factory calibration (`SN59302748.conf`).
   The recorded frames are raw/distorted/toed-in; rectification is mandatory
   (it drops the stereo vertical error from ~3.5 px to ~0 px).
2. **Stereo match** (SGBM) → disparity → metric depth, `Z = fx·baseline/disp`
   (fx ≈ 361.5 px, baseline = 49.68 mm).
3. **ORB features** in the left image, each given a 3D point from its depth.
4. **Motion** between frames via `solvePnPRansac` (3D→2D).
5. **Fuse** each keyframe's depth into a voxel-downsampled colored point cloud.

Outputs in `--out`: `map.ply`, `trajectory_tum.txt`, `trajectory_topdown.png`, `run.json`.

## Install
```bash
python3 -m venv sv && ./sv/bin/pip install numpy opencv-python-headless matplotlib
```

## Get the stereo pair off Almond (no SSH needed)
The control panel serves recorded dataset videos. For a dataset `<repo>` episode `<n>`:
```bash
B=https://<robot-ip>:8001
curl -k "$B/api/datasets/video?repo_id=<repo>&episode=<n>&camera=observation.images.overhead_left&fps=30"  -o overhead_left.mp4
curl -k "$B/api/datasets/video?repo_id=<repo>&episode=<n>&camera=observation.images.overhead_right&fps=30" -o overhead_right.mp4
```
List datasets: `curl -k "$B/api/datasets"` · list episodes: `curl -k "$B/api/datasets/episodes?repo_id=<repo>"`.

## Run
```bash
./sv/bin/python stereo_vslam.py \
  --left overhead_left.mp4 --right overhead_right.mp4 \
  --calib SN59302748.conf --out runs/area1 \
  --start 0 --count 0 --max-depth 3.0 --voxel 0.04
```
Open `map.ply` in MeshLab / CloudCompare; `trajectory_topdown.png` is a quick look.

## IMPORTANT — how to record a good mapping run on Almond
The quality is set by how the robot moves while recording. The `retail_1` test
clip was mostly **parked** (only ~20 s of motion in 248 s), which is why its map
is partial. To map an area:

- **Drive Almond slowly and continuously** through the whole space while a
  **Collect data** session records (the overhead camera saves `overhead_left` +
  `overhead_right` because `record.overhead = "both"`).
- **Keep moving**; avoid long stationary stretches (they add nothing) and avoid
  fast spins (they break tracking). ~0.3 m/s is ideal.
- **Add some sideways / turning motion**, not just straight-ahead. Pure forward
  motion gives weak depth parallax and a noisy map.
- **Return to the start** if you can — it helps when loop closure is added.
- Good lighting, textured surroundings. Blank walls and glass map poorly.

## Known limits (honest)
- **Visual odometry only** — no loop closure or bundle adjustment yet, so the
  path drifts over long runs. Fine for a room in one pass; a large loop will not
  close by itself. (Next step: pose-graph optimization / g2o or GTSAM.)
- **Short baseline (50 mm) + SVGA** → depth is reliable to ~3 m; beyond that it
  smears. `--max-depth 3.0` keeps the map clean.
- The overhead camera also sees Almond's own body at the bottom of the frame;
  those pixels are static and currently just contribute near, redundant points.
  A body mask would speed things up (not yet added).

## Files
- `stereo_vslam.py` — this pipeline
- `SN59302748.conf` — example factory calibration for one ZED X Mini; download your own from `https://calib.stereolabs.com/?SN=<serial>`
- `zed_slam.py` — the on-robot ZED SDK alternative (needs robot login), see [ZED_SLAM.md](ZED_SLAM.md)
- `example_run/` — sample results (not in the repository; recorded data is kept out of git)
