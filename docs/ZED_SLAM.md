# zed_slam.py: the on-robot ZED SDK SLAM script

This is the original standalone script. The day-to-day commands (`scan.sh`, `localize.sh`, `goto.sh`) are in [COMMANDS.md](COMMANDS.md); they use `live_capture.py`, which is built on the same ZED SDK calls.

`zed_slam.py` runs visual SLAM on a ZED stereo camera (written for Almond's overhead ZED X Mini). It opens the first camera found, or the one given with `--serial`. It uses ZED SDK positional tracking with area memory for loop closure, plus spatial mapping. The output is a point cloud (or mesh), a relocalization file and the camera trajectory.

**The script runs on the robot**, not on the Mac. The cameras connect to the ZED Box over GMSL2, and the ZED SDK needs the Orin's NVIDIA GPU.

The two wrist cameras (ZED XOne GS) aren't used. They're mono, so they give no depth, and they move with the arms.

## Before you start

- You need SSH access to Almond. The examples use `axol` as the SSH host; use your own (see the main README).
- **No Axol operation can be running.** Teleoperation, Collect data and Jog all lock the cameras. The script checks `https://127.0.0.1:8001/api/op/status` and refuses to start if one is running.
- Check that the ZED Python API is installed on the robot:
  ```bash
  ssh axol 'python3 -c "import pyzed.sl as sl; print(sl.Camera.get_sdk_version())"'
  ```
  If that fails, install it on the robot with `python3 /usr/local/zed/get_python_api.py`.

## Run

Copy the script from the Mac to the robot:

```bash
scp "zed_slam.py" axol:~/
```

Map until you press Ctrl+C:

```bash
ssh -t axol 'python3 ~/zed_slam.py'
```

Other useful runs:

```bash
ssh -t axol 'python3 ~/zed_slam.py --duration 120 --record-svo'     # 2 min, also keep the raw stereo recording
ssh -t axol 'python3 ~/zed_slam.py --svo-input ~/almond_slam_runs/<run>/recording.svo2'   # rerun SLAM offline
ssh -t axol 'python3 ~/zed_slam.py --area-in ~/almond_slam_runs/<run>/map.area'          # relocalize in an existing map
ssh axol 'python3 ~/zed_slam.py --help'
```

Each run writes `~/almond_slam_runs/<timestamp>/` on the robot:

| File | What it is |
|---|---|
| `map.ply` | Fused point cloud (or a mesh, with `--mesh`) |
| `map.area` | Area memory. Pass it to `--area-in` to relocalize in the same map. |
| `poses_tum.txt` | Trajectory in TUM format (`t x y z qx qy qz qw`), in metres, Z up / X forward. Works with [`evo`](https://github.com/MichaelGrupp/evo). |
| `run.json` | Settings, SDK version, frame counts |
| `recording.svo2` | Raw stereo recording, only with `--record-svo` (about 1 GB per minute) |

Copy the results back to the Mac:

```bash
scp -r axol:~/almond_slam_runs ./runs
```

Open `map.ply` in MeshLab or CloudCompare, or run `python3 -c "import open3d as o3d; o3d.visualization.draw_geometries([o3d.io.read_point_cloud('runs/<run>/map.ply')])"`.

## Tips

- **Move slowly**, especially when turning. Fast rotation is what loses tracking.
- To close loops, end the run where you started, facing the same way.
- `--depth-mode neural-light` is the default because it's a good balance on the Orin NX. Try `neural` for a better map at lower FPS.
- Mapping uses a lot of GPU memory. If a long run slows down, use a coarser `--map-resolution`, such as `0.08`, or set `--no-mapping` and rebuild the map later from the SVO.

## Moving the robot while mapping

While SLAM holds the overhead camera, Teleoperation cannot open it. The approach that worked: in the control panel under **Settings > Cameras**, turn off **Stream** for the overhead camera. Teleoperation then starts without it, and `scan.sh` can run alongside while you drive with the headset.
