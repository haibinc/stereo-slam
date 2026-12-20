# stereo-slam

Mapping, localization and slow autonomous driving for an Almond robot (Axol arms on a Jelly omnidirectional base) using its overhead ZED X Mini stereo camera.

You scan a room into a 3D map, label places in it, then tell the robot to drive to a labeled place or to an exact spot and heading that you click on the map.

> **This code moves a real robot and cannot see new obstacles.** It only knows what was in the saved scan. Drive with a person at the physical E-stop, a clear path, and the default low speed.

## What it does

| Step | Command | Result |
|---|---|---|
| Scan a room | `./scan.sh <name>` | A fused 3D point cloud, a relocalization file and the raw recording |
| Rebuild at higher quality | `./reprocess.sh <name>` | A sharper map from the same recording |
| Check localization | `./localize.sh <name>` | The live camera position shown in the saved map |
| Label objects | `./label.sh <name>` | Named 3D boxes saved with the scan |
| Drive somewhere | `./goto.sh <name>` | Click a spot and direction on the map; the robot drives there |
| Manage scans | `./merge.sh`, `./delete_scan.sh` | Combine or remove scans |

Every command, with its options and current test status, is in [docs/COMMANDS.md](docs/COMMANDS.md).

## How it is built

| Layer | What does it | File |
|---|---|---|
| Localization and mapping | ZED SDK positional tracking, area memory and spatial mapping, running on the robot's Jetson Orin | `live_capture.py`, `zed_slam.py` |
| Navigation map | 2D floor grid with 5 cm cells built from the point cloud; obstacles grown by half the base width plus a margin | `plan.py` |
| Route planning | Dijkstra distance field from the goal over the driveable cells | `plan.py` |
| Path following | Pursuit controller with safety stops; turns to a chosen heading and slides to an exact spot | `drive_route.py` |
| Wheel control | Almond's own Jog operation, which ramps the wheels and stops them if commands stop for 0.25 s | Almond's software |
| Interface | WebGL map viewer with labeling and a click-to-place target picker | `viewer/` |
| Glue | Shell scripts that start everything over SSH | `*.sh` |

The Mac-side code uses only the Python standard library, bash and browser JavaScript. Details of the driving side are in [docs/DRIVING.md](docs/DRIVING.md).

A move to ROS 2 and Nav2 with live obstacle detection is planned but not started: [docs/ROS2_PLAN.md](docs/ROS2_PLAN.md).

## What you need

| For | You need |
|---|---|
| Scanning, localizing, labeling, planning | Any ZED stereo camera on an NVIDIA Jetson (or other Linux computer with the ZED SDK 5.x and its Python API, `pyzed`) that you can reach over SSH. The scripts were written for Almond's overhead ZED X Mini on a Jetson Orin NX. |
| Driving (`goto.sh`) | An Almond robot with the Jelly base. Driving goes through Almond's Jog operation and assumes Jelly's wheel geometry. |
| Your own computer | macOS or Linux with Python 3, bash and SSH. No Python packages to install. (`open` is used to launch the browser; on Linux open the printed URL yourself.) |
| Offline pipeline only (`stereo_vslam.py`) | `numpy`, `opencv-python-headless`, `matplotlib`, and your camera's calibration file |

## Setup

1. Clone this repository on your computer and join the same network as the robot.
2. Make SSH to the robot's computer work without a password prompt:

   ```bash
   ssh-copy-id <robot-user>@<robot-ip>
   ```

3. Copy the example settings and edit them:

   ```bash
   cp config.example config.local
   ```

   | Setting | Meaning | Default |
   |---|---|---|
   | `SLAM_ROBOT` | SSH host of the robot's computer: a `Host` name from `~/.ssh/config`, or `user@address` | `axol` |
   | `SLAM_CAMERA_SERIAL` | Serial number of the ZED camera to open | empty: the first camera found |
   | `SLAM_BASE_SIZE` | Width of the square base in metres, used for route clearance | `0.606` |
   | `SLAM_CAM_AHEAD`, `SLAM_CAM_LEFT` | Where the camera sits relative to the base's turning centre, in metres | `0` |

   `config.local` is not committed. The same names also work as environment variables for one run.
4. Check the ZED Python API on the robot:

   ```bash
   ssh <robot> 'python3 -c "import pyzed.sl as sl; print(sl.Camera.get_sdk_version())"'
   ```

   If that fails, install it on the robot with `python3 /usr/local/zed/get_python_api.py`.
5. Before driving for the first time, measure the camera offset: do one `goto` that makes the robot turn around, then run `python3 calibrate_camera_offset.py` and copy the two values it prints into `config.local`. Until then the driver assumes the camera is over the centre of the base, and stops will be off by the real offset.

On a robot that is not an Almond, the scan scripts skip the check for a running Almond operation and everything except driving works the same way.

## Quick start

```bash
./scan.sh livingroom          # drive or carry the camera around the room, Ctrl+C to finish
./label.sh livingroom         # optional: name objects in the map
./goto.sh livingroom          # click a spot and direction, press "Go here"
./goto.sh --stop              # when done: stop localization, Jog and the command tunnel
```

How to move the camera for a good scan: [docs/SCANNING_GUIDE.md](docs/SCANNING_GUIDE.md).

## Files

| Path | Purpose |
|---|---|
| `scan.sh`, `reprocess.sh`, `localize.sh`, `navigate.sh`, `label.sh`, `merge.sh`, `delete_scan.sh`, `goto.sh` | The commands |
| `live_capture.py` | Runs on the robot: scan, or localize in a saved map, and publish the live state for the viewer |
| `zed_slam.py` | Runs on the robot: the original standalone SLAM script, also used for reprocessing ([docs/ZED_SLAM.md](docs/ZED_SLAM.md)) |
| `plan.py` | Builds the floor grid and the route to a goal, writes `scans/<name>/nav.json` |
| `drive_route.py` | Drives the base along the route through Almond's Jog operation |
| `shadow_drive.py` | Same decisions as the driver, printed only; it has no connection to the wheels |
| `calibrate_camera_offset.py` | Fits the camera's offset from the base centre out of a drive log |
| `config.sh`, `config.example` | Shared settings; your own values go in `config.local` |
| `viewer/` | Map viewer, its local server and a PLY converter |
| `stereo_vslam.py` | Offline stereo visual odometry on recorded left/right video ([docs/STEREO_VSLAM.md](docs/STEREO_VSLAM.md)) |
| `SN59302748.conf` | Example factory calibration, for one specific ZED X Mini. Download your own camera's file from `https://calib.stereolabs.com/?SN=<serial>` |

Scans are written to `scans/<name>/`, which is not in git: they hold images of the mapped rooms.

## Status and limits

- The general setup path (another camera, another robot, Linux) is untested: everything was run on one Almond from a Mac.
- Works on one test room: scanning, relocalization, labeling, and driving to a labeled place or a picked pose at 0.05 m/s.
- No live obstacle detection. The driver can stop but never steer around something, and anything not in the scan is invisible to it.
- The map holds the floor and objects up to about 0.8 m. Overhanging things are not in it.
- The robot's position reaches the driver about 3 times a second over Wi-Fi.
- Stopping accuracy has been checked on a handful of runs only (within about 3 cm of the picked spot by the robot's own position estimate, not measured on the floor).
- Wheel control goes through the control panel's Jog channel, which is not a documented Almond API and may change.

## License

MIT. See [LICENSE](LICENSE).
