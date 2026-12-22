# Plan: move navigation to ROS 2 and add obstacle detection

Status: proposed, under review. Nothing here is implemented.

## Goal

Replace the custom planner and driver with ROS 2 Humble and Nav2 running on the robot's Jetson Orin, and add live obstacle detection from the camera's depth. Keep the ZED SDK for localization and mapping, through the ZED ROS 2 wrapper.

## What replaces what

| Today | Planned |
|---|---|
| `live_capture.py` calling the ZED SDK | ZED ROS 2 wrapper (same SDK, same area file), publishing pose, odometry and a depth point cloud |
| `plan.py` grid and Dijkstra | Nav2 costmap (saved map + live obstacles + inflation) and a Nav2 planner |
| `drive_route.py` on the operator's computer, over Wi-Fi | Nav2 controller on the robot, so Wi-Fi is no longer in the control loop |
| Python obstacle stop (rebuilt from each picture, no memory) | Nav2 collision monitor (stop and slow-down zones) plus NVIDIA nvblox: a GPU 3D map built from the ZED's depth and pose, sliced into a Nav2 costmap layer for replanning |
| Jog websocket called from the operator's computer | A small bridge node on the robot: velocity in, Jog websocket out, same speed caps and deadman |
| `goto.sh` and the map picker | Kept; they send a Nav2 goal instead of starting the Python driver |

## Steps, each with a check before the next

0. **Confirm the facts.** Checked on the robot on 2026-12-21: Jetson Orin NX, JetPack 6.2.1 (L4T 36.4.4), Ubuntu 22.04, 16 GB memory, 790 GB free disk, MAXN power mode. No ROS and no Docker are installed. Measured load with the current camera session running (neural depth plus the Python obstacle detector): 5.2 GB of 15.6 GB memory, GPU about 26% busy on average (peaks of 85%), CPU 28% of 8 cores, 70 C. `sudo` on the robot needs a password, so system installs must be run by the owner. NVIDIA's own figure for nvblox on an Orin NX is about 5 updates a second, and one user of the same hardware (Orin NX 16 GB, Isaac ROS 3.2, ZED X Mini) reported Nav2 timing trouble, eased by lowering camera resolution and rate. The current ZED ROS 2 wrapper supports SDK 5.0.7 and newer, so SDK 5.2.3 is covered. Still to confirm: that Isaac ROS 3.2 accepts JetPack 6.2.1 (its documents list 6.1 and 6.2).
1. **ROS 2 and the ZED wrapper in a Docker container.** Check: the pose in the saved map matches what the current viewer shows, and the Orin has headroom.
2. **Base bridge node.** Check: keyboard driving through ROS at capped speed, and the wheels stop when the node is killed.
3. **Obstacle stop.** Filter the depth cloud (remove the robot's own body, keep 5 cm to 1.7 m above the floor) and feed the collision monitor. Check: a box placed in front makes it slow and then stop.
3b. **nvblox obstacle map.** Run Isaac ROS nvblox on the ZED wrapper's depth and pose, with the depth mode set to neural (its ZED example reportedly defaults to an older mode). Check: a box put down in front appears in the map slice within a second and disappears after it is taken away; a person walking through does not leave a trail; the Orin keeps the camera at a usable rate.
4. **Nav2 navigation.** The costmap takes the saved map, the nvblox layer and inflation. Convert an existing scan to a Nav2 map, set the base footprint and the measured camera offset, and tune an omnidirectional controller. Check: it drives to a picked pose and replans around a box that was not in the scan.
5. **Hook up `goto.sh` and the picker,** then measure stopping repeatability.

The current Python driver stays as a fallback until step 4 passes.

## Limits this plan does not fix

- **Small objects on the floor.** nvblox maps what depth can measure, and this camera's depth is about 2 cm uneven on a flat floor. Objects lower than about 3 cm still need the colour cue from the current Python detector, or a segmentation network, fed in as a second costmap source.

- **One forward camera.** Obstacles are only seen ahead. Sideways and backward moves, including the final slide to an exact spot, stay blind, so they should be kept short and slow. Full coverage needs another sensor, such as a 2D lidar.
- **Overhangs.** Anything above the camera's downward view is still invisible.
- **Compute.** Depth plus Nav2 on an Orin NX may be tight; two heavy jobs at once exhausted it during development.
- **Teleoperation** still cannot run at the same time.

## Open decisions

0. **Isaac ROS version.** The robot's JetPack 6.2.1 matches Isaac ROS 3.2 on ROS 2 Humble. Newer Isaac ROS releases (4.x, ROS 2 Jazzy) need JetPack 7, which would mean reflashing the robot and re-checking Almond's own software. Recommended: stay on JetPack 6.2.1 with Isaac ROS 3.2.

1. **Docker or native install.** Docker is recommended: it keeps the install removable on a shared robot, and Isaac ROS is distributed as a container. Docker is not on the robot yet, so installing it (with NVIDIA's GPU runtime) is the first change to the robot's system.
2. **Base interface.** The Jog websocket is the control panel's channel, not a documented API. Ask Almond for a supported way to send base velocity; use the websocket meanwhile.
3. **Order.** The obstacle stop (step 3) comes before full Nav2 so the safety gain arrives first. Going straight to Nav2 is fewer steps but a longer wait before anything is safer.
4. **Extra sensor.** Add one for side and rear coverage, or accept forward-only detection for now.
