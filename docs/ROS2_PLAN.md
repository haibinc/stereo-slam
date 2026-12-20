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
| No obstacle detection | Nav2 collision monitor (stop and slow-down zones) plus a live obstacle layer for replanning |
| Jog websocket called from the operator's computer | A small bridge node on the robot: velocity in, Jog websocket out, same speed caps and deadman |
| `goto.sh` and the map picker | Kept; they send a Nav2 goal instead of starting the Python driver |

## Steps, each with a check before the next

0. **Confirm the facts.** Ubuntu and JetPack version, free disk and memory, whether Docker with GPU access is available, and wrapper support for the installed ZED SDK.
1. **ROS 2 and the ZED wrapper in a Docker container.** Check: the pose in the saved map matches what the current viewer shows, and the Orin has headroom.
2. **Base bridge node.** Check: keyboard driving through ROS at capped speed, and the wheels stop when the node is killed.
3. **Obstacle stop.** Filter the depth cloud (remove the robot's own body, keep 5 cm to 1.7 m above the floor) and feed the collision monitor. Check: a box placed in front makes it slow and then stop.
4. **Nav2 navigation.** Convert an existing scan to a Nav2 map, set the base footprint and the measured camera offset, and tune an omnidirectional controller. Check: it drives to a picked pose and replans around a box that was not in the scan.
5. **Hook up `goto.sh` and the picker,** then measure stopping repeatability.

The current Python driver stays as a fallback until step 4 passes.

## Limits this plan does not fix

- **One forward camera.** Obstacles are only seen ahead. Sideways and backward moves, including the final slide to an exact spot, stay blind, so they should be kept short and slow. Full coverage needs another sensor, such as a 2D lidar.
- **Overhangs.** Anything above the camera's downward view is still invisible.
- **Compute.** Depth plus Nav2 on an Orin NX may be tight; two heavy jobs at once exhausted it during development.
- **Teleoperation** still cannot run at the same time.

## Open decisions

1. **Docker or native install.** Docker is recommended: it keeps the install removable on a shared robot.
2. **Base interface.** The Jog websocket is the control panel's channel, not a documented API. Ask Almond for a supported way to send base velocity; use the websocket meanwhile.
3. **Order.** The obstacle stop (step 3) comes before full Nav2 so the safety gain arrives first. Going straight to Nav2 is fewer steps but a longer wait before anything is safer.
4. **Extra sensor.** Add one for side and rear coverage, or accept forward-only detection for now.
