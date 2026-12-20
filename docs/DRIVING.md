# How driving works

`goto.sh` chains four things: a plan (`plan.py`), a live position (`live_capture.py --localize` on the robot), a wheel channel (Almond's Jog operation) and a driver (`drive_route.py`) that connects them.

> The driver cannot see new obstacles or people. It only knows the saved scan, which holds the floor and objects up to about 0.8 m. Keep a person at the physical E-stop for every run.

## Data the driver reads

### `meta.json`, the live position

`live_capture.py --localize` tracks the camera against the saved map and rewrites `meta.json` about 3 times a second. It is served on the robot at port 8088 and reaches your computer through an SSH tunnel at `http://localhost:8088/`.

| Field | Meaning |
|---|---|
| `state` | Tracking state: `OK`, `SEARCHING`, `UNAVAILABLE` |
| `waiting_for_map` | `true` until the saved map has been recognised. The position is meaningless while true. |
| `memory` | Map-recognition status: `SEARCHING`, `OK`, `LOOP_CLOSED` |
| `loop_closures` | How many times the position was corrected against the map |
| `T` | World-from-camera transform, 16 numbers, row-major 4x4. Camera axes: X forward, Y left, Z up |
| `frames`, `elapsed`, `fps` | Health counters; `frames` not changing means localization has stalled |

The robot's heading on the floor is the camera's forward and image-up directions added together and projected onto the floor, which also works when the camera looks steeply down. The base centre is the camera position minus the camera offset (`SLAM_CAM_AHEAD`, `SLAM_CAM_LEFT`).

### `nav.json`, the plan

Written by `plan.py` into `scans/<name>/` and copied to the live session.

| Field | Meaning |
|---|---|
| `goal`, `goal_name` | Where the route ends: a driveable cell `[x, y]`, and its name |
| `goal_exact`, `goal_heading` | Optional exact stopping point and final heading in degrees (from the map picker) |
| `origin`, `res`, `w`, `h` | The floor grid: cell `(cx, cy)` covers `origin + (cx, cy) * res`, 5 cm cells |
| `dist` | For every cell, row-major: driving distance to the goal in metres, or `-1` where the base's centre may not go |
| `cells` | The same grid as text: `#` obstacle, `.` driveable, `x` floor inside the keep-out margin, space = never scanned |
| `floor_z`, `margin`, `robot` | Floor height, clearance margin used, base width |

How the grid is made:

- A cell is an obstacle if it has two or more map points between 8 cm and 1.7 m above the floor.
- A floor cell is driveable if it is further from every obstacle than half the base width plus the margin (20 cm by default).
- `dist` is a Dijkstra distance field from the goal over driveable cells, 8-connected, without cutting corners.

A route from anywhere is found by stepping to the neighbouring cell with the smallest `dist`.

## What the driver does

1. **Start-up slide.** If the robot starts inside the keep-out margin, it slides straight to the nearest floor that is clear all round, without turning, so its corners don't swing into whatever it is next to.
2. **Follow the route.** It aims at the point 0.4 m along the route. If that is more than 12° off its heading it turns on the spot; otherwise it drives forward with a proportional heading correction.
3. **Finish.** At the end of the route it stops, or, for a picked pose, turns to the chosen heading on the clear floor and then slides straight to the exact spot without turning. It counts as arrived within 3 cm and 4°.

Speeds are capped at 0.05 m/s and 8 deg/s by default, with hard limits of 0.10 m/s and 15 deg/s in the code.

## When it stops

It stops and exits, and must be started again by a person, when any of these is true:

- Tracking is not `OK`, or the saved map has not been recognised.
- The position has not updated for 0.8 s.
- The position jumps by more than 15 cm between updates (a map correction or a tracking slip).
- The robot is more than 10 cm off the planned floor (after the start-up slide).
- A mapped obstacle cell is inside the base's outline plus 3 cm.
- It was told to move or turn for 8 s and the position or heading did not change, or changed the wrong way.
- Almond's Jog reports a wheel fault, a faster speed than commanded, or the channel is lost.
- The time limit (5 minutes) passes.
- Ctrl+C, a terminal close or a kill signal.

Losing the network also stops the robot, without the driver doing anything: see below.

## The wheel channel

The driver sends velocity to Almond's Jog operation over the control panel's websocket, `wss://<robot>:8001/api/jog/ws`. This is the channel the Jog page's drive pad uses.

- Message, sent every 50 ms: `{"type": "hold", "drive": [vx, vy, wz], "lift": 0}`, with each value from -1 to 1 (forward, left, counter-clockwise).
- Almond's controller ramps the wheels and stops them at once if no message arrives for 0.25 s. That is the deadman that covers a crashed program or a lost network.
- `goto.sh` starts Jog with the arms off (`POST /api/op/start {"op": "jog", "args": {"arms": false}}`), so only the base is powered.
- The driver converts m/s to the normalized values using Jelly's wheel radius (63.35 mm), wheel-centre distance and Jog's default wheel speed limit (20 rad/s). It checks the velocity Jog reports back and stops if that is more than twice what it asked for.
- `goto.sh` reaches the channel through an SSH tunnel on `localhost:8001`.

This websocket is the control panel's own channel, not a documented Almond API. It may change with an Almond software update.

## Camera offset

The camera is usually not over the centre of the base, so the position ZED reports is not the base's position. `calibrate_camera_offset.py` measures the offset: when the base turns on the spot the camera moves in a circle, and the script fits that circle from the drive log. On the robot this was developed on, the camera sits 22.5 cm ahead and 2.8 cm left of the turning centre, fitted to within 1 cm.

## Running the pieces by hand

```bash
. ./config.sh
python3 plan.py <scan> --to "<label>"                 # or --at x,y --heading deg
./localize.sh <scan>                                  # in another terminal
python3 shadow_drive.py                               # prints decisions only, no connection to the wheels
python3 drive_route.py                                # dry run: prints what it would send
python3 drive_route.py --zero --robot 127.0.0.1       # connects to Jog and sends zeros only
python3 drive_route.py --go --robot 127.0.0.1         # drives
```

`--zero` and `--go` need Jog running and the tunnel open; `goto.sh` does both.

## Known limits

- No live obstacle detection, and no steering around anything: it can only stop.
- Sideways and backward moves are made blind even in principle, since the one camera faces forward.
- The position arrives about 3 times a second over Wi-Fi, so the robot acts on a position that is a fraction of a second old.
- Map corrections smaller than 15 cm are driven through.
- Objects under 8 cm tall (cables, thin rugs) count as floor.
- Position accuracy has been judged from the robot's own estimate and by eye, not measured on the floor.
