# How driving works

`goto.sh` chains four things: a plan (`plan.py`), a live position (`live_capture.py --localize` on the robot), a wheel channel (Almond's Jog operation) and a driver (`drive_route.py`) that connects them.

> The driver only sees obstacles in front of the camera (see "Live obstacle stop"). Sideways and backward moves are blind. Keep a person at the physical E-stop for every run.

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
- A mapped obstacle cell is inside the base's outline. Set `SLAM_FOOT_PAD` (metres) to add a safety band round the outline.
- It was told to move or turn for 8 s and the position or heading did not change, or changed the wrong way.
- Almond's Jog reports a wheel fault, a faster speed than commanded, or the channel is lost.
- The time limit (5 minutes) passes.
- Ctrl+C, a terminal close or a kill signal.

Losing the network also stops the robot, without the driver doing anything: see below.

## Live obstacle stop

`localize.sh` starts the capture with `--obstacles`. About 3 times a second the robot turns the camera's depth and colour pictures into a list of 5 cm floor cells that have something on them, in a level frame centred on the camera, and puts it in `meta.json` as `obs`. It needs no map and no localization. Two cues are used:

- **Height.** A plane is fitted to the floor in each picture; anything from 3 cm to 1.7 m above it counts (`--obstacle-height`). Depth is about 2 cm uneven on a flat floor, so lower than 3 cm gives false alarms.
- **Look.** Floor-level pixels that do not look like the floor round them count too (`--look-threshold`, `--no-look`). This catches thin and flat things depth smooths away: cables, thin metal legs, paper. It also flags glare and hard shadows.

The robot's own body is masked out (`--body-front`, `--body-half`). `obs.small` lists the cells found by look only.

Before each move the driver slides the base's outline (plus 3 cm) along the direction of travel for 20 cm (`SLAM_OBSTACLE_STOP`), or checks the whole turning circle for a turn. If a cell is in the way it holds still (`WAIT`), resumes when the way has been clear for 1.5 s, and exits after 30 s blocked. If depth drops out it also waits. A session started without `--obstacles` drives on the saved map only and says so.

Limits: only what the forward camera sees; something under 3 cm tall that also looks like the floor is missed; glare and shadows can cause false stops; it stops, it does not steer around. Detection takes about 0.25 s per picture on the Orin NX and lowers the camera rate from 30 to about 17 frames a second.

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

- Live obstacle detection only covers what the forward camera sees, and there is no steering around anything: it can only stop and wait.
- Sideways and backward moves are made blind even in principle, since the one camera faces forward.
- The position arrives about 3 times a second over Wi-Fi, so the robot acts on a position that is a fraction of a second old.
- Map corrections smaller than 15 cm are driven through.
- Objects under 8 cm tall (cables, thin rugs) count as floor.
- Position accuracy has been judged from the robot's own estimate and by eye, not measured on the floor.

## Wheel odometry and the way in to a picked pose

**Odometry.** The driver fuses the wheels' own measured speed (from Jog, 20 times a second) with the camera's position
(a few times a second, each a moment old) in a small Kalman filter, and steers on the result ten times a second.
A camera position more than 15 cm from where the wheels say the base is stops the drive.

| Setting | Default | Meaning |
|---|---|---|
| `SLAM_ODOMETRY` | `1` | `0` steers on the camera's position alone |
| `SLAM_ODO_LINEAR` | `0.90` | real distance per metre the wheels report |
| `SLAM_ODO_TURN` | `0.95` | real turn per degree the wheels report |
| `SLAM_CAMERA_AGE` | `0.3` | assumed age of a camera position, seconds (not measured) |

The two scale factors were measured on one base, against the camera, in one short drive. Check them on yours: drive a
known distance and compare `jog_velocity` with `x`/`y` in `drive_log.csv`.

**The way in.** For a pose picked with `./goto.sh` (`plan.py --at x,y --heading deg`), the planner looks for a clear
straight line up to 0.8 m long that ends on the spot and points the way the robot must face. The route ends at the far
end of that line. Coming from behind the spot, the robot curves onto the line as it drives; coming from anywhere
else it goes to the line's far end, turns there, and drives in nose first. Either way the turning is done away from the
spot, the camera looks where the robot is going, and the last stretch is always the same line. If no such line is clear
in the map, the planner says so and the robot turns at the end of the route and slides in, as before.

## Driving round obstacles that stay put

The driver remembers, on the map's grid, where the camera keeps seeing obstacles. A cell counts as fixed once it has been
seen 6 times over at least 3 seconds, which a person walking past does not manage.

- **Stop rule.** Fixed obstacles count for the stop rule even after they leave the camera's view, so something the robot
  has driven up beside still stops a sideways move or a turn into it.
- **Way round.** When the robot has waited 4 seconds on something fixed, it plans the route again with a keep-out round
  those cells (half the base plus 14 cm) and carries on. If the goal can no longer be reached it stops and says so.
- **Forgetting.** A remembered cell fades once the camera looks straight at that spot and sees nothing there.
- **Limits.** Only the route is re-planned, not the final straight way in to a picked pose: something left on that line
  makes the robot wait 30 seconds and stop. A false alarm that persists (glare on the floor) is treated as a fixed obstacle.

**Lone cells are ignored.** A single 5 cm obstacle cell with no neighbour is usually glare or depth noise, and one such cell
next to the base used to stop the robot from starting. The driver now needs at least two touching cells before something
counts (`SLAM_OBSTACLE_MIN_CELLS`, default 2; 1 keeps every cell). The cost: something small enough to fill only one cell
(under about 5 cm across) is no longer seen.

## Carrying the position between picture matches

Picture matching only works where the scan has reference pictures of what the camera sees. Between matches the position is
carried by the ZED's motion tracking with the last correction applied. It is trusted until the robot has moved 2.5 m
(`SLAM_CARRY_M`), turned 540 degrees (`SLAM_CARRY_DEG`) or 180 s have passed (`SLAM_CARRY_S`) since the last agreeing match,
or the tracking jumps. After that the driver stops with "position lost". The status page shows how far the position has been
carried. The lasting fix for an area with no matches is to re-scan it.

## Tight passes, overhangs and the robot's own arm

When something fixed blocks the route and no roomy route round it exists, the driver plans a tight pass: a path on a 2 cm grid
against the exact obstacle points the camera reports (and the fixed ones it remembers), for the base sliding at the heading it
already has. It tries clearances of 12, 9, 7, 5.5 and 4.5 cm (base outline to the centre of a 5 cm obstacle cell) and takes the
widest that works, then follows the path at 4 cm/s, stopping 5 cm ahead of anything instead of the usual 20 cm.
`SLAM_TIGHT=0` switches this off. A tight pass does not consult the saved map, only what the camera sees and remembers; the
"mapped obstacle inside the footprint" stop still applies.

Overhangs: the robot-side detector reports cells where nothing is lower than 40 cm (`SLAM_OVERHANG_HEIGHT`, e.g. a table top that
sticks out past its legs) as `over`. The driver drops them and passes under (`SLAM_PASS_UNDER=0` to count them again). The camera
looks down, so it cannot see what is under an overhang, and anything on the robot taller than that height is not protected there.

The robot's own arms show up as a small patch beside the base's front corners. Cells 0 to 0.2 m ahead of the base centre and
0.48 to 0.66 m to either side are treated as the robot (`SLAM_ARM_ZONE="ahead_from,ahead_to,side_from,side_to"`, empty = off).

Last resort: if no tight pass exists at the base's real size, the planner tries again as if the base were 1, 2 and then 3 cm
narrower on each side (`SLAM_THIN_MAX`, metres; `0` = off), drives it at 3 cm/s and prints "NO PASS AT THE BASE'S REAL SIZE ...
IT MAY TOUCH". The real base is not narrower: this only uses up the slack between a 5 cm obstacle cell's centre and the thing's
real edge. In a corridor of obstacle cells it passes down to 64 cm between cell centres (base 60.6 cm), leaving 1.5 cm a side.

## People and other things that appear during a drive

- On a tight pass, the short 5 cm stop distance applies only to the things the pass was planned against. Anything else the camera
  sees (a person stepping in, something dropped) stops the robot at the usual 20 cm in the direction of travel, and at 10 cm on any side.
- Once a tight pass has been planned, the driver never plans past something that then gets in the way: it waits, and stops for
  good after 30 s. It may be a person.
- Overhangs are passed under only if they were already there, as overhangs, in the first 5 s of the drive. Seen from above, a
  person standing close looks like an overhang (body visible, feet hidden), so anything that shows up later counts in full.
- The camera reports obstacles about half a second late and only sees ahead. Do not step in front of or beside the moving robot.

## Corrections after the 17:46 drive (it planned a tight pass through the black shelf)

- Passing under overhangs is now OFF unless you start the drive with `SLAM_PASS_UNDER=1`. From above, a solid shelf seen from a
  distance shows only its top, exactly like a table top, so "nothing lower is visible" does not mean "nothing lower is there".
- A tight pass now also plans against the saved map for everything more than 1.2 m away that the camera has not seen empty.
- If something not in the tight pass blocks it, the driver checks whether the camera had seen that floor empty before. If so the
  thing has arrived since (maybe a person): it waits, and stops after 30 s. If the camera is seeing that floor for the first
  time, it was always there: the driver plans again (up to 4 passes), with at least 7 cm clearance and never the narrower-base fallback.

## Re-planning (updated)

The driver now always tries to plan again when something blocks a tight pass, up to 4 passes per drive:
- something that was always there but out of view when the pass was planned: straight away, with at least 7 cm clearance;
- something that arrived on floor the camera had seen empty (it may be a person): after it has stayed put for 8 s, keeping 14 cm
  away from it, and it stays under the normal stop rule (20 cm ahead, 10 cm to the side it is moving towards).
If no other pass exists it keeps waiting and stops after 30 s. Things it has passed stay in its memory (fixed things seen for 3 s),
so a sideways move behind or beside the base is planned and checked against them even though the camera no longer sees them.
