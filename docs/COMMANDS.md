# Commands

Run every command from the repository folder on your own computer (called the Mac below), after the setup in the [README](../README.md).

## Rules for all commands

- Only one camera command (`scan.sh`, `localize.sh`, `navigate.sh`, `goto.sh`) can run at a time, because they share the camera and port 8088.
- On an Almond robot, no Axol operation that uses the overhead camera can be running. Teleoperation is allowed alongside a scan only when the overhead camera's Stream is off in Settings > Cameras. `goto.sh` is the exception for Jog: it starts Jog itself.
- The Mac must be on the robot's network, with SSH to the robot working (`SLAM_ROBOT` in `config.local`).
- The raw recording and area file for each scan stay on the robot in `~/almond_slam_runs/<name>/`.
- Do not run a reprocess while a scan or localization is running. Two heavy jobs at once exhausted the robot's computer.

## 1. Scan a room

```bash
./scan.sh livingroom
```

- What it does: checks that the robot is free, starts the capture, and opens the live 3D view at `http://localhost:8088/viewer.html`.
- Starting: hold still until the badge is green, then move.
- Stopping: press Ctrl+C in that terminal. This saves the map on the robot, copies it to `scans/livingroom/` on the Mac, and opens the finished 3D map.
- Stopping by itself: `./scan.sh livingroom 120` stops after 120 seconds.
- Continuing a map: `./scan.sh livingroom_b --extend livingroom` starts from the first scan's map so the two share coordinates. Not yet tested live.
- With Teleoperation running, it hides the robot's own body from the map automatically.
- How to move for a good scan: [SCANNING_GUIDE.md](SCANNING_GUIDE.md).

## 2. Localize in a saved map

```bash
./localize.sh livingroom
```

- What it does: loads the saved map from the scan you name, builds nothing new, and opens the 3D view with a green dot and the robot's outline where the camera thinks it is.
- Needs: a finished scan with that name.
- Starting: point the camera at something that was scanned. It recognises the map when the view is similar to one from the scan, so keep the camera on its mount at the same tilt.
- Already running: if a session is already up (for example one that `./goto.sh` started), the command does not start a second one. It prints the links, reconnects the tunnel and restarts the status page if either has gone.
- Two ways of finding the position: the ZED's own map match, and picture matching against the scan's pictures (section 10). The status page at `http://localhost:8094/` says LOCALIZED when either has it. The live view with the picture-matched position is `http://localhost:8089/viewer.html`; port 8088 is the robot's raw view.
- What to watch: the status line starts at `map memory: SEARCHING`. `LOOP_CLOSED` or `OK` with the message "saved map recognised" means the position is real.
- Stopping: press Ctrl+C in that terminal, or it ends by itself after 20 minutes. Nothing is saved.
- Status: works on the test room when the camera is mounted as it was during the scan.

## 3. Reprocess a scan at high quality

```bash
./reprocess.sh livingroom
```

- What it does: replays the scan's recording on the robot with the better depth model at 2 cm detail, copies the result to `scans/livingroom_hq/`, and opens it at `http://localhost:8092/viewer.html`.
- Needs: a finished scan with that name. No camera is needed.
- For a scan made with the camera on its mount: add `--mounted` to hide the robot's own body.
- Takes: a few minutes. It stops by itself.

## 4. Label objects in a saved scan

```bash
./label.sh livingroom
```

- What it does: opens that scan's 3D map at `http://localhost:8091/viewer.html` with labeling switched on.
- Adding a label: click **+ Add label**, type a name, click a few points on the object (corners and edges work best), then **Done**. The box is the smallest one containing your clicks, plus a 5 cm margin.
- Getting the box right: click points at the object's top and bottom as well as its sides. Dragging rotates the view and doesn't count as a click.
- Editing: the Labels panel lists them. Click a name to centre on it, or ✕ to delete.
- Where labels go: `scans/livingroom/labels.json`, saved after every change.
- Stopping: Ctrl+C in that terminal.

## 5. Delete scans

```bash
./delete_scan.sh
```

- With no name: lists every scan on the Mac and on the robot with its size. Nothing is deleted.
- With names: `./delete_scan.sh livingroom livingroom_hq` shows what will go, then asks you to type `yes`.
- What it removes: the scan's folder on the Mac and on the robot (map, area file and raw recording). This is permanent.
- Exact names only: `livingroom` does not touch `livingroom_hq`.

## 6. Merge scans

```bash
./merge.sh room_all room_day room_night
```

- What it does: writes a new combined map to `scans/room_all/`, including the labels from each scan. The originals are not changed.
- Which scans can merge: the first scan plus any scans made by continuing it with `--extend`. Unrelated scans each have their own origin, so `merge.sh` refuses them; `--force` overrides.
- Status: the file handling and the refusal are tested. A real merge of an extended scan has not been done.

## 7. Drive to a spot you click on the map

```bash
./goto.sh livingroom
```

**This moves the robot.** Someone must be at the E-stop, and nobody should step in front of or beside it while it moves: it stops for things the forward camera sees, about half a second late, and sees nothing beside or behind it. See [DRIVING.md](DRIVING.md).

- What it does: opens the map in your browser, waits for you to pick a target, plans the route, starts localization and Almond's Jog operation (base only, arms off) if they aren't running, waits until the saved map is recognised, then drives there.
- Picking the target:
  1. Click the floor where the centre of the robot should stop.
  2. Move the mouse to point the arrow the way it should face, and click again.
  3. The outline is green if the pose is allowed and red if the base would overlap something in the map. Click a new spot to change it.
  4. Press **Go here**.
- How it drives: along the route to the nearest clear floor, then it turns to your direction and slides straight to the exact spot without turning. It counts as arrived within 3 cm and 4°.
- Needs: Teleoperation and Collect data stopped.
- Speed: `./goto.sh livingroom 0.08` sets the top speed in m/s. The default is 0.05 and the hard limit is 0.10.
- Stopping: press Ctrl+C in that terminal and the robot stops. It also stops by itself if tracking is lost, the position is stale or jumps, it leaves the planned floor, a mapped obstacle is inside its outline, or it is not moving as commanded.
- Afterwards: localization and Jog stay running so the next `goto` starts at once. Run `./goto.sh --stop` when you are done, and before using Teleoperation or `scan.sh`.
- Log: `drive_log.csv`, overwritten each run.

## 8. Drive to a labeled place

```bash
./goto.sh livingroom "grey daybed"
```

- What it does: the same as above, but the target is the clear floor nearest to that label, with no set direction.
- Naming the place: it ignores case, treats gray and grey the same, and accepts part of a name if only one label matches. Map coordinates such as `1.2,-0.4` also work.
- Listing places: `./goto.sh livingroom --list`.
- Speed: an optional third value, for example `./goto.sh livingroom "black couch" 0.08`.

## 9. Drive it yourself with guidance

```bash
./navigate.sh livingroom "black table"
```

- What it does: plans the route and starts localization. The viewer draws the route and tells you which way to steer. Nothing here moves the robot; you drive with Teleoperation.
- Checking the driver's logic without moving: run `python3 shadow_drive.py` alongside. It prints what it would command and why, and has no connection to the wheels.

## 10. Localization status page and picture matching

```bash
./localize.sh livingroom
```

- Starts by itself with `localize.sh` and `goto.sh` when `.venv` has numpy and opencv and the scan has pictures (`scans/<name>/keyframes/`).
- Status page: `http://localhost:8094/` shows the live picture, whether the robot is localized, how many points agree, the live obstacle cells in red and overhangs in yellow.
- The position is carried by the ZED's motion tracking between picture matches, for up to 2.5 m (see Settings).

One-off checks, none of which touch the wheels:

```bash
.venv/bin/python relocalize_test.py livingroom --live
```

```bash
.venv/bin/python relocalize_test.py livingroom --validate
```

```bash
.venv/bin/python relocalize_test.py livingroom --image frame.jpg
```

- `--live` locates the current camera picture once. `--validate` scores the method on the scan's own pictures. `--image` locates one saved picture.

## 11. Tighten label boxes

```bash
.venv/bin/python tighten_labels.py livingroom
```

- What it does: fits an angled rectangle to the map points inside each label's drawn box and prints what it would change. Add `--write` to save it; the old labels go to `labels.before_tighten.json`.
- A fit is only accepted when it is clearly smaller than the drawn box. Labels it cannot separate from their surroundings are left alone: redraw those with `./label.sh`.

## 12. Compare picture matchers

```bash
.venv/bin/python compare_matchers.py livingroom --xfeat /path/to/accelerated_features
```

- What it does: compares SIFT with XFeat, each with and without spreading matches across the picture, on scan pictures, dimmed and blurred copies, and `--live` pictures. Needs torch in `.venv` and a checkout of the XFeat repository (not included here).

## 13. Dry run of the driver

```bash
python3 drive_route.py --url http://localhost:8089 --camera-ahead 0.225 --camera-left 0.028 --max-seconds 8
```

- What it does: runs the whole driver against the live position and prints what it would command. Without `--go` nothing is sent to the wheels. Writes `drive_log_dry.csv`.
- Use your own camera offsets. Without them the driver thinks the camera is at the base's centre.

## 14. Stop everything

```bash
./goto.sh --stop
```

- Stops localization, the status page, Jog and the command tunnel. Run it before Teleoperation or `scan.sh`, and when you are done for the day.

## Settings

Set these in `config.local`, or in front of a command for one run, for example `SLAM_TIGHT=0 ./goto.sh livingroom`.

| Setting | Default | What it does |
|---|---|---|
| `SLAM_ROBOT` | `axol` | SSH host of the robot's computer |
| `SLAM_CAMERA_SERIAL` | empty | ZED serial number to open; empty means the first camera found |
| `SLAM_BASE_SIZE` | 0.606 | Width of the square base in metres |
| `SLAM_CAM_AHEAD`, `SLAM_CAM_LEFT` | 0, 0 | Where the camera sits relative to the base's centre, in metres. Measure these for your robot |
| `SLAM_BODY_MARGIN` | 0.10 | How far past the base's sides the camera ignores as the robot's own body |
| `SLAM_OBSTACLE_OPTS` | `--depth neural` | Extra options for the robot-side obstacle detector |
| `SLAM_OVERHANG_HEIGHT` | 0.40 | A cell with nothing lower than this is reported as an overhang |
| `SLAM_PASS_UNDER` | 0 | 1 lets the base pass under overhangs that were there when the drive began. Off by default: from above a solid shelf looks like a table top |
| `SLAM_OBSTACLE_STOP` | 0.20 | Stop for a live obstacle this far ahead in the direction of travel |
| `SLAM_OBSTACLE_MIN_CELLS` | 2 | Obstacle cells with fewer touching neighbours than this are ignored as noise; 1 keeps every cell |
| `SLAM_ARM_ZONE` | `0.0,0.2,0.48,0.66` | Strip beside each front corner treated as the robot's own arm; empty switches it off |
| `SLAM_TIGHT` | 1 | 0 switches off tight passes (fine planning through narrow gaps) |
| `SLAM_THIN_MAX` | 0.03 | Last resort for a tight pass: plan as if the base were up to this much narrower per side. It may touch. 0 switches it off |
| `SLAM_ODOMETRY` | 1 | 0 drives on the camera position alone, without the wheel odometry filter |
| `SLAM_ODO_LINEAR`, `SLAM_ODO_TURN` | 0.90, 0.95 | Scale applied to the wheels' reported distance and turning |
| `SLAM_CAMERA_AGE` | 0.3 | Assumed age of a camera position in seconds |
| `SLAM_CARRY_M`, `SLAM_CARRY_DEG`, `SLAM_CARRY_S` | 2.5, 540, 180 | How far, how much turning and how long the position is carried by motion tracking after the last picture match |

## Ports on the Mac

| Port | What is there |
|---|---|
| 8088 | The robot's live session (viewer, `meta.json`, `frame.jpg`), through an SSH tunnel |
| 8089 | The same session with the picture-matched position filled in |
| 8094 | Localization status page |
| 8093 | The target picker for `goto.sh` |
| 8091, 8092 | Labeling and reprocessed-map viewers |
| 8001 | Tunnel to the robot's control panel, used for Jog |

## On the robot

Everything below is read-only and is safe to run at any time. Replace `axol` with your `SLAM_ROBOT`.

```bash
ssh axol 'ls ~/almond_slam_runs'
```

```bash
ssh axol "pgrep -fl 'live_capture.py|zed_slam.py'"
```

```bash
ssh axol 'curl -k -s https://127.0.0.1:8001/api/op/status'
```

```bash
ssh axol 'curl -k -s https://127.0.0.1:8001/api/jog/state'
```

- `~/almond_slam_runs/<name>/` holds each scan's recording and `map.area`. `<name>_loc` is the working folder of a localization session and is recreated each time.
- `~/live_capture.py` is copied to the robot by `scan.sh` and `localize.sh` every time they start, so the robot always runs the version in this repository.
- The second command shows whether a camera session is running. Only one can run at a time.
- The third shows which Almond operation is running (`"command":"jog"` while `goto.sh` is in use). Jog and Teleoperation cannot run together, and Jog does not take the hand controller.
- The fourth shows the base's state under Jog, including any wheel fault.
- The scripts never need `sudo` on the robot.

## Test status of driving

- Three real drives worked in the test room at 0.05 m/s: two to labeled places and one to a picked spot and heading.
- Later real drives, one each: stopping and resuming for live obstacles; a tight pass (planned and followed for about 1.3 m); a drive that ended early when picture matching lost the position. One drive made contact with a person who stepped in front during a tight pass; the stop rule was changed afterwards (see [DRIVING.md](DRIVING.md)) and that change has only been tested in simulation.
- Not yet run on the robot: stopping for something that arrives during a tight pass, re-planning after a block, passing under overhangs, the narrower-base fallback, and the final turn after a tight pass.
- `./goto.sh --stop` and Ctrl+C while the robot is moving have not been exercised on the robot. Ctrl+C was tested in dry-run and zeros-only modes.
