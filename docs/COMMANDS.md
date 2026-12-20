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

**This moves the robot.** Someone must be at the E-stop: it only knows the saved map and cannot see new obstacles or people.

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

## Test status of driving

- Three real drives worked in the test room at 0.05 m/s: two to labeled places and one to a picked spot and heading.
- `./goto.sh --stop` and Ctrl+C while the robot is moving have not been exercised on the robot. Ctrl+C was tested in dry-run and zeros-only modes.
