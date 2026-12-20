# How to scan a room with Almond's ZED X Mini (handheld)

## The short answer: one full lap, not repeated passes

A room model needs **every surface seen once, well** — a full 360° lap. Scanning the same wall
several times adds almost nothing, and if tracking drifts between passes you get a blurry "double wall".
Go around once, slowly, and come back to where you started.

## Where to stand and how to move

The camera measures depth well from **0.5 m to about 3 m**, and the map ignores anything past 4 m.
So don't stand in the middle and spin — far walls come out noisy or missing.

1. **Put Jelly near the middle of the room** so the cable reaches everywhere. Turn the base as you go.
2. **Start facing a busy, textured spot** (shelves, couch, plant) about 1.5–2 m away. Hold still 2 seconds.
3. **Walk the room in a ring, facing outward at the walls**, about **1.5–2 m from each wall**.
   Sidestep along the wall with the camera pointed at it — like painting the wall with the camera.
4. **At each corner, turn slowly** (take ~3 seconds for a 90° turn) and keep going along the next wall.
5. **Keep a third of the last view in frame** as you move on. Never jump to a totally new view.
6. **Finish on your starting view** and hold 2–3 seconds. This "closes the loop" and straightens the whole map.
7. **Optional second lap, camera tilted ~30° down**, for the floor, table tops and couch seats.

## Speed

- Walking: about **1 metre every 3–4 seconds**. Slower than feels natural.
- Turning: a quarter turn takes **3 seconds or more**.
- No quick swings, no shaking. Blur = lost tracking = streaks in the map.

## Watch the live 3D view while you scan

- **Badge green (OK)** — keep going.
- **Badge amber/red** — stop. Point back at the last area that was working until it goes green, then continue slower.
- **See a hole in the 3D map?** Go back and sweep that spot now, while the neighbouring area is still in view.
- The **red line** is your path; the **green dot** is the camera. If the dot jumps, tracking slipped — return to a mapped area.

## Things that map badly (and what to do)

| Problem surface | Why | What to do |
|---|---|---|
| Blank white walls | nothing for the camera to match | keep a furniture edge, door frame or picture in frame too |
| Windows, blinds, mirrors, TV screens, glass | reflections / repeating stripes give false depth | sweep past them steadily, don't linger; expect holes |
| Bright window behind a dark room | exposure swings | close blinds or turn lights on |
| People or pets moving | they get baked into the map | keep the room still |
| Very close objects (< 0.4 m) | too near for stereo | step back |

## Cable care

The camera stays plugged into Jelly by its GMSL cable. Keep slack, don't tug the connector, and
roll or turn the base rather than stretching the cable.

## After the scan

The live map is the quick version. The scan is also recorded, and it gets **reprocessed afterwards at
higher quality** (better depth, finer detail), so the final model is sharper than what you saw live.
