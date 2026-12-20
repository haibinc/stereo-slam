#!/usr/bin/env python3
"""Convert a ZED ascii .ply (x y z [nx ny nz] r g b) into the viewer's cloud.bin + meta.json.

  python3 ply_to_bin.py map.ply [out_dir] [--note "text"]

cloud.bin = N*3 float32 positions, then N*3 uint8 colors.  Z is up, metres.
Drops the few far-flung outlier points so the view centres on the room.
"""
import json, sys, time
from pathlib import Path
import numpy as np

src = Path(sys.argv[1]); out = Path(sys.argv[2]) if len(sys.argv) > 2 and not sys.argv[2].startswith("--") else src.parent
note = sys.argv[sys.argv.index("--note") + 1] if "--note" in sys.argv else src.name
props, skip = [], 0
with open(src, "rb") as f:
    for i, line in enumerate(f):
        s = line.decode("ascii", "replace").strip()
        if s.startswith("property"): props.append(s.split()[-1])
        if s == "end_header": skip = i + 1; break
d = np.loadtxt(src, skiprows=skip, dtype=np.float32, ndmin=2)
xyz = d[:, [props.index(k) for k in ("x", "y", "z")]]
rgb = d[:, [props.index(k) for k in ("red", "green", "blue")]].astype(np.uint8)
# statistical outlier trim: keep points whose every coordinate is within the 0.2-99.8 percentile box
lo, hi = np.percentile(xyz, 0.2, axis=0), np.percentile(xyz, 99.8, axis=0)
keep = np.all((xyz >= lo) & (xyz <= hi), axis=1)
xyz, rgb = xyz[keep], rgb[keep]
out.mkdir(parents=True, exist_ok=True)
with open(out / "cloud.bin", "wb") as f:
    f.write(np.ascontiguousarray(xyz, np.float32).tobytes()); f.write(np.ascontiguousarray(rgb, np.uint8).tobytes())
(out / "meta.json").write_text(json.dumps({"state": "map", "version": int(time.time()), "note": note, "n": int(len(xyz))}))
ext = xyz.max(0) - xyz.min(0)
print(f"{len(xyz)} points  extent {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} m -> {out/'cloud.bin'}")
