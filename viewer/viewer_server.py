#!/usr/bin/env python3
"""Serve a scan folder for viewer.html and let it save labels.json and goal.json (a picked target pose).
   python3 viewer_server.py <folder> [port]      (localhost only)"""
import json, os, sys, urllib.request
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

folder = os.path.abspath(sys.argv[1]); port = int(sys.argv[2]) if len(sys.argv) > 2 else 8091

class H(SimpleHTTPRequestHandler):
    def __init__(self, *a, **k): super().__init__(*a, directory=folder, **k)
    def log_message(self, *a): pass
    def end_headers(self):
        self.send_header("Cache-Control", "no-store"); super().end_headers()
    def do_GET(self):
        if self.path.split("?")[0] != "/live_meta.json": return super().do_GET()
        try:   # the running localization session's position, if there is one (so the picker can show the robot)
            body = b"{}"
            for port in (8089, 8088):   # the picture-matching feed if it is running, else the robot's own
                try:
                    with urllib.request.urlopen(f"http://127.0.0.1:{port}/meta.json", timeout=1) as r: body = r.read(); break
                except Exception: pass
        except Exception: body = b"{}"
        self.send_response(200); self.send_header("Content-Type", "application/json"); self.end_headers(); self.wfile.write(body)
    def do_POST(self):
        if self.path.split("?")[0] == "/goal.json":
            try:
                g = json.loads(self.rfile.read(min(int(self.headers.get("Content-Length", 0)), 10000)))
                goal = {"x": round(float(g["x"]), 3), "y": round(float(g["y"]), 3), "heading_deg": round(float(g["heading_deg"]), 1)}
                if not all(abs(v) < 1000 for v in goal.values()): raise ValueError("out of range")
                tmp = os.path.join(folder, "goal.json.tmp")
                with open(tmp, "w") as f: json.dump(goal, f)
                os.replace(tmp, os.path.join(folder, "goal.json"))
                self.send_response(200); self.end_headers(); self.wfile.write(b"ok")
            except Exception as e:
                self.send_error(400, str(e))
            return
        if self.path.split("?")[0] != "/labels.json": self.send_error(404); return
        try:
            n = int(self.headers.get("Content-Length", 0))
            if n > 1_000_000: raise ValueError("too big")
            data = json.loads(self.rfile.read(n))
            labels = [{"name": str(b["name"])[:60], "min": [float(x) for x in b["min"]][:3], "max": [float(x) for x in b["max"]][:3]}
                      for b in data["labels"]]
            tmp = os.path.join(folder, "labels.json.tmp")
            with open(tmp, "w") as f: json.dump({"labels": labels}, f, indent=1)
            os.replace(tmp, os.path.join(folder, "labels.json"))
            self.send_response(200); self.end_headers(); self.wfile.write(b"ok")
        except Exception as e:
            self.send_error(400, str(e))

print(f"viewer: http://localhost:{port}/viewer.html   (folder {folder}, Ctrl+C to stop)")
ThreadingHTTPServer(("127.0.0.1", port), H).serve_forever()
