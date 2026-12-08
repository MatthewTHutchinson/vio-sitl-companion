"""Serve only this viewer and explicitly exported replay assets on loopback.

No ROS, remote CDN, arbitrary filesystem browser or uploaded telemetry needed.
Raw images are resolved from each export's recorded input directory.
"""

import argparse
import json
import mimetypes
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlsplit


def serve(run, port):
    root = Path(run).resolve() / "replay-viewer"
    assets = Path(__file__).resolve().parent
    replays = {}
    for folder in sorted(root.iterdir()):
        if (folder / "data.json").is_file():
            replays[folder.name] = json.loads((folder / "data.json").read_text())
    if not replays:
        raise ValueError("No exports. Run viewer/export_replay.py first.")

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            path = unquote(urlsplit(self.path).path)
            parts = path.strip("/").split("/")
            if path == "/api/replays":
                payload = [
                    dict(id=k, title=v["title"], run=v["run"], frames=len(v["frames"]))
                    for k, v in replays.items()
                ]
                return self.send_bytes(json.dumps(payload).encode(), "application/json")
            if len(parts) == 2 and parts[0] == "data" and parts[1] in replays:
                data = dict(replays[parts[1]])
                data.pop("raw_dir", None)
                return self.send_bytes(
                    json.dumps(data, separators=(",", ":")).encode(), "application/json"
                )
            if (
                len(parts) == 4
                and parts[0] == "image"
                and parts[1] in replays
                and parts[2] in ("tracks", "raw")
            ):
                case, kind, name = parts[1:]
                data = replays[case]
                allowed = {f["image" if kind == "tracks" else "raw"] for f in data["frames"]}
                if name not in allowed:
                    return self.send_error(404)
                parent = root / case / "tracks" if kind == "tracks" else Path(data["raw_dir"])
                file = parent / name
            elif path in ("/", "/index.html", "/app.js", "/style.css"):
                file = assets / ("index.html" if path == "/" else path[1:])
            else:
                return self.send_error(404)
            if not file.is_file():
                return self.send_error(404)
            self.send_bytes(
                file.read_bytes(), mimetypes.guess_type(file.name)[0] or "application/octet-stream"
            )

        def send_bytes(self, body, content_type):
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    print(f"VIO Replay: http://127.0.0.1:{server.server_port} ({len(replays)} replays)", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("run")
    p.add_argument("--port", type=int, default=8790)
    a = p.parse_args()
    serve(a.run, a.port)
