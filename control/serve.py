"""Read-only local report server. Only named assets and recorded frames are served."""

import argparse
import json
import mimetypes
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlsplit


def main():
    p = argparse.ArgumentParser()
    p.add_argument("report")
    p.add_argument("--port", type=int, default=8791)
    a = p.parse_args()
    data = json.loads((Path(a.report) / "data.json").read_text())
    assets = Path(__file__).parent
    allowed = {str(i): {f["image"] for f in r["frames"]} for i, r in enumerate(data["runs"])}

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            path = unquote(urlsplit(self.path).path)
            file = None
            if path == "/data.json":
                body = json.dumps(data).encode()
                mime = "application/json"
            else:
                if path in ["/", "/comparison.js", "/comparison.css"]:
                    file = assets / ({"/": "comparison.html"}.get(path, path[1:]))
                elif path.startswith("/image/"):
                    parts = path.split("/")
                    if len(parts) == 4 and parts[2] in allowed and parts[3] in allowed[parts[2]]:
                        file = (
                            Path(data["runs"][int(parts[2])]["run"])
                            / "sensors/mav0/cam0/data"
                            / parts[3]
                        )
                if file is None or not file.is_file():
                    self.send_error(404)
                    return
                body = file.read_bytes()
                mime = mimetypes.guess_type(file.name)[0] or "application/octet-stream"
            self.send_response(200)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    print(f"Controller comparison: http://127.0.0.1:{a.port}", flush=True)
    ThreadingHTTPServer(("127.0.0.1", a.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
