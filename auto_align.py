"""Validate same-session GPS overlap when the flight script requests alignment."""

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

from vio_source import source_paths


def main():
    p = argparse.ArgumentParser()
    p.add_argument("run")
    p.add_argument("--vio-source", choices=["direct", "fc"], default="direct")
    a = p.parse_args()
    r = Path(a.run)
    end = time.monotonic() + 300
    while not (r / "alignment.request").exists():
        if time.monotonic() > end:
            raise SystemExit("alignment request timeout")
        if (r / "sensors/capture.done").exists():
            raise SystemExit("capture ended before alignment")
        time.sleep(0.1)
    d = r / "alignment-input"
    d.mkdir()
    trajectory, _ = source_paths(r, a.vio_source)
    for source, name in [
        (trajectory, "live-vio.csv"),
        (r / "fc-observations.jsonl", "fc-observations.jsonl"),
    ]:
        data = source.read_bytes()
        (d / name).write_bytes(data[: data.rfind(b"\n") + 1])
    (d / "source.json").write_text(
        json.dumps({"vio_source": a.vio_source, "trajectory": str(trajectory)}, indent=2) + "\n"
    )
    subprocess.run(
        [sys.executable, str(Path(__file__).with_name("align_vio_fc.py")), str(d)], check=True
    )
    result = json.loads((d / "alignment-candidate.json").read_text())
    if not result["validated"]:
        raise SystemExit("GPS-overlap validation failed")
    result["vio_source"] = a.vio_source
    (r / "alignment.tmp").write_text(json.dumps(result, indent=2) + "\n")
    (r / "alignment.tmp").replace(r / "alignment.json")


if __name__ == "__main__":
    main()
