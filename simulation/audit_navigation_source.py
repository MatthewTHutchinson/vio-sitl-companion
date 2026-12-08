"""Reconstruct each transmitted estimate from the selected recorded VIO stream.

This checks estimator provenance, not EKF fusion or the runtime freshness gate.
Use receiver BIN/source/innovation evidence and trajectory error alongside it.
"""

import argparse
import csv
import hashlib
import json
import sys
from pathlib import Path

from native_vio_adapter import convert_native
from vio_source import source_paths, validate_alignment_source


def audit(run):
    run = Path(run)
    selection = json.loads((run / "navigation-source.json").read_text())
    source = selection["vio_source"]
    trajectory, imu = source_paths(run, source)
    alignment = json.loads((run / "alignment.json").read_text())
    validate_alignment_source(alignment, source)
    captured = (run / "alignment-input/live-vio.csv").read_bytes()
    original = trajectory.read_bytes()
    alignment_matches = (
        original.startswith(captured)
        and hashlib.sha256(captured).hexdigest() == alignment["source_sha256"]["live-vio.csv"]
    )
    states = {}
    for row in csv.DictReader(trajectory.open()):
        if row["initialized"] == "1":
            stamp = round(float(row["t_imu"]) * 1e6) + alignment["clock_offset_us"]
            if stamp in states:
                raise ValueError("ambiguous repeated state timestamp")
            states[stamp] = row
    count = 0
    mismatches = []
    last = -1
    for line in (run / "odometry-send.jsonl").open():
        event = json.loads(line)
        if event["event"] != "sent":
            continue
        estimate = event["estimate"]
        stamp = estimate["time_us"]
        count += 1
        row = states.get(stamp)
        if row is None or stamp <= last:
            mismatches.append({"time_us": stamp, "reason": "missing or nonmonotonic state"})
        else:
            # Replay the deterministic frame/covariance conversion. Freshness
            # is deliberately not inferred from a completed recording.
            expected = convert_native(row, alignment, float(row["t_imu"]))
            if expected != estimate:
                mismatches.append({"time_us": stamp, "reason": "converted estimate differs"})
        last = stamp
    return dict(
        vio_source=source,
        trajectory=str(trajectory),
        imu_watermark=str(imu),
        alignment_input_matches_selected_stream=alignment_matches,
        transmitted_estimates=count,
        mismatches=mismatches,
        provenance_verified=bool(alignment_matches and count and not mismatches),
        scope="Sender provenance only; does not prove receiver fusion or runtime freshness",
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("run")
    a = p.parse_args()
    report = audit(a.run)
    text = json.dumps(report, indent=2) + "\n"
    (Path(a.run) / "navigation-source-audit.json").write_text(text)
    print(text)
    sys.exit(0 if report["provenance_verified"] else 1)
