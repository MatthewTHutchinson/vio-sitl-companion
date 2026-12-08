"""Measure live estimator backlog in simulation sample time, not wall-clock age.

A file tail is a development transport. This monitor compares the latest
received simulator IMU timestamp with the latest VIO state's measurement time.
It does not estimate physical camera/IMU latency or benchmark Orin hardware.
"""

import argparse
import csv
import math
import time
from pathlib import Path

from vio_source import source_paths


def last_line(path):
    if not path.exists():
        return None
    with path.open("rb") as f:
        f.seek(0, 2)
        size = f.tell()
        f.seek(max(0, size - 8192))
        data = f.read()
    lines = data.split(b"\n")[:-1]
    return lines[-1].decode() if lines else None


def main():
    p = argparse.ArgumentParser()
    p.add_argument("run")
    p.add_argument("--vio-source", choices=["direct", "fc"], default="direct")
    a = p.parse_args()
    r = Path(a.run)
    trajectory, imu = source_paths(r, a.vio_source)
    start = time.monotonic()
    header = None
    with (r / "live-age.csv").open("w") as f:
        writer = csv.writer(f)
        writer.writerow(
            ["wall_elapsed_s", "latest_imu_s", "vio_time_s", "age_s", "initialized", "visual_ready"]
        )
        while time.monotonic() - start < 400:
            try:
                if header is None and trajectory.exists():
                    with trajectory.open() as src:
                        header = src.readline().strip().split(",")
                    if "t_imu" not in header:
                        header = None
                il = last_line(imu)
                vl = last_line(trajectory)
                if il and vl and header and not il.startswith("#"):
                    row = dict(zip(header, next(csv.reader([vl]))))
                    it = int(il.split(",")[0]) * 1e-9
                    vt = float(row["t_imu"])
                    if math.isfinite(vt):
                        writer.writerow(
                            [
                                time.monotonic() - start,
                                it,
                                vt,
                                it - vt,
                                row["initialized"],
                                row["visual_ready"],
                            ]
                        )
                        f.flush()
            except (ValueError, KeyError):
                pass  # No complete state row yet.
            if (r / "sensors/capture.done").exists():
                break
            time.sleep(0.1)


if __name__ == "__main__":
    main()
