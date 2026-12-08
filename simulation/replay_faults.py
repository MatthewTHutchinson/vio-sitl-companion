"""Repeatable sensor faults on a preserved flight recording, without flight control.

Compare a clean replay, missing camera frames, and incorrectly stamped frames.
All cases share the same seeded noisy IMU and the same calibration. A timestamp
error changes sensor association; it is NOT a simulated delivery/network delay.
"""

import argparse
import csv
import hashlib
import json
import shutil
import subprocess
from pathlib import Path


def main():
    ROOT = Path("/Volumes/Extreme-SSD-APFS/Development/vio-sitl")
    p = argparse.ArgumentParser()
    p.add_argument("run", type=Path)
    a = p.parse_args()
    r = a.run.resolve()
    base = r / "fault-replays"
    base.mkdir(exist_ok=False)
    source = r / "noisy-replay"
    if not (source / "execution.json").exists():
        raise SystemExit("first generate the seeded noisy replay")
    with (r / "sensors/mav0/cam0/data.csv").open() as f:
        rows = [row for row in csv.reader(f) if row and not row[0].startswith("#")]
    scenarios = [
        dict(name="control", start_s=70.0, end_s=72.0, drop=False, offset_s=0.0),
        dict(name="camera-dropout-2s", start_s=70.0, end_s=72.0, drop=True, offset_s=0.0),
        dict(name="camera-clock-plus-50ms", start_s=65.0, end_s=100.0, drop=False, offset_s=0.05),
    ]
    # A permanent clock step at 65 s remains in force thereafter; reverting would
    # duplicate a timestamp at a 20 Hz frame rate. end_s marks the analysis window.
    for scenario in scenarios:
        out = base / scenario["name"]
        (out / "mav0/cam0").mkdir(parents=True)
        (out / "mav0/cam0/data").symlink_to(r / "sensors/mav0/cam0/data", target_is_directory=True)
        (out / "mav0/imu0").symlink_to(source / "sensors/mav0/imu0", target_is_directory=True)
        shutil.copytree(r / "vio-config", out / "config")
        written = []
        removed = []
        for stamp, image in rows:
            t = int(stamp) * 1e-9
            if scenario["drop"] and scenario["start_s"] <= t < scenario["end_s"]:
                removed.append(int(stamp))
                continue
            shifted = int(stamp) + (
                round(scenario["offset_s"] * 1e9) if t >= scenario["start_s"] else 0
            )
            written.append([shifted, image])
        with (out / "mav0/cam0/data.csv").open("w") as f:
            f.write("#timestamp [ns],filename\n")
            csv.writer(f).writerows(written)
        command = [
            str(ROOT / "build/openvins/run_euroc_mono"),
            str(out / "config/estimator_config.yaml"),
            str(out / "mav0"),
            str(out / "trajectory.csv"),
        ]
        manifest = dict(
            scenario,
            source_run=str(r),
            input_images=len(rows),
            delivered_images=len(written),
            removed_frames=len(removed),
            imu_source=str(source / "sensors/mav0/imu0/data.csv"),
            imu_sha256=hashlib.sha256(
                (source / "sensors/mav0/imu0/data.csv").read_bytes()
            ).hexdigest(),
            command=command,
            binary_sha256=hashlib.sha256(Path(command[0]).read_bytes()).hexdigest(),
            truth_used_by_estimator=False,
            clock_error_persists=scenario["offset_s"] != 0,
        )
        (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        with (out / "replay.log").open("w") as log:
            result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, timeout=300)
        (out / "execution.json").write_text(
            json.dumps(dict(exit_code=result.returncode), indent=2) + "\n"
        )
        print(scenario["name"], result.returncode, flush=True)
        if result.returncode:
            raise SystemExit("replay failed; preserve logs and inspect before proceeding")


if __name__ == "__main__":
    main()
