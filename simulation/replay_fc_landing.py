"""Isolate FC-IMU landing drift without changing the recorded images.

Cases change one factor from the FC shadow: substitute simulator IMU values
at the same timestamps, or allow stationary updates after initialization.
Original FC replay is retained as a reproducibility control. No truth is input.
"""

import argparse
import hashlib
import json
import shutil
import subprocess
from pathlib import Path

import numpy as np

from simulation.check_landing_drift import check

ROOT = Path("/Volumes/Extreme-SSD-APFS/Development/vio-sitl")


def run(source):
    source = Path(source).resolve()
    out = source / "landing-ablations"
    out.mkdir(exist_ok=False)
    fc = source / "fc-input/mav0/imu0/data.csv"
    sim = source / "sensors/mav0/imu0/data.csv"
    for case in ["fc-control", "sim-at-fc-times", "fc-stationary-updates"]:
        dest = out / case
        dest.mkdir()
        shutil.copytree(source / "fc-vio-config", dest / "config")
        (dest / "mav0/imu0").mkdir(parents=True)
        (dest / "mav0/cam0").symlink_to(source / "fc-input/mav0/cam0", target_is_directory=True)
        imu = dest / "mav0/imu0/data.csv"
        if case == "sim-at-fc-times":
            # Keep the FC sample count and timestamps; replace only measurements.
            # This tests sampling cadence separately from FC filtering/send delay.
            data = np.loadtxt(fc, delimiter=",", comments="#")
            direct = np.loadtxt(sim, delimiter=",", comments="#")
            if data[0, 0] < direct[0, 0] or data[-1, 0] > direct[-1, 0]:
                raise ValueError("simulator IMU does not cover FC timestamps")
            for j in range(1, 7):
                data[:, j] = np.interp(data[:, 0], direct[:, 0], direct[:, j])
            np.savetxt(
                imu,
                data,
                delimiter=",",
                fmt=["%.0f"] + ["%.17g"] * 6,
                header="timestamp,wx,wy,wz,ax,ay,az",
            )
        else:
            shutil.copyfile(fc, imu)
        config = dest / "config/estimator_config.yaml"
        if case == "fc-stationary-updates":
            text = config.read_text()
            old = "zupt_only_at_beginning: true"
            if text.count(old) != 1:
                raise ValueError("unexpected ZUPT config")
            config.write_text(text.replace(old, "zupt_only_at_beginning: false"))
        command = [
            str(ROOT / "build/openvins/run_euroc_mono"),
            str(config),
            str(dest / "mav0"),
            str(dest / "trajectory.csv"),
        ]
        manifest = dict(
            case=case,
            command=command,
            truth_input=False,
            original_fc_imu_sha256=hashlib.sha256(fc.read_bytes()).hexdigest(),
            replay_imu_sha256=hashlib.sha256(imu.read_bytes()).hexdigest(),
        )
        (dest / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        with (dest / "replay.log").open("w") as log:
            result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, timeout=180)
        (dest / "exit-code.json").write_text(json.dumps({"exit_code": result.returncode}) + "\n")
        if result.returncode:
            raise RuntimeError("replay failed: " + case)
        report = check(source, dest / "trajectory.csv")
        (dest / "landing-check.json").write_text(json.dumps(report, indent=2) + "\n")
        print(case, json.dumps(report), flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("run")
    a = p.parse_args()
    run(a.run)
