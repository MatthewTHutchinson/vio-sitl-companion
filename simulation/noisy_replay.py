"""Replay the same images with a seeded IMU noise model for two estimators.

Noise parameters come from this run's explicit OpenVINS configuration, not from
measured hardware. White measurement noise scales as density/sqrt(dt); bias
random-walk increments scale as diffusion*sqrt(dt). Preserve the original run.
"""

import argparse
import hashlib
import json
import re
import shutil
import subprocess
from pathlib import Path

import numpy as np

from simulation.imu_baseline import run as run_imu


def main():
    ROOT = Path("/Volumes/Extreme-SSD-APFS/Development/vio-sitl")
    p = argparse.ArgumentParser()
    p.add_argument("run", type=Path)
    p.add_argument("--seed", type=int, default=42)
    a = p.parse_args()
    r = a.run.resolve()
    out = r / "noisy-replay"
    out.mkdir(exist_ok=False)
    shutil.copytree(r / "vio-config", out / "vio-config")
    imu_path = r / "sensors/mav0/imu0/data.csv"
    data = np.loadtxt(imu_path, delimiter=",", comments="#")
    text = (r / "vio-config/kalibr_imu_chain.yaml").read_text()

    def parameter(name):
        return float(re.search(r"^\s*" + name + r":\s*([\deE.+-]+)", text, re.M)[1])

    noise = {
        k: parameter(k)
        for k in [
            "gyroscope_noise_density",
            "gyroscope_random_walk",
            "accelerometer_noise_density",
            "accelerometer_random_walk",
        ]
    }
    dt = np.diff(data[:, 0]) * 1e-9
    if np.any(dt <= 0) or np.max(dt) > 0.02:
        raise ValueError("invalid sample spacing")
    dt = np.r_[np.median(dt), dt]
    rng = np.random.default_rng(a.seed)
    biases = []
    for columns, name in [(slice(1, 4), "gyroscope"), (slice(4, 7), "accelerometer")]:
        walk = rng.normal(size=(len(data), 3)) * noise[name + "_random_walk"] * np.sqrt(dt[:, None])
        walk[0] = 0
        bias = np.cumsum(walk, axis=0)
        white = (
            rng.normal(size=(len(data), 3)) * noise[name + "_noise_density"] / np.sqrt(dt[:, None])
        )
        data[:, columns] += bias + white
        biases.append(bias)
    imu_out = out / "sensors/mav0/imu0"
    imu_out.mkdir(parents=True)
    # Share immutable images/CSV; write only the new noisy IMU stream.
    (out / "sensors/mav0/cam0").symlink_to(r / "sensors/mav0/cam0", target_is_directory=True)
    np.savetxt(
        imu_out / "data.csv",
        data,
        delimiter=",",
        fmt=["%.0f"] + ["%.17g"] * 6,
        header="timestamp [ns],wx,wy,wz,ax,ay,az",
    )
    np.savetxt(
        out / "injected-bias.csv",
        np.column_stack([data[:, 0] * 1e-9, *biases]),
        delimiter=",",
        header="time_s,bgx,bgy,bgz,bax,bay,baz",
        comments="",
    )
    manifest = dict(
        seed=a.seed,
        noise=noise,
        scope="assumed stochastic noise model, not calibrated hardware",
        original_imu_sha256=hashlib.sha256(imu_path.read_bytes()).hexdigest(),
        noisy_imu_sha256=hashlib.sha256((imu_out / "data.csv").read_bytes()).hexdigest(),
        camera_source=str(r / "sensors/mav0/cam0"),
        truth_used_by_estimators=False,
    )
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    run_imu(out)
    command = [
        str(ROOT / "build/openvins/run_euroc_mono"),
        str(out / "vio-config/estimator_config.yaml"),
        str(out / "sensors/mav0"),
        str(out / "live-vio.csv"),
    ]
    with (out / "vio.log").open("w") as log:
        result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, timeout=300)
    (out / "execution.json").write_text(
        json.dumps(dict(command=command, exit_code=result.returncode), indent=2) + "\n"
    )
    if result.returncode:
        raise SystemExit("noisy VIO replay failed; inspect log")
    print(out)


if __name__ == "__main__":
    main()
