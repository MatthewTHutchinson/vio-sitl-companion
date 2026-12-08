"""Measure sensitivity to fixed wrong calibration, preserving recorded inputs.

Focal scale and IMU-camera rotation are independent cases. OpenVINS calibration
optimization remains disabled, so neither case silently estimates away the
injected error. These are controlled assumptions, not measured hardware faults.
"""

import argparse
import ast
import hashlib
import json
import re
import shutil
import subprocess
from pathlib import Path

import numpy as np

from evaluate_replay import evaluate

ROOT = Path("/Volumes/Extreme-SSD-APFS/Development/vio-sitl")


def perturb(text, case):
    if case == "control":
        return text
    if case == "focal-plus-5percent":
        match = re.search(r"intrinsics: (\[[^\n]+\])", text)
        if not match:
            raise ValueError("intrinsics not found")
        k = ast.literal_eval(match[1])
        k[0] *= 1.05
        k[1] *= 1.05
        return text[: match.start(1)] + str(k) + text[match.end(1) :]
    if case == "extrinsic-rotation-5deg":
        match = re.search(r"  T_imu_cam:\n((?:    - \[[^\n]+\]\n){4})", text)
        if not match:
            raise ValueError("IMU-camera transform not found")
        transform = np.array([ast.literal_eval(line.strip()[2:]) for line in match[1].splitlines()])
        angle = np.deg2rad(5)
        c, s = np.cos(angle), np.sin(angle)
        # Left multiplication rotates camera axes about IMU Z; keep the
        # measured lever arm fixed to isolate rotational miscalibration.
        transform[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ transform[:3, :3]
        replacement = "".join("    - " + str(row.tolist()) + "\n" for row in transform)
        return text[: match.start(1)] + replacement + text[match.end(1) :]
    raise ValueError("unknown calibration case")


def run(source):
    source = Path(source).resolve()
    base = source / "calibration-errors"
    base.mkdir(exist_ok=False)
    for case in ["control", "focal-plus-5percent", "extrinsic-rotation-5deg"]:
        dest = base / case
        dest.mkdir()
        shutil.copytree(source / "fc-vio-config", dest / "config")
        (dest / "mav0").symlink_to(source / "fc-input/mav0", target_is_directory=True)
        p = dest / "config/kalibr_imucam_chain.yaml"
        original = p.read_text()
        p.write_text(perturb(original, case))
        estimator = (dest / "config/estimator_config.yaml").read_text()
        for flag in ["calib_cam_extrinsics", "calib_cam_intrinsics"]:
            if not re.search(r"^" + flag + r": false\b", estimator, re.M):
                raise ValueError("calibration optimization must be disabled")
        cmd = [
            str(ROOT / "build/openvins/run_euroc_mono"),
            str(dest / "config/estimator_config.yaml"),
            str(dest / "mav0"),
            str(dest / "trajectory.csv"),
        ]
        manifest = dict(
            case=case,
            source_run=str(source),
            command=cmd,
            truth_input=False,
            original_calibration_sha256=hashlib.sha256(original.encode()).hexdigest(),
            modified_calibration_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),
        )
        (dest / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        with (dest / "replay.log").open("w") as log:
            result = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, timeout=180)
        (dest / "execution.json").write_text(json.dumps({"exit_code": result.returncode}) + "\n")
        if result.returncode:
            raise RuntimeError("calibration replay failed: " + case)
        evaluate(dest / "trajectory.csv", source / "truth.csv", dest / "evaluation")
        print(case, "complete", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("run")
    a = p.parse_args()
    run(a.run)
