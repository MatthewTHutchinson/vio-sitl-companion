"""Run existing native ORB-SLAM3 as a camera-only, loop-closure-disabled baseline.

No IMU, GPS, VIO state, or ground truth is supplied. The output has arbitrary
monocular scale. Reuse the existing SSD binary without changing Perception Lab.
"""

import argparse
import ast
import csv
import hashlib
import json
import os
import re
import subprocess
from pathlib import Path


def main():
    p = argparse.ArgumentParser()
    p.add_argument("run", type=Path)
    a = p.parse_args()
    r = a.run.resolve()
    out = r / "camera-only"
    out.mkdir(exist_ok=False)
    orb = Path("/Volumes/Extreme-SSD-APFS/Development/PerceptionLab/upstream/ORB_SLAM3-macos")
    binary = orb / "Examples/Monocular/mono_euroc"
    vocabulary = orb / "Vocabulary/ORBvoc.txt"
    calibration = (r / "vio-config/kalibr_imucam_chain.yaml").read_text()

    def vector(key):
        return ast.literal_eval(re.search(r"^\s*" + key + r":\s*(\[.*\])", calibration, re.M)[1])

    fx, fy, cx, cy = map(float, vector("intrinsics"))
    width, height = vector("resolution")
    config = (orb / "Examples/Monocular/EuRoC.yaml").read_text()
    values = {
        "Camera1.fx": fx,
        "Camera1.fy": fy,
        "Camera1.cx": cx,
        "Camera1.cy": cy,
        "Camera1.k1": 0.0,
        "Camera1.k2": 0.0,
        "Camera1.p1": 0.0,
        "Camera1.p2": 0.0,
        "Camera.width": width,
        "Camera.height": height,
        "Camera.newWidth": width,
        "Camera.newHeight": height,
    }
    for key, value in values.items():
        config = re.sub(r"^" + re.escape(key) + r":.*$", f"{key}: {value}", config, flags=re.M)
    config += "\n# Disable loop closure so this baseline measures camera-only odometry drift.\nloopClosing: 0\n"
    (out / "camera.yaml").write_text(config)
    with (r / "sensors/mav0/cam0/data.csv").open() as f:
        times = [row[0] for row in csv.reader(f) if row and not row[0].startswith("#")]
    (out / "timestamps.txt").write_text("\n".join(times) + "\n")
    patch = subprocess.check_output(["git", "-C", str(orb), "diff"])
    (out / "source.patch").write_bytes(patch)
    env = os.environ.copy()
    env["DYLD_LIBRARY_PATH"] = ":".join(
        str(x)
        for x in [
            orb / "lib",
            orb / "Thirdparty/g2o/lib",
            orb / "Thirdparty/DBoW2/lib",
            orb.parent.parent / "native/lib",
        ]
    )
    command = [
        str(binary),
        str(vocabulary),
        str(out / "camera.yaml"),
        str(r / "sensors"),
        str(out / "timestamps.txt"),
    ]
    manifest = dict(
        command=command,
        input_images=len(times),
        imu_used=False,
        truth_used=False,
        loop_closure=False,
        upstream_revision=subprocess.check_output(
            ["git", "-C", str(orb), "rev-parse", "HEAD"], text=True
        ).strip(),
        binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
        patch_sha256=hashlib.sha256(patch).hexdigest(),
        calibration_sha256=hashlib.sha256((out / "camera.yaml").read_bytes()).hexdigest(),
    )
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    with (out / "run.log").open("w") as log:
        result = subprocess.run(
            command, cwd=out, env=env, stdout=log, stderr=subprocess.STDOUT, timeout=600
        )
    trajectory = out / "CameraTrajectory.txt"
    status = dict(
        exit_code=result.returncode,
        retained_frames=len(trajectory.read_text().splitlines()) if trajectory.exists() else 0,
        input_frames=len(times),
    )
    (out / "execution.json").write_text(json.dumps(status, indent=2) + "\n")
    print(json.dumps(status))
    if result.returncode or status["retained_frames"] < 2:
        raise SystemExit("camera-only baseline failed; inspect retained log")


if __name__ == "__main__":
    main()
