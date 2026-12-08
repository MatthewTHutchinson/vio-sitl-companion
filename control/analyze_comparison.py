"""Build a local comparison from two completed flights, with held-out truth.

The primary score is reference versus FC estimate (what each controller saw).
Truth scores use known Gazebo ENU -> NED axes and a pre-controller translation
and effective clock fit. No rotation, scale, or test-trajectory fit is allowed.
"""

import argparse
import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from simulation.export_truth import export


def load(run):
    run = Path(run)
    config = json.loads((run / "controller-config.json").read_text())
    events = [json.loads(x) for x in (run / "flight-events.jsonl").read_text().splitlines()]
    if not any(e["event"] == "complete" for e in events) or any(
        e["event"] == "failed" for e in events
    ):
        raise ValueError("flight not successfully completed")
    frames = [json.loads(x) for x in (run / "controller.jsonl").read_text().splitlines()]
    start = next(e["fc_time_s"] for e in events if e["event"] == "comparison_start")
    export(run / "sensors/world-poses.jsonl", run / "truth.csv")
    gt = np.loadtxt(run / "truth.csv", delimiter=",", comments="#")
    gt[:, 0] *= 1e-9
    # Gazebo plugin explicitly rotates world ENU to NED: N=y, E=x, D=-z.
    truth = gt[:, [2, 1, 3]] * np.array([1, 1, -1])
    pre = np.array(
        [
            [e["time_boot_ms"] * 0.001, e["x"], e["y"], e["z"]]
            for e in events
            if e["event"] == "LOCAL_POSITION_NED" and e["time_boot_ms"] * 0.001 < start
        ]
    )
    pre = pre[np.r_[True, np.diff(pre[:, 0]) > 0]]
    # Fit on the takeoff/settling window only, without using comparison data.
    pre = pre[
        (pre[:, 0] > start - 13) & (pre[:, 0] > gt[0, 0] + 0.6) & (pre[:, 0] < gt[-1, 0] - 0.6)
    ]
    if len(pre) < 30 or np.ptp(pre[:, 3]) < 0.3:
        raise ValueError("insufficient moving preflight clock-fit data")
    best = None
    for offset in np.linspace(-0.5, 0.5, 201):
        sampled = np.column_stack(
            [np.interp(pre[:, 0] + offset, gt[:, 0], truth[:, j]) for j in range(3)]
        )
        shift = np.mean(pre[:, 1:] - sampled, axis=0)
        rmse = float(np.sqrt(np.mean(np.sum((sampled + shift - pre[:, 1:]) ** 2, axis=1))))
        if best is None or rmse < best[0]:
            best = (rmse, offset, shift)
    fit_rmse, offset, shift = best
    if abs(offset) >= 0.499:
        raise ValueError("clock fit reached search boundary")
    cams = np.loadtxt(run / "sensors/mav0/cam0/data.csv", delimiter=",", comments="#", dtype=str)
    cam_t = cams[:, 0].astype(float) * 1e-9
    for f in frames:
        sim_t = f["fc_time_s"] + offset
        j = np.searchsorted(gt[:, 0], sim_t)
        if not 0 < j < len(gt) or gt[j, 0] - gt[j - 1, 0] > 0.02:
            raise ValueError("missing truth coverage")
        f["truth"] = (
            np.array([np.interp(sim_t, gt[:, 0], truth[:, j]) for j in range(3)]) + shift
        ).tolist()
        f["estimate_error"] = float(np.linalg.norm(np.array(f["p"]) - f["pd"]))
        f["truth_error"] = float(np.linalg.norm(np.array(f["truth"]) - f["pd"]))
        f["velocity_error"] = float(np.linalg.norm(np.array(f["v"]) - f["vd"]))
        k = int(np.argmin(abs(cam_t - sim_t)))
        f["image"] = cams[k, 1]
        f["image_time_error_s"] = float(cam_t[k] - sim_t)

    def rmse(key):
        return float(np.sqrt(np.mean([f[key] ** 2 for f in frames])))

    commands = [f["command"] for f in frames if f["command"]]
    summary = dict(
        estimate_tracking_rmse_m=rmse("estimate_error"),
        truth_tracking_rmse_m=rmse("truth_error"),
        estimated_velocity_rmse_mps=rmse("velocity_error"),
        max_truth_error_m=max(f["truth_error"] for f in frames),
        max_dt_s=max(f["dt"] for f in frames),
        saturated_fraction=float(np.mean([c["saturated"] for c in commands])) if commands else None,
        observed_control_hz=float(1 / np.median([f["dt"] for f in frames])),
        complete=True,
        clock_fit=dict(
            sim_equals_fc_plus_s=offset,
            translation_ned_m=shift.tolist(),
            preflight_rmse_m=fit_rmse,
            interval_fc_s=[float(pre[0, 0]), float(pre[-1, 0])],
            scope="effective pre-controller fit; not independent sensor-clock calibration",
        ),
    )
    return dict(
        run=str(run),
        config=config,
        summary=summary,
        frames=frames,
        source_sha256=json.loads((run / "manifest.json").read_text())["source_sha256"],
    )


def main():
    p = argparse.ArgumentParser()
    p.add_argument("native")
    p.add_argument("custom")
    p.add_argument("output")
    a = p.parse_args()
    runs = [load(a.native), load(a.custom)]
    if [r["config"]["controller"] for r in runs] != ["native", "custom"]:
        raise ValueError("expected native then custom")
    for key in ["side_m", "leg_seconds", "hold_seconds", "rate_hz", "navigation", "reference"]:
        if runs[0]["config"][key] != runs[1]["config"][key]:
            raise ValueError("comparison mismatch: " + key)
    for rel in ["control/outer_loop.py"]:
        if (Path(a.native) / "source" / rel).read_bytes() != (
            Path(a.custom) / "source" / rel
        ).read_bytes():
            raise ValueError("controller implementation changed between paired runs")
    scene = Path(a.native) / "source/world.sdf"
    if scene.read_bytes() != (Path(a.custom) / "source/world.sdf").read_bytes():
        raise ValueError("scene changed between flights")
    patches = []
    for model in ET.parse(scene).getroot().find("world").findall("model"):
        if model.get("name", "").startswith(("patch", "landmark")):
            pose = list(map(float, model.findtext("pose").split()))
            patches.append(dict(name=model.get("name"), enu=pose[:3]))
    result = dict(
        runs=runs,
        patches=patches,
        scene_sha256=hashlib.sha256(scene.read_bytes()).hexdigest(),
        scope="Two GPS/EKF3 flights; one run per controller, no VIO or GPS-denial claim. Native position-only versus custom PD/feedforward/integral controller.",
    )
    out = Path(a.output)
    out.mkdir(exist_ok=False)
    (out / "data.json").write_text(json.dumps(result, allow_nan=False))
    (out / "summary.json").write_text(
        json.dumps({r["config"]["controller"]: r["summary"] for r in runs}, indent=2)
    )
    print((out / "summary.json").read_text())


if __name__ == "__main__":
    main()
