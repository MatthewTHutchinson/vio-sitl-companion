"""Export a recorded experiment for the ROS-free browser replay viewer.

OpenVINS is rerun to obtain real feature histories. Original flight telemetry
is retained separately: an offline degraded replay did not control that flight.
Truth is read only after estimation, for evaluation and coordinate alignment.
"""

import argparse
import bisect
import csv
import hashlib
import json
import math
import subprocess
from pathlib import Path

import numpy as np

from evaluate_replay import rigid_fit
from integration.mavlink import mavutil
from native_vio_adapter import convert_native
from tracking_health import TrackingHealth

ROOT = Path("/Volumes/Extreme-SSD-APFS/Development/vio-sitl")
CASES = {
    "baseline": "Baseline flight",
    "featureless": "Feature loss (5 s)",
    "moving-foreground": "Moving foreground (5 s)",
    "dim": "Dim lighting (5 s)",
}


def interpolate_truth(truth, t):
    i = np.searchsorted(truth[:, 0], t)
    if i == 0 or i >= len(truth) or truth[i, 0] - truth[i - 1, 0] > 0.02:
        return None
    return np.array([np.interp(t, truth[:, 0], truth[:, j]) for j in (1, 2, 3)])


def export(run, case):
    run = Path(run).resolve()
    root = run / "replay-viewer"
    out = root / case
    out.mkdir(parents=True, exist_ok=False)
    source = run if case == "baseline" else run / "visual-degradation" / case
    config = source / ("fc-vio-config" if case == "baseline" else "config")
    mav0 = source / ("fc-input/mav0" if case == "baseline" else "mav0")
    visual = out / "tracks"
    visual.mkdir()
    command = [
        str(ROOT / "build/openvins/run_euroc_mono"),
        str(config / "estimator_config.yaml"),
        str(mav0),
        str(out / "trajectory.csv"),
        "--viz-dir",
        str(visual),
    ]
    manifest = {
        "command": command,
        "case": case,
        "source": str(source),
        "binary_sha256": hashlib.sha256(Path(command[0]).read_bytes()).hexdigest(),
        "truth_used_by_estimator": False,
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    with (out / "export.log").open("w") as log:
        subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=True, timeout=300)
    alignment = json.loads((run / "alignment.json").read_text())
    offset = alignment["clock_offset_us"] * 1e-6
    # Flight milestones use the latest FC position timestamp, mapped to sensor
    # time with the recorded overlap offset. These are not new flight commands.
    events = []
    last_fc = None
    takeoff = None
    switch = None
    labels = {
        "takeoff_reached": "Takeoff",
        "gps_loss_observed": "GPS lost",
        "gps_recovery_requested": "GPS restored / source 1",
        "complete": "Flight complete",
        "tracking_loss_observed": "Tracking lost",
    }
    for line in (run / "flight-events.jsonl").open():
        event = json.loads(line)
        if event["event"] == "LOCAL_POSITION_NED":
            last_fc = event["time_boot_ms"] * 0.001 - offset
        if last_fc is None:
            continue
        if event["event"] == "takeoff_reached":
            takeoff = last_fc
        if event["event"] == "source_command_accepted" and event["source_set"] == 2:
            switch = last_fc
            events.append({"t": last_fc, "label": "ExternalNav selected"})
        if event["event"] in labels:
            events.append({"t": last_fc, "label": labels[event["event"]]})
    if takeoff is None or switch is None:
        raise ValueError("need completed pre-switch alignment flight")
    if case != "baseline":
        events.extend(
            [
                {"t": 80, "label": "Image degradation starts"},
                {"t": 85, "label": "Original images return"},
            ]
        )
    truth = np.loadtxt(run / "truth.csv", delimiter=",", comments="#")
    truth[:, 0] *= 1e-9
    rows = list(csv.DictReader((out / "trajectory.csv").open()))
    fit = []
    targets = []
    for row in rows:
        t = float(row["t_imu"])
        if row["initialized"] == "1" and takeoff <= t < switch:
            gt = interpolate_truth(truth, t)
            if gt is not None:
                fit.append([float(row[k]) for k in ("x", "y", "z")])
                targets.append(gt)
    if len(fit) < 30:
        raise ValueError("insufficient pre-switch alignment")
    rotation, translation = rigid_fit(np.array(fit), np.array(targets))
    # Decode recorded GPS and selected EKF core-0 source, rather than infer
    # receiver state from the sender's intentions.
    telemetry = []
    gps = None
    ekf_source = None
    reader = mavutil.mavlink_connection(str(run / "logs/00000001.BIN"))
    while (msg := reader.recv_match(type=["GPS", "XKFS"])) is not None:
        if msg.get_type() == "GPS":
            gps = int(msg.Status)
        elif msg.C == 0:
            ekf_source = int(msg.SS) + 1
        else:
            continue
        telemetry.append((msg.TimeUS * 1e-6 - offset, gps, ekf_source))
    times = [x[0] for x in telemetry]
    camera = {
        round(int(stamp) * 1e-3): name
        for stamp, name in csv.reader(
            line for line in (mav0 / "cam0/data.csv").open() if not line.startswith("#")
        )
    }
    frames = []
    health = TrackingHealth()
    raw_rows = {round(float(row["t_camera"]) * 1e6): row for row in rows}
    for line in (visual / "frames.jsonl").open():
        item = json.loads(line)
        t = item["t"]
        row = raw_rows[round(t * 1e6)]
        state_time = float(row["t_imu"])
        valid = row["initialized"] == "1" and math.isfinite(state_time)
        gt = interpolate_truth(truth, state_time if valid else t)
        p = None
        velocity = None
        uncertainty = None
        error = None
        reason = "Not initialized"
        accepted = False
        if valid:
            p = rotation @ np.array([float(row[k]) for k in ("x", "y", "z")]) + translation
            velocity = rotation @ np.array([float(row[k]) for k in ("vx", "vy", "vz")])
            uncertainty = [
                math.sqrt(float(row[k]))
                for k in ("position_variance_bound", "velocity_variance_bound")
            ]
            error = float(np.linalg.norm(p - gt)) if gt is not None else None
            try:
                convert_native(row, alignment, t)
                accepted = True
                reason = "Supported estimate"
            except (ValueError, KeyError) as e:
                reason = str(e)
            try:
                health.convert(row, alignment, t)
            except (ValueError, KeyError):
                pass
        i = bisect.bisect_right(times, t) - 1
        tele = telemetry[i] if i >= 0 else (None, None, None)
        current_features = item["tracks_time"] is not None and abs(item["tracks_time"] - t) < 1e-5
        features = []
        if current_features:
            for f in item["features"]:
                point = rotation @ np.array(f[4:7]) + translation
                features.append([*f[:4], *point.tolist()])
        frames.append(
            dict(
                t=t,
                image=item["image"],
                raw=camera[round(t * 1e6)],
                p=None if p is None else p.tolist(),
                truth=None if gt is None else gt.tolist(),
                velocity=None if velocity is None else velocity.tolist(),
                uncertainty=uncertainty,
                error=error,
                msckf=int(row["msckf_features"]),
                slam=int(row["slam_features"]),
                features=features,
                active_features_current=current_features,
                tracks_time=item["tracks_time"],
                has_history=item["has_history"],
                accepted=accepted,
                health=health.state,
                reason=health.reason or reason,
                gps=tele[1],
                source=tele[2],
                processing_ms=float(row["processing_ms"]),
            )
        )
    bounds = {"min": truth[:, 1:4].min(0).tolist(), "max": truth[:, 1:4].max(0).tolist()}
    data = dict(
        case=case,
        title=CASES[case],
        run=run.name,
        frames=frames,
        events=sorted(events, key=lambda x: x["t"]),
        alignment={
            "method": "Rigid SE3, unit scale, fit before ExternalNav switch",
            "fit_interval": [takeoff, switch],
            "scale": 1,
        },
        truth_bounds=bounds,
        telemetry_scope="Recorded original flight; quality/health are offline replay diagnostics",
        uncertainty_scope="Square root of conservative covariance block bound; model uncertainty, not measured error",
        original_flight=json.loads((run / "flight-evaluation.json").read_text()),
        raw_dir=str(mav0 / "cam0/data"),
    )
    (out / "data.json").write_text(json.dumps(data, separators=(",", ":"), allow_nan=False) + "\n")
    manifest.update(
        frames=len(frames),
        frames_with_active_points=sum(bool(f["features"]) for f in frames),
        alignment=data["alignment"],
    )
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(
        json.dumps(
            {
                "output": str(out),
                "frames": len(frames),
                "point_frames": manifest["frames_with_active_points"],
            }
        ),
        flush=True,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run")
    parser.add_argument("--case", choices=CASES, default="baseline")
    args = parser.parse_args()
    export(args.run, args.case)
