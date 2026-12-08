"""Compare FC navigation with independent truth using only pre-switch alignment.

Truth is used for evaluation, never the estimator or the MAVLink sender. A rigid
unit-scale fit before the source switch removes arbitrary local-frame origins.
Later GPS-loss error is held out from that fit. This report does not alone prove
fusion: inspect the BIN's source selection, innovations and timeout evidence too.
"""

import argparse
import json
from pathlib import Path

import numpy as np

from evaluate_replay import errors, rigid_fit
from simulation.export_truth import export


def analyze(run):
    run = Path(run)
    alignment = json.loads((run / "alignment.json").read_text())
    offset = alignment["clock_offset_us"] * 1e-6
    events = []
    positions = []
    last_t = None
    for line in (run / "flight-events.jsonl").open():
        event = json.loads(line)
        if event["event"] == "LOCAL_POSITION_NED":
            last_t = event["time_boot_ms"] * 0.001
            positions.append([last_t, *[event[k] for k in ("x", "y", "z")]])
        elif last_t is not None:
            events.append(dict(event, time_s=last_t))

    def event_time(name):
        return next(e["time_s"] for e in events if e["event"] == name)

    switch = next(
        e["time_s"]
        for e in events
        if e["event"] == "source_command_accepted" and e["source_set"] == 2
    )
    takeoff = event_time("takeoff_reached")
    loss = event_time("gps_loss_observed")
    # Parameter readback marks the end of the deliberately disabled-GPS interval.
    restore = next(
        (
            e["time_s"]
            for e in events
            if e["event"] == "parameter_verified"
            and e.get("name") == "SIM_GPS_DISABLE"
            and e.get("value") == 0
        ),
        None,
    )
    end_denied = restore if restore is not None else positions[-1][0]
    truth_path = run / "truth.csv"
    export(run / "sensors/world-poses.jsonl", truth_path)
    gt = np.loadtxt(truth_path, delimiter=",", comments="#")
    gt[:, 0] *= 1e-9
    fc = np.asarray(positions)
    fc = fc[np.r_[True, np.diff(fc[:, 0]) > 0]]
    # The overlap's effective clock mapping is t_FC=t_VIO+offset.
    sim_t = fc[:, 0] - offset
    idx = np.searchsorted(gt[:, 0], sim_t)
    j = np.clip(idx, 1, len(gt) - 1)
    valid = (idx > 0) & (idx < len(gt)) & ((gt[j, 0] - gt[j - 1, 0]) < 0.02)
    fc = fc[valid]
    sim_t = sim_t[valid]
    truth = np.column_stack([np.interp(sim_t, gt[:, 0], gt[:, k]) for k in (1, 2, 3)])
    fit = (fc[:, 0] >= takeoff) & (fc[:, 0] < switch)
    if fit.sum() < 30:
        raise ValueError("insufficient pre-switch flight alignment")
    rotation, translation = rigid_fit(fc[fit, 1:4], truth[fit])
    estimate = fc[:, 1:4] @ rotation.T + translation
    error = np.linalg.norm(estimate - truth, axis=1)
    denied = (fc[:, 0] >= loss) & (fc[:, 0] < end_denied)
    if denied.sum() < 30:
        raise ValueError("insufficient GPS-loss evaluation")
    summary = dict(
        scope="FC position versus truth; unit scale; alignment frozen before source switch; clock offset includes state filtering",
        fit_samples=int(fit.sum()),
        fit_error=errors(error[fit]),
        gps_disabled_samples=int(denied.sum()),
        gps_disabled_observed_duration_s=end_denied - loss,
        gps_disabled_error=errors(error[denied]),
        source_switch_fc_time_s=switch,
        gps_loss_fc_time_s=loss,
        gps_restore_requested_fc_time_s=restore,
        flight_complete=any(e["event"] == "complete" for e in events),
        failed_events=[e for e in events if e["event"] == "failed"],
    )
    np.savetxt(
        run / "flight-errors.csv",
        np.column_stack([fc[:, 0], error]),
        delimiter=",",
        header="fc_time_s,position_error_m",
        comments="",
    )
    if (run / "transport-outage.json").exists():
        fault = json.loads((run / "transport-outage.json").read_text())
        begin = fault["start_fc_us"] * 1e-6
        end = begin + fault["duration_s"]
        interval = (fc[:, 0] >= begin) & (fc[:, 0] < end)
        recovery = (fc[:, 0] >= end) & (fc[:, 0] < end + 5)
        summary["transport_outage"] = dict(
            requested_fc_interval_s=[begin, end],
            samples=int(interval.sum()),
            error=errors(error[interval]) if interval.any() else None,
            recovery_5s_error=errors(error[recovery]) if recovery.any() else None,
        )
    (run / "flight-evaluation.json").write_text(json.dumps(summary, indent=2) + "\n")
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 1, figsize=(10, 8), layout="constrained")
    axes[0].plot(truth[:, 0], truth[:, 1], label="Gazebo truth")
    axes[0].plot(estimate[:, 0], estimate[:, 1], label="FC navigation, pre-switch alignment")
    axes[0].set(xlabel="World X (m)", ylabel="World Y (m)")
    axes[0].axis("equal")
    axes[0].legend()
    axes[1].plot(fc[:, 0], error, label="3D position error")
    axes[1].axvspan(loss, end_denied, alpha=0.2, color="orange", label="GPS disabled")
    if "transport_outage" in summary:
        begin, end = summary["transport_outage"]["requested_fc_interval_s"]
        axes[1].axvspan(begin, end, alpha=0.3, color="red", label="VIO-link outage")
    axes[1].axvline(switch, linestyle="--", color="gray", label="Source set 2 requested")
    axes[1].set(xlabel="FC time (s)", ylabel="Position error (m)")
    axes[1].legend()
    fig.savefig(run / "flight-evaluation.png", dpi=160)
    plt.close(fig)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("run")
    a = p.parse_args()
    analyze(a.run)
