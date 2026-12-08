"""Audit actual camera loss and GPS-denied LAND in the local simulation.

Do not equate a LAND command or a sender latch with a completed landing.
Check preserved input timestamps, sender events, receiver packets, GPS and
disarm telemetry together. Horizontal drift is reported, not hidden by success.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from integration.mavlink import mavutil
from simulation.export_truth import export


def stamps(path):
    return [
        int(row[0]) for row in csv.reader(Path(path).open()) if row and not row[0].startswith("#")
    ]


def audit(run):
    r = Path(run)
    fault = json.loads((r / "camera-outage.json").read_text())
    begin = fault["start_sensor_ns"]
    end = begin + round(fault["duration_s"] * 1e9)
    original = stamps(r / "sensors/mav0/cam0/data.csv")
    delivered = set(stamps(r / "fc-input/mav0/cam0/data.csv"))
    expected = [t for t in original if begin <= t < end]
    observed = json.loads((r / "fc-input/camera-outage-observed.json").read_text())[
        "dropped_stamps_ns"
    ]
    events = [json.loads(x) for x in (r / "odometry-send.jsonl").open()]
    losses = [x for x in events if x["event"] == "tracking_health" and x["state"] == "lost"]
    if len(losses) != 1:
        raise ValueError("expected one latched tracking loss")
    loss = losses[0]
    sent_after = [x for x in events if x["event"] == "sent" and x["wall_ns"] >= loss["wall_ns"]]
    flight = [json.loads(x) for x in (r / "flight-events.jsonl").open()]
    t = None
    loss_fc = None
    disarm_fc = None
    gps = []
    modes = []
    for e in flight:
        if e["event"] == "LOCAL_POSITION_NED":
            t = e["time_boot_ms"] * 0.001
        if e["event"] == "tracking_loss_observed":
            loss_fc = t
        if loss_fc is not None:
            if e["event"] == "GPS_RAW_INT":
                gps.append(e["fix_type"])
            if e["event"] == "HEARTBEAT":
                modes.append(e["custom_mode"])
                if not (e["base_mode"] & 128) and disarm_fc is None:
                    disarm_fc = t
    if loss_fc is None or disarm_fc is None:
        raise ValueError("missing loss/disarm evidence")
    reader = mavutil.mavlink_connection(str(r / "logs/00000001.BIN"))
    vision = []
    while (m := reader.recv_match(type=["VISP"])) is not None:
        if not m.Ign:
            vision.append(m.TimeUS * 1e-6)
    export(r / "sensors/world-poses.jsonl", r / "truth.csv")
    truth = np.loadtxt(r / "truth.csv", delimiter=",", comments="#")
    truth[:, 0] *= 1e-9
    offset = json.loads((r / "alignment.json").read_text())["clock_offset_us"] * 1e-6
    first = begin * 1e-9
    last = disarm_fc - offset
    if not truth[0, 0] <= first < last <= truth[-1, 0]:
        raise ValueError("truth does not cover fallback")
    point = np.array([np.interp(first, truth[:, 0], truth[:, k]) for k in (1, 2, 3)])
    section = truth[(truth[:, 0] >= first) & (truth[:, 0] <= last)]
    drift = np.linalg.norm(section[:, 1:3] - point[:2], axis=1)
    completed = any(e["event"] == "degraded_landing_complete" for e in flight) and any(
        e["event"] == "complete" for e in flight
    )
    codes = json.loads((r / "exit-codes.json").read_text())
    report = dict(
        scope="simulated fallback landing, not VIO recovery or hardware safety",
        requested_interval_sensor_s=[first, end * 1e-9],
        expected_missing_frames=len(expected),
        observed_missing_frames=len(observed),
        missing_frames_verified=bool(
            expected and expected == observed and not set(expected) & delivered
        ),
        camera_input_resumed=any(t >= end for t in delivered),
        latched_reason=loss["reason"],
        sent_estimates_after_latch=len(sent_after),
        loss_observed_fc_s=loss_fc,
        disarm_fc_s=disarm_fc,
        last_receiver_visual_packet_fc_s=max(vision) if vision else None,
        receiver_packets_after_loss_grace=sum(t > loss_fc + 0.5 for t in vision),
        gps_fix_values_after_loss=sorted(set(gps)),
        mode_ids_after_loss=sorted(set(modes)),
        fallback_duration_s=disarm_fc - loss_fc,
        max_horizontal_truth_displacement_m=float(drift.max()),
        final_imu_world_height_m=float(section[-1, 3]),
        completed_landing=completed,
        exit_codes=codes,
    )
    report["verified"] = bool(
        report["missing_frames_verified"]
        and report["camera_input_resumed"]
        and not sent_after
        and report["receiver_packets_after_loss_grace"] == 0
        and gps
        and max(gps) < 3
        and 9 in modes
        and completed
        and codes
        and all(code == 0 for code in codes.values())
        and not any(e["event"] == "failed" for e in flight)
    )
    (r / "camera-fallback-audit.json").write_text(json.dumps(report, indent=2) + "\n")
    return report


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("run")
    a = p.parse_args()
    result = audit(a.run)
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["verified"] else 1)
