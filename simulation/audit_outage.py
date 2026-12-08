"""Check that a requested simulated VIO-link outage actually reached the FC.

Combine receiver-side DataFlash packet gaps, EKF source selection, GPS reception,
flight events, and independent trajectory error. Sender intent is insufficient.
"""

import argparse
import json
from pathlib import Path

import numpy as np

from integration.mavlink import mavutil


def main():
    p = argparse.ArgumentParser()
    p.add_argument("run", type=Path)
    a = p.parse_args()
    r = a.run
    fault = json.loads((r / "transport-outage.json").read_text())
    start = fault["start_fc_us"] * 1e-6
    end = start + fault["duration_s"]
    reader = mavutil.mavlink_connection(str(r / "logs/00000001.BIN"))
    vision = []
    sources = {}
    ekf = {}
    messages = []
    while (m := reader.recv_match(type=["VISP", "XKFS", "XKF4", "MSG"])) is not None:
        d = m.to_dict()
        t = d["TimeUS"] * 1e-6
        if m.get_type() == "VISP" and not d["Ign"]:
            vision.append(t)
        if start <= t < end:
            if m.get_type() == "XKFS":
                sources.setdefault(str(d["C"]), []).append(d["SS"])
            if m.get_type() == "XKF4":
                ekf.setdefault(str(d["C"]), []).append(d)
        if m.get_type() == "MSG" and start - 1 <= t < end + 10:
            messages.append(d)
    v = np.array(vision)
    gaps = np.diff(v)
    overlap = (v[:-1] < end + 0.5) & (v[1:] > start - 0.5)
    if not overlap.any():
        raise ValueError("no receiver-side visual packet coverage around fault")
    index = np.where(overlap)[0][np.argmax(gaps[overlap])]
    observed = [float(v[index]), float(v[index + 1])]
    last_t = None
    gps = []
    modes = []
    health = []
    events = []
    for line in (r / "flight-events.jsonl").open():
        e = json.loads(line)
        if e["event"] == "LOCAL_POSITION_NED":
            last_t = e["time_boot_ms"] * 0.001
        if e["event"] in ["failed", "complete", "transport_recovery_observed"]:
            events.append(e)
        if last_t is not None and start <= last_t < end:
            if e["event"] == "GPS_RAW_INT":
                gps.append(e["fix_type"])
            if e["event"] == "HEARTBEAT":
                modes.append(e["custom_mode"])
            if e["event"] == "SYS_STATUS":
                health.append(
                    bool(
                        e["onboard_control_sensors_health"]
                        & mavutil.mavlink.MAV_SYS_STATUS_SENSOR_VISION_POSITION
                    )
                )
    report = dict(
        scope="receiver-side audit of local simulated transport outage",
        requested_fc_interval_s=[start, end],
        observed_VISP_gap_s=float(gaps[index]),
        observed_gap_bounds_s=observed,
        source_sets_during_outage={k: sorted(set(v)) for k, v in sources.items()},
        ekf_during_outage={
            k: dict(
                rows=len(v),
                fault_rows=sum(bool(x["FS"]) for x in v),
                position_velocity_timeout_rows=sum(bool(x["TS"] & 3) for x in v),
            )
            for k, v in ekf.items()
        },
        gps_fix_types=sorted(set(gps)),
        mode_ids=sorted(set(modes)),
        vision_health_samples=health,
        vision_health_scope="Shared SYS_STATUS flag can also be set by precision landing; use receiver VISP gap as outage evidence",
        events=events,
        nearby_flight_stack_messages=messages,
        flight_error=json.loads((r / "flight-evaluation.json").read_text())["transport_outage"],
    )
    report["outage_verified"] = bool(
        abs(gaps[index] - fault["duration_s"]) < 0.3
        and sources
        and all(set(x) == {1} for x in sources.values())
        and gps
        and max(gps) < 3
    )
    report["scenario_completed"] = (
        any(x["event"] == "complete" for x in events)
        and any(x["event"] == "transport_recovery_observed" for x in events)
        and not any(x["event"] == "failed" for x in events)
    )
    (r / "outage-audit.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
