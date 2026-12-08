"""Summarize 4.6.3 visual odometry intake and EKF source evidence from a BIN log."""

import argparse
import json
from collections import Counter, defaultdict

FIELDS = {"PARM", "GPS", "VISP", "VISV", "XKFS", "XKF1", "XKF3", "XKF4"}


def value(msg, field, default=None):
    return getattr(msg, field, default)


def summarize(messages):
    counts = Counter()
    parameters = {}
    parameter_history = []
    source_sets = defaultdict(set)
    vision = defaultdict(Counter)
    ekf = defaultdict(Counter)
    external_windows = defaultdict(
        lambda: dict(
            rows=0,
            position_or_velocity_timeouts=0,
            fault_rows=0,
            max_velocity_test_ratio=0.0,
            max_position_test_ratio=0.0,
        )
    )
    first_last = {}
    current_set = {}
    for msg in messages:
        kind = msg.get_type()
        if kind not in FIELDS:
            continue
        counts[kind] += 1
        t = value(msg, "TimeUS")
        if t is not None:
            first_last.setdefault(kind, [t, t])[1] = t
        if kind == "PARM":
            key = value(msg, "Name")
            if key and (
                key.startswith("EK3_SRC")
                or key
                in {
                    "VISO_TYPE",
                    "VISO_QUAL_MIN",
                    "EK3_LOG_LEVEL",
                    "AHRS_EKF_TYPE",
                    "EK3_ENABLE",
                    "SIM_GPS_DISABLE",
                }
            ):
                parameters[key] = value(msg, "Value")
                parameter_history.append(dict(time_us=t, name=key, value=parameters[key]))
        elif kind == "XKFS":
            core, selected = value(msg, "C"), value(msg, "SS")
            if selected is not None:
                current_set[core] = selected
                source_sets[core].add(selected)
        elif kind in ("VISP", "VISV"):
            # Ign=0 means passed the visual-odometry frontend's quality gate.
            vision[kind]["accepted" if value(msg, "Ign") == 0 else "ignored"] += 1
        elif kind == "XKF4":
            core = value(msg, "C")
            if current_set.get(core) == 1:
                window = external_windows[core]
                window["rows"] += 1
                window["position_or_velocity_timeouts"] += bool(int(value(msg, "TS", 0)) & 3)
                window["fault_rows"] += bool(value(msg, "FS", 0))
                window["max_velocity_test_ratio"] = max(
                    window["max_velocity_test_ratio"], value(msg, "SV", 0.0)
                )
                window["max_position_test_ratio"] = max(
                    window["max_position_test_ratio"], value(msg, "SP", 0.0)
                )
            if value(msg, "TS") is not None and int(value(msg, "TS")) & 3:
                ekf[core]["position_or_velocity_timeout"] += 1
        elif kind == "XKF3":
            core = value(msg, "C")
            if current_set.get(core) == 1:
                ekf[core]["innovation_rows_during_source_set_2"] += 1
    return {
        "message_counts": dict(counts),
        "time_us_bounds": first_last,
        "parameters_logged": parameters,
        "parameter_history": parameter_history,
        "controller_estimator_warning": (
            "Simulator-state AHRS was configured; flight success cannot prove EKF-controlled navigation"
            if any(x["name"] == "AHRS_EKF_TYPE" and x["value"] == 10 for x in parameter_history)
            else "Verify AHRS_EKF_TYPE=3 during the entire tested flight and inspect active-EKF messages"
        ),
        "source_sets_by_core_zero_based": {str(k): sorted(v) for k, v in source_sets.items()},
        "vision_frontend": {k: dict(v) for k, v in vision.items()},
        "ekf": {str(k): dict(v) for k, v in ekf.items()},
        "external_source_windows": {str(k): v for k, v in external_windows.items()},
        "interpretation": (
            "XKFS.SS=1 denotes source set 2 in ArduCopter 4.6.3. Check logged EK3_SRC2_* "
            "values before attributing this to ExternalNav. VISP/VISV Ign=0 means the visual "
            "frontend passed data onward, not that EKF fused it. Inspect source-set time overlap, "
            "XKF3 innovations, XKF4 timeout/test ratios and EKF state against ground truth. "
            "GPS packets show GPS reception, not GPS fusion. This summary alone cannot prove fusion."
        ),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bin_log", help="ArduPilot DataFlash .BIN file")
    parser.add_argument("--output", help="optional JSON report path")
    args = parser.parse_args()
    from integration.mavlink import mavutil

    reader = mavutil.mavlink_connection(args.bin_log)

    def messages():
        while (msg := reader.recv_match(type=list(FIELDS))) is not None:
            yield msg

    report = json.dumps(summarize(messages()), indent=2, sort_keys=True)
    if args.output:
        with open(args.output, "w") as handle:
            handle.write(report + "\n")
    print(report)


if __name__ == "__main__":
    main()
