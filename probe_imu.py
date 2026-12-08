"""Measure delivered ArduPilot IMU MAVLink samples on a dedicated companion link."""

import argparse
import csv
import math
import os
import statistics
import time
from collections import defaultdict

FIELDS = [
    "type",
    "imu_id",
    "message_time_us",
    "receive_monotonic_ns",
    "receive_wall_ns",
    "ax_m_s2",
    "ay_m_s2",
    "az_m_s2",
    "gx_rad_s",
    "gy_rad_s",
    "gz_rad_s",
    "fields_updated",
]


def sample(message, receive_monotonic_ns, receive_wall_ns):
    kind = message.get_type()
    if kind not in ("RAW_IMU", "HIGHRES_IMU"):
        return None
    if kind == "RAW_IMU":
        # ArduPilot's RAW_IMU xacc is milli-g, xgyro is milliradians/s.
        a_scale, g_scale = 9.80665 / 1000, 0.001
    else:
        a_scale, g_scale = 1.0, 1.0
    return dict(
        type=kind,
        imu_id=getattr(message, "id", 0),
        message_time_us=int(message.time_usec),
        receive_monotonic_ns=receive_monotonic_ns,
        receive_wall_ns=receive_wall_ns,
        ax_m_s2=float(message.xacc) * a_scale,
        ay_m_s2=float(message.yacc) * a_scale,
        az_m_s2=float(message.zacc) * a_scale,
        gx_rad_s=float(message.xgyro) * g_scale,
        gy_rad_s=float(message.ygyro) * g_scale,
        gz_rad_s=float(message.zgyro) * g_scale,
        fields_updated=getattr(message, "fields_updated", ""),
    )


def summarize(rows):
    result = {}
    grouped = defaultdict(list)
    for row in rows:
        grouped[row["type"]].append(row)
    for kind, group in grouped.items():
        source = [r["message_time_us"] for r in group]
        receives = [r["receive_monotonic_ns"] for r in group]
        deltas = [b - a for a, b in zip(source, source[1:])]
        positive = [d for d in deltas if d > 0]
        elapsed = (receives[-1] - receives[0]) / 1e9 if len(receives) > 1 else 0
        result[kind] = {
            "samples": len(group),
            "received_hz": round((len(group) - 1) / elapsed, 2) if elapsed > 0 else 0,
            "source_median_hz": round(1e6 / statistics.median(positive), 2) if positive else 0,
            "source_repeated_or_reversed": sum(d <= 0 for d in deltas),
            "source_max_gap_ms": round(max(positive) / 1000, 2) if positive else None,
            "source_epoch_guess": "unix_us" if source[0] > 1e15 else "boot_us_or_other",
        }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--endpoint", default="udpin:127.0.0.1:14551")
    parser.add_argument("--duration", type=float, default=20)
    parser.add_argument("--rate", type=float, default=100)
    parser.add_argument("--output", default="imu_probe.csv")
    args = parser.parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0 or args.duration <= 0:
        parser.error("duration and rate must be positive and finite")
    os.environ.setdefault("MAVLINK20", "1")
    from integration.mavlink import mavutil

    link = mavutil.mavlink_connection(args.endpoint, source_system=245)
    heartbeat = link.wait_heartbeat(timeout=15)
    if heartbeat is None:
        raise SystemExit("No heartbeat: configure an SITL output to this endpoint")
    interval = round(1e6 / args.rate)
    for message_id in (
        mavutil.mavlink.MAVLINK_MSG_ID_RAW_IMU,
        mavutil.mavlink.MAVLINK_MSG_ID_HIGHRES_IMU,
    ):
        link.mav.command_long_send(
            link.target_system,
            link.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            message_id,
            interval,
            0,
            0,
            0,
            0,
            0,
        )
    rows = []
    acks = []
    deadline = time.monotonic() + args.duration
    while time.monotonic() < deadline:
        msg = link.recv_match(blocking=True, timeout=min(0.5, max(0, deadline - time.monotonic())))
        recv_mono, recv_wall = time.monotonic_ns(), time.time_ns()
        if msg is None:
            continue
        if (
            msg.get_type() == "COMMAND_ACK"
            and msg.command == mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL
        ):
            acks.append(int(msg.result))
        row = sample(msg, recv_mono, recv_wall)
        if row is not None:
            rows.append(row)
    with open(args.output, "w", newline="") as handle:
        writer = csv.DictWriter(handle, FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    print(f"CSV: {args.output}; interval request ACK results: {acks}")
    for kind, info in summarize(rows).items():
        print(f"{kind}: {info}")
    if not rows:
        raise SystemExit("No IMU messages received; check stream support and link routing")


if __name__ == "__main__":
    main()
