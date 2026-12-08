"""Exercise the real sender over loopback MAVLink with a frozen input clock.

The peer is a synthetic heartbeat/packet receiver, not a vehicle. No arming or
motion commands are issued. Preserve all inputs, sender logs and received
odometry so a latch result is observable at the transport boundary.
"""

import csv
import hashlib
import json
import os
import socket
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

os.environ["MAVLINK20"] = "1"
from integration.mavlink import mavutil

ROOT = Path("/Volumes/Extreme-SSD-APFS/Development/vio-sitl")
PROJECT = Path(__file__).resolve().parents[1]


def run():
    # Refuse interference with an existing companion sender.
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as check:
        check.bind(("127.0.0.1", 14553))
    out = ROOT / "runs" / datetime.now(timezone.utc).strftime("sender-watchdog-%Y%m%dT%H%M%SZ")
    out.mkdir()
    imu = out / "sensors/mav0/imu0/data.csv"
    imu.parent.mkdir(parents=True)
    row = dict(
        initialized="1",
        visual_ready="1",
        t_imu="10",
        msckf_features="20",
        slam_features="0",
        position_variance_bound=".01",
        orientation_variance_bound=".01",
        velocity_variance_bound=".01",
        x="0",
        y="0",
        z="0",
        vx="0",
        vy="0",
        vz="0",
        q_GtoI_x="0",
        q_GtoI_y="0",
        q_GtoI_z="0",
        q_GtoI_w="1",
    )
    alignment = dict(
        validated=True,
        vio_source="direct",
        q_ned_global_wxyz=[1, 0, 0, 0],
        p_ned_global_m=[0, 0, 0],
        q_body_imu_wxyz=[1, 0, 0, 0],
        p_body_imu_m=[0, 0, 0],
        clock_offset_us=0,
        reset_counter=0,
    )
    (out / "alignment.json").write_text(json.dumps(alignment) + "\n")

    def write_inputs(stamp):
        row["t_imu"] = str(stamp)
        with (out / "live-vio.csv").open("w") as f:
            writer = csv.DictWriter(f, fieldnames=list(row))
            writer.writeheader()
            writer.writerow(row)
        imu.write_text(
            "#timestamp,wx,wy,wz,ax,ay,az\n" + str(round(stamp * 1e9)) + ",0,0,0,0,0,-9.8\n"
        )

    write_inputs(10)
    peer = mavutil.mavlink_connection("udpout:127.0.0.1:14553", source_system=1, source_component=1)
    command = [sys.executable, str(PROJECT / "vio_sender.py"), str(out), "--duration", "7"]
    (out / "manifest.json").write_text(
        json.dumps(
            dict(
                command=command,
                scope="synthetic input; actual sender and MAVLink UDP",
                source_sha256={
                    name: hashlib.sha256((PROJECT / name).read_bytes()).hexdigest()
                    for name in ["vio_sender.py", "tracking_health.py"]
                },
            ),
            indent=2,
        )
        + "\n"
    )
    received = []
    first = None
    lost = None
    restored = None
    start = time.monotonic()
    with (out / "sender.log").open("w") as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        try:
            while process.poll() is None and time.monotonic() - start < 10:
                peer.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_QUADROTOR,
                    mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                    0,
                    0,
                    0,
                )
                while (message := peer.recv_match(blocking=False)) is not None:
                    if message.get_type() == "ODOMETRY":
                        received.append(
                            dict(wall_elapsed_s=time.monotonic() - start, **message.to_dict())
                        )
                        if first is None:
                            first = time.monotonic()
                            imu.unlink()  # Stop the clock and remove input entirely.
                health = out / "tracking-health.json"
                if (
                    health.exists()
                    and json.loads(health.read_text())["state"] == "lost"
                    and lost is None
                ):
                    lost = time.monotonic()
                    write_inputs(10.1)
                    restored = time.monotonic()  # A fresh valid state must remain inhibited.
                time.sleep(0.05)
            code = process.wait(timeout=2)
        finally:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=5)
            peer.close()
    (out / "received-odometry.json").write_text(json.dumps(received, indent=2) + "\n")
    events = [json.loads(line) for line in (out / "odometry-send.jsonl").open()]
    report = dict(
        exit_code=code,
        received_odometry_packets=len(received),
        first_packet_observed=first is not None,
        lost_observed=lost is not None,
        inputs_restored=restored is not None,
        loss_detection_wall_s=None if lost is None or first is None else lost - first,
        final_health=json.loads((out / "tracking-health.json").read_text()),
        rejection_after_restore=any(
            e["event"] == "rejected" and "input stopped advancing" in e["reason"] for e in events
        ),
    )
    report["passed"] = bool(
        code == 0
        and first
        and lost
        and restored
        and len(received) == 1
        and report["rejection_after_restore"]
        and report["final_health"]["state"] == "lost"
        and 1.5 < report["loss_detection_wall_s"] < 3
    )
    (out / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    print(out)
    print(json.dumps(report, indent=2))
    return report["passed"]


if __name__ == "__main__":
    raise SystemExit(0 if run() else 1)
