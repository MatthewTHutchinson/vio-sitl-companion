"""Run only local, disarmed SITL and a bounded companion IMU probe.

No hardware endpoints or arming commands are used. All subprocesses, parameters
and logs belong to a fresh SSD run directory, preserving prior experiments.
"""

import argparse
import hashlib
import json
import os
import signal
import socket
import subprocess
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path("/Volumes/Extreme-SSD-APFS/Development/vio-sitl")
SOURCE = ROOT / "src/ardupilot"
ENV = ROOT / "env/sitl-py312/bin"
PROJECT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=20)
    args = parser.parse_args()
    binary = SOURCE / "build/sitl/bin/arducopter"
    if not binary.is_file():
        raise SystemExit("Build SITL first; no arducopter binary exists.")
    # Refuse occupied ports instead of accidentally attaching to another run.
    for port, kind in [(5760, socket.SOCK_STREAM), (14551, socket.SOCK_DGRAM)]:
        with socket.socket(socket.AF_INET, kind) as sock:
            sock.bind(("127.0.0.1", port))
    run = ROOT / "runs" / datetime.now(timezone.utc).strftime("imu-smoke-%Y%m%dT%H%M%SZ")
    run.mkdir(parents=True, exist_ok=False)
    # Log even while disarmed; this run measures communication, not flight.
    params = run / "defaults.parm"
    params.write_text(
        (SOURCE / "Tools/autotest/default_params/copter.parm").read_text() + "\nLOG_DISARMED 1\n"
    )
    commands = [
        [
            str(binary),
            "-S",
            "--model",
            "+",
            "--speedup",
            "1",
            "--defaults",
            str(params),
            "--home",
            "-35.363261,149.165230,584,353",
            "--serial0",
            "tcp:0",
        ],
        [
            str(ENV / "mavproxy.py"),
            "--master=tcp:127.0.0.1:5760",
            "--out=udp:127.0.0.1:14551",
            "--non-interactive",
            "--mav20",
            "--default-modules=link,param",
            "--streamrate=-1",
        ],
        [
            str(ENV / "python"),
            str(PROJECT / "probe_imu.py"),
            "--endpoint",
            "udpin:127.0.0.1:14551",
            "--duration",
            str(args.duration),
            "--rate",
            "100",
            "--output",
            str(run / "imu_probe.csv"),
        ],
    ]
    manifest = dict(
        commands=commands,
        ardupilot_revision=subprocess.check_output(
            ["git", "-C", str(SOURCE), "rev-parse", "HEAD"], text=True
        ).strip(),
        binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
        scenario="disarmed stationary native SITL; no VIO or EKF fusion claim",
    )
    (run / "manifest.json").write_text(json.dumps(manifest, indent=2))
    processes, handles = [], []
    try:
        for name, command in zip(["sitl", "mavproxy", "probe"], commands):
            handle = (run / f"{name}.log").open("w")
            handles.append(handle)
            process = subprocess.Popen(
                command, cwd=run, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True
            )
            processes.append(process)
            # MAVProxy retries the TCP connection; probe waits for its heartbeat.
        result = processes[-1].wait(timeout=args.duration + 40)
        if result:
            raise RuntimeError(f"Probe exited {result}; inspect {run}/probe.log")
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
        for handle in handles:
            handle.close()
    print(run)
    print((run / "probe.log").read_text())


if __name__ == "__main__":
    main()
