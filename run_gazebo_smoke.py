"""Bounded local Gazebo/SITL experiments with optional flight and live VIO.

The default is disarmed connectivity. Explicit flags enable GPS flight,
ExternalNav GPS-loss/return, and a bounded odometry-link outage.
"""

import argparse
import hashlib
import json
import os
import shutil
import signal
import socket
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--record-seconds", type=int, default=0)
    parser.add_argument(
        "--flight", action="store_true", help="run bounded local-SITL flight pattern"
    )
    parser.add_argument("--live-vio", action="store_true")
    parser.add_argument("--observe-vio", action="store_true")
    parser.add_argument(
        "--external-nav",
        action="store_true",
        help="send live VIO and exercise simulated GPS loss/return",
    )
    parser.add_argument(
        "--vio-outage-seconds",
        type=float,
        default=0,
        help="suppress odometry during GPS-denied simulated flight",
    )
    parser.add_argument(
        "--fc-imu-shadow",
        action="store_true",
        help="run a second live VIO from companion-link HIGHRES_IMU",
    )
    parser.add_argument("--fc-imu-offset-s", type=float, default=0.0)
    parser.add_argument(
        "--vio-source",
        choices=["direct", "fc"],
        default="direct",
        help="estimator used for alignment and navigation; fixed for the run",
    )
    parser.add_argument(
        "--camera-dropout-seconds",
        type=float,
        default=0,
        help="FC camera input outage followed by GPS-denied LAND",
    )
    parser.add_argument(
        "--controller",
        choices=["native", "custom"],
        help="isolated GPS controller comparison, same timed square",
    )
    args = parser.parse_args()
    if args.controller and (
        not args.flight or args.record_seconds < 240 or args.external_nav or args.live_vio
    ):
        raise SystemExit(
            "controller comparison requires --flight --record-seconds >=240; no VIO/source switching in this isolated test"
        )
    if not 0 <= args.camera_dropout_seconds <= 10:
        raise SystemExit("camera dropout must be 0..10 seconds")
    if args.camera_dropout_seconds and (
        args.vio_source != "fc" or not args.external_nav or args.vio_outage_seconds
    ):
        raise SystemExit(
            "camera dropout requires FC ExternalNav and no simultaneous transport fault"
        )
    if args.vio_source == "fc" and not (args.fc_imu_shadow and args.external_nav):
        raise SystemExit("FC navigation requires --fc-imu-shadow --external-nav")
    if args.fc_imu_shadow and not (args.live_vio and (args.observe_vio or args.external_nav)):
        raise SystemExit("FC shadow requires live VIO and companion observer/sender")
    if not 0 <= args.vio_outage_seconds <= 10:
        raise SystemExit("outage duration must be 0..10 seconds")
    if args.vio_outage_seconds and not args.external_nav:
        raise SystemExit("outage requires external navigation")
    if args.external_nav and not (args.live_vio and args.flight and args.record_seconds >= 240):
        raise SystemExit(
            "external navigation requires --live-vio --flight and at least 240 recording seconds"
        )
    if args.external_nav and args.observe_vio:
        raise SystemExit("choose external navigation or observation only")
    if args.observe_vio and not args.live_vio:
        raise SystemExit("VIO observations require live VIO")
    if args.live_vio and not args.record_seconds:
        raise SystemExit("live VIO requires recording")
    if not 0 <= args.record_seconds <= 300:
        raise SystemExit("record seconds must be 0..300")
    ROOT = Path("/Volumes/Extreme-SSD-APFS/Development/vio-sitl")
    PROJECT = Path(__file__).resolve().parent
    ENV = ROOT / "env/sitl-py312/bin"
    AP = ROOT / "src/ardupilot"
    DOCKER = "/usr/local/bin/docker"
    NAME = "vio-coupled-smoke"
    for port, kind in [
        (9002, socket.SOCK_DGRAM),
        (5760, socket.SOCK_STREAM),
        (14551, socket.SOCK_DGRAM),
        (14552, socket.SOCK_DGRAM),
        (14553, socket.SOCK_DGRAM),
    ]:
        with socket.socket(socket.AF_INET, kind) as s:
            s.bind(("127.0.0.1", port))
    # Refuse to replace an existing named container.
    existing = subprocess.run(
        [DOCKER, "container", "inspect", NAME], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    if existing.returncode == 0:
        raise SystemExit("smoke container already exists")
    run = ROOT / "runs" / datetime.now(timezone.utc).strftime("gazebo-coupled-%Y%m%dT%H%M%SZ")
    run.mkdir()
    # Preserve the exact scenario/bridge code used by this run for later audits.
    (run / "navigation-source.json").write_text(
        json.dumps(
            {"vio_source": args.vio_source, "fc_imu_offset_s": args.fc_imu_offset_s}, indent=2
        )
        + "\n"
    )
    snapshot = run / "source"
    snapshot.mkdir()
    for rel in [
        "run_gazebo_smoke.py",
        "simulation/fly_pattern.py",
        "simulation/external-nav.parm",
        "vio_sender.py",
        "auto_align.py",
        "align_vio_fc.py",
        "native_vio_adapter.py",
        "openvins_adapter.py",
        "odometry.py",
        "transport_fault.py",
        "fc_imu_input.py",
        "probe_imu.py",
        "vio_source.py",
        "monitor_vio_age.py",
        "tracking_health.py",
        "control/outer_loop.py",
        "control/fly_comparison.py",
    ]:
        dest = snapshot / rel
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(PROJECT / rel, dest)
    shutil.copy2(
        ROOT / "simulation/models/iris_with_ardupilot/model.sdf", snapshot / "iris-model.sdf"
    )
    shutil.copy2(ROOT / "simulation/world.sdf", snapshot / "world.sdf")
    params = run / "defaults.parm"
    params.write_text(
        (AP / "Tools/autotest/default_params/copter.parm").read_text()
        + "\n"
        + (AP / "Tools/autotest/default_params/gazebo-iris.parm").read_text()
        + "\nLOG_DISARMED 1\nAHRS_EKF_TYPE 3\nPLND_ENABLED 0\n"
    )
    if args.external_nav:
        with params.open("a") as f:
            f.write((PROJECT / "simulation/external-nav.parm").read_text())
    commands = [
        [
            DOCKER,
            "run",
            "--name",
            NAME,
            "-p",
            "127.0.0.1:9002:9002/udp",
            "-v",
            str(ROOT) + ":/workspace",
            "-e",
            "GZ_SIM_SYSTEM_PLUGIN_PATH=/workspace/build/ardupilot_gazebo-linux",
            "-e",
            "GZ_SIM_RESOURCE_PATH=/workspace/simulation/models:/workspace/src/ardupilot_gazebo/models",
            "vio-gazebo:plugin",
            "gz",
            "sim",
            "-s",
            "-r",
            "--headless-rendering",
            "-v",
            "3",
            "/workspace/simulation/world.sdf",
        ],
        [
            str(AP / "build/sitl/bin/arducopter"),
            "-S",
            "--model",
            "JSON",
            "--sim-address",
            "127.0.0.1",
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
            "--out=udp:127.0.0.1:14552",
            "--out=udp:127.0.0.1:14553",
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
            str(max(20, args.record_seconds - 15)),
            "--rate",
            "100",
            "--output",
            str(run / "imu_probe.csv"),
        ],
    ]
    (run / "manifest.json").write_text(
        json.dumps(
            {
                "commands": commands,
                "options": vars(args),
                "source_sha256": {
                    str(p.relative_to(snapshot)): hashlib.sha256(p.read_bytes()).hexdigest()
                    for p in snapshot.rglob("*")
                    if p.is_file()
                },
                "scope": "local simulated flight pattern"
                if args.flight
                else "disarmed simulator connectivity",
            },
            indent=2,
        )
    )
    ps = []
    handles = []
    codes = {}
    try:
        for label, cmd in zip(["gazebo", "sitl", "mavproxy", "probe"], commands):
            h = (run / (label + ".log")).open("w")
            handles.append(h)
            ps.append(
                subprocess.Popen(
                    cmd, cwd=run, stdout=h, stderr=subprocess.STDOUT, start_new_session=True
                )
            )
        probe = ps[-1]
        recorder = None
        if args.record_seconds:
            # Wait for our named container to be running, not for arbitrary startup time.
            for attempt in range(50):
                state = subprocess.run(
                    [DOCKER, "inspect", "-f", "{{.State.Running}}", NAME],
                    capture_output=True,
                    text=True,
                )
                if state.returncode == 0 and state.stdout.strip() == "true":
                    break
                time.sleep(0.2)
            else:
                raise RuntimeError("Gazebo container did not start")
            cmd = [
                DOCKER,
                "exec",
                NAME,
                "/workspace/build/sensor-recorder/record_sensors",
                "/workspace/runs/" + run.name + "/sensors",
                str(args.record_seconds),
            ]
            (run / "recorder-command.json").write_text(json.dumps(cmd, indent=2))
            h = (run / "recorder.log").open("w")
            handles.append(h)
            recorder = subprocess.Popen(
                cmd, stdout=h, stderr=subprocess.STDOUT, start_new_session=True
            )
            ps.append(recorder)
        vio = None
        if args.live_vio:
            shutil.copytree(ROOT / "simulation/openvins-config", run / "vio-config")
            for attempt in range(200):
                if all(
                    (run / "sensors/mav0" / name / "data.csv").exists() for name in ["cam0", "imu0"]
                ):
                    break
                time.sleep(0.1)
            else:
                raise RuntimeError("recorder inputs did not appear")
            cmd = [
                str(ROOT / "build/openvins/run_euroc_mono"),
                str(run / "vio-config/estimator_config.yaml"),
                str(run / "sensors/mav0"),
                str(run / "live-vio.csv"),
                "--follow",
            ]
            (run / "vio-command.json").write_text(json.dumps(cmd, indent=2))
            h = (run / "live-vio.log").open("w")
            handles.append(h)
            vio = subprocess.Popen(cmd, stdout=h, stderr=subprocess.STDOUT, start_new_session=True)
            ps.append(vio)
            monitor = subprocess.Popen(
                [
                    str(ENV / "python"),
                    str(PROJECT / "monitor_vio_age.py"),
                    str(run),
                    "--vio-source",
                    args.vio_source,
                ],
                stdout=h,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            ps.append(monitor)
        observer = None
        aligner = None
        if args.observe_vio or args.external_nav:
            h = (run / "sender.log").open("w")
            handles.append(h)
            observer = subprocess.Popen(
                [
                    str(ENV / "python"),
                    str(PROJECT / "vio_sender.py"),
                    str(run),
                    "--duration",
                    str(args.record_seconds + 30),
                    "--vio-source",
                    args.vio_source,
                ]
                + (["--observe-only"] if args.observe_vio else [])
                + (
                    ["--fc-imu-shadow", "--fc-imu-offset-s", str(args.fc_imu_offset_s)]
                    if args.fc_imu_shadow
                    else []
                ),
                stdout=h,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            ps.append(observer)
        shadow = None
        if args.fc_imu_shadow:
            shutil.copytree(run / "vio-config", run / "fc-vio-config")
            config = run / "fc-vio-config/kalibr_imu_chain.yaml"
            config.write_text(
                config.read_text().replace("update_rate: 1000.0", "update_rate: 100.0")
            )
            # The 100 Hz FC stream loses visual support around the touchdown impulse
            # unless stationary updates can resume. Recorded replay validates recovery;
            # this remains a simulator configuration, not a hardware calibration.
            config = run / "fc-vio-config/estimator_config.yaml"
            text = config.read_text()
            if text.count("zupt_only_at_beginning: true") != 1:
                raise RuntimeError("unexpected FC ZUPT configuration")
            config.write_text(
                text.replace("zupt_only_at_beginning: true", "zupt_only_at_beginning: false")
            )
            for attempt in range(200):
                if (run / "fc-input/mav0/cam0/data.csv").exists():
                    break
                if observer.poll() is not None:
                    raise RuntimeError("companion capture exited before shadow input appeared")
                time.sleep(0.1)
            else:
                raise RuntimeError("FC shadow input did not appear")
            cmd = [
                str(ROOT / "build/openvins/run_euroc_mono"),
                str(run / "fc-vio-config/estimator_config.yaml"),
                str(run / "fc-input/mav0"),
                str(run / "fc-live-vio.csv"),
                "--follow",
            ]
            (run / "fc-vio-command.json").write_text(json.dumps(cmd, indent=2))
            h = (run / "fc-live-vio.log").open("w")
            handles.append(h)
            shadow = subprocess.Popen(
                cmd, stdout=h, stderr=subprocess.STDOUT, start_new_session=True
            )
            ps.append(shadow)
        if args.external_nav:
            h = (run / "alignment.log").open("w")
            handles.append(h)
            aligner = subprocess.Popen(
                [
                    str(ENV / "python"),
                    str(PROJECT / "auto_align.py"),
                    str(run),
                    "--vio-source",
                    args.vio_source,
                ],
                stdout=h,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            ps.append(aligner)
        flight = None
        if args.flight:
            if not args.record_seconds:
                raise RuntimeError("flight requires recording")
            h = (run / "flight.log").open("w")
            handles.append(h)
            flight_script = PROJECT / (
                "control/fly_comparison.py" if args.controller else "simulation/fly_pattern.py"
            )
            flight = subprocess.Popen(
                [str(ENV / "python"), str(flight_script), str(run / "flight-events.jsonl")]
                + (["--controller", args.controller] if args.controller else [])
                + (["--external-nav"] if args.external_nav else [])
                + (
                    ["--vio-outage-seconds", str(args.vio_outage_seconds)]
                    if args.vio_outage_seconds
                    else []
                )
                + (
                    ["--camera-dropout-seconds", str(args.camera_dropout_seconds)]
                    if args.camera_dropout_seconds
                    else []
                ),
                stdout=h,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            ps.append(flight)
        codes["probe"] = probe.wait(timeout=max(65, args.record_seconds + 30))
        if flight is not None:
            codes["flight"] = flight.wait(timeout=350)
            if codes["flight"]:
                raise RuntimeError("flight failed; inspect flight-events.jsonl")
        if recorder is not None:
            codes["recorder"] = recorder.wait(timeout=args.record_seconds + 15)
        if vio is not None:
            codes["vio"] = vio.wait(timeout=50)
            codes["monitor"] = monitor.wait(timeout=5)
        if observer is not None:
            codes["observer"] = observer.wait(timeout=10)
        if shadow is not None:
            codes["fc_vio_shadow"] = shadow.wait(timeout=50)
        if aligner is not None:
            codes["alignment"] = aligner.wait(timeout=5)
        for name, topic in [
            ("camera", "/vio/camera"),
            (
                "imu",
                "/world/vio_lab/model/iris_with_ardupilot/model/iris_with_standoffs/link/imu_link/sensor/imu_sensor/imu",
            ),
            ("pose", "/model/iris_with_ardupilot/model/iris_with_standoffs/pose"),
        ]:
            with (run / (name + ".json")).open("w") as f:
                p = subprocess.run(
                    [
                        DOCKER,
                        "exec",
                        NAME,
                        "timeout",
                        "15s",
                        "gz",
                        "topic",
                        "-e",
                        "-t",
                        topic,
                        "-n",
                        "1",
                        "--json-output",
                    ],
                    stdout=f,
                    stderr=subprocess.PIPE,
                    text=True,
                    timeout=20,
                )
                codes[name] = p.returncode
                (run / (name + "-stderr.log")).write_text(p.stderr)
        p = subprocess.run(
            [DOCKER, "exec", NAME, "gz", "topic", "-l"], capture_output=True, text=True, timeout=10
        )
        (run / "topics.txt").write_text(p.stdout)
    finally:
        for p in reversed(ps[1:]):
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGTERM)
                try:
                    p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.wait()
        subprocess.run(
            [DOCKER, "stop", "-t", "3", NAME], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        subprocess.run([DOCKER, "rm", NAME], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for h in handles:
            h.close()
        (run / "exit-codes.json").write_text(json.dumps(codes, indent=2))
        print(run, flush=True)
        print(codes, flush=True)


if __name__ == "__main__":
    main()
