"""Local SITL transport for quality-gated native OpenVINS estimates.

Reads only estimator output and its sensor-time watermark, never simulator
truth. Records FC observations for GPS-overlap alignment. Source switching and
GPS denial are separate explicit scenario steps, not actions of this sender.
"""

import argparse
import csv
import json
import os
import time
from pathlib import Path

os.environ["MAVLINK20"] = "1"
from fc_imu_input import FCInput
from integration.mavlink import mavutil
from monitor_vio_age import last_line
from odometry import encode_vio
from tracking_health import TrackingHealth
from transport_fault import TransportOutage
from vio_source import source_paths, validate_alignment_source


def main():
    p = argparse.ArgumentParser()
    p.add_argument("run")
    p.add_argument("--observe-only", action="store_true")
    p.add_argument("--duration", type=float, default=300)
    p.add_argument("--fc-imu-shadow", action="store_true")
    p.add_argument("--fc-imu-offset-s", type=float, default=0.0)
    p.add_argument("--vio-source", choices=["direct", "fc"], default="direct")
    a = p.parse_args()
    r = Path(a.run)
    if a.vio_source == "fc" and not a.fc_imu_shadow:
        p.error("FC navigation requires FC IMU capture")
    trajectory, imu = source_paths(r, a.vio_source)
    fc_input = FCInput(r, a.fc_imu_offset_s) if a.fc_imu_shadow else None
    health = TrackingHealth()
    health_state = health.state
    m = mavutil.mavlink_connection("udpin:127.0.0.1:14553", source_system=246, source_component=197)
    deadline = time.monotonic() + a.duration
    header = None
    last_sent = -1
    sent_count = 0
    alignment = None
    requested = False
    last_heartbeat = 0
    outage = None
    fault_phase = None
    with (
        (r / "fc-observations.jsonl").open("w") as obs,
        (r / "odometry-send.jsonl").open("w") as events,
    ):

        def event(kind, **kw):
            events.write(json.dumps(dict(event=kind, wall_ns=time.time_ns(), **kw)) + "\n")
            events.flush()

        while time.monotonic() < deadline:
            while True:
                msg = m.recv_match(blocking=False)
                if msg is None:
                    break
                if fc_input is not None:
                    fc_input.accept(msg, time.monotonic_ns(), time.time_ns())
                if msg.get_type() in [
                    "ATTITUDE_QUATERNION",
                    "LOCAL_POSITION_NED",
                    "EKF_STATUS_REPORT",
                    "SYSTEM_TIME",
                    "HEARTBEAT",
                    "COMMAND_ACK",
                ]:
                    obs.write(
                        json.dumps(dict(receive_wall_ns=time.time_ns(), **msg.to_dict())) + "\n"
                    )
                    obs.flush()
                if msg.get_type() == "HEARTBEAT" and not requested:
                    if msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
                        raise RuntimeError("unexpected autopilot")
                    for msgid in [31, 32, 193, 2]:
                        m.mav.command_long_send(
                            m.target_system, m.target_component, 511, 0, msgid, 50000, 0, 0, 0, 0, 0
                        )
                    if fc_input is not None:
                        m.mav.command_long_send(
                            m.target_system, m.target_component, 511, 0, 105, 10000, 0, 0, 0, 0, 0
                        )
                    requested = True
            if fc_input is not None:
                fc_input.forward_camera()
            now = time.monotonic()
            if requested and now - last_heartbeat > 1:
                m.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0,
                    0,
                    0,
                )
                last_heartbeat = now
            if header is None and trajectory.exists():
                with trajectory.open() as f:
                    header = f.readline().strip().split(",")
                if "t_imu" not in header:
                    header = None
            # Alignment is frozen once loaded. A new alignment requires a new session
            # with an explicitly incremented reset counter, not an invisible frame jump.
            if not a.observe_only and alignment is None and (r / "alignment.json").exists():
                candidate = json.loads((r / "alignment.json").read_text())
                if candidate.get("validated") is not True:
                    raise RuntimeError("alignment has not passed its overlap checks")
                validate_alignment_source(candidate, a.vio_source)
                alignment = candidate
                event("alignment_loaded", alignment=alignment)
            vl = last_line(trajectory)
            il = last_line(imu)
            watermark = None
            if il and not il.startswith("#"):
                try:
                    watermark = int(il.split(",")[0]) * 1e-9
                except ValueError:
                    pass
            health.observe_input(now, watermark)
            if requested and alignment and header and vl and il and not il.startswith("#"):
                row = dict(zip(header, next(csv.reader([vl]))))
                if outage is None and (r / "transport-outage.json").exists():
                    config = json.loads((r / "transport-outage.json").read_text())
                    outage = TransportOutage(config["start_fc_us"], config["duration_s"])
                    event("outage_loaded", config=config)
                suppress = False
                if outage is not None:
                    fc_watermark = (
                        round(int(il.split(",")[0]) * 1e-3) + alignment["clock_offset_us"]
                    )
                    phase = outage.phase(fc_watermark)
                    suppress = phase == "active"
                    if phase != fault_phase:
                        fault_phase = phase
                        status = dict(
                            phase=phase, fc_watermark_us=fc_watermark, sent_count=sent_count
                        )
                        event("outage_phase", **status)
                        (r / "fault-status.tmp").write_text(json.dumps(status))
                        (r / "fault-status.tmp").replace(r / "fault-status.json")
                try:
                    estimate = health.convert(row, alignment, int(il.split(",")[0]) * 1e-9)
                    if estimate["time_us"] > last_sent and not suppress:
                        m.mav.send(encode_vio(m.mav, estimate))
                        last_sent = estimate["time_us"]
                        sent_count += 1
                        event("sent", estimate=estimate)
                        status = {
                            "sent_count": sent_count,
                            "last_send_wall_ns": time.time_ns(),
                            "last_measurement_us": last_sent,
                        }
                        (r / "sender-status.tmp").write_text(json.dumps(status))
                        (r / "sender-status.tmp").replace(r / "sender-status.json")
                except (ValueError, KeyError) as e:
                    event("rejected", reason=str(e), state_time=row.get("t_imu"))
            if health.state != health_state:
                health_state = health.state
                status = dict(
                    state=health.state,
                    reason=health.reason,
                    last_good_measurement_s=health.last_good,
                )
                event("tracking_health", **status)
                (r / "tracking-health.tmp").write_text(json.dumps(status))
                (r / "tracking-health.tmp").replace(r / "tracking-health.json")
            if (r / "sensors/capture.done").exists():
                break
            time.sleep(0.02)
    if fc_input is not None:
        fc_input.close()
    m.close()


if __name__ == "__main__":
    main()
