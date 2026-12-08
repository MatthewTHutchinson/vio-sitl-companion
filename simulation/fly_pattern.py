"""Fly a bounded pattern on this lab's local SITL output only.

No force-arm or pre-arm bypass. Commands and observed states are logged so a
successful command ACK cannot be mistaken for successful vehicle motion.
"""

import argparse
import json
import sys
import time
from pathlib import Path

from integration.mavlink import mavutil


def main():
    p = argparse.ArgumentParser()
    p.add_argument("output")
    p.add_argument("--external-nav", action="store_true")
    p.add_argument("--vio-outage-seconds", type=float, default=0)
    p.add_argument("--camera-dropout-seconds", type=float, default=0)
    args = p.parse_args()
    run = Path(args.output).parent
    f = Path(args.output).open("w")
    m = mavutil.mavlink_connection("udpin:127.0.0.1:14552", source_system=245)
    start = time.monotonic()
    state = {}
    seen_text = set()

    def log(kind, **kw):
        f.write(json.dumps(dict(wall_s=time.monotonic() - start, event=kind, **kw)) + "\n")
        f.flush()

    def pump(timeout=1):
        msg = m.recv_match(blocking=True, timeout=timeout)
        if msg:
            kind = msg.get_type()
            state[kind] = msg
            if kind == "STATUSTEXT":
                seen_text.add(msg.text)
            if kind in [
                "HEARTBEAT",
                "LOCAL_POSITION_NED",
                "GLOBAL_POSITION_INT",
                "COMMAND_ACK",
                "STATUSTEXT",
                "SYS_STATUS",
                "GPS_RAW_INT",
                "EKF_STATUS_REPORT",
            ]:
                log(kind, **msg.to_dict())
        return msg

    def wait_for(pred, timeout, label):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            pump()
            if pred():
                return
        raise RuntimeError("timeout: " + label)

    def command(cmd, *params):
        values = list(params) + [0] * (7 - len(params))
        m.mav.command_long_send(m.target_system, m.target_component, cmd, 0, *values)
        log("sent_command", command=cmd, params=values)

    def mode(name):
        m.set_mode(m.mode_mapping()[name])
        log("sent_mode", mode=name)
        wait_for(
            lambda: (
                "HEARTBEAT" in state and state["HEARTBEAT"].custom_mode == m.mode_mapping()[name]
            ),
            15,
            name,
        )

    def pos():
        msg = state.get("LOCAL_POSITION_NED")
        return None if msg is None else (msg.x, msg.y, msg.z)

    def pattern(origin):
        for dx, dy in [(1.5, 0), (1.5, 1.5), (0, 1.5), (0, 0)]:
            target = (origin[0] + dx, origin[1] + dy, -2.0)
            deadline = time.monotonic() + 45
            while time.monotonic() < deadline:
                # Position-only LOCAL_NED setpoint; velocity/acceleration/yaw fields ignored.
                m.mav.set_position_target_local_ned_send(
                    0,
                    m.target_system,
                    m.target_component,
                    mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                    3576,
                    *target,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                )
                pump(0.25)
                if state["HEARTBEAT"].custom_mode != m.mode_mapping()["GUIDED"]:
                    raise RuntimeError("flight mode changed during waypoint traversal")
                point = pos()
                if point and sum((a - b) ** 2 for a, b in zip(point, target)) < 0.2**2:
                    break
            else:
                raise RuntimeError("waypoint not reached")
            log("waypoint_reached", target=target, position=pos())

    def set_param(name, value):
        state.pop("PARAM_VALUE", None)
        m.mav.param_set_send(
            m.target_system,
            m.target_component,
            name.encode(),
            value,
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
        )
        wait_for(
            lambda: (
                "PARAM_VALUE" in state
                and state["PARAM_VALUE"].param_id == name
                and abs(state["PARAM_VALUE"].param_value - value) < 1e-5
            ),
            10,
            "parameter " + name,
        )
        log("parameter_verified", name=name, value=value)

    def source_set(number):
        state.pop("COMMAND_ACK", None)
        command(mavutil.mavlink.MAV_CMD_SET_EKF_SOURCE_SET, number)
        wait_for(
            lambda: (
                "COMMAND_ACK" in state
                and state["COMMAND_ACK"].command == mavutil.mavlink.MAV_CMD_SET_EKF_SOURCE_SET
            ),
            10,
            "source switch ACK",
        )
        if state["COMMAND_ACK"].result != 0:
            raise RuntimeError("source switch rejected")
        log("source_command_accepted", source_set=number)

    def hold_sim(seconds):
        start_ms = state["LOCAL_POSITION_NED"].time_boot_ms
        wait_for(
            lambda: state["LOCAL_POSITION_NED"].time_boot_ms - start_ms >= seconds * 1000,
            seconds * 6 + 10,
            "simulation hold",
        )

    try:
        hb = m.wait_heartbeat(timeout=30)
        if not hb:
            raise RuntimeError("no SITL heartbeat")
        # Verify the stream identifies an ArduPilot quadrotor before any motion command.
        if (
            hb.autopilot != mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
            or hb.type != mavutil.mavlink.MAV_TYPE_QUADROTOR
        ):
            raise RuntimeError("unexpected simulator identity")
        state["HEARTBEAT"] = hb
        # Explicit selection plus readback prevents simulator-state AHRS from passing
        # a flight test intended to demonstrate estimator-driven navigation.
        set_param("AHRS_EKF_TYPE", 3)
        # Keep translation corners from commanding abrupt 90/180-degree camera pans.
        # A deliberate slow yaw sweep below provides rotational alignment excitation.
        set_param("WP_YAW_BEHAVIOR", 0)
        if args.external_nav:
            # The MAV backend was allocated at boot. Keep the unused sensor disabled
            # during GPS alignment flight, then enable it before the source switch.
            # This pinned firmware retains the backend when TYPE is changed to zero.
            # Ready is emitted after AP_Vehicle initializes the visual-odometry backend.
            wait_for(
                lambda: (
                    "ArduPilot Ready" in seen_text
                    and "EKF3 IMU0 initialised" in seen_text
                    and "EKF3 IMU1 initialised" in seen_text
                ),
                40,
                "vehicle and both EKF cores initialized",
            )
            # External-nav buffers are allocated only while an external source is
            # configured at EKF initialization. Disabling the source earlier loses them.
            set_param("EK3_SRC2_POSXY", 0)
            set_param("EK3_SRC2_VELXY", 0)
            set_param("VISO_TYPE", 0)
        for msgid in [1, 32, 33, 24, 193]:
            command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msgid, 100000)
        wait_for(
            lambda: (
                pos() is not None and "GPS_RAW_INT" in state and state["GPS_RAW_INT"].fix_type >= 3
            ),
            120,
            "GPS and local estimate",
        )
        # The estimator and redundant IMUs need their consistency window, measured
        # by the flight stack. GPS fix alone is not sufficient to arm.
        wait_for(
            lambda: (
                "SYS_STATUS" in state
                and bool(
                    state["SYS_STATUS"].onboard_control_sensors_health
                    & mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
                )
                and "EKF_STATUS_REPORT" in state
                and bool(state["EKF_STATUS_REPORT"].flags & mavutil.mavlink.EKF_POS_HORIZ_ABS)
            ),
            120,
            "pre-arm health and absolute position",
        )
        mode("GUIDED")
        command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        wait_for(
            lambda: state["HEARTBEAT"].base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
            20,
            "normal arm",
        )
        command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 2)
        wait_for(lambda: pos() is not None and pos()[2] < -1.7, 60, "takeoff altitude")
        origin = pos()
        log("takeoff_reached", position=origin)
        heading_target = (state["GLOBAL_POSITION_INT"].hdg * 0.01 + 30) % 360
        command(mavutil.mavlink.MAV_CMD_CONDITION_YAW, 30, 10, 1, 1)
        # Position-only setpoints reset GUIDED yaw mode, so finish the sweep first.
        wait_for(
            lambda: (
                abs((state["GLOBAL_POSITION_INT"].hdg * 0.01 - heading_target + 180) % 360 - 180)
                < 3
            ),
            25,
            "controlled yaw sweep",
        )
        log("yaw_sweep_reached", heading_deg=state["GLOBAL_POSITION_INT"].hdg * 0.01)
        pattern(origin)
        if args.external_nav:
            (run / "alignment.request").write_text(
                "GPS pattern complete; validate overlap before sending\n"
            )

            def sender_ready():
                p = run / "sender-status.json"
                if not p.exists():
                    return False
                d = json.loads(p.read_text())
                return (
                    d["sent_count"] >= 60 and time.time_ns() - d["last_send_wall_ns"] < 500_000_000
                )

            wait_for(sender_ready, 60, "sustained gated odometry")
            set_param("VISO_TYPE", 1)
            set_param("EK3_SRC2_POSXY", 6)
            set_param("EK3_SRC2_VELXY", 6)
            hold_sim(3)
            # FC reception health is independent evidence from the sender's packet count.
            wait_for(
                lambda: (
                    "SYS_STATUS" in state
                    and bool(
                        state["SYS_STATUS"].onboard_control_sensors_health
                        & mavutil.mavlink.MAV_SYS_STATUS_SENSOR_VISION_POSITION
                    )
                ),
                15,
                "flight-controller VIO reception health",
            )
            log("vio_reception_healthy")
            source_set(2)
            hold_sim(5)
            set_param("SIM_GPS_DISABLE", 1)
            wait_for(
                lambda: "GPS_RAW_INT" in state and state["GPS_RAW_INT"].fix_type < 3,
                35,
                "GPS loss observed",
            )
            log("gps_loss_observed")
            if args.camera_dropout_seconds:
                # Sensor-time fault starts after GPS is already unavailable. Camera files
                # remain recorded; only the FC-IMU estimator's camera input is suppressed.

                from monitor_vio_age import last_line

                latest = last_line(run / "fc-input/mav0/imu0/data.csv")
                fault = dict(
                    start_sensor_ns=int(latest.split(",")[0]) + 1_000_000_000,
                    duration_s=args.camera_dropout_seconds,
                )
                (run / "camera-outage.tmp").write_text(json.dumps(fault))
                (run / "camera-outage.tmp").replace(run / "camera-outage.json")
                log("camera_outage_requested", **fault)

                def tracking_lost():
                    status = run / "tracking-health.json"
                    return status.exists() and json.loads(status.read_text())["state"] == "lost"

                wait_for(tracking_lost, 40, "latched estimator loss")
                log("tracking_loss_observed")
                # Explicit bounded experiment fallback; do not resume drifted odometry or
                # conjure GPS availability. Measure LAND behavior with GPS still disabled.
                mode("LAND")
                wait_for(
                    lambda: (
                        not (
                            state["HEARTBEAT"].base_mode
                            & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                        )
                    ),
                    90,
                    "degraded land and disarm",
                )
                log("degraded_landing_complete", gps_fix=state["GPS_RAW_INT"].fix_type)
                log("complete", scenario="camera_dropout_land")
                sys.exit(0)
            if args.vio_outage_seconds:
                # Start during the next leg. The sender uses synchronized sensor/FC time,
                # so duration is independent of the simulator's real-time factor.
                fault = dict(
                    start_fc_us=state["LOCAL_POSITION_NED"].time_boot_ms * 1000 + 1_000_000,
                    duration_s=args.vio_outage_seconds,
                )
                (run / "transport-outage.tmp").write_text(json.dumps(fault))
                (run / "transport-outage.tmp").replace(run / "transport-outage.json")
                log("transport_outage_requested", **fault)
            pattern(origin)
            hold_sim(10)
            if args.vio_outage_seconds:

                def recovered():
                    fault_path = run / "fault-status.json"
                    status_path = run / "sender-status.json"
                    if not fault_path.exists() or not status_path.exists():
                        return False
                    fault_status = json.loads(fault_path.read_text())
                    sender_status = json.loads(status_path.read_text())
                    return (
                        fault_status["phase"] == "complete"
                        and sender_status["sent_count"] - fault_status["sent_count"] >= 40
                        and time.time_ns() - sender_status["last_send_wall_ns"] < 500_000_000
                        and bool(
                            state["SYS_STATUS"].onboard_control_sensors_health
                            & mavutil.mavlink.MAV_SYS_STATUS_SENSOR_VISION_POSITION
                        )
                    )

                wait_for(recovered, 20, "resumed odometry and FC reception health")
                log("transport_recovery_observed")
            set_param("SIM_GPS_DISABLE", 0)
            wait_for(
                lambda: "GPS_RAW_INT" in state and state["GPS_RAW_INT"].fix_type >= 3,
                45,
                "GPS returned",
            )
            hold_sim(5)
            source_set(1)
            hold_sim(5)
            log("gps_recovery_requested")
        mode("LAND")
        wait_for(
            lambda: not (state["HEARTBEAT"].base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED),
            90,
            "land and disarm",
        )
        log("complete")
    except Exception as e:
        log("failed", error=str(e))
        if m.target_system:
            m.set_mode("LAND")
        raise
    finally:
        f.close()
        m.close()


if __name__ == "__main__":
    main()
