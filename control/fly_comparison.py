"""Fly the SAME timed reference with stock position control or our outer loop.

Only launched by our local Gazebo harness. GPS/EKF3 stays identical in both
arms of this first experiment. Truth is recorded separately, never fed here.
"""

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np

from control.outer_loop import OuterLoop, square_reference
from integration.mavlink import mavutil


def main():
    p = argparse.ArgumentParser()
    p.add_argument("output")
    p.add_argument("--controller", choices=["native", "custom"], required=True)
    a = p.parse_args()
    run = Path(a.output).parent
    # Require the harness's manifest and explicit controller selection; no endpoint CLI.
    manifest = json.loads((run / "manifest.json").read_text())
    if manifest["options"].get("controller") != a.controller:
        raise SystemExit("requires local simulation harness")
    m = mavutil.mavlink_connection("udpin:127.0.0.1:14552", source_system=245)
    f = Path(a.output).open("w")
    samples = (run / "controller.jsonl").open("w")
    state = {}
    wall = time.monotonic()
    armed = False

    def log(event, **kw):
        f.write(json.dumps(dict(event=event, wall_s=time.monotonic() - wall, **kw)) + "\n")
        f.flush()

    def pump(timeout=0.1):
        msg = m.recv_match(blocking=True, timeout=timeout)
        if msg:
            state[msg.get_type()] = msg
            if msg.get_type() in ["LOCAL_POSITION_NED", "HEARTBEAT", "STATUSTEXT", "COMMAND_ACK"]:
                log(msg.get_type(), **msg.to_dict())
        return msg

    def wait(pred, seconds, label):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            pump()
            if pred():
                return
        raise RuntimeError("timeout: " + label)

    def command(cmd, *args):
        m.mav.command_long_send(
            m.target_system, m.target_component, cmd, 0, *(list(args) + [0] * (7 - len(args)))
        )

    def parameter(name, value=None):
        state.pop("PARAM_VALUE", None)
        if value is None:
            m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
        else:
            m.mav.param_set_send(
                m.target_system,
                m.target_component,
                name.encode(),
                value,
                mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
            )
        wait(lambda: "PARAM_VALUE" in state and state["PARAM_VALUE"].param_id == name, 10, name)
        observed = float(state["PARAM_VALUE"].param_value)
        if value is not None and abs(observed - value) > 1e-5:
            raise RuntimeError("parameter readback failed: " + name)
        log("parameter", name=name, value=observed)
        return observed

    def mode(name):
        m.set_mode(m.mode_mapping()[name])
        wait(
            lambda: (
                state.get("HEARTBEAT") is not None
                and state["HEARTBEAT"].custom_mode == m.mode_mapping()[name]
            ),
            15,
            name,
        )

    def position_target(pd):
        # Mask 3576 deliberately reproduces the existing POSITION-ONLY interface.
        # Our controller additionally uses analytic velocity/acceleration feedforward;
        # the report identifies this difference instead of claiming equal tuning.
        m.mav.set_position_target_local_ned_send(
            0, m.target_system, m.target_component, 1, 3576, *pd, 0, 0, 0, 0, 0, 0, 0, 0
        )

    try:
        hb = m.wait_heartbeat(timeout=30)
        if not hb or hb.autopilot != 3 or hb.type != 2:
            raise RuntimeError("expected local ArduPilot quadrotor")
        state["HEARTBEAT"] = hb
        parameter("AHRS_EKF_TYPE", 3)
        parameter("WP_YAW_BEHAVIOR", 0)
        parameter("GUID_OPTIONS", 8 if a.controller == "custom" else 0)
        # Freeze hover learning so thrust calibration cannot change mid-comparison.
        parameter("MOT_HOVER_LEARN", 0)
        hover = parameter("MOT_THST_HOVER")
        if not 0.15 <= hover <= 0.65:
            raise RuntimeError("unexpected hover calibration")
        for mid, hz in [(32, 50), (30, 20), (83, 20), (1, 5), (193, 5), (24, 5)]:
            command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, mid, 1e6 / hz)
        wait(
            lambda: (
                "LOCAL_POSITION_NED" in state
                and "ATTITUDE" in state
                and "GPS_RAW_INT" in state
                and state["GPS_RAW_INT"].fix_type >= 3
                and "SYS_STATUS" in state
                and state["SYS_STATUS"].onboard_control_sensors_health
                & mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
                and "EKF_STATUS_REPORT" in state
                and state["EKF_STATUS_REPORT"].flags & mavutil.mavlink.EKF_POS_HORIZ_ABS
            ),
            180,
            "navigation and prearm",
        )
        mode("GUIDED")
        command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        wait(lambda: state["HEARTBEAT"].base_mode & 128, 20, "armed")
        armed = True
        command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 2)
        wait(lambda: state["LOCAL_POSITION_NED"].z < -1.8, 60, "takeoff")
        # Both runs use native takeoff/settling. Measure hover thrust from its actual
        # ATTITUDE_TARGET output while vertical speed and attitude are near zero.
        msg = state["LOCAL_POSITION_NED"]
        origin = np.array([msg.x, msg.y, -2.0])
        begin = msg.time_boot_ms * 0.001
        hover_samples = {}
        while state["LOCAL_POSITION_NED"].time_boot_ms * 0.001 - begin < 8:
            position_target(origin)
            pump(0.05)
            local = state["LOCAL_POSITION_NED"]
            att = state["ATTITUDE"]
            target = state.get("ATTITUDE_TARGET")
            if (
                target
                and local.time_boot_ms * 0.001 - begin > 5
                and abs(local.vz) < 0.1
                and abs(local.z + 2) < 0.15
                and math.hypot(att.roll, att.pitch) < math.radians(5)
            ):
                hover_samples[target.time_boot_ms] = float(target.thrust)
        if len(hover_samples) < 20:
            raise RuntimeError("insufficient stationary hover calibration")
        nominal_hover = hover
        hover = float(np.median(list(hover_samples.values())))
        if not 0.15 <= hover <= 0.65:
            raise RuntimeError("invalid measured hover thrust")
        log("hover_calibrated", nominal=nominal_hover, measured=hover, samples=len(hover_samples))
        # Our norm(f) already compensates tilt. Disable ArduPilot's extra angle
        # boost during custom control so the same compensation is not applied twice.
        if a.controller == "custom":
            parameter("ATC_ANGLE_BOOST", 0)
        yaw = state["ATTITUDE"].yaw
        ctl = OuterLoop(hover)
        start = state["LOCAL_POSITION_NED"].time_boot_ms * 0.001
        last = start
        last_rx = time.monotonic()
        last_stamp = None
        log(
            "comparison_start",
            fc_time_s=start,
            origin=origin.tolist(),
            yaw=yaw,
            controller=a.controller,
            hover_thrust=hover,
        )
        (run / "controller-config.json").write_text(
            json.dumps(
                dict(
                    controller=a.controller,
                    origin=origin.tolist(),
                    yaw=yaw,
                    hover_thrust=hover,
                    nominal_hover_thrust=nominal_hover,
                    hover_samples=len(hover_samples),
                    angle_boost=0 if a.controller == "custom" else 1,
                    side_m=1.5,
                    leg_seconds=6,
                    hold_seconds=6,
                    rate_hz=20,
                    navigation="GPS/EKF3",
                    reference="quintic square",
                    native_interface="position only",
                    custom_interface="attitude and normalized thrust",
                ),
                indent=2,
            )
        )
        deadline = time.monotonic() + 200
        while time.monotonic() < deadline:
            pump(0.05)
            msg = state["LOCAL_POSITION_NED"]
            now = msg.time_boot_ms * 0.001
            if msg.time_boot_ms != last_stamp:
                last_rx = time.monotonic()
                last_stamp = msg.time_boot_ms
            if time.monotonic() - last_rx > 1:
                raise RuntimeError("stale position telemetry")
            if state["HEARTBEAT"].custom_mode != m.mode_mapping()["GUIDED"]:
                raise RuntimeError("unexpected flight mode")
            if now - last < 0.049:
                continue
            dt = now - last
            last = now
            t = now - start
            if dt > 0.2:
                raise RuntimeError("control clock gap")
            if t > 30:
                break
            pos = np.array([msg.x, msg.y, msg.z])
            vel = np.array([msg.vx, msg.vy, msg.vz])
            if np.linalg.norm(pos - origin) > 8 or not -5 < pos[2] < -0.3:
                raise RuntimeError("experiment flight envelope exceeded")
            pd, vd, ad = square_reference(t, origin)
            out = ctl.update(pos, vel, pd, vd, ad, yaw, dt)
            if a.controller == "custom":
                # Quaternion + collective thrust; mask 7 ignores all body-rate fields.
                m.mav.set_attitude_target_send(
                    msg.time_boot_ms,
                    m.target_system,
                    m.target_component,
                    7,
                    out["q"],
                    0,
                    0,
                    0,
                    out["thrust"],
                )
            else:
                position_target(pd)
            samples.write(
                json.dumps(
                    dict(
                        t=t,
                        fc_time_s=now,
                        p=pos.tolist(),
                        v=vel.tolist(),
                        pd=pd.tolist(),
                        vd=vd.tolist(),
                        ad=ad.tolist(),
                        dt=dt,
                        command=out if a.controller == "custom" else None,
                    )
                )
                + "\n"
            )
            samples.flush()
        else:
            raise RuntimeError("comparison wall-time deadline")
        log("comparison_complete")
        if a.controller == "custom":
            parameter("ATC_ANGLE_BOOST", 1)
        mode("LAND")
        wait(lambda: not (state["HEARTBEAT"].base_mode & 128), 90, "landing and disarm")
        armed = False
        log("complete")
    except Exception as e:
        log("failed", error=str(e))
        if armed:
            if a.controller == "custom":
                parameter("ATC_ANGLE_BOOST", 1)
            # Keep the harness alive until controlled landing is observed or timeout.
            mode("LAND")
            wait(lambda: not (state["HEARTBEAT"].base_mode & 128), 90, "abort landing")
        raise
    finally:
        samples.close()
        f.close()
        m.close()


if __name__ == "__main__":
    main()
