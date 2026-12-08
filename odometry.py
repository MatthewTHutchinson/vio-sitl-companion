"""Validate a VIO estimate and encode ArduCopter 4.6.3-compatible ODOMETRY."""

import math
import os


def encode_vio(mav, estimate):
    """Input contract: local NED position, BODY_FRD velocity, body→NED quaternion.

    `time_us` is the measurement time in a clock mapped to the autopilot,
    not the time this encoder or transport happens to run.
    """
    if estimate.get("source") != "vio":
        raise ValueError("only real VIO outputs are accepted, never simulator truth")
    if estimate.get("frame") != "local_ned" or estimate.get("child_frame") != "body_frd":
        raise ValueError("requires local NED position and body FRD velocity")
    q = estimate["q_ned_body_wxyz"]
    p = estimate["p_ned_m"]
    v = estimate["v_body_m_s"]
    omega = estimate["omega_body_rad_s"]
    pose_cov = estimate["pose_covariance_upper_triangular"]
    vel_cov = estimate["velocity_covariance_upper_triangular"]
    if any(
        len(x) != n for x, n in ((q, 4), (p, 3), (v, 3), (omega, 3), (pose_cov, 21), (vel_cov, 21))
    ):
        raise ValueError("wrong vector or covariance length")
    if not all(
        math.isfinite(float(n)) for part in (q, p, v, omega, pose_cov, vel_cov) for n in part
    ):
        raise ValueError("nonfinite VIO state or covariance")
    if abs(sum(float(n) ** 2 for n in q) - 1) > 0.02:
        raise ValueError("body-to-NED quaternion is not normalized")
    # Diagonal offsets in 6x6 upper triangular MAVLink covariance order.
    if any(float(cov[i]) <= 0 for cov in (pose_cov, vel_cov) for i in (0, 6, 11, 15, 18, 20)):
        raise ValueError("covariance diagonal must be positive")
    quality = int(estimate["quality"])
    time_us = int(estimate["time_us"])
    reset = int(estimate.get("reset_counter", 0))
    if not 1 <= quality <= 100 or time_us < 0 or not 0 <= reset <= 255:
        raise ValueError("invalid quality, timestamp or reset counter")

    os.environ.setdefault("MAVLINK20", "1")
    from integration.mavlink import mavutil

    return mav.odometry_encode(
        time_us,
        mavutil.mavlink.MAV_FRAME_LOCAL_FRD,
        mavutil.mavlink.MAV_FRAME_BODY_FRD,
        *p,
        q,
        *v,
        *omega,
        pose_cov,
        vel_cov,
        reset,
        mavutil.mavlink.MAV_ESTIMATOR_TYPE_VISION,
        quality,
    )
