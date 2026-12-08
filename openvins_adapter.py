"""Convert OpenVINS odomimu fields into the explicit ODOMETRY input contract.

This pure-Python boundary deliberately requires a measured OpenVINS-global to
ArduPilot-NED alignment. The native OpenVINS runner is built separately on the
SSD; this conversion does not require ROS.
"""

import math


def _quat_mul(a, b):
    w, x, y, z = a
    s, i, j, k = b
    return [w*s-x*i-y*j-z*k, w*i+x*s+y*k-z*j,
            w*j-x*k+y*s+z*i, w*k+x*j-y*i+z*s]


def _conj(q):
    return [q[0], -q[1], -q[2], -q[3]]


def _rotate(q, v):
    return _quat_mul(_quat_mul(q, [0, *v]), _conj(q))[1:]


def _upper_diagonal(position_bound, orientation_bound):
    values = [0.0] * 21
    for index in (0, 6, 11):
        values[index] = position_bound
    for index in (15, 18, 20):
        values[index] = orientation_bound
    return values


def _block_bound(matrix, start):
    """Conservative bound on a symmetric 3x3 covariance block after rotation."""
    if len(matrix) != 36 or any(not math.isfinite(float(x)) for x in matrix):
        raise ValueError("expected finite 6x6 row-major covariance")
    bound = max(sum(abs(float(matrix[6 * (start + row) + start + col]))
                    for col in range(3)) for row in range(3))
    if bound <= 0:
        raise ValueError("unavailable covariance block")
    return bound


def convert_odomimu(odom, alignment, quality):
    """Input is a plain dict extracted from OpenVINS nav_msgs/Odometry.

    Alignment's q_ned_global_wxyz and p_ned_global_m are established during
    overlap with GPS, and its q_body_imu_wxyz is R^B_I. Simulator baseline
    requires the IMU and body origins to coincide; lever arms need a separate
    calibrated velocity correction and are rejected here.
    """
    if odom["frame_id"] != "global" or odom["child_frame_id"] != "imu":
        raise ValueError("unexpected OpenVINS frame IDs")
    if alignment.get("p_body_imu_m") != [0, 0, 0]:
        raise ValueError("nonzero IMU lever arm needs body position/velocity correction")
    q_ng = alignment["q_ned_global_wxyz"]
    q_bi = alignment["q_body_imu_wxyz"]
    q_gi = [odom["orientation_xyzw"][3], *odom["orientation_xyzw"][:3]]
    quats = (q_ng, q_bi, q_gi)
    if any(len(q) != 4 or not all(math.isfinite(float(x)) for x in q) or
           abs(sum(float(x)**2 for x in q) - 1) > 1e-3 for q in quats):
        raise ValueError("invalid frame-alignment or estimator quaternion")
    p_gi = odom["position_global_m"]
    v_gi = odom["linear_velocity_global_m_s"]  # upstream odomimu uses global velocity
    p_ng = alignment["p_ned_global_m"]
    if any(len(v) != 3 or not all(math.isfinite(float(x)) for x in v)
           for v in (p_gi, v_gi, p_ng)):
        raise ValueError("invalid position or velocity")
    q_nb = _quat_mul(_quat_mul(q_ng, q_gi), _conj(q_bi))
    p_nb = [a+b for a, b in zip(p_ng, _rotate(q_ng, p_gi))]
    v_nb = _rotate(q_ng, v_gi)
    v_body = _rotate(_conj(q_nb), v_nb)
    pose_cov = odom["pose_covariance_row_major"]
    twist_cov = odom["twist_covariance_row_major"]
    # Upper bounds survive rigid rotation; zero cross terms are conservative
    # per block but do not retain correlations. Revisit for hardware use.
    p_var = _block_bound(pose_cov, 0)
    angle_var = _block_bound(pose_cov, 3)
    v_var = _block_bound(twist_cov, 0)
    return dict(source="vio", frame="local_ned", child_frame="body_frd",
                time_us=int(odom["stamp_us"]) + int(alignment["clock_offset_us"]),
                p_ned_m=p_nb, q_ned_body_wxyz=q_nb, v_body_m_s=v_body,
                # OpenVINS explicitly says angular rates in odomimu are not estimated.
                # ArduCopter 4.6.3 ignores ODOMETRY angular rates; do not use upstream fields.
                omega_body_rad_s=[0, 0, 0],
                pose_covariance_upper_triangular=_upper_diagonal(p_var, angle_var),
                velocity_covariance_upper_triangular=_upper_diagonal(v_var, 100.0),
                # nav_msgs/Odometry has no reset counter. Increment externally
                # whenever OpenVINS relocalizes or the frame alignment changes.
                reset_counter=int(alignment["reset_counter"]), quality=int(quality))
