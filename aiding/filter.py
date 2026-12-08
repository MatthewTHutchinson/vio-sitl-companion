"""Educational loosely coupled inertial/VIO/barometer/magnetometer error-state EKF.

Offline only. Nominal state: NED p,v; Hamilton body-to-NED quaternion; gyro and
accelerometer residual biases. Error ordering: [dp,dv,dtheta,dbg,dba].
VIO shares the FC IMU, so its errors are correlated with this predictor: this
implementation DOES NOT claim statistically independent updates or certified
covariance. It is a transparent ablation baseline, not a replacement for EKF3.
"""

import numpy as np
from scipy.spatial.transform import Rotation


def skew(v):
    x, y, z = v
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def rotation(q):
    return Rotation.from_quat(np.asarray(q)[[1, 2, 3, 0]]).as_matrix()


def quaternion(r):
    return Rotation.from_matrix(r).as_quat()[[3, 0, 1, 2]]


class AidedFilter:
    def __init__(self, p, v, q):
        self.p = np.array(p, dtype=float)
        self.v = np.array(v, dtype=float)
        self.R = rotation(q)
        self.bg = np.zeros(3)
        self.ba = np.zeros(3)
        self.P = np.diag(
            [0.1**2] * 3 + [0.15**2] * 3 + [np.deg2rad(5) ** 2] * 3 + [0.02**2] * 3 + [0.1**2] * 3
        )
        self.counts = {k: dict(accepted=0, rejected=0) for k in ["vio", "baro", "mag"]}

    def predict(self, gyro, accel, dt):
        """Propagate nominal dynamics and small-error covariance in seconds.

        For right attitude error R_true=R*Exp(dtheta):
        dv_dot = -R*[specific_force]x*dtheta - R*dba.
        dtheta_dot = -[angular_rate]x*dtheta - dbg.
        """
        if not 0 < dt <= 0.1:
            raise ValueError("invalid or missing IMU interval")
        w = np.asarray(gyro) - self.bg
        f = np.asarray(accel) - self.ba
        if not np.isfinite(np.r_[w, f]).all():
            raise ValueError("nonfinite IMU")
        mid = self.R @ Rotation.from_rotvec(w * dt * 0.5).as_matrix()
        a = mid @ f + np.array([0, 0, 9.8])  # rest accelerometer reads approximately -g on body Z
        self.p += self.v * dt + 0.5 * a * dt * dt
        self.v += a * dt
        F = np.zeros((15, 15))
        F[0:3, 3:6] = np.eye(3)
        F[3:6, 6:9] = -mid @ skew(f)
        F[3:6, 12:15] = -mid
        F[6:9, 6:9] = -skew(w)
        F[6:9, 9:12] = -np.eye(3)
        Phi = np.eye(15) + F * dt + 0.5 * (F @ F) * dt * dt
        # Explicit development noise densities, NOT fitted hardware values.
        Q = np.diag([0] * 3 + [0.15**2] * 3 + [0.015**2] * 3 + [0.0005**2] * 3 + [0.005**2] * 3)
        self.P = Phi @ self.P @ Phi.T + Q * dt
        self.R = self.R @ Rotation.from_rotvec(w * dt).as_matrix()
        self.P = (self.P + self.P.T) * 0.5

    def update(self, residual, H, noise, kind, gate):
        """Innovation gating, Joseph covariance update and error-state injection.

        Joseph form preserves covariance symmetry/PSD better under roundoff.
        After rotating nominal attitude, reset the small-error coordinates too.
        """
        y = np.atleast_1d(residual)
        V = np.atleast_2d(noise)
        if not np.isfinite(y).all():
            self.counts[kind]["rejected"] += 1
            return False
        S = H @ self.P @ H.T + V
        nis = float(y @ np.linalg.solve(S, y))
        if not np.isfinite(nis) or nis > gate:
            self.counts[kind]["rejected"] += 1
            return False
        K = np.linalg.solve(S, H @ self.P).T
        dx = K @ y
        A = np.eye(15) - K @ H
        self.P = A @ self.P @ A.T + K @ V @ K.T
        self.p += dx[:3]
        self.v += dx[3:6]
        self.R = self.R @ Rotation.from_rotvec(dx[6:9]).as_matrix()
        self.bg += dx[9:12]
        self.ba += dx[12:15]
        J = np.eye(15)
        J[6:9, 6:9] -= 0.5 * skew(dx[6:9])
        self.P = J @ self.P @ J.T
        self.P = (self.P + self.P.T) * 0.5
        self.counts[kind]["accepted"] += 1
        return True

    def update_vio(self, p, v, q, pos_var, vel_var, angle_var):
        y = np.r_[
            np.asarray(p) - self.p,
            np.asarray(v) - self.v,
            Rotation.from_matrix(self.R.T @ rotation(q)).as_rotvec(),
        ]
        H = np.zeros((9, 15))
        H[:9, :9] = np.eye(9)
        # Floors avoid treating ideal simulation VIO as exact truth. Correlations
        # remain unmodeled even with floors; don't interpret these as guarantees.
        V = np.diag(
            [max(pos_var, 0.1**2)] * 3
            + [max(vel_var, 0.15**2)] * 3
            + [max(angle_var, np.deg2rad(5) ** 2)] * 3
        )
        return self.update(y, H, V, "vio", 30.0)

    def update_baro(self, altitude_up, datum):
        # h = -p_D + datum. datum is set once during initialization, never from GT.
        H = np.zeros((1, 15))
        H[0, 2] = -1
        return self.update([altitude_up - (-self.p[2] + datum)], H, [[0.15**2]], "baro", 9.0)

    def update_mag(self, body_field, world_field):
        m = np.asarray(body_field, dtype=float)
        ref = np.asarray(world_field, dtype=float)
        norm = np.linalg.norm(m)
        base = np.linalg.norm(ref)
        # Reject gross field-strength changes before using normalized direction.
        if not np.isfinite(m).all() or base < 1e-9 or not 0.7 * base < norm < 1.3 * base:
            self.counts["mag"]["rejected"] += 1
            return False
        predicted = self.R.T @ (ref / base)
        H = np.zeros((3, 15))
        H[:, 6:9] = skew(predicted)
        return self.update(m / norm - predicted, H, np.eye(3) * 0.05**2, "mag", 16.0)

    def state(self):
        return dict(
            p=self.p.tolist(),
            v=self.v.tolist(),
            q=quaternion(self.R).tolist(),
            position_sigma_m=np.sqrt(np.diag(self.P)[:3]).tolist(),
        )
