"""Educational NED position/velocity controller. No communication or truth input.

NED: +z points DOWN. Body FRD: +z also points down, so rotor thrust is -body_z.
All vectors use meters, seconds and radians; normalized thrust is dimensionless.
"""

import math
from dataclasses import dataclass

import numpy as np

G = 9.8


def square_reference(t, origin, side=1.5, leg_seconds=6.0):
    """Quintic rest-to-rest legs: position, velocity, acceleration are continuous.

    s(u)=10u^3-15u^4+6u^5 has zero speed AND acceleration at each endpoint.
    This is a time-indexed reference, unlike the old arrival-triggered waypoints.
    """
    vertices = np.array([[0, 0, 0], [side, 0, 0], [side, side, 0], [0, side, 0], [0, 0, 0.0]])
    t = max(0.0, t)
    leg = min(3, int(t / leg_seconds))
    u = min(1.0, (t - leg * leg_seconds) / leg_seconds)
    s = 10 * u**3 - 15 * u**4 + 6 * u**5
    sd = (30 * u**2 - 60 * u**3 + 30 * u**4) / leg_seconds
    sdd = (60 * u - 180 * u**2 + 120 * u**3) / leg_seconds**2
    delta = vertices[leg + 1] - vertices[leg]
    return np.asarray(origin) + vertices[leg] + s * delta, sd * delta, sdd * delta


def rotation_quaternion(r):
    """Convert body-to-NED rotation to MAVLink's unit [w,x,y,z] quaternion.

    Eigenvector construction stays well-conditioned even near 180 degree yaw.
    """
    xx, xy, xz = r[0]
    yx, yy, yz = r[1]
    zx, zy, zz = r[2]
    k = (
        np.array(
            [
                [xx - yy - zz, xy + yx, xz + zx, zy - yz],
                [xy + yx, yy - xx - zz, yz + zy, xz - zx],
                [xz + zx, yz + zy, zz - xx - yy, yx - xy],
                [zy - yz, xz - zx, yx - xy, xx + yy + zz],
            ]
        )
        / 3
    )
    _, v = np.linalg.eigh(k)
    q = v[:, -1][[3, 0, 1, 2]]
    return q if q[0] >= 0 else -q


@dataclass
class OuterLoop:
    # For e'' + Kd e' + Kp e = 0, Kp=omega_n^2 and Kd=2*zeta*omega_n.
    # XY: omega_n=1.2 rad/s, zeta=1. Z is slightly stiffer.
    hover_thrust: float = 0.39
    z_integral: float = 0.0

    def update(self, p, v, pd, vd, ad, yaw, dt):
        p, v, pd, vd, ad = map(lambda x: np.asarray(x, dtype=float), (p, v, pd, vd, ad))
        if not all(np.isfinite(x).all() for x in (p, v, pd, vd, ad)) or not 0 < dt <= 0.2:
            raise ValueError("invalid state or control timestep")
        ep = pd - p
        ev = vd - v
        # A bounded integral compensates small vertical thrust-model errors.
        candidate = float(np.clip(self.z_integral + ep[2] * dt, -1.0, 1.0))
        a = ad + np.array([1.44, 1.44, 2.25]) * ep + np.array([2.4, 2.4, 3.0]) * ev
        a[2] += 0.6 * candidate
        unclipped_z = a[2]
        a[2] = np.clip(a[2], -3.0, 3.0)
        # Limit tilt to 20 degrees. Keep positive vertical thrust authority.
        down = G - a[2]
        xy = np.linalg.norm(a[:2])
        max_xy = down * math.tan(math.radians(20))
        if xy > max_xy:
            a[:2] *= max_xy / xy
        # a = g*e3 - (T/m)*b3  => b3=(g*e3-a)/||g*e3-a||.
        specific_thrust = np.array([0.0, 0.0, G]) - a
        magnitude = np.linalg.norm(specific_thrust)
        b3 = specific_thrust / magnitude
        # Select heading, then complete an orthonormal right-handed body frame.
        heading = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        b2 = np.cross(b3, heading)
        b2 /= np.linalg.norm(b2)
        b1 = np.cross(b2, b3)
        q = rotation_quaternion(np.column_stack([b1, b2, b3]))
        # ArduPilot accepts normalized collective thrust, not Newtons or PWM.
        # The hover point supplies a local force-to-command approximation.
        raw = self.hover_thrust * magnitude / G
        thrust = float(np.clip(raw, 0.1, 0.8))
        saturated = bool(raw != thrust or unclipped_z != a[2] or xy > max_xy)
        if not saturated:
            self.z_integral = candidate  # conditional anti-windup
        return dict(
            q=q.tolist(),
            thrust=thrust,
            acceleration=a.tolist(),
            position_error=ep.tolist(),
            velocity_error=ev.tolist(),
            saturated=saturated,
        )
