"""Educational strapdown IMU-only dead reckoning, without GPS/camera corrections.

Gyros rotate the IMU frame into the initial gravity-aligned world. Accelerometers
measure specific force, so rotate it into that world and subtract gravity before
integrating velocity and position. Small attitude/bias errors therefore accumulate
into large position errors. Initial yaw and position remain arbitrary.
"""

import argparse
import json
from pathlib import Path

import numpy as np


def skew(v):
    x, y, z = v
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0.0]])


def exp_rotation(v):
    """Rodrigues exponential: an axis-angle increment becomes a rotation matrix."""
    theta = np.linalg.norm(v)
    w = skew(v)
    if theta < 1e-8:
        return np.eye(3) + w + 0.5 * w @ w
    return np.eye(3) + (np.sin(theta) / theta) * w + ((1 - np.cos(theta)) / theta**2) * w @ w


def gravity_alignment(force):
    """Map initial measured upward specific force to world +Z; yaw is arbitrary."""
    a = force / np.linalg.norm(force)
    b = np.array([0.0, 0.0, 1.0])
    cross = np.cross(a, b)
    cosine = np.clip(a @ b, -1.0, 1.0)
    if cosine > 1 - 1e-12:
        return np.eye(3)
    if cosine < -1 + 1e-12:
        return np.diag([1.0, -1.0, -1.0])
    w = skew(cross)
    return np.eye(3) + w + w @ w / (1 + cosine)


def integrate(samples, rotation, bias, gravity=9.8):
    """Midpoint attitude/force integration; no hidden stationary resets or truth.

    samples columns: seconds, gyro XYZ rad/s, specific-force XYZ m/s².
    Returns seconds, position XYZ m, velocity XYZ m/s in the initial world.
    """
    samples = np.asarray(samples)
    r = rotation.copy()
    p = np.zeros(3)
    v = np.zeros(3)
    result = np.zeros((len(samples), 7))
    result[0, 0] = samples[0, 0]
    for i in range(1, len(samples)):
        before, after = samples[i - 1], samples[i]
        dt = after[0] - before[0]
        if not 0 < dt <= 0.02:
            raise ValueError("nonmonotonic or unsupported IMU gap")
        angular = 0.5 * (before[1:4] + after[1:4]) - bias
        midpoint = r @ exp_rotation(angular * dt * 0.5)
        acceleration = midpoint @ (0.5 * (before[4:7] + after[4:7])) - np.array([0.0, 0.0, gravity])
        p = p + v * dt + 0.5 * acceleration * dt * dt
        v = v + acceleration * dt
        r = r @ exp_rotation(angular * dt)
        result[i] = [after[0], *p, *v]
    return result


def run(folder):
    folder = Path(folder)
    out = folder / "imu-only"
    out.mkdir(exist_ok=False)
    samples = np.loadtxt(folder / "sensors/mav0/imu0/data.csv", delimiter=",", comments="#")
    samples[:, 0] *= 1e-9
    # This lab flight explicitly starts stationary. Ignore startup contact impulses.
    initial = samples[(samples[:, 0] >= 2) & (samples[:, 0] < 4)]
    if len(initial) < 100:
        raise ValueError("missing stationary initialization window")
    bias = initial[:, 1:4].mean(0)
    force = initial[:, 4:7].mean(0)
    if np.max(initial[:, 1:4].std(0)) > 0.01 or np.max(initial[:, 4:7].std(0)) > 0.1:
        raise ValueError("initialization window was not stationary")
    states = integrate(samples[samples[:, 0] >= 4], gravity_alignment(force), bias)
    np.savetxt(
        out / "trajectory.csv", states, delimiter=",", header="time_s,x,y,z,vx,vy,vz", comments=""
    )
    manifest = dict(
        algorithm="midpoint strapdown dead reckoning",
        initialization_window_s=[2, 4],
        initial_velocity_m_s=[0, 0, 0],
        gyro_bias_rad_s=bias.tolist(),
        gravity_m_s2=9.8,
        accelerometer_bias="not separately observable from gravity in one static orientation; assumed zero",
        initial_yaw="arbitrary",
        truth_used=False,
        camera_used=False,
        zupt_after_initialization=False,
        imu_samples=len(states),
        duration_s=float(states[-1, 0] - states[0, 0]),
    )
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("run")
    a = p.parse_args()
    run(a.run)
