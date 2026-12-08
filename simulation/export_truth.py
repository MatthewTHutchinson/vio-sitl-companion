"""Compose the known Iris scene hierarchy into world-frame IMU ground truth.

Gazebo dynamic_pose/info contains poses relative to each entity's parent.
For this generated scene: world -> iris_with_ardupilot -> iris_with_standoffs
-> imu_link -> imu_sensor. The final sensor transform is a 180-degree X turn.
Never send this truth stream to the VIO bridge as though it were an estimate.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np


def quat_mul(a, b):
    x, y, z, w = a
    u, v, s, t = b
    return np.array(
        [
            w * u + x * t + y * s - z * v,
            w * v - x * s + y * t + z * u,
            w * s + x * v - y * u + z * t,
            w * t - x * u - y * v - z * s,
        ]
    )


def rotate(q, v):
    q = np.asarray(q, dtype=float)
    q = q / np.linalg.norm(q)
    return quat_mul(quat_mul(q, np.r_[v, 0]), np.r_[-q[:3], q[3]])[:3]


def compose(parent, child):
    p, q = parent
    r, s = child
    return p + rotate(q, r), quat_mul(q, s)


def pose(d):
    p = d.get("position", {})
    q = d.get("orientation", {})
    return np.array([p.get(k, 0.0) for k in ["x", "y", "z"]]), np.array(
        [q.get(k, 0.0) for k in ["x", "y", "z", "w"]]
    )


def export(source, dest):
    rows = []
    for line in Path(source).open():
        d = json.loads(line)
        stamp = d["header"]["stamp"]
        t = int(stamp.get("sec", 0)) * 10**9 + int(stamp.get("nsec", 0))
        byname = {}
        for x in d["pose"]:
            if x["name"] in byname:
                raise ValueError("ambiguous entity name")
            byname[x["name"]] = x
        chain = [
            pose(byname[k]) for k in ["iris_with_ardupilot", "iris_with_standoffs", "imu_link"]
        ]
        p, q = compose(compose(chain[0], chain[1]), chain[2])
        p, q = compose((p, q), (np.zeros(3), np.array([1.0, 0, 0, 0])))
        rows.append((t, p, q))
    ts = np.array([r[0] for r in rows], dtype=np.int64)
    if len(ts) < 3 or np.any(np.diff(ts) <= 0):
        raise ValueError("insufficient/nonmonotonic truth")
    positions = np.array([r[1] for r in rows])
    velocity = np.gradient(positions, (ts - ts[0]) * 1e-9, axis=0)
    with Path(dest).open("w") as f:
        f.write("#timestamp,p_x,p_y,p_z,q_w,q_x,q_y,q_z,v_x,v_y,v_z,bgx,bgy,bgz,bax,bay,baz\n")
        writer = csv.writer(f)
        for i, (t, p, q) in enumerate(rows):
            writer.writerow([t, *p, q[3], *q[:3], *velocity[i], 0, 0, 0, 0, 0, 0])
    print(
        json.dumps(
            {
                "samples": len(ts),
                "duration_s": float((ts[-1] - ts[0]) * 1e-9),
                "position_min": positions.min(0).tolist(),
                "position_max": positions.max(0).tolist(),
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("source")
    p.add_argument("output")
    a = p.parse_args()
    export(a.source, a.output)
