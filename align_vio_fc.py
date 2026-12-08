"""Fit VIO-world to FC-NED alignment from GPS-overlap observations, not truth.

Fit a rigid transform and effective time offset on early moving observations;
validate on later observations. Unit scale is mandatory. The IMU/body origins
and axes coincide in this lab's generated Iris model, not arbitrary hardware.
"""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from integration.frames import conj as _conj
from integration.frames import quat_mul as _quat_mul
from integration.frames import rotate as _rotate


def normalized(q):
    q = np.asarray(q, dtype=float)
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def qmean(qs):
    _, vectors = np.linalg.eigh(qs.T @ qs)
    q = vectors[:, -1]
    return q if q[0] >= 0 else -q


def interpolate_q(t, qt, q):
    q = q.copy()
    for i in range(1, len(q)):
        if q[i - 1] @ q[i] < 0:
            q[i] *= -1
    return normalized(np.column_stack([np.interp(t, qt, q[:, i]) for i in range(4)]))


def fit(vt, vp, vq, pt, fp, qt, fq):
    keep = (vt > max(pt[0], qt[0]) + 0.3) & (vt < min(pt[-1], qt[-1]) - 0.3)
    vt, vp, vq = vt[keep], vp[keep], vq[keep]
    if len(vt) < 100:
        raise ValueError("insufficient overlap")
    # Exclude quiescent tail so held-out validation includes actual movement.
    delta = np.linalg.norm(np.diff(vp, axis=0), axis=1)
    moving = np.flatnonzero(delta > 0.002)
    if len(moving) < 30:
        raise ValueError("insufficient translation for alignment validation")
    stop = moving[-1] + 2
    vt, vp, vq = vt[:stop], vp[:stop], vq[:stop]
    cut = int(len(vt) * 0.6)
    train = np.arange(len(vt)) < cut
    held = ~train
    sweep = np.arange(-0.25, 0.2501, 0.002)
    candidates = []
    for offset in sweep:
        times = vt + offset
        qfc = interpolate_q(times, qt, fq)
        pfc = np.column_stack([np.interp(times, pt, fp[:, i]) for i in range(3)])
        relative = normalized([_quat_mul(a, _conj(b)) for a, b in zip(qfc, vq)])
        rotation = qmean(relative[train])
        rotp = np.array([_rotate(rotation, p) for p in vp])
        translation = np.median(pfc[train] - rotp[train], axis=0)
        perr = np.linalg.norm(rotp + translation - pfc, axis=1)
        angle = 2 * np.arccos(np.clip(np.abs(relative @ rotation), 0, 1))
        candidates.append(
            (
                float(np.mean(perr[train] ** 2 + angle[train] ** 2)),
                offset,
                rotation,
                translation,
                perr,
                angle,
            )
        )
    best = min(candidates, key=lambda c: c[0])
    _, offset, q, p, pe, ae = best
    prms = float(np.sqrt(np.mean(pe[held] ** 2)))
    arms = float(np.degrees(np.sqrt(np.mean(ae[held] ** 2))))
    rotation_span = float(np.degrees(np.max(2 * np.arccos(np.clip(np.abs(vq @ vq[0]), 0, 1)))))
    valid = abs(offset) < 0.249 and prms < 0.3 and arms < 5 and rotation_span > 20
    return dict(
        validated=bool(valid),
        q_ned_global_wxyz=q.tolist(),
        p_ned_global_m=p.tolist(),
        q_body_imu_wxyz=[1, 0, 0, 0],
        p_body_imu_m=[0, 0, 0],
        clock_offset_us=round(offset * 1e6),
        reset_counter=0,
        fit_samples=int(train.sum()),
        held_out_samples=int(held.sum()),
        rotation_span_deg=rotation_span,
        held_out_position_rmse_m=prms,
        held_out_orientation_rmse_deg=arms,
        fit_position_rmse_m=float(np.sqrt(np.mean(pe[train] ** 2))),
        scope="GPS-overlap effective state-clock offset and rigid frame alignment; not hardware acquisition calibration",
    )


def load_fc(path, kind, keys):
    rows = [d for line in Path(path).open() if (d := json.loads(line))["mavpackettype"] == kind]
    bytime = {d["time_boot_ms"]: d for d in rows}
    rows = [bytime[k] for k in sorted(bytime)]
    if len(rows) < 100:
        raise ValueError("insufficient " + kind)
    return np.array([d["time_boot_ms"] * 0.001 for d in rows]), np.array(
        [[d[k] for k in keys] for d in rows]
    )


def main():
    p = argparse.ArgumentParser()
    p.add_argument("run")
    a = p.parse_args()
    r = Path(a.run)
    rows = [x for x in csv.DictReader((r / "live-vio.csv").open()) if x["visual_ready"] == "1"]
    vt = np.array([float(x["t_imu"]) for x in rows])
    vp = np.array([[float(x[k]) for k in ["x", "y", "z"]] for x in rows])
    vq = normalized([[float(x["q_GtoI_" + k]) for k in ["w", "x", "y", "z"]] for x in rows])
    pt, fp = load_fc(r / "fc-observations.jsonl", "LOCAL_POSITION_NED", ["x", "y", "z"])
    qt, fq = load_fc(r / "fc-observations.jsonl", "ATTITUDE_QUATERNION", ["q1", "q2", "q3", "q4"])
    result = fit(vt, vp, vq, pt, fp, qt, normalized(fq))
    result["source_sha256"] = {
        name: hashlib.sha256((r / name).read_bytes()).hexdigest()
        for name in ["live-vio.csv", "fc-observations.jsonl"]
    }
    (r / "alignment-candidate.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
