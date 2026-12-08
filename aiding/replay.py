"""Replay four aiding ablations on identical logged inputs, without flight output.

VIO is initialized/aligned using the existing pre-switch alignment. Barometer
zero and magnetic world vector are initialized from past sensor data and initial
VIO pose, never truth. This measures relative aiding, not surveyed true heading.
BIN sample timestamps remain FC timestamps; hardware acquisition accuracy is not
claimed. Full IMU/VIO cross-correlation is not modeled by this educational filter.
"""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from aiding.filter import AidedFilter, rotation
from integration.mavlink import mavutil
from native_vio_adapter import convert_native


def file_digest(path):
    """Fingerprint inputs in chunks without loading a large flight log in RAM."""
    digest = hashlib.sha256()
    with Path(path).open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def replay(run, out):
    run = Path(run)
    out = Path(out)
    out.mkdir(exist_ok=False)
    alignment = json.loads((run / "alignment.json").read_text())
    offset = alignment["clock_offset_us"] * 1e-6
    flight = json.loads((run / "flight-evaluation.json").read_text())
    switch_time = flight["source_switch_fc_time_s"]
    begin = switch_time
    end = begin + 35
    measurements = []
    for row in csv.DictReader((run / "fc-live-vio.csv").open()):
        try:
            e = convert_native(row, alignment, float(row["t_imu"]))
        except (ValueError, KeyError):
            continue
        t = e["time_us"] * 1e-6
        if begin <= t <= end:
            v = rotation(e["q_ned_body_wxyz"]) @ e["v_body_m_s"]
            measurements.append(
                (
                    t,
                    "vio",
                    dict(
                        p=e["p_ned_m"],
                        v=v,
                        q=e["q_ned_body_wxyz"],
                        pos_var=float(row["position_variance_bound"]),
                        vel_var=float(row["velocity_variance_bound"]),
                        angle_var=float(row["orientation_variance_bound"]),
                    ),
                )
            )
    if len(measurements) < 100:
        raise ValueError("insufficient valid VIO measurements")
    begin = measurements[0][0]
    initial = measurements[0][2]
    imu = np.loadtxt(run / "fc-input/mav0/imu0/data.csv", delimiter=",", comments="#")
    imu[:, 0] *= 1e-9
    # FC input used zero explicit clock correction in this baseline; refuse others.
    if json.loads((run / "navigation-source.json").read_text()).get("fc_imu_offset_s", 0) != 0:
        raise ValueError("nonzero FC-input correction needs explicit replay clock handling")
    bin_path = next((run / "logs").glob("*.BIN"))
    m = mavutil.mavlink_connection(str(bin_path))
    aux = []
    while True:
        msg = m.recv_match(type=["BARO", "MAG"])
        if msg is None:
            break
        d = msg.to_dict()
        if d.get("I") != 0 or not d.get("Health", 0):
            continue
        if msg.get_type() == "BARO":
            t = d["SMS"] * 0.001
            kind = "baro"
            value = float(d["Alt"])
        else:
            t = d["S"] * 1e-6
            kind = "mag"
            value = np.array([d[k] for k in ("MagX", "MagY", "MagZ")], dtype=float)
        aux.append((t, kind, value))
    m.close()
    aux.sort(key=lambda x: x[0])
    past_baro = [x for x in aux if x[1] == "baro" and x[0] <= begin]
    past_mag = [x for x in aux if x[1] == "mag" and x[0] <= begin]
    if not past_baro or not past_mag or begin - min(past_baro[-1][0], past_mag[-1][0]) > 0.2:
        raise ValueError("no fresh initialization aiding")
    datum = past_baro[-1][2] + initial["p"][2]
    field = rotation(initial["q"]) @ past_mag[-1][2]
    # Sorting is legitimate here: this is offline replay of independently logged
    # streams, not silently repairing a reversed timestamp in live sensor input.
    events = [e for e in measurements if e[0] > begin]
    events += [(r[0], "imu", r[1:]) for r in imu if begin < r[0] <= end]
    events += [e for e in aux if begin < e[0] <= end]
    events.sort(key=lambda e: (e[0], {"imu": 0, "baro": 1, "mag": 2, "vio": 3}[e[1]]))
    old = imu[imu[:, 0] <= begin]
    if not len(old) or begin - old[-1, 0] > 0.1:
        raise ValueError("no initialization IMU")
    if np.max(np.diff(imu[(imu[:, 0] >= begin) & (imu[:, 0] <= end), 0])) > 0.1:
        raise ValueError("IMU gap")
    modes = {
        "vio": (False, False),
        "vio_baro": (True, False),
        "vio_compass": (False, True),
        "vio_both": (True, True),
    }
    filters = {k: AidedFilter(initial["p"], initial["v"], initial["q"]) for k in modes}
    history = {k: [] for k in modes}
    held = old[-1, 1:]
    last = begin
    for t, kind, value in events:
        dt = t - last
        if dt > 1e-9:
            for f in filters.values():
                f.predict(held[:3], held[3:], dt)
        last = t
        if kind == "imu":
            held = value
            continue
        for name, f in filters.items():
            use_baro, use_mag = modes[name]
            if kind == "baro" and use_baro:
                f.update_baro(value, datum)
            elif kind == "mag" and use_mag:
                f.update_mag(value, field)
            elif kind == "vio":
                f.update_vio(**value)
                history[name].append(dict(t=t, **f.state()))
    # Evaluation ONLY: known ENU->NED axes and a pre-switch translation fit
    # from original FC observations. Truth never entered the filter above.
    gt = np.loadtxt(run / "truth.csv", delimiter=",", comments="#")
    gt[:, 0] *= 1e-9
    gt_p = gt[:, [2, 1, 3]] * np.array([1, 1, -1])
    fc = []
    for line in (run / "fc-observations.jsonl").read_text().splitlines():
        d = json.loads(line)
        if (
            d["mavpackettype"] == "LOCAL_POSITION_NED"
            and switch_time - 15 <= d["time_boot_ms"] * 0.001 < switch_time
        ):
            fc.append([d["time_boot_ms"] * 0.001, d["x"], d["y"], d["z"]])
    fc = np.asarray(fc)
    sim_t = fc[:, 0] - offset
    shift = np.mean(
        fc[:, 1:] - np.column_stack([np.interp(sim_t, gt[:, 0], gt_p[:, j]) for j in range(3)]),
        axis=0,
    )
    truth_rotation = Slerp(gt[:, 0], Rotation.from_quat(gt[:, [5, 6, 7, 4]]))
    world_to_ned = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1.0]])
    summary = {}
    for name, rows in history.items():
        errors = []
        z_errors = []
        yaw_errors = []
        for row in rows:
            t = row["t"] - offset
            j = np.searchsorted(gt[:, 0], t)
            if not 0 < j < len(gt) or gt[j, 0] - gt[j - 1, 0] > 0.02:
                raise ValueError("truth coverage gap")
            truth = np.array([np.interp(t, gt[:, 0], gt_p[:, i]) for i in range(3)]) + shift
            err = np.array(row["p"]) - truth
            row["truth"] = truth.tolist()
            row["position_error_m"] = float(np.linalg.norm(err))
            row["yaw_deg"] = float(
                Rotation.from_matrix(rotation(row["q"])).as_euler("xyz")[2] * 180 / np.pi
            )
            truth_yaw = Rotation.from_matrix(world_to_ned @ truth_rotation(t).as_matrix()).as_euler(
                "xyz"
            )[2]
            yaw_error = float(
                np.arctan2(
                    np.sin(np.deg2rad(row["yaw_deg"]) - truth_yaw),
                    np.cos(np.deg2rad(row["yaw_deg"]) - truth_yaw),
                )
                * 180
                / np.pi
            )
            row["yaw_error_deg"] = yaw_error
            yaw_errors.append(yaw_error)
            errors.append(np.linalg.norm(err))
            z_errors.append(err[2])
        summary[name] = dict(
            position_rmse_m=float(np.sqrt(np.mean(np.square(errors)))),
            vertical_rmse_m=float(np.sqrt(np.mean(np.square(z_errors)))),
            yaw_rmse_deg=float(np.sqrt(np.mean(np.square(yaw_errors)))),
            updates=filters[name].counts,
        )
    # Retain exact input/code fingerprints so the comparison can be reproduced.
    # This metadata includes evaluation inputs; those are never filter inputs.
    inputs = [
        run / name
        for name in (
            "alignment.json",
            "flight-evaluation.json",
            "fc-live-vio.csv",
            "fc-input/mav0/imu0/data.csv",
            "navigation-source.json",
            "truth.csv",
            "fc-observations.jsonl",
        )
    ] + [bin_path]
    code = [Path(__file__), Path(__file__).with_name("filter.py")]
    provenance = {str(path.resolve()): file_digest(path) for path in inputs + code}
    report = dict(
        scope="Offline loosely coupled experimental ESKF, not live OpenVINS modification or flight validation. Shared-IMU correlations unmodeled; ideal simulated barometer/magnetometer.",
        run=str(run),
        interval_fc_s=[begin, end],
        evaluation_alignment_window_fc_s=[switch_time - 15, switch_time],
        sha256=provenance,
        initialization=dict(
            baro_datum=datum,
            magnetic_reference_ned=field.tolist(),
            source="initial VIO orientation plus preceding healthy MAG/BARO; no truth",
        ),
        summary=summary,
        series=history,
    )
    (out / "comparison.json").write_text(json.dumps(report, allow_nan=False))
    (out / "summary.json").write_text(
        json.dumps({k: v for k, v in report.items() if k != "series"}, indent=2)
    )
    print((out / "summary.json").read_text())


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("run")
    p.add_argument("output")
    a = p.parse_args()
    replay(a.run, a.output)
