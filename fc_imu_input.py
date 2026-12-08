"""Adapt FC HIGHRES_IMU and recorded camera rows into the native live input API.

FC timestamps are send times, not hardware acquisition times. The explicit
constant correction is an experimental assumption; preserve both timestamps in
the raw companion-link probe for later timing validation. No truth is read.
"""

import csv
import json
import math
from pathlib import Path

from probe_imu import FIELDS, sample


class FCInput:
    def __init__(self, run, offset_s=0.0):
        if not math.isfinite(offset_s) or abs(offset_s) > 0.2:
            raise ValueError("unsupported clock correction")
        self.run = Path(run)
        self.root = self.run / "fc-input"
        self.offset_ns = round(offset_s * 1e9)
        self.first = None
        self.last = None
        self.camera_source = None
        self.camera_outage = None
        self.dropped_camera_stamps = []
        (self.root / "mav0/imu0").mkdir(parents=True, exist_ok=False)
        (self.root / "mav0/cam0").mkdir(parents=True)
        (self.root / "mav0/cam0/data").symlink_to(
            self.run / "sensors/mav0/cam0/data", target_is_directory=True
        )
        self.imu = (self.root / "mav0/imu0/data.csv").open("w")
        self.iw = csv.writer(self.imu)
        self.iw.writerow(["#timestamp [ns]", "wx", "wy", "wz", "ax", "ay", "az"])
        self.imu.flush()
        self.cam = (self.root / "mav0/cam0/data.csv").open("w")
        self.cw = csv.writer(self.cam)
        self.cw.writerow(["#timestamp [ns]", "filename"])
        self.cam.flush()
        self.raw = (self.root / "companion-imu.csv").open("w")
        self.rw = csv.DictWriter(self.raw, FIELDS)
        self.rw.writeheader()
        self.raw.flush()

    def accept(self, message, monotonic_ns, wall_ns):
        if message.get_type() != "HIGHRES_IMU":
            return
        row = sample(message, monotonic_ns, wall_ns)
        self.rw.writerow(row)
        self.raw.flush()
        if row["imu_id"] != 0:
            raise ValueError("unexpected IMU instance")
        stamp = row["message_time_us"] * 1000 + self.offset_ns
        values = [
            row[k] for k in ["gx_rad_s", "gy_rad_s", "gz_rad_s", "ax_m_s2", "ay_m_s2", "az_m_s2"]
        ]
        if not all(math.isfinite(x) for x in values):
            raise ValueError("nonfinite FC IMU")
        if self.last is not None and stamp <= self.last:
            raise ValueError("nonmonotonic FC IMU timestamp")
        if stamp < 0:
            return
        self.first = stamp if self.first is None else self.first
        self.last = stamp
        self.iw.writerow([stamp, *values])
        self.imu.flush()

    def forward_camera(self):
        path = self.run / "sensors/mav0/cam0/data.csv"
        if self.first is None or not path.exists():
            return
        if self.camera_source is None:
            self.camera_source = path.open()
        fault_path = self.run / "camera-outage.json"
        if self.camera_outage is None and fault_path.exists():
            config = json.loads(fault_path.read_text())
            start = config["start_sensor_ns"]
            duration = config["duration_s"]
            if (
                not isinstance(start, int)
                or start < 0
                or not math.isfinite(duration)
                or not 0 < duration <= 10
            ):
                raise ValueError("invalid camera outage")
            self.camera_outage = (start, start + round(duration * 1e9))
        while True:
            before = self.camera_source.tell()
            line = self.camera_source.readline()
            if not line or not line.endswith("\n"):
                self.camera_source.seek(before)
                break
            if line.startswith("#"):
                continue
            stamp, image = next(csv.reader([line]))
            if self.camera_outage and self.camera_outage[0] <= int(stamp) < self.camera_outage[1]:
                # Preserve original images and camera CSV. Suppress only this
                # estimator's input, while FC IMU and recording continue.
                self.dropped_camera_stamps.append(int(stamp))
                continue
            # Earlier images have no FC inertial coverage. Do not invent it.
            if int(stamp) > self.first:
                self.cw.writerow([stamp, image])
                self.cam.flush()
        if self.camera_outage:
            report = dict(
                interval_ns=self.camera_outage, dropped_stamps_ns=self.dropped_camera_stamps
            )
            (self.root / "camera-outage-observed.json").write_text(json.dumps(report) + "\n")

    def close(self):
        self.forward_camera()
        for f in [self.imu, self.cam, self.raw, self.camera_source]:
            if f is not None:
                f.close()
        (self.root / "capture.done").write_text("companion stream closed\n")
