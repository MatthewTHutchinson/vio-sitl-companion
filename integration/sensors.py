"""Timestamped FC sensor adapters; no filtering or estimator state lives here."""

import csv
import json
import math
from contextlib import ExitStack
from pathlib import Path

from integration.frames import conj as _conj
from integration.frames import rotate as _rotate


class CsvTail:
    """Read appended complete lines without re-reading a growing recording."""

    def __init__(self, path):
        self.path, self.file = Path(path), None

    def rows(self):
        if self.file is None:
            if not self.path.exists():
                return
            self.file = self.path.open()
        while True:
            position = self.file.tell()
            line = self.file.readline()
            if not line.endswith("\n"):
                self.file.seek(position)
                return
            if line.strip() and not line.startswith("#"):
                yield next(csv.reader([line]))

    def close(self):
        if self.file:
            self.file.close()


class FCStreams:
    def __init__(self, run, bridge, camera):
        self.settings = bridge["sensors"]
        self.q_imu_body = _conj(bridge["alignment"]["q_body_imu_wxyz"])
        self.run = Path(run)
        self.root = self.run / "fc-input"
        self.last = {}
        self.watermark = None
        self.first_imu = None
        self.files, self.writers = {}, {}
        self._resources = ExitStack()
        try:
            streams = {
                "imu": (
                    "mav0/imu0/data.csv",
                    ["#timestamp [ns]", "wx", "wy", "wz", "ax", "ay", "az"],
                ),
                "barometer": ("aux/barometer.csv", ["#timestamp [ns]", "pressure_hpa"]),
                "compass": ("aux/compass.csv", ["#timestamp [ns]", "mx_ut", "my_ut", "mz_ut"]),
                "camera": ("mav0/cam0/data.csv", ["#timestamp [ns]", "filename"]),
            }
            for name, (relative, header) in streams.items():
                path = self.root / relative
                path.parent.mkdir(parents=True, exist_ok=True)
                self.files[name] = self._resources.enter_context(path.open("x"))
                self.writers[name] = csv.writer(self.files[name])
                self.writers[name].writerow(header)
                self.files[name].flush()
            (self.root / "mav0/cam0/data").symlink_to(
                Path(camera["images"]), target_is_directory=True
            )
            self.camera = CsvTail(camera["csv"])
            self._resources.callback(self.camera.close)
            self.pending_camera = None
            self.raw = self._resources.enter_context(
                (self.root / "fc-sensor-messages.jsonl").open("x")
            )
        except BaseException:
            self._resources.close()
            raise

    def write(self, name, stamp, values):
        if not all(math.isfinite(x) for x in values):
            raise ValueError(f"nonfinite {name} data")
        if stamp < 0 or (name in self.last and stamp <= self.last[name]):
            raise ValueError(f"{name} clock reversed/repeated; restart with a new session")
        self.last[name] = stamp
        self.writers[name].writerow([stamp, *values])
        self.files[name].flush()

    def accept(self, message, arrival_ns):
        kind = message.get_type()
        if kind not in ("HIGHRES_IMU", "RAW_IMU", "SCALED_PRESSURE"):
            return
        self.raw.write(
            json.dumps(dict(arrival_monotonic_ns=arrival_ns, **message.to_dict())) + "\n"
        )
        self.raw.flush()
        shift = self.settings["fc_to_input_offset_s"]
        if kind == "HIGHRES_IMU":
            if message.id != self.settings["imu_id"]:
                raise ValueError("unexpected FC IMU instance")
            stamp = round((message.time_usec * 1e-6 + shift) * 1e9)
            # FC getters use vehicle axes. Express BOTH vectors in the configured
            # OpenVINS IMU axes, consistently with camera extrinsics and output.
            gyro = _rotate(self.q_imu_body, [message.xgyro, message.ygyro, message.zgyro])
            accel = _rotate(self.q_imu_body, [message.xacc, message.yacc, message.zacc])
            self.write("imu", stamp, gyro + accel)
            self.watermark = stamp * 1e-9
            if self.first_imu is None:
                self.first_imu = stamp
        elif kind == "SCALED_PRESSURE":
            # Pressure is hPa; conversion to height belongs to the OpenVINS updater.
            if (
                not self.settings["pressure_min_hpa"]
                <= message.press_abs
                <= self.settings["pressure_max_hpa"]
            ):
                return
            t = message.time_boot_ms * 0.001 + shift + self.settings["barometer_time_offset_s"]
            self.write("barometer", round(t * 1e9), [message.press_abs])
        elif message.id == self.settings["compass_imu_id"]:
            # ArduPilot RAW_IMU field units: milligauss. 1 milligauss = 0.1 uT.
            # This avoids the pinned HIGHRES_IMU magnetic-field scaling bug.
            t = message.time_usec * 1e-6 + shift + self.settings["compass_time_offset_s"]
            field = _rotate(
                self.q_imu_body, [message.xmag * 0.1, message.ymag * 0.1, message.zmag * 0.1]
            )
            self.write("compass", round(t * 1e9), field)

    def forward_camera(self):
        if self.first_imu is None:
            return
        while True:
            row = self.pending_camera
            if row is None:
                row = next(self.camera.rows(), None)
            if row is None:
                break
            stamp = int(row[0]) + round(self.settings["camera_to_input_offset_s"] * 1e9)
            if stamp > round(self.watermark * 1e9):
                self.pending_camera = row
                break
            self.pending_camera = None
            if stamp <= self.first_imu:
                continue
            name = Path(row[1])
            if name.is_absolute() or ".." in name.parts or len(name.parts) != 1:
                raise ValueError("camera CSV filename must be a single relative filename")
            if "camera" in self.last and stamp <= self.last["camera"]:
                raise ValueError("camera timestamps must increase")
            self.last["camera"] = stamp
            self.writers["camera"].writerow([stamp, row[1]])
            self.files["camera"].flush()

    def close(self):
        self._resources.close()
        (self.root / "capture.done").write_text("closed\n")
