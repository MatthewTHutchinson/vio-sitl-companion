import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from fc_imu_input import FCInput


class Message(SimpleNamespace):
    def get_type(self):
        return "HIGHRES_IMU"


def message(t):
    return Message(
        time_usec=t,
        id=0,
        xgyro=0.1,
        ygyro=0.2,
        zgyro=0.3,
        xacc=1.0,
        yacc=2.0,
        zacc=-9.8,
        fields_updated=63,
    )


class InputTest(unittest.TestCase):
    def test_camera_outage_preserves_recording_and_resumes_at_boundary(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            src = root / "sensors/mav0/cam0"
            src.mkdir(parents=True)
            text = "#timestamp,filename\n1100000000,a.png\n1200000000,b.png\n1300000000,c.png\n"
            (src / "data.csv").write_text(text)
            (root / "camera-outage.json").write_text(
                json.dumps(dict(start_sensor_ns=1200000000, duration_s=0.1))
            )
            adapter = FCInput(root)
            adapter.accept(message(1_000_000), 1, 2)
            adapter.forward_camera()
            adapter.close()
            output = (root / "fc-input/mav0/cam0/data.csv").read_text()
            self.assertIn("a.png", output)
            self.assertNotIn("b.png", output)
            self.assertIn("c.png", output)
            self.assertEqual((src / "data.csv").read_text(), text)
            self.assertEqual(
                json.loads((root / "fc-input/camera-outage-observed.json").read_text())[
                    "dropped_stamps_ns"
                ],
                [1200000000],
            )

    def test_units_clock_and_camera_coverage(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            src = root / "sensors/mav0/cam0"
            src.mkdir(parents=True)
            camera = src / "data.csv"
            camera.write_text(
                "#timestamp,filename\n900000000,a.png\n1100000000,b.png\n1200000000,c"
            )
            adapter = FCInput(root, -0.006)
            adapter.accept(message(1_000_000), 1, 2)
            adapter.forward_camera()
            imu = (root / "fc-input/mav0/imu0/data.csv").read_text()
            self.assertIn("994000000,0.1,0.2,0.3,1.0,2.0,-9.8", imu)
            output = root / "fc-input/mav0/cam0/data.csv"
            self.assertNotIn("a.png", output.read_text())
            self.assertIn("b.png", output.read_text())
            self.assertNotIn("1200000000", output.read_text())
            with camera.open("a") as f:
                f.write(".png\n")
            adapter.forward_camera()
            self.assertIn("1200000000,c.png", output.read_text())
            adapter.close()
            self.assertTrue((root / "fc-input/capture.done").exists())

    def test_clock_reversal_is_not_silently_sorted(self):
        with tempfile.TemporaryDirectory() as folder:
            adapter = FCInput(folder)
            adapter.accept(message(1000), 1, 2)
            with self.assertRaises(ValueError):
                adapter.accept(message(999), 2, 3)
            adapter.close()


if __name__ == "__main__":
    unittest.main()
