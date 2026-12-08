"""Create a simulation-specific OpenVINS configuration, never hardware calibration.

Camera optical coordinates are right/down/forward. Gazebo camera coordinates
are forward/left/up; the IMU sensor is rotated 180 degrees about base X.
Consequently optical (x,y,z) maps to IMU (z,x,y), and the camera offset in
IMU coordinates is (0.12,0,-0.05) metres. Validate this under motion next.
"""

import json
import shutil
from pathlib import Path


def main():
    ROOT = Path("/Volumes/Extreme-SSD-APFS/Development/vio-sitl")
    dest = ROOT / "simulation/openvins-config"
    shutil.copytree(ROOT / "src/open_vins/config/euroc_mav", dest, dirs_exist_ok=True)
    info = json.loads((ROOT / "simulation/camera-info.json").read_text())
    k = info["intrinsics"]["k"]
    (dest / "kalibr_imucam_chain.yaml").write_text(f"""%YAML:1.0
    cam0:
      T_imu_cam:
        - [0.0, 0.0, 1.0, 0.12]
        - [1.0, 0.0, 0.0, 0.0]
        - [0.0, 1.0, 0.0, -0.05]
        - [0.0, 0.0, 0.0, 1.0]
      cam_overlaps: []
      camera_model: pinhole
      distortion_coeffs: [0.0, 0.0, 0.0, 0.0]
      distortion_model: radtan
      intrinsics: [{k[0]}, {k[4]}, {k[2]}, {k[5]}]
      resolution: [{info["width"]}, {info["height"]}]
      rostopic: /vio/camera
    """)
    p = dest / "estimator_config.yaml"
    s = p.read_text()
    for a, b in [
        ("try_zupt: false", "try_zupt: true"),
        ("zupt_only_at_beginning: false", "zupt_only_at_beginning: true"),
        ("use_stereo: true", "use_stereo: false"),
        ("max_cameras: 2", "max_cameras: 1"),
        ("gravity_mag: 9.81", "gravity_mag: 9.8"),
        ("calib_cam_extrinsics: true", "calib_cam_extrinsics: false"),
        ("calib_cam_intrinsics: true", "calib_cam_intrinsics: false"),
        ("calib_cam_timeoffset: true", "calib_cam_timeoffset: false"),
    ]:
        s = s.replace(a, b)
    p.write_text(s)
    p = dest / "kalibr_imu_chain.yaml"
    s = p.read_text().replace("update_rate: 200.0", "update_rate: 1000.0")
    p.write_text(s)
    # Keep upstream conservative nonzero filter noise as a numerical modeling
    # assumption. The simulation sensor is currently ideal/no-noise; do not claim
    # the inherited values were measured from hardware or fitted to this simulation.
    (dest / "PROVENANCE.txt").write_text(
        "Intrinsics: captured Gazebo camera_info. Extrinsics: SDF geometry and optical-axis conversion, pending moving-data validation. IMU noise: upstream EuRoC filter assumptions, not measured. Gravity: Gazebo default 9.8 m/s^2. No ground truth initialization.\n"
    )
    print(dest)


if __name__ == "__main__":
    main()
