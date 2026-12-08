"""Build a self-contained learning page from an explicit source-code index.

Rebuild after code changes: snippets and hashes are a snapshot, not a live IDE.
Only allowlisted project/upstream functions are embedded; no logs or secrets.
"""

import argparse
import ast
import hashlib
import json
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
ROOT = Path("/Volumes/Extreme-SSD-APFS/Development/vio-sitl")

# id, file, function/anchor, caller, input, output, teaching explanation
ENTRIES = [
    (
        "configuration",
        "integration/config.py",
        "resolve",
        "integrate.py prepare/run",
        "Vehicle file, explicit overlays and project YAML",
        "Resolved ArduPilot/OpenVINS/bridge settings and provenance",
        "Reads originals without modifying them. Defaults fill absent values; the vehicle file wins next; selected overlays win last.",
    ),
    (
        "integration",
        "integration/runtime.py",
        "run_session",
        "integrate.py run",
        "Resolved configuration",
        "Owned services, one OpenVINS estimator and FC link",
        "No automatic arming, flight pattern, GPS disable or source switching. Required FC parameter values are read back before ODOMETRY output.",
    ),
    (
        "fc_sensors",
        "integration/sensors.py",
        "FCStreams.accept",
        "run_session receive loop",
        "HIGHRES_IMU, SCALED_PRESSURE, RAW_IMU",
        "Timestamped IMU, pressure and magnetic-field streams",
        "All three streams come from the FC. RAW_IMU magnetic values are converted from milligauss to microtesla; duplicated gyro/acceleration are ignored.",
    ),
    (
        "registration",
        "integration/navigation.py",
        "Navigation.convert",
        "run_session output loop",
        "OpenVINS output plus time-matched FC pose",
        "Frozen frame registration and gated ODOMETRY dictionary",
        "Registers the VIO world to FC NED once. This is not the old GPS-overlap comparison or a sensor-clock calibration.",
    ),
    (
        "baro_update",
        "integration/openvins/FcAiding.h",
        "bool pressure(",
        "native runner → fc_aiding::Updater.update",
        "Pressure and historical OpenVINS poses",
        "Correction to the same OpenVINS state/covariance",
        "The pressure datum is initialized as an uncertain scalar with pose cross-covariance, not assumed to be ground truth.",
    ),
    (
        "mag_update",
        "integration/openvins/FcAiding.h",
        "bool magnetic(",
        "native runner → fc_aiding::Updater.update",
        "Magnetic field and historical OpenVINS poses",
        "Correction to the same OpenVINS state/covariance",
        "An uncertain magnetic world vector is part of the OpenVINS state. This supplies relative heading aiding; initial true north is not assumed.",
    ),
    (
        "launch",
        "run_gazebo_smoke.py",
        "main",
        "CLI",
        "Experiment flags",
        "Gazebo / SITL / MAVProxy / recorder / runner subprocesses",
        "Starts the actual programs. The experiment flags decide which paths are active; this is not one monolithic process.",
    ),
    (
        "capture",
        "fc_imu_input.py",
        "FCInput.accept",
        "vio_sender.main receive loop",
        "HIGHRES_IMU and host arrival clocks",
        "Timestamped FC gyro/acceleration CSV plus raw capture",
        "Validates instance, finite values and increasing timestamps. FC send time is not proven sensor acquisition time.",
    ),
    (
        "camera",
        "fc_imu_input.py",
        "FCInput.forward_camera",
        "vio_sender.main loop",
        "Recorded camera rows and IMU coverage",
        "Camera input CSV / image symlinks",
        "Only forwards images after inertial coverage begins. Fault injection can suppress estimator input while preserving original images.",
    ),
    (
        "runner",
        "run_euroc_mono.cpp",
        "while(read_row(cam",
        "Native runner main loop",
        "Camera rows and bracketing IMU samples",
        "OpenVINS calls and frame-time state CSV",
        "Feeds IMU through the first sample after image time, then processes the image. Export is at the image/state epoch, not an independently predicted current-time state.",
    ),
    (
        "vio",
        "@ov/core/VioManager.cpp",
        "void VioManager::do_feature_propagate_update",
        "VioManager camera handling",
        "Tracked features, IMU history and previous state",
        "Updated state/covariance, camera clones and landmarks",
        "Upstream handles propagation and visual updates. The new runner then invokes FC sensor updaters on this same state through public StateHelper APIs.",
    ),
    (
        "align",
        "align_vio_fc.py",
        "fit",
        "auto_align.py → align_vio_fc.py",
        "GPS-overlap FC poses and selected VIO stream",
        "Rigid coordinate alignment and effective clock offset",
        "Fit uses pre-switch overlap and held-out checks. Scale is fixed. It is not independent hardware timing calibration.",
    ),
    (
        "health",
        "tracking_health.py",
        "TrackingHealth.convert",
        "vio_sender.main",
        "VIO row, frozen alignment, latest sensor time",
        "Accepted estimate or rejection / latched loss",
        "Checks the gap before accepting returning data. Lost sessions cannot silently re-enable when features return.",
    ),
    (
        "watchdog",
        "integration/estimates.py",
        "Health.observe_input",
        "vio_sender.main",
        "Host monotonic clock and sensor progress",
        "Input-stall detection",
        "Uses a host clock so a frozen simulation/sensor clock cannot also freeze the watchdog.",
    ),
    (
        "adapter",
        "native_vio_adapter.py",
        "convert_native",
        "TrackingHealth.convert",
        "Native state, covariance bounds, support counts",
        "Aligned ODOMETRY-ready dictionary",
        "Requires visual readiness, fresh state and enough visual support. These are development gates, not calibrated reliability probabilities.",
    ),
    (
        "frames",
        "openvins_adapter.py",
        "convert_odomimu",
        "convert_native",
        "VIO pose/velocity and calibration transforms",
        "NED pose, body-FRD velocity, covariance bounds",
        "Converts frames and quaternion conventions. Current bridge rejects nonzero IMU lever arms; hardware integration must address them.",
    ),
    (
        "encode",
        "odometry.py",
        "encode_vio",
        "vio_sender.main",
        "Validated estimate dictionary",
        "MAVLink ODOMETRY packet",
        "Navigation measurement, not a motion command. Position and velocity frames must match the receiver contract.",
    ),
    (
        "sender",
        "vio_sender.py",
        "main",
        "Launcher subprocess",
        "MAVLink observations, VIO CSV and alignment",
        "ODOMETRY, sensor capture and health logs",
        "Coordinates capture and transmission; intentionally does not command source switching or read simulator truth.",
    ),
    (
        "flight",
        "simulation/fly_pattern.py",
        "main.pattern",
        "Flight supervisor",
        "Origin and LOCAL_POSITION_NED feedback",
        "Position-only waypoint targets",
        "Original arrival-triggered square. Supervisor separately handles source switching, GPS loss, LAND and disarm.",
    ),
    (
        "native_outer",
        "@ap/AC_AttitudeControl/AC_PosControl.cpp",
        "void AC_PosControl::update_xy_controller",
        "ModeGuided position/velocity handlers",
        "Position/velocity targets and navigation state",
        "Horizontal acceleration and attitude demands",
        "ArduPilot horizontal position and velocity cascade. Its separate update_z_controller handles height; the companion supervisor only sends references.",
    ),
    (
        "reference",
        "control/outer_loop.py",
        "square_reference",
        "control/fly_comparison.py loop",
        "Elapsed simulation time and origin",
        "Desired position, velocity and acceleration",
        "Quintic rest-to-rest legs provide an analytic reference. Distinguish these setpoints from estimated vehicle state.",
    ),
    (
        "outer",
        "control/outer_loop.py",
        "OuterLoop.update",
        "control/fly_comparison.py loop",
        "EKF position/velocity and desired motion",
        "Attitude quaternion and normalized collective thrust",
        "PD plus acceleration feedforward and bounded vertical integral. ArduPilot keeps attitude/rate stabilization and motor mixing.",
    ),
    (
        "control",
        "control/fly_comparison.py",
        "try:",
        "Launcher --controller",
        "FC telemetry, hover calibration, reference",
        "SET_POSITION_TARGET_LOCAL_NED or SET_ATTITUDE_TARGET",
        "Two separate GPS/EKF3 flights. This comparison has not yet demonstrated our outer controller with VIO/GPS loss.",
    ),
    (
        "gyro",
        "@ap/AP_InertialSensor/AP_InertialSensor_Backend.cpp",
        "void AP_InertialSensor_Backend::apply_gyro_filters",
        "IMU backend sample handling",
        "Calibrated gyro rate",
        "Notch/low-pass filtered angular rate",
        "Notches are applied if enabled, low-pass last. Saved baseline: 20 Hz low-pass cutoff; notches disabled. Cutoff is not sample rate.",
    ),
    (
        "imu_export",
        "@ap/GCS_MAVLink/GCS_Common.cpp",
        "void GCS_MAVLINK::send_highres_imu",
        "ArduPilot MAVLink scheduler",
        "ins.get_accel / ins.get_gyro",
        "HIGHRES_IMU",
        "The implementation stamps the message with micros64() when constructed. This telemetry snapshot differs from EKF3 integrated inertial increments.",
    ),
    (
        "odom_rx",
        "@ap/GCS_MAVLink/GCS_Common.cpp",
        "void GCS_MAVLINK::handle_odometry",
        "MAVLink receive dispatch",
        "ODOMETRY packet",
        "External-nav pose and velocity measurements",
        "Checks frames, maps timestamps and reduces pose covariance to scalar error quantities. Full transmitted covariance is not fused unchanged.",
    ),
    (
        "ekf",
        "@ap/AP_NavEKF3/AP_NavEKF3_core.cpp",
        "void NavEKF3_core::UpdateFilter",
        "ArduPilot AHRS/EKF update",
        "Integrated inertial increments and aiding buffers",
        "Delayed navigation state and covariance",
        "ArduPilot owns its navigation filter. Which barometer, compass, GPS and ExternalNav sources are fused depends on source settings and health.",
    ),
    (
        "predictor",
        "@ap/AP_NavEKF3/AP_NavEKF3_core.cpp",
        "void NavEKF3_core::calcOutputStates",
        "NavEKF3_core.UpdateFilter",
        "Delayed corrected state and newer inertial increments",
        "Current-time control outputs",
        "Advances toward now and smooths corrections. Correct timing is still required; this is not a cure for mislabeled measurements.",
    ),
    (
        "rate",
        "@ap/AC_AttitudeControl/AC_AttitudeControl_Multi.cpp",
        "void AC_AttitudeControl_Multi::rate_controller_run_dt",
        "ArduPilot fast control loop",
        "Desired angular rates and latest gyro",
        "Roll/pitch/yaw motor demands",
        "The fast rate loop does not wait for the camera. Gyro drift correction is supplied through the AHRS gyro interface.",
    ),
    (
        "aided",
        "aiding/filter.py",
        "AidedFilter",
        "aiding/replay.py event loop",
        "FC IMU, VIO, optional barometer and magnetometer",
        "Experimental state and covariance",
        "Offline educational error-state filter. No live integration. Shared-IMU correlations are not modeled.",
    ),
    (
        "replay",
        "aiding/replay.py",
        "replay",
        "CLI",
        "One recorded run; same inputs in four ablations",
        "Scores, states and accepted/rejected update counts",
        "Reads BARO and MAG sample clocks from BIN. Truth enters only after all filtering for independent scoring.",
    ),
]


def locate(file, anchor):
    if file.startswith("@ap/"):
        path = ROOT / "src/ardupilot/libraries" / file[4:]
    elif file.startswith("@ov/"):
        path = ROOT / "src/open_vins/ov_msckf/src" / file[4:]
    else:
        path = PROJECT / file
    text = path.read_text()
    lines = text.splitlines()
    start = None
    end = None
    if path.suffix == ".py" and not anchor.endswith(":") and anchor not in ("main",):
        tree = ast.parse(text)
        bits = anchor.split(".")
        nodes = tree.body
        for bit in bits:
            node = next(
                (
                    n
                    for n in nodes
                    if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name == bit
                ),
                None,
            )
            if node is None:
                break
            nodes = getattr(node, "body", [])
        else:
            start = node.lineno - 1
            end = node.end_lineno
    if start is None:
        start = next(i for i, line in enumerate(lines) if anchor in line)
        end = min(len(lines), start + 65)
    end = min(end, start + 85)
    return dict(
        path=str(path),
        line=start + 1,
        code="\n".join(lines[start:end]),
        sha256=hashlib.sha256(text.encode()).hexdigest(),
        excerpt=True,
    )


def build(dest, aiding=None):
    entries = []
    for id, file, anchor, caller, inp, out, why in ENTRIES:
        entries.append(
            dict(
                id=id,
                file=file,
                function=anchor,
                caller=caller,
                input=inp,
                output=out,
                why=why,
                **locate(file, anchor),
            )
        )
    payload = json.dumps(
        dict(
            entries=entries,
            scope="Source snapshot of fixed camera + flight-controller IMU. Gimbal camera IMU is separate and not integrated.",
            generated_from=str(PROJECT),
        ),
        ensure_ascii=False,
    ).replace("<", "\\u003c")
    aux = Path(aiding).read_text().replace("<", "\\u003c") if aiding else "null"
    html = (
        (Path(__file__).parent / "template.html")
        .read_text()
        .replace("/*SOURCE_DATA*/", payload)
        .replace("/*AIDING_DATA*/", aux)
    )
    html = html.replace(
        "<!--INTEGRATION_TAB-->", (Path(__file__).parent / "integration.html").read_text()
    )
    dest = Path(dest)
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(html)
    print(json.dumps(dict(output=str(dest), functions=len(entries), bytes=dest.stat().st_size)))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("output")
    p.add_argument("--aiding")
    a = p.parse_args()
    build(a.output, a.aiding)
