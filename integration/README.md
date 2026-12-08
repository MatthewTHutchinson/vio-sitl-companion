# OpenVINS + ArduPilot integration

This is the normal ROS-free entry point: one OpenVINS estimator, one FC sensor
connection, and one MAVLink ODOMETRY output. The extra Python filter in `aiding/`
is an earlier offline experiment and is not imported by this pipeline.

The baseline is a **fixed camera without an onboard IMU, using the FC IMU**.
Barometer and compass measurements also come from that same FC. The gimbal
camera's IMU is not part of this input adapter.

## Start here

Install the editable package and constrained dependencies using
[CONTRIBUTING.md](../CONTRIBUTING.md), then run from the repository root.
The default profile uses the SSD environment:

```sh
sitl_python=/Volumes/Extreme-SSD-APFS/Development/vio-sitl/env/sitl-py312/bin/python

# Build the native OpenVINS runner with the FC measurement updaters.
"$sitl_python" integrate.py build

# Prepare configuration and inspect the merge; connects to nothing.
"$sitl_python" integrate.py prepare --vehicle-params /absolute/path/to/your/vehicle.parm

# Start the configured simulator services and integration, without a flight pattern.
"$sitl_python" integrate.py run --vehicle-params /absolute/path/to/your/vehicle.parm
```

Omit `--vehicle-params` to use the explicitly labeled SITL example. Matthew's
personal vehicle file has not been supplied; the example is not that file.
Alternatively change `ardupilot.vehicle_file` in `config/project.yaml` once.
The original parameter file is never written to. Personal copies may be placed
under ignored `config/local/`.

The default services start Gazebo, SITL, MAVProxy and the existing camera
recorder. Every session has a fresh directory and therefore fresh SITL parameter
storage. Nothing automatically arms, flies a trajectory, disables GPS or
switches EKF source sets. The FC remains on source 1; source 2 is configured for
ExternalNav. Ctrl-C shuts down only the session's own processes/container.
The configured recording/session limit is one hour. Images and logs can grow
large; reduce `runtime.session_limit_s` when appropriate (recorder limit: 3600 s).

To attach to an existing FC/camera provider, use a separate project profile with
`services: []`, the appropriate connection, and camera CSV/image paths. `run`
checks required FC parameters by reading them; it does not write parameters to
an attached FC. It also checks the reported firmware version against the selected
profile. Apply the generated `.parm` through your normal FC workflow.

## Configuration ownership

| File | Owns |
|---|---|
| `config/project.yaml` | File selection, explicit native dependency prefixes, SSD/build paths, service commands, session timing |
| Your `vehicle.parm` | Base vehicle parameters |
| `config/ardupilot/openvins-integration.parm` | Explicit ExternalNav overrides, pinned to Copter 4.6.3 |
| `config/ardupilot/sitl.parm` | Simulator-only overrides |
| `config/bridge.yaml` | FC connection, stream/output rates, clock offsets, axis transform, registration and output gates |
| `config/openvins/estimator_config.yaml` | Native OpenVINS tuning and scheduling |
| `config/openvins/kalibr_*_chain.yaml` | Camera/IMU calibration and inertial noise |
| `config/openvins/fc_aiding.yaml` | Sensor enable switches, measurement noise/gates and pressure datum drift |

All operational tuning for this entry point belongs in these files. Frame and
unit conventions, the pressure-height formula and numerical differentiation
resolution are mathematical implementation details, not tuning switches.
`integration/schema.py` validates complete nested schemas and rejects unknown keys,
wrong types and invalid bounds before services start. Python and C++ aiding parsers
share valid/invalid test fixtures. Unsupported combinations fail explicitly.
The old experiment scripts retain their previous interfaces and are not used as
the normal launcher.

Parameter precedence is **defaults → vehicle → explicit overlays**. Default
files fill absent names; the base vehicle wins next; selected overlays win last.
`prepare` writes `resolved/ardupilot.parm`, `parameter-changes.csv`, and
`configuration.json` with source paths and hashes. Unknown names are reported
against a catalog from the pinned SITL build; set `unknown_parameter_policy:
error` to reject them. This catalog does not enumerate every optional hardware
build. Required overlay values are separately read back from the connected FC.

OpenVINS IMU `update_rate` metadata is generated from the requested FC rate in
`bridge.yaml`, avoiding two independently edited values. This does not assert
that the FC actually delivers that rate. Native camera/IMU YAML files are parsed
as mappings, not edited with string substitutions. The resolved copy preserves
the selected camera and IMU noise values.

## Sensor path and timestamps

1. `HIGHRES_IMU`: gyro in rad/s and specific force in m/s².
2. `SCALED_PRESSURE`: absolute pressure in hPa.
3. `RAW_IMU`: calibrated FC magnetometer instance 0 in milligauss, converted to
   microtesla. This avoids the magnetic scaling error in the pinned
   `HIGHRES_IMU` implementation. RAW_IMU's duplicated gyro/accel fields are ignored.
4. All vectors are rotated from FC body axes into configured OpenVINS IMU axes.
5. Camera timestamps are mapped to the input clock using the configured offset.
   FC timestamps remain telemetry timestamps, not proven acquisition timestamps.
6. The bridge writes separate timestamped inputs under `fc-input/`. The native
   runner feeds IMU/camera data to OpenVINS and applies the auxiliary updaters to
   its same state/covariance after each camera update.

Barometer/compass observations are processed once, at their own timestamps.
Between available poses, translation is interpolated linearly and orientation
with quaternion SLERP. Both historical pose variables enter the measurement
Jacobian, so their covariance with the current navigation state is retained.
Interpolation is a discrete-trajectory approximation with a configurable gap
limit. No measurement is silently relabeled as current. Samples outside the
retained history are rejected and recorded in `aiding.csv`.

## What the two new updaters do

**Barometer:** convert pressure to pressure altitude, then model
`height_measurement = global_position_z + datum`. OpenVINS uses Z-up internally.
The datum is initialized as an uncertain scalar inside OpenVINS, including its
cross-covariance with pose; optional datum random walk accommodates slow drift.

**Compass:** model `field_imu = R_global_to_imu * field_global`. The global field
is initialized as an uncertain three-vector inside OpenVINS. It is not a fixed
ground-truth vector. This supports relative heading consistency; initial global
yaw remains arbitrary until the MAVLink bridge registers the world frame to FC
NED. Absolute magnetic north/declination is not inferred from the first sample.

Both use upstream `StateHelper::initialize_invertible`,
`get_marginal_covariance` and `EKFUpdate`. There is no independent covariance or
pose estimator in these classes. When FEJ is enabled, auxiliary Jacobians use
first estimates. Magnetic interpolation derivatives follow OpenVINS's JPL
left-error convention, rather than importing a Hamilton-error formula.

## Frame registration and output

At the first eligible VIO estimate, the bridge uses time-bracketing FC local
position/attitude samples to establish one fixed VIO-world-to-NED transform.
This is coordinate registration, not an estimator performance comparison or
clock calibration. It does not require the old automated GPS-overlap maneuver.
Each restart creates a new session; use the configured reset counter when the
receiving FC is kept running across an estimator restart.

The bridge then sends measurement-time ODOMETRY using the existing pinned
LOCAL_FRD/BODY_FRD contract. EKF3 remains the FC's navigation filter. Sensor age,
visual support and covariance gates are configurable. Sustained loss latches
output off until a new session. Required parameter mismatch inhibits output.

Current supported geometry is one fixed monocular camera and coincident
IMU/body output origins. A nonzero body/IMU lever arm is rejected. FC aiding
currently requires fixed camera/IMU time offset and synchronous OpenVINS updates;
online time-offset calibration needs additional measurement Jacobians before
being enabled with these updaters.

## Reading the code

Read `schema.py`, `config.py:resolve`, `runtime.py:run_session`, `sensors.py:FCStreams.accept`,
the native runner camera loop, `openvins/FcAiding.h:Updater`, then
`estimates.py` and `navigation.py:Navigation.convert`. These follow configuration → input → shared
state updates → frame registration → output.

Validation includes the full Python suite, shared Python/C++ configuration fixtures,
a pristine-source native build and deterministic native tests for Jacobians,
covariance initialization/correlation, one-time sample consumption and outlier/age
rejection. No new simulator flights or hardware trials were performed during this
refactor. Earlier flight results describe the historical baseline.

The native target and test definitions live in the repository's root `CMakeLists.txt`.
`openvins.source` points to a clean repository root at the pinned revision; the build
never copies files into it. `openvins.prefix_paths` declares dependency installations
explicitly. The default output is `build/companion` on the SSD, leaving historical
`build/openvins` artifacts available for reproducing earlier experiments.
