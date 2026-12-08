# Companion-side barometer and compass aiding

Historical offline experiment. The normal implementation now applies FC sensor
updates directly to OpenVINS; see [the integration guide](../integration/README.md).
This Python filter is not in that runtime path.

This is an **offline educational error-state EKF**, alongside the existing
OpenVINS implementation. It is not wired into live flight or the ODOMETRY sender.
ArduPilot's own EKF3 already uses barometer and compass in the existing flights.

## Why a separate filter?

The four-way replay isolates optional aiding while keeping the same input data,
initialization, inertial propagation and VIO updates. It is a readable first
implementation before considering tighter integration inside OpenVINS.

All four variants have IMU prediction and OpenVINS pose/velocity updates:

1. No auxiliary aiding.
2. Barometer only.
3. Magnetometer only.
4. Both.

This is not a comparison of raw OpenVINS against three entirely different
filters. It compares the same added filter with optional measurement updates.

## State and updates

`filter.py` stores nominal NED position/velocity, body-to-NED orientation, gyro
bias and accelerometer bias. Its 15-dimensional error state is
`[delta_p, delta_v, delta_theta, delta_bg, delta_ba]`.

- Prediction integrates FC gyro and specific force, propagating covariance with
  a local dynamics Jacobian. Gravity is +9.8 m/s² down in NED.
- VIO updates correct position, velocity and orientation using covariance floors.
- Barometer predicts `altitude_up = -position_down + datum`.
- Magnetic direction predicts `body_field = R_body_to_NED.T @ world_field`.
  Field-strength and innovation gates reject some disturbances; they are not a
  complete magnetic-interference detector.
- Joseph-form covariance updates and an attitude error-state reset follow each
  accepted correction. No future samples or truth are read by the filter.

The reference magnetic vector is initialized from the initial aligned VIO pose
and the preceding healthy compass sample. Barometer datum is similarly fixed
at initialization. These establish relative aiding; they do not supply surveyed
true north, absolute altitude, or hardware compass calibration.

## Recorded inputs and timing

`replay.py` reads FC IMU CSV, the existing aligned OpenVINS output, and BARO/MAG
records from the original BIN log. It uses BARO's sample-time field `SMS` and
MAG's `S`, in the FC clock domain. This is not a validated live sensor transport.
It checks initialization freshness and IMU gaps. Offline merging of independently
logged streams is allowed; this does not permit silently repairing bad clocks
in a live sensor adapter. The inertial sample is held over each propagation
interval; improvements to interpolation should be tested explicitly.

The original ExternalNav switch begins the approximately 35-second replay.
Simulator truth is loaded only after all filtering. Scoring uses the known
ENU-to-NED axes, the existing effective clock mapping and a pre-switch
translation fit from FC observations. No trajectory scale or yaw fit is applied.

## Limitations that matter

- OpenVINS and this filter share FC IMU information. Their cross-correlations are
  **not modeled**; the filter's covariance is not a calibrated accuracy guarantee.
- Filter noise values and gates are explicit development assumptions, not sensor
  calibration. The sensor inputs in this experiment are idealized simulation.
- The initial compass reference inherits initial VIO orientation error.
- Barometer constrains height; compass constrains orientation. Neither directly
  observes horizontal position, and neither guarantees recovery from bad vision.
- Tightly coupling these measurements into OpenVINS's existing state could avoid
  some duplicated estimation, but requires upstream updater work and consistency
  tests. This implementation does not claim to have done that.

## First result

| Optional aiding | Position RMSE | Vertical RMSE | Heading RMSE |
|---|---:|---:|---:|
| None | 0.0768 m | 0.0457 m | 2.258° |
| Barometer | 0.0776 m | 0.0472 m | 2.258° |
| Compass | 0.0767 m | 0.0457 m | 2.273° |
| Both | 0.0776 m | 0.0472 m | 2.273° |

These small differences do not show a meaningful gain. The healthy short run
and initialized reference leave little drift for the auxiliary sensors to
correct. Each variant accepted 699 VIO updates; enabled auxiliary sensors each
supplied 350 accepted updates. No claim of robustness follows from zero rejected
updates on ideal inputs. Next tests should inject pressure drift, magnetic
interference, vision loss and timestamp errors independently.

## Run

Use the SSD Python environment. The only newly installed dependency was SciPy
1.18.1; NumPy and pymavlink were already installed there.

```sh
sitl_python=/Volumes/Extreme-SSD-APFS/Development/vio-sitl/env/sitl-py312/bin/python
"$sitl_python" -m pip install -r aiding/requirements.txt
"$sitl_python" -m unittest discover -s aiding -p 'test_*.py'
"$sitl_python" aiding/replay.py EXISTING_RUN NEW_OUTPUT_DIRECTORY
```

The replay refuses to overwrite an existing output directory. It sends no
MAVLink commands. Results contain full trajectories and accepted/rejected update
counts for each variant. The architecture-guide builder can embed that JSON.
Input files and filter/replay code are fingerprinted with SHA-256 in the report.
The current evidence is on the SSD under
`runs/aiding-comparison-20261207-v3/`, replaying
`runs/gazebo-coupled-20261206T214408Z/`.
