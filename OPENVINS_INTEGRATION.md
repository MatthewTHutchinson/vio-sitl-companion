# OpenVINS integration contract

> Historical experiment notes. The current launcher, build and reading order are in
> [integration/README.md](integration/README.md) and [CONTRIBUTING.md](CONTRIBUTING.md).
> The current build uses pristine source and repository-owned CMake targets.


OpenVINS is the selected first estimator. Its pinned ROS-free C++ library now runs monocular dataset replay and live simulator camera/IMU input on this Mac. The simulator-direct IMU estimator has completed EKF-controlled GPS-denied flight; the flight-controller IMU estimator has also completed a short GPS-denied simulated flight (run `gazebo-coupled-20261206T214408Z`). These are simulation results, not Orin or physical-camera validation. See the README for current run evidence; historical checkpoints below describe earlier stages. Its upstream ROS 2 node `ov_msckf/run_subscribe_msckf` subscribes to `sensor_msgs/Imu` (default `/imu0`) and mono `sensor_msgs/Image` (default `/cam0/image_raw`, converted to `MONO8`). The `odomimu` publication is `nav_msgs/Odometry`: `header.frame_id=global`, `child_frame_id=imu`, pose of the IMU, linear velocity in `global`, and angular velocity explicitly marked as unestimated in the source. The ROS `header.stamp` is the propagated state time, so keep a raw input log too. Consult the exact pinned upstream revision when creating its YAML calibration files.

## First live gates

1. Run OpenVINS's own simulator/dataset example with its supplied configuration; record revision, build platform, trajectory error and initialization status. This checks the estimator independently of ArduPilot/Gazebo.
2. Feed grayscale images and timestamped angular velocity/specific force directly to the ROS-free OpenVINS API. ROS message wrappers are optional, not required by the current runner. Use **sample-time-corrected** timestamps. Log raw Gazebo image header, MAVLink message/send timestamp, receive timestamp, simulated ground truth and clock transform. Stop if the IMU timing cannot support the estimator.
3. Calibrate intrinsics, distortion, IMU-to-camera extrinsics and camera–IMU time offset. The example JSON values are assumptions; do not feed them as measured OpenVINS calibration. Compare VO, inertial propagation and OpenVINS against the same ground truth.
4. During GPS overlap, estimate and validate `R_NED_global`, `p_NED_global` and camera/IMU→autopilot clock offset. Record residuals on held-out overlap data. The visual world's yaw and translation are arbitrary until this alignment. `openvins_adapter.py` requires these explicit transforms and currently requires coincident IMU/body origins; add the lever-arm correction after measuring hardware geometry.
5. Derive a quality signal from initialization, features, innovation consistency, timestamp age and covariance. Increment `reset_counter` when OpenVINS resets or the map alignment changes. Only then send `ODOMETRY` using `odometry.py`, switch EKF sources, and analyze BIN with `analyze_bin.py`.

## Historical runtime constraints

The earlier session could not access network or local sockets or write to the SSD.
Those restrictions do not apply to the current session: native SITL, MAVProxy,
and the dedicated UDP IMU probe have executed successfully. These results do
not establish camera synchronization or external-navigation fusion.

## Deployment direction — December 4

The Orin deployment should not require ROS. Use OpenVINS as a C++ library,
with a separate input layer for timestamped camera frames and IMU samples,
and a separate output layer for aligned, quality-gated MAVLink odometry.
ROS can remain an optional development adapter rather than the estimator contract.
The upstream ROS-free build uses `-DENABLE_ROS=OFF`; `run_simulation` demonstrates
constructing `VioManagerOptions` and feeding the estimator. Upstream describes
this interface as having limited support, so compilation and replay must be
verified before selecting it for deployment. No Orin performance is claimed.

Reference: https://docs.openvins.com/gs-installing-free.html

## Verified native build status — December 4

- ArduCopter SITL and a fresh `host_stage1.sh --resume` both completed successfully.
- SSD `env/sitl-py312/bin/mavproxy.py --version` exits successfully: MAVProxy 1.8.75.
- Ceres 2.1.0 is built and installed in the VIO SSD native prefix.
- OpenVINS is pinned in `dependencies.json`. `run_simulation` and
  `run_reference_logged` build with ROS disabled. The original source checkout
  remains separate from the `open_vins-macos` experimental worktree.
- `build_openvins_reference.py` regenerates CMake before building the added
  logging target. It preserves upstream reference behavior and license headers.
- Reference simulation uses synthetic feature coordinates and ground-truth
  initialization. Its trajectory CSV evaluates the estimator backend only;
  it does not test image tracking or autonomous initialization.

Reference artifacts live under SSD `runs/openvins-reference/`. The logged run
was launched after the successful build; inspect its completion and trajectory
before reporting aggregate errors. Position and velocity errors compare the
estimated IMU state with truth at camera timestamp plus camera-to-IMU offset.
The configuration is the supplied stereo reference, not a monocular benchmark.


### Completed reference and image runner

The logged reference completed successfully with 2,921 states over 292 seconds.
Without fitting an alignment, position RMSE was 0.03856 m (maximum 0.07808 m),
and velocity RMSE was 0.006855 m/s. Machine-readable results are in SSD
`runs/openvins-reference/summary.json`. These are synthetic-feature, truth-
initialized stereo results, not real-image or flight performance.

`run_euroc_mono.cpp` now compiles against the ROS-free library. It reads EuRoC
camera 0 images and IMU CSV, rejects non-increasing timestamps, feeds IMU through
the exposure boundary, and records initialization status, native IMU state and
processing time. It does not read ground truth or force initialization. Its
quaternion columns explicitly use OpenVINS world-to-IMU JPL convention; do not
feed them directly into the ROS-pose conversion adapter.

The mono configuration copy is SSD `runs/euroc-mono/config/`. The first dataset
download from the ETH HTTPS endpoint timed out; actual-image execution is still
pending. A compiled replay runner alone is not evidence of successful VIO.

The ETH original dataset host timed out on both HTTP and HTTPS. The replacement
source is ETH's Research Collection record:
https://www.research-collection.ethz.ch/entities/researchdata/bcaf173e-5dac-484b-bc37-faf97a594f1f
`fetch_euroc.py` selects only the MH_01_easy ZIP member of the Machine Hall archive
using HTTP ranges and verifies its ZIP CRC before renaming the partial download.
The download is in progress; its metadata and log are retained on the SSD.
`build_openvins_replay.py` makes the compiled replay adapter reproducible.

### Replay evaluation

`evaluate_replay.py trajectory.csv groundtruth.csv output_directory` reports
initialization delay, fresh/stale state counts, truth coverage, and state gaps.
It applies rigid SE3 alignment with scale fixed to one. Both a whole-run fit
and a 30-second early fit (evaluated on later, held-out states) are reported.
Truth is interpolated only across gaps shorter than 20 ms; no extrapolation.
The replay records the estimated camera-to-IMU time offset in `t_imu` for correct
truth association. These are offline diagnostics, not flight quality gates.
The rigid-alignment tests verify a known transform, retained scale error, and
rejection of degenerate straight-line alignment.


### Actual image replay — December 6

The EuRoC MH_01_easy monocular replay completed with autonomous initialization
and no ground-truth input. Of 3,682 images, 2,784 produced fresh states, with no
stale/repeated output states. Initialization took 44.9 seconds; overall fresh
coverage was 75.61%. Position RMSE was 0.10782 m after whole-run rigid alignment,
and 0.20972 m on held-out states after alignment using the first 30 seconds of
truth overlap. Maximum fresh-state interval was 0.05001 seconds. Camera update
processing p50/p95 was 5.00/8.45 ms, excluding image loading and IMU feed time.
This is an offline dataset result, not an Orin or live camera benchmark.

Artifacts: SSD `runs/euroc-mono/trajectory.csv`, `manifest.json`, and
`evaluation/{summary.json,trajectory.png}`. The long initialization delay remains
an issue to investigate before flight use. Successful pose output alone is not
a quality gate or permission to switch flight-controller navigation sources.


## ROS-free deployment boundary for Orin

The current implementation is a development file-stream transport:

1. The camera recorder writes grayscale images and exposure timestamps.
2. `FCInput` logs incoming HIGHRES_IMU messages, preserves send/receive times,
   and emits gyro (rad/s) and specific force (m/s²) samples.
3. `run_euroc_mono` feeds these measurements into OpenVINS and exports state,
   covariance bounds, initialization status and feature support.
4. `auto_align.py` freezes a validated same-session GPS-overlap transform.
5. `vio_sender.py` checks support, covariance and age, transforms the state to
   the FC frames, and sends MAVLink 2 ODOMETRY.

`--vio-source direct|fc` selects both the trajectory and its IMU watermark.
An alignment is tagged with that source; the sender rejects a mismatch.
Selection is fixed for the run. Switching estimators automatically would also
require an explicit reset/frame-continuity policy and is not implemented.

For an Orin deployment, retain the estimator and conversion logic, and replace
the image/CSV transport with bounded timestamp-ordered input queues. Each camera
packet should include exposure time, clock identifier, image dimensions, pixel
format, sequence number, and calibration identifier. Each IMU packet should
include acquisition time, clock identifier, angular velocity, specific force,
sequence number, sensor identity, and calibration identifier. Preserve original
hardware timestamps as well as any mapped common-clock time. Log drops and queue
age rather than hiding them by sorting or replaying old measurements.

The flight-controller HIGHRES_IMU adapter is currently an experimental input.
In the pinned ArduPilot source, its timestamp is message-send time; the values
come from the inertial-sensor frontend. A fitted constant offset cannot prove
hardware synchronization or remove variable filtering/transport delay. For work
hardware, select a timestamped camera/IMU path with measured synchronization;
do not assume that increasing MAVLink message rate provides raw IMU sampling.

Hardware-specific work remains: identify the Orin/JetPack version, camera and
IMU interfaces, calibrate camera intrinsics and IMU-camera extrinsics, measure
clock mapping and latency, characterize IMU noise, and account for the measured
IMU-to-vehicle lever arm. No Orin build, deployment, or hardware accuracy has
been verified. ROS can help visualize or record topics locally but is not a
required dependency of this proposed production interface.
