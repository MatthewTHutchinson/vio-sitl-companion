# Headless ARM64 Gazebo runtime

This development runtime uses Ubuntu 24.04 and Gazebo Harmonic without ROS.
The native Mac OpenVINS adapter remains independent of this simulator runtime.

Build from the companion directory:

```sh
docker build --platform linux/arm64 -t vio-gazebo:harmonic -f simulation/Dockerfile simulation
```

The base and plugin dependency images build successfully. Gazebo 8.15.0
rendered a headless camera frame; ArduPilot coupling remains unverified. Software rendering is selected for the Mac Linux VM.
Sources, simulation assets, builds, datasets and logs should be mounted from
`/Volumes/Extreme-SSD-APFS/Development/vio-sitl`. Docker's base/runtime layers
occupy its existing managed disk; this does not relocate global Docker storage.

Package instructions: https://gazebosim.org/docs/harmonic/install_ubuntu/

Next gates: record installed package versions and image digest; render a camera
headlessly; pin/build ardupilot_gazebo; couple the vehicle to SITL; verify camera,
IMU and truth timestamps before feeding the estimator. Container startup is not
proof of image rendering or sensor synchronization.


## Camera smoke evidence — December 6

The built-in camera world was copied to SSD `runs/gazebo-camera-smoke/world.sdf`,
with GUI and remote Fuel assets removed. A headless Ogre2 server published an
RGB_INT8 320x240 frame at simulation time 4.173 seconds. Its 230,400 bytes were
decoded from Gazebo Transport JSON and saved as `frame.png`; visual inspection
confirmed the red box and green sphere. This verifies rendering and transport,
not vehicle motion or camera-IMU synchronization. The smoke container was stopped
and removed after capture. `message.json` preserves its timestamp and frame ID.

The plugin needs `cppzmq-dev` explicitly: without it, Gazebo Transport's imported
CMake target CPPZMQ::CPPZMQ was missing. The dependency image now includes it.
The plugin compile is being retried; check `runs/gazebo-plugin-build.log`.

## Coupled disarmed smoke — December 6

`python simulation/prepare_scene.py` creates an isolated fixed-camera Iris scene
on the SSD. `run_gazebo_smoke.py` then launches Gazebo, native ArduCopter JSON SITL,
MAVProxy and a bounded FC IMU probe, and captures camera/IMU/pose messages. It
checks local ports and refuses an existing named container, and cleans up its
own subprocesses. No arming command is sent.

The successful run is SSD `runs/gazebo-coupled-20261206T201059Z/`. All four capture
exit codes were zero. SITL received JSON sensor state and MAVProxy received a
heartbeat. Both FC IMU streams had 992 messages, median source rate 100 Hz,
maximum source gap 11 ms, no repeated/reversed timestamps, and received rate
54.37 Hz in wall time. The simulator was slower than real time: these rates
must not be conflated. A 640x480 camera frame and timestamped simulator IMU and
pose messages were captured. This is connectivity evidence, not a synchronized
sequence or successful flight.

The first run stalled after a custom IMU topic was added. The plugin hardcodes
its subscription from the scoped sensor name, so the generator now preserves
that generated topic. The upstream plugin source is unchanged. The separate
camera topic remains `/vio/camera`.

Frame caveat: PosePublisher link messages are relative to their named parent,
not automatically world-space truth. Build the parent-to-world chain before
comparing IMU position. The upstream IMU sensor has a 180-degree X rotation;
stationary acceleration is approximately -9.8 m/s^2 on its Z axis. Camera
optical axes and the camera's 0.12/0/0.05 m translation require explicit extrinsics.

Next: record simultaneous sensor sequences and world-model transforms, compare
FC send timestamps with sensor sample timestamps, then calibrate and replay the
moving simulated camera. Do not treat the sequential one-message captures as
synchronization proof.

## Simultaneous recording — December 6

`simulation/recorder` is a ROS-free C++ Gazebo Transport subscriber. It writes
camera grayscale PNGs and IMU CSV in the replay adapter's EuRoC layout, raw local
and world pose JSONL with frame metadata, and callback arrival times separately.
The callback timestamps are not substituted for sensor acquisition timestamps.
Build with the plugin image, source mounted at `/source`, and SSD at `/workspace`:

```sh
cmake -S /source -B /workspace/build/sensor-recorder
cmake --build /workspace/build/sensor-recorder -j2
```

Run `run_gazebo_smoke.py --record-seconds 40` using the SSD Python environment.
The duration is wall time; the software-rendered simulation may run slower.
Analyze with `simulation/analyze_capture.py <run>/sensors`.

Verified run: `runs/gazebo-coupled-20261206T201314Z/`. All capture exit codes were
zero. In approximately 19 simulation seconds, the recorder saved 379 images at
20 Hz and 18,960 IMU samples at 1000 Hz. No images were missing; no timestamps
were non-increasing; camera/IMU maximum gaps were 50/1 ms. Every image timestamp
matched an IMU timestamp exactly, with bracketing IMU samples available. Mean
stationary acceleration was [0,0,-9.8] m/s^2 in the sensor frame. Also recorded:
1,896 local-pose vectors and 1,958 world-scene pose vectors.

This validates the simulator sensor clock and basic capture coverage only.
It does not identify FC MAVLink sample latency, camera-to-IMU geometry under
motion, pose composition correctness, or VIO accuracy. The recorder serializes
callbacks while saving PNGs; assess dropped samples again on longer moving
sequences, and introduce a bounded writer queue if measured throughput needs it.

## Bounded flight runner

`run_gazebo_smoke.py --record-seconds 240 --flight` adds a separate local MAVProxy
output on port 14552 and runs `simulation/fly_pattern.py`. The pattern requests
normal arming, takeoff to 2 m, a 1.5 m square, landing and disarming, with bounded
waits and observed positions recorded in `flight-events.jsonl`. It waits for
pre-arm health and an absolute EKF position, not just GPS fix. No checks are
disabled and no force-arm parameter is used. A failed flight aborts the harness.

The first attempt (`gazebo-coupled-20261206T201516Z`) remained disarmed: ArduPilot
reported Accels inconsistent. Inspection of both logged IMUs showed agreement
after settling; the pinned AP_Arming code requires ten seconds of consistency.
The first request preceded that readiness window. The runner now waits for the
reported health bit and EKF status before requesting arming. A retry is running;
completion must be verified from position and disarm events, not inferred here.

`prepare_vio_config.py` creates the simulation-only OpenVINS configuration from
captured camera_info and model geometry. It locks camera calibration while this
geometry is tested, uses Gazebo gravity 9.8, and preserves explicit provenance
for the inherited filter-noise assumptions. This is not hardware calibration.

## GPS flight baseline and first simulated-image replay

The retry `gazebo-coupled-20261206T201700Z` armed normally, reached all four
position targets, landed and disarmed. `flight-events.jsonl` records completion
at wall time 94.47 seconds. Composed simulation truth has horizontal bounds of
approximately -0.06 to 1.57 m and height 0.195 to 2.080 m. This was GPS-based
flight; there was no VIO odometry sent or fused.

`export_truth.py` composes the generated scene's known parent hierarchy and the
IMU sensor rotation. Its transform test verifies that parent rotation also
rotates child translation. The initial stationary dataset exports the expected
0.195 m sensor height. The evaluator still needs moving-data frame verification.

A `flight-snapshot` retains complete flushed CSV/JSONL rows and hardlinks to
already-closed images from the active recording. It contains 1,186 images through
59.25 seconds; truth/IMU extend slightly farther because stream flush boundaries
differ. Replay uses only available camera frames and bracketed IMU samples.
The initial OpenVINS replay returned no initialized estimates (exit 4). Diagnostic
logging is now enabled through the configuration's verbosity field; do not claim
simulated-image VIO success from the previously successful EuRoC replay.

## Initialization and scene diagnosis

A stationary-start ZUPT replay initialized from images and IMU without truth.
The earlier “no accel jerk” dispatcher log also reflects a visual-disparity gate;
it was not sufficient evidence that acceleration alone was below threshold.
`try_zupt: true` and `zupt_only_at_beginning: true` enable the upstream stationary
startup path, then stop using ZUPT after movement is detected.

The first ZUPT replay still drifted late: camera contact-sheet inspection shows
the aircraft yawed away from the one-sided feature wall, leaving blank ground
and sky. It is a useful visual-dropout example, not a passing VIO baseline.
The scene generator now distributes deterministic patches on four sides; the
same simulated flight is being repeated for comparison.

Logging correction: OpenVINS `initialized()` also requires a normal visual update.
The runner now uses `initialized_time() >= 0` for filter initialization and logs
`visual_ready`, `startup_time`, MSCKF feature count and SLAM feature count
separately. Older replay “initialization delay” values measured first visual-ready
output and can overstate initialization delay during ZUPT startup. They have not
been silently relabeled; repeat the replay to obtain the corrected measurements.

## Four-sided scene baseline

Run `gazebo-coupled-20261206T202248Z` completed with all six harness exit codes
zero, including flight, recorder and all sensor captures. It contains 1,405
camera frames, 70,249 simulator IMU samples, and 9,390 world pose vectors.
The corrected stationary-start replay produced 1,363 initialized states (97.01%)
and initialized after 2.098 s. Whole-run unit-scale SE3 position RMSE is 0.02611 m;
held-out RMSE after the first 30 s alignment is 0.04533 m (held-out max 0.08032 m).
The reported maximum state-time gap is 1.049 s; this includes initialization's
historical state and must not be reported as steady-state sensor packet loss.
These are ideal simulated-sensor, offline-replay measurements, not FC-IMU VIO
or live external-navigation fusion. Results: `evaluation/summary.json` and PNG.

The native adapter now has `--follow` for a shared-filesystem development stream,
and exports position/orientation/velocity covariance block bounds. The recorder
source flushes camera rows and short IMU batches and writes `capture.done` after
completion. Live end-to-end operation of these changes remains to be verified.

`native_vio_adapter.py` uses OpenVINS's native JPL quaternion components directly
as Hamilton IMU-to-world components, matching upstream ROS pose publication.
Tests reject stale states and visual dropout and verify the 90-degree rotation
case without a second conjugation. Its feature/covariance thresholds are explicit
development gates, not calibrated confidence probabilities. No runtime sender
has yet demonstrated ArduPilot external-navigation fusion.

## Live development transport

`run_gazebo_smoke.py --record-seconds 180 --flight --live-vio` starts the native
OpenVINS runner while Gazebo records images and IMU samples. `--follow` waits
for complete appended CSV lines, retains sensor timestamps, and exits when the
recorder flushes files and writes `capture.done`. Shared SSD files are a local
development transport, not a proposed hardware camera driver.

`monitor_vio_age.py` records the difference between the latest received simulator
IMU sample time and the VIO state time. It measures pipeline backlog in simulation
time, not physical sensor latency or Linux-to-Mac wall-clock offset. The first
live flight reached all waypoints and disarmed; final capture/evaluation checks
are pending in `runs/gazebo-coupled-20261206T202744Z/`.

`vio_sender.py` is the local SITL MAVLink transport under development. It records
attitude, local position and EKF status for alignment, requires a validated
alignment artifact before sending, and uses the native converter's freshness,
visual-support and covariance checks. It never reads truth and never switches
EKF sources or disables GPS. Import validation passes; live sending/fusion has
not yet been demonstrated. Its dedicated MAVProxy output will be port 14553.

`compare_fc_imu.py` fits an effective timing offset from rotational motion and
checks it on held-out motion. Tests recover a known 37 ms synthetic offset and
reject a stationary sequence. This offset combines clock/sampling/filter effects;
it must not be represented as independently measured hardware acquisition delay.

## GPS-overlap alignment

`align_vio_fc.py` fits a unit-scale rigid transform and effective state-time
offset from native VIO and FC attitude/local position. It excludes the quiescent
tail and validates on the later 40% of moving observations. A synthetic test
recovers a known transform and 36 ms offset. Inputs and output hashes are saved.

The first observer-only flight (`gazebo-coupled-20261206T203202Z`) completed its
pattern and disarmed. An immutable `alignment-input` snapshot passed validation:
246 fit states, 164 held-out states, 2.52 cm held-out position RMS and 0.185 degree
orientation RMS, with effective time offset -16 ms. No simulator truth entered
the fit. This offset includes sampling/filter effects and is not hardware timing
calibration. No odometry was sent: the observer was explicitly `--observe-only`.

`simulation/external-nav.parm` prepares VISO and source set 2 for a future test.
It retains GPS as source set 1 and barometer/compass in set 2; inactive velocity
sources are not combined. The file has not yet demonstrated successful fusion.
Every new run must establish its own alignment; do not copy the previous run's
validated result into a new estimator session as though frames were guaranteed.

## FC IMU replay comparison

The completed observer-only run `gazebo-coupled-20261206T203202Z` has all nine
harness exit codes zero. Its extended companion IMU probe includes the flight.
`compare_fc_imu.py` found an effective -6 ms correction from FC message time to
simulator sample time. Gyro RMS was 0.03756 rad/s on fit data and 0.03531 rad/s
held out, versus 0.09208 rad/s on fit data with zero correction. This combines
clock/sample/filter effects and differs from the attitude-state alignment offset.

The same camera frames were replayed using the FC HIGHRES_IMU stream with that
correction, restricted to its temporal coverage. It initialized after 2.0 s,
produced estimates for 97.22% of 1,438 images, and achieved 0.03702 m whole-run
position RMSE and 0.06473 m held-out RMSE (unit-scale rigid alignment). Artifacts:
`fc-imu-replay/provenance.json`, `fc-vio.csv`, `fc-vio-evaluation/summary.json`.
This is an offline simulated FC-link comparison, not a live hardware VIO result.
The inherited filter-noise configuration was not refitted; timing uses early
motion and accuracy validation includes later data. Live FC-IMU feeding and
external-navigation fusion are still separate pending tests.

### Validation correction: simulator AHRS

Inspection of run `gazebo-coupled-20261206T204327Z/mav.parm` found
`AHRS_EKF_TYPE=10`. The upstream Gazebo model sets `no_time_sync=1`, which
causes the pinned JSON SITL backend to default to simulator-state AHRS. Thus
previous GPS flights and FC-state alignment comparisons exercised simulator-state
control, not EKF3-controlled flight, even though EKF3 ran alongside it. Their
camera/VIO and MAVLink measurements remain useful, but do not prove EKF fusion.
The transport trial completed GPS loss, a second square, GPS return, and landing;
the recorder was stopped early after landing to correct this configuration.

`prepare_scene.py` now selects synchronized simulation time (`no_time_sync=0`),
and the flight harness explicitly sets and reads back `AHRS_EKF_TYPE=3`.
The corrected experiment must pass before claiming VIO-controlled GPS-loss flight.

## External-navigation startup and failure evidence

Run `gazebo-coupled-20261206T204852Z` used synchronized physics time and
explicit EKF3 AHRS. It armed normally, completed a GPS square, received VIO
(`VISP`/`VISV`), switched to source set 2 and disabled GPS. It then triggered an
EKF failsafe and landed; the requested second square did not complete. This is
an unsuccessful navigation test, not a successful VIO flight.

Source inspection found an initialization dependency: EKF3 allocates external
navigation buffers only if an external source is configured when its cores are
initialized. Temporarily removing source set 2 before that point left no buffers,
even though the visual-odometry frontend later accepted packets. The revised
scenario waits for both EKF cores to initialize before temporarily disabling the
unused source/sensor for GPS alignment. It restores the source/sensor and checks
FC reception health before selecting set 2. No arming or failsafe checks are
bypassed. This startup sequence is specific to the pinned two-core simulator.

`analyze_flight.py RUN` compares FC local position with independent Gazebo truth,
using a rigid unit-scale alignment fitted only to pre-switch flight. Failed run
`204852Z` had pre-switch fit RMSE 0.0236 m, then 2.15 m RMSE and 4.18 m maximum
error over the 9.60 seconds of available local-position output during GPS loss.
The report does not extrapolate after local-position output stops. GPS was not
restored in that failed scenario. See `flight-evaluation.json` and
`flight-evaluation.png`; source reception remains distinct from EKF fusion.

New harness runs retain a hashed source snapshot under `source/`, including the
Iris model, bridge and flight scenario, so later edits cannot change the evidence
for which code was executed.

## Successful controlled-yaw baseline

`gazebo-coupled-20261206T210037Z` completed the corrected startup and full
GPS-loss/return flight, with all ten harness processes exiting zero. See the main
README for the measured error and BIN evidence. The source snapshot records the
actual successful code. The baseline uses `WP_YAW_BEHAVIOR=0`, then a slow
30-degree `CONDITION_YAW` sweep before the first square. It waits for the heading
to reach its target: sending position-only setpoints immediately would reset the
GUIDED yaw mode and interrupt the sweep. The original sharp-turn scenario is a
separate unpassed tracking challenge; quality gates were not relaxed to pass it.

Startup ordering is deliberate: VISO and an ExternalNav source exist at boot;
both EKF cores initialize and allocate their observation buffers; unused external
sources and VISO are then temporarily disabled for normal GPS arming/alignment.
Once alignment and sending pass, VISO/source set 2 are configured again, reception
health is checked, and only then is source set 2 selected. This is a development
scenario, not a recommended general-purpose flight startup procedure.
