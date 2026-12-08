# VIO → ArduPilot 4.6.3: simulation workbench

This repository contains the integration, simulator tools and experiment documentation.
Recordings, datasets, upstream dependencies and build outputs stay outside Git.
The checked-in project profile describes Matthew's SSD; select or copy a profile
for another machine. Local `/Volumes/...` evidence links are not hosted downloads.

Start with [the current integration](integration/README.md). For installation,
one-command checks and native builds, see [CONTRIBUTING.md](CONTRIBUTING.md).
The [module map](ARCHITECTURE.md) explains ownership and dependency boundaries.

This companion project lives outside the ArduPilot checkout. Native macOS SITL connects to Gazebo Harmonic in an ARM64 Linux container. A ROS-free OpenVINS C++ runner processes recorded or live camera/IMU input. GPS-guided flight, live VIO, and an EKF3-controlled ExternalNav GPS-loss/return baseline are verified in simulation. Successful packet transmission alone does not prove EKF fusion.

For a normal Mac Terminal with network/socket/SSD access, `bash host_stage1.sh --install` prepares a Python environment on the SSD, builds the pinned ArduCopter SITL checkout, and prints the two commands for the first IMU probe. If dependencies were installed but the build failed, `bash host_stage1.sh --resume` reconfigures and rebuilds using that environment without reinstalling Homebrew or Python packages. `bash host_stage1.sh --check` is a read-only preflight. The installer keeps Homebrew and pip download caches on the SSD; Homebrew's installed utilities still occupy its existing `/opt/homebrew` prefix. Do not run the installer from a sandboxed terminal.

## Engineering status — December 7, 2026

The current integration has a repository-owned CMake build against pristine,
revision-checked OpenVINS source; shared navigation validation and loss policy;
typed configuration schemas; and exception-safe service cleanup. Python dependencies
and developer tools use `requirements/constraints.txt`. GitHub Actions runs Python
checks and a separate native build/test job. CI jobs do not launch aircraft or SITL.

`python check.py --native-build /path/to/build` runs all Python suites, lint,
format checks, the scoped strict type checker, CTest and shared Python/C++ option
fixtures. The native tests exercise the real OpenVINS state helpers; these checks
do not establish flight performance of the new sensor updaters.

## Historical simulation evidence — December 7, 2026

**The requested handoff steps 1–6 are verified for the simulation scope.**
The requirement-by-requirement evidence index is
[the six-step audit](/Volumes/Extreme-SSD-APFS/Development/vio-sitl/runs/six-step-simulation-audit.json).
Final checks passed: 27 companion tests, 12 simulation tests, native host
preflight and MAVProxy CLI. The original ArduPilot checkout remains clean.

The camera + flight-controller IMU → ROS-free OpenVINS → MAVLink → EKF3
vertical slice is demonstrated in simulation. The sections below retain the
experiment history; use this summary for current status.

| Capability | Verified evidence |
| --- | --- |
| Native SITL and dedicated MAVLink IMU stream | Native binary executed; RAW/HIGHRES delivered about 100 Hz; SSD MAVProxy executable verified |
| Synchronized simulation recording | Camera, simulator IMU, FC IMU and independent truth retained; send-time versus acquisition-time limitation explicit |
| OpenVINS without ROS | Native C++ runner, EuRoC image replay, live FC-IMU input |
| VO / IMU / VIO comparisons | Same-recording comparisons, explicit monocular scale fit, seeded-noise sensitivity |
| FC-IMU-controlled GPS loss and return | `20261206T214408Z`: 18.2 s without GPS, 0.09823 m FC-position RMSE, landing/disarm |
| Tracking-loss fallback | `20261207T071028Z`: 100 camera frames removed, latch inhibited odometry, GPS-denied LAND/disarm; 0.8421 m horizontal drift |
| Frozen-input watchdog | `sender-watchdog-20261207T071817Z`: actual sender detected loss in 1.94 s and did not resume after input returned |
| Degradation and calibration | Image-space feature/lighting/foreground tests, timing error, 5% focal and 5° extrinsic errors; exact manifests and plots retained |

The watchdog test uses a synthetic MAVLink peer, not a flying vehicle. Fallback
landing was commanded by the experiment supervisor; it is not an onboard
production supervisor. Recovery from prolonged tracking loss remains a **new
validated-session requirement**, not automatic relocalization. Physically
rendered water/reflections, sustained GPS-denied endurance, robust in-flight
re-alignment and Orin hardware validation remain unverified.

## Interactive architecture guide and optional sensor aiding

The normal entry point is now [the modular OpenVINS integration](integration/README.md):
`integrate.py prepare`, `build`, and `run`. It reads the user's base ArduPilot
parameter file plus explicit overlays, resolves native OpenVINS YAML and bridge
settings, and starts one estimator. IMU, pressure and compass data come from the
FC. The barometer/magnetometer updaters use OpenVINS's shared state/covariance.
This path has been compiled and checked with deterministic configuration,
sensor, navigation and native updater tests. It has not undergone new flight
or performance runs. Existing results below concern the
earlier baseline. The selected base file is currently a labeled SITL example
until the user's file path is supplied.

The [implementation field guide](guide/README.md) builds a standalone HTML page
with separate flight-controller and companion diagrams, IMU/filter paths,
an adjustable timing example, and 31 clickable source excerpts showing callers,
inputs and outputs. Start with **Current integration**, then **IMU paths**, **Timing**
and **Code tour**. The locally served guide is at http://127.0.0.1:8793 while its
server is running; rebuilding and serving instructions are in the linked guide.

The hardware baseline is a **fixed camera without its own IMU, using the FC
IMU**. The gimbal camera has an IMU according to the hardware description; raw
access, synchronization and moving transforms still need verification before
integrating it.

[The earlier barometer and compass experiment](aiding/README.md) adds an offline, commented
error-state filter with four same-recording variants: no auxiliary aiding,
barometer, compass and both. This is companion-side experimentation, separate
from the barometer/compass already used by ArduPilot EKF3. It is not connected
to the live ODOMETRY sender and does not modify OpenVINS. Shared-IMU error
correlations remain unmodeled. The initial short healthy replay shows no
material accuracy gain; see the guide for the measured results and limitations.
That separate Python filter is not used by the normal integration above.

## Replay viewer

For the custom position/velocity controller, commented math, paired simulation
test and camera/map comparison, see [the controller guide](control/README.md).
The first comparison isolates control with GPS/EKF3 retained; it does not claim
GPS-denied or 100 m validation of the new controller.

The [ROS-free replay viewer](viewer/README.md) synchronizes camera images,
actual OpenVINS feature trails, an orbitable estimated-versus-true trajectory,
and error, uncertainty, velocity and tracking-support charts. Baseline and
feature-loss exports are available locally; recordings remain outside Git.
Follow the linked guide to export and start the local viewer.

The baseline is a **1.5 m square at about 2 m altitude**. Its 9.8 cm metric is
flight-controller position RMSE during 18.2 seconds of GPS loss, after rigid
alignment on preceding GPS-assisted motion with scale fixed at one. The viewer
instead plots replayed OpenVINS error. Neither result establishes real-world
accuracy; the degraded-image replay can drift several meters.

## Read the current implementation in this order

1. `integrate.py`, `integration/schema.py`, then `integration/config.py`: typed
   configuration, parameter precedence and a resolved copy of each session's inputs.
2. `integration/processes.py` and `integration/runtime.py`: service ownership,
   FC readback, input routing and shutdown. They do not automatically arm or fly.
3. `integration/sensors.py`: FC measurement units, timestamps and camera coverage.
4. `run_euroc_mono.cpp` and `integration/openvins/`: camera/IMU delivery,
   measurement models and corrections to the single OpenVINS state/covariance.
5. `integration/estimates.py`, `integration/navigation.py`, `openvins_adapter.py`
   and `odometry.py`: shared health policy, initial frame registration, frame
   conversion and MAVLink output.
6. `tests/test_integration.py`, `tests/test_config_contract.py` and
   `tests/native/test_fc_aiding.cpp`: executable examples of contracts and failure cases.

The historical experiment path uses `run_gazebo_smoke.py`, `fc_imu_input.py`,
`align_vio_fc.py`, `vio_sender.py` and `simulation/fly_pattern.py`. Its GPS-overlap
calibration and supervisor-driven source switching differ from the normal launcher.
Its adapter and watchdog reuse the current shared estimate policy; experiment
orchestration remains separate. See [ARCHITECTURE.md](ARCHITECTURE.md).

## Vertical slice and gates

1. **SITL + Gazebo Harmonic**: pin an `ardupilot_gazebo` revision, add a fixed camera to an Iris SDF, and log raw Gazebo image timestamps and ground truth. Keep Gazebo assets/builds on the external SSD when writable. The checkout at `92b0cd788e` is the flight-stack baseline.
2. **Clock and IMU gate**: run `probe_imu.py` on the *same companion link* that will carry external navigation. Record `RAW_IMU` and `HIGHRES_IMU` message timestamps, local monotonic reception times, gaps, repeats and achievable rates. Compare with the Gazebo image header stamp on a common simulation timeline. Correlating two arrival clocks is insufficient to prove sensor synchronization or one-way latency. In this checkout, both IMU MAVLink messages are stamped by `AP_HAL::micros64()` **when sent**, and use `ins.get_accel/get_gyro` values; they do not expose each sensor's acquisition timestamp. This is a substantive VIO timing limitation to quantify. If sensor-grade timestamps cannot be obtained on the real companion link, use a synchronized companion IMU or an explicitly measured delay model.
3. **Estimator**: start with a mature monocular VIO implementation after synchronized image/IMU acquisition is proven; record VO-only and IMU-only diagnostic baselines, then VIO and ground truth. Metric scale, initialization and bias observability must be measured.
4. **EKF bridge**: send MAVLink `ODOMETRY` at the estimator measurement time in LOCAL_FRD (world axes NED) with BODY_FRD child, body-frame velocity, quaternion body→world, calibrated covariance, reset counter and quality. ArduCopter 4.6.3 rejects other `frame_id`/`child_frame_id` pairs in `GCS_Common.cpp`. Set `VISO_TYPE=1`, source set 1 GPS and set 2 ExternalNav (baro vertical at first), reboot, then select set 2 via `MAV_CMD_SET_EKF_SOURCE_SET` after VIO health is established. Establish the local origin before GPS denial. Do not forward truth as though it were VIO.
5. **GPS-loss run**: log source-set command and acknowledgement, GPS status, VISO messages, EKF innovations/source status and ground truth in a BIN plus sidecar CSV. Confirm selected/fused sources and innovation behavior in the BIN. A GPS record by itself does not establish GPS fusion. Run controlled dropout and return cases only after the baseline passes.

## Probe

Python 3.12 or newer, with `pymavlink` in an isolated environment. The native Terminal install populated the SSD environment at `/Volumes/Extreme-SSD-APFS/Development/vio-sitl/env/sitl-py312`; use that environment for the probe. The earlier restricted session used `sh bootstrap_offline.sh` to copy the pinned checkout's pymavlink and message definitions into this project's `.venv` as an offline fallback. It is no longer the only installed pymavlink environment. Point the endpoint at an output **from SITL/MAVProxy dedicated to this companion**, so rate requests do not alter the ground-station link.

```sh
sitl_python=/Volumes/Extreme-SSD-APFS/Development/vio-sitl/env/sitl-py312/bin/python
"$sitl_python" probe_imu.py --endpoint udpin:127.0.0.1:14551 --duration 20 --rate 100 --output /path/on/SSD/imu_probe.csv
"$sitl_python" analyze_bin.py /path/on/SSD/flight.BIN --output /path/on/SSD/ekf_summary.json
```

`udpin` listens; configure SITL/MAVProxy to emit UDP to `127.0.0.1:14551` first. The probe requests `RAW_IMU` and `HIGHRES_IMU` individually using `MAV_CMD_SET_MESSAGE_INTERVAL` and records ACKs. A request or ACK is not proof of delivery at that rate. `RAW_IMU` uses milligravity and milliradians/sec on this ArduPilot version; `HIGHRES_IMU` uses SI units. The CSV includes a normalized SI column for both. The `time_usec` field's epoch must be classified per stream: boot-relative and Unix epoch are both legal MAVLink interpretations. Reception uses the local monotonic clock; only rates and gaps within one timestamp domain are reported. Multiple IMUs require checking `SCALED_IMU2/3` and the actual hardware instance routing.

`config.example.json` holds **simulation assumptions**, never hardware calibration. Its `R_B_C` maps camera optical (right, down, forward) into body (forward, right, down); replace it with a calibrated rotation. Record camera exposure mid-time, intrinsic/distortion model, rigid camera→body transform, source clock mapping, gravity sign, covariance and estimator reset transforms before enabling external navigation. A gimbal camera needs time-varying joint angles and is out of this first baseline.

### Verified SSD Python environment — December 4, 2026

Direct inspection of `/Volumes/Extreme-SSD-APFS/Development/vio-sitl/env/sitl-py312` found:

| Component | Observed version / status |
| --- | --- |
| Python | 3.12.12 |
| MAVProxy | 1.8.75 installed; package import succeeds |
| pymavlink | 2.4.50 installed; import succeeds |
| empy | 3.3.4 installed; `em` import succeeds |

`bin/mavproxy.py` exists, has executable permission, and its shebang points to this SSD environment's Python. The first executable check failed because `gnureadline` was missing. On December 4, installing `gnureadline==8.3.3` into this SSD environment resolved that failure: `bin/mavproxy.py --version` exited successfully and reported MAVProxy 1.8.75. The installer now includes that dependency. This verifies CLI startup, not a live MAVLink connection or stream delivery.

The Mac has Xcode command-line tools. As of December 6, Gazebo Harmonic 8.15 runs in the ARM64 Linux container `vio-gazebo:plugin`, including headless camera rendering and the pinned ArduPilot plugin. Assets, recorder output, source and builds reside on the SSD; Docker image layers remain in the existing engine storage.

In the earlier restricted session, local UDP socket binding was denied, which limited that session to an in-process protocol test. Later live SITL measurements below supersede that limitation. The BIN analyzer reports `XKFS.SS` (zero-based source set in this firmware), `VISP`/`VISV` frontend acceptance, EKF innovations and timeouts separately. It deliberately does not call frontend acceptance proof of EKF fusion.

`odometry.py` provides a validated encoder for a future VIO output. It explicitly requires body-frame velocity and a body-to-NED quaternion; passing simulator truth or zero covariance raises an error. It does not send packets or stand in for a VIO estimator. Its input `time_us` must be mapped from the camera/IMU clock to the autopilot clock before use.

`openvins_adapter.py` now converts OpenVINS's `odomimu` contract into that encoder's input. Upstream publishes pose of the IMU in its arbitrary `global` frame and **linear velocity in that global frame** even though `child_frame_id` is `imu`. It says its published angular rates are not estimated. The adapter requires an explicit measured world-to-NED rotation/translation and clock offset, rejects an unmodeled IMU lever arm, rotates velocity into BODY_FRD, and never treats `odomimu` as already aligned with ArduPilot. It is a unit-tested interface, not a running OpenVINS node. ArduCopter 4.6.3 ignores MAVLink ODOMETRY `velocity_covariance` and instead uses its `VISO_VEL_M_NSE` parameter; it uses pose covariance fields for position/attitude error. Verify this behavior and the chosen values from the firmware and BIN during integration.

### SITL build recovery — December 4, 2026

The quiet DroneCAN generation step was not making useful progress: an isolated
one-message generation test showed workers repeatedly exiting with
`No module named 'pkg_resources'`. Installing `setuptools==80.9.0` in the SSD
Python environment supplied that legacy dependency. The already-running build
then advanced into C++ compilation without being restarted. The installer pins
this dependency so fresh environments reproduce the fix. A compiled executable
and live IMU probe remain separate acceptance checks.

### First live native SITL measurement — December 4, 2026

ArduCopter compiled successfully as an arm64 Mach-O executable. The bounded
`run_imu_smoke.py` run started native SITL and MAVProxy, requested both IMU streams,
saved a disarmed DataFlash BIN, and shut down its own processes. No aircraft was
armed and no external hardware connection was used.

Artifacts: SSD `runs/imu-smoke-20261205T023527Z/` (directory timestamp is UTC).
The 20-second probe recorded 1,830 messages of each type. Each stream delivered
98.5 Hz over its observed reception span, median source interval equivalent to
100.04 Hz, zero repeated/reversed source timestamps, and a maximum source gap
of 39.98 ms. Both interval command ACK results were 0 (accepted). CSV, machine-
readable IMU summary, BIN analysis, process logs, parameters, and binary SHA-256
are retained in that directory. This measures native stationary SITL while
builds were also running; it is not a hardware or camera-synchronization result.

The outer build wrapper initially exited after compilation because its file was
edited while the shell was still executing it. The compiler completed successfully;
the binary's actual execution in this smoke test is the stronger result. Do not
edit an active shell script during future builds.


The subsequent clean `host_stage1.sh --resume` completed compilation and the
wrapper's final instructions successfully (`runs/stage1-recheck.log`). MAVProxy
1.8.75 was rechecked with the SSD executable. OpenVINS now builds without ROS;
see [OpenVINS integration](OPENVINS_INTEGRATION.md) for the reference-test scope
and remaining image-input and flight-integration gates.

## Live simulation experiment

From this directory, with the SSD mounted and the existing Docker engine running:

```sh
sitl_python=/Volumes/Extreme-SSD-APFS/Development/vio-sitl/env/sitl-py312/bin/python
"$sitl_python" run_gazebo_smoke.py --record-seconds 300 --flight --live-vio --external-nav
```

This command operates only the lab's local simulator endpoints. It records a GPS
alignment flight, validates a frozen frame/time transform on held-out samples,
then sends quality-gated OpenVINS estimates. The scenario requests source set 2,
disables simulated GPS, flies a second square, restores GPS/source set 1, and lands.
This sequence completed end to end in run `gazebo-coupled-20261206T210037Z`. Inspect each run's
flight events, sender events, alignment report and BIN before claiming success.

The MAV visual-odometry backend is allocated at boot, then its sensor type is
disabled during GPS alignment flight. It is re-enabled before switching sources.
This ordering avoids requiring a healthy, aligned VIO sensor before the motion
needed to establish alignment. Arming checks remain enabled; there is no force arm.
Runtime backend retention is specific to the pinned firmware and must be revisited
when upgrading. External navigation currently replaces horizontal position and
velocity; barometer altitude and compass yaw remain enabled.

The observer-only run `gazebo-coupled-20261206T203202Z` completed all processes
successfully. Its GPS-overlap alignment had held-out position RMSE 0.02523 m and
orientation RMS 0.18537 degrees. This is estimator-to-flight-controller agreement,
not independent ground-truth accuracy or hardware calibration.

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

## Verified EKF3 GPS-loss baseline — December 6

Run `gazebo-coupled-20261206T210037Z` completed normal arming, takeoff, a
controlled 30-degree yaw sweep, GPS alignment square, ExternalNav selection,
GPS disable, a second square, GPS restoration/source set 1, landing and disarm.
All ten harness exit codes are zero. The controller used `AHRS_EKF_TYPE=3`,
confirmed by the BIN parameter record and the `AHRS: EKF3 active` startup message.

Both EKF cores logged source set 2 during the experiment. Across 283 status
records per core in that interval, there were zero position/velocity timeouts
and zero fault records; maximum velocity test ratio was 0.04. The log contains
1,766 accepted visual-position and 1,766 accepted visual-velocity measurements.
Together with GPS loss, active EKF3, source configuration and bounded independent
truth error, these establish the baseline beyond merely observing sender ACKs.

During 17.701 seconds with GPS disabled, FC position versus Gazebo truth had
**0.0441 m RMSE and 0.0829 m maximum error**. The unit-scale rigid alignment was
fitted only before the source switch (169 states); 177 GPS-disabled states were
held out. These are ideal simulated-scene results with barometer/compass retained,
not hardware performance, long-duration drift bounds or calibrated uncertainty.
Artifacts on the SSD: `flight-evaluation.{json,png}`, `ekf-summary.json`,
`flight-events.jsonl`, `alignment.json`, `logs/00000001.BIN`, and `source/`.

Remaining work includes repeatable degradation/recovery trials, independent
VO-only and IMU-only diagnostic baselines, live FC-IMU VIO input, and hardware
timestamp/calibration requirements for the ROS-free Orin implementation. The
sharp-turn tracking failure remains a recorded failure, not a solved limitation.

## Camera-only, IMU-only and VIO comparison

The same successful flight now has independent diagnostic baselines:

- `run_camera_only.py RUN` reuses the existing M1 ORB-SLAM3 binary read-only,
  supplies only the images/calibration, and disables loop closure. Its exported
  trajectory is map-refined offline, so it is not a causal online VO benchmark.
- `simulation/imu_baseline.py RUN` estimates initial gyro bias and gravity
  direction from the known stationary 2–4 second interval, then integrates gyro
  and specific force without camera, GPS, or subsequent zero-velocity corrections.
  Position/yaw are arbitrary; initial velocity is assumed zero. Accelerometer
  bias cannot be separated from gravity using one stationary orientation.
- `simulation/noisy_replay.py RUN` preserves the recording and applies seeded
  white IMU noise plus bias random walks using the run's declared filter-noise
  parameters. Both IMU integration and OpenVINS receive exactly that new stream.
  These parameters are assumptions inherited from the reference configuration,
  not measurements from a phone, flight controller or Orin-connected IMU.
- `simulation/compare_baselines.py RUN` fits coordinate alignment using the
  pre-switch flight only, then evaluates the later flight segment. Camera-only
  VO gets an explicitly disclosed Sim(3) scale fit; IMU/VIO keep unit scale.
  Camera VO is compared to camera-center truth, accounting for the rigid offset.

For `gazebo-coupled-20261206T210037Z`, the fit window is simulation time
46.665–63.565 s and the held-out flight window is 63.565–109.965 s:

| Estimator | Held-out position RMSE | Scale treatment |
| --- | ---: | --- |
| IMU only, ideal simulator samples | 0.000904 m | Unit scale |
| Camera only, ORB-SLAM3 | 0.0286 m | Scale 6.3206 fitted from evaluation truth |
| OpenVINS, ideal simulator samples | 0.0647 m | Unit scale |
| IMU only, modeled noise (seed 42) | 161.91 m | Unit scale |
| OpenVINS, same modeled noise | 0.0623 m | Unit scale |

All five cover every camera timestamp in the evaluated flight window. ORB kept
2,068 of 2,977 total images, with the excluded initial stationary period preceding
monocular initialization; it used one map. The ideal IMU's unusually small error
reflects this simulation's essentially perfect sensor. The noisy IMU accumulated
315.56 m final error after uncorrected integration from startup. This illustrates
why small gravity-direction and bias errors matter; it is not a prediction of
hardware drift. The noisy OpenVINS result is one seed, not a statistical ranking
against the ideal run. Its slightly smaller RMSE should not be interpreted as
noise improving the estimator.

Artifacts: `baseline-comparison/{summary.json,comparison.png,*.csv}`,
`camera-only/{manifest.json,execution.json,source.patch,CameraTrajectory.txt}`,
`imu-only/`, and `noisy-replay/`. Five new tests cover analytic strapdown motion,
gravity removal, known monocular scale/rotation, and degenerate alignment.

## Repeatable camera dropout and clock-error replays

`simulation/replay_faults.py RUN` preserves the recording and builds three cases
under `fault-replays/`. Each uses the same seed-42 noisy IMU, camera calibration,
and OpenVINS executable. Only camera delivery/timestamps differ. The estimators
never read truth. `simulation/analyze_faults.py RUN` freezes a pre-fault rigid
alignment and reports position error separately from the runtime sender's
freshness, visual-support and covariance checks.

Measured on `gazebo-coupled-20261206T210037Z`:

| Case | Held-out position RMSE | Sender gate accepted in evaluated flight window |
| --- | ---: | ---: |
| Unchanged control replay | 0.0623 m | 100% |
| Camera frames removed for 70–72 s | 0.0688 m | 96.2% |
| Camera timestamps shifted +50 ms from 65 s onward | 0.4236 m | 49.4% |

The dropout removes exactly 40 frames and creates a 2.05 s state-output gap.
During that gap, the previous state is rejected once it exceeds the existing
0.2 s freshness limit. After camera return, the first sustained healthy interval
starts at +0.60 s and is confirmed at +1.10 s (0.5 s of consecutive supported
states with position error below 0.25 m). This definition uses truth for offline
assessment; the production sender cannot use truth as a quality signal.

The +50 ms error is a persistent incorrect sensor timestamp, not network delay.
Frames still arrive, but they are paired with the wrong IMU interval. Its longest
continuous sender rejection was 26.35 s, due to insufficient visual support.
Some inaccurate states still passed the gate: these development thresholds do
not guarantee accuracy. Transport delay is a separate experiment because valid
acquisition timestamps can survive delayed delivery; stale outputs must still
be rejected.

All three estimator processes exited zero. That alone would conceal the clock
error failure, so inspect `fault-replays/{summary.json,comparison.png}` and each
case's `state-errors.csv`, `manifest.json`, `execution.json`, and replay log.
Four tests verify continuous recovery timing and gap/rejection accounting.
These are offline estimator/quality-gate experiments; live aircraft response to
outage and recovery remains to be tested in SITL.

## Live GPS-denied VIO-link outage

Run `gazebo-coupled-20261206T212104Z` completed this repeatable local scenario:

```sh
"$sitl_python" run_gazebo_smoke.py --record-seconds 300 --flight --live-vio --external-nav --vio-outage-seconds 2
```

The bridge suppresses odometry for two seconds of simulation/FC time during the
GPS-denied square. OpenVINS and heartbeat traffic continue. Afterward, it sends
the newest valid estimate rather than replaying queued stale poses. The flight
scenario requires resumed packets and completes GPS return, landing and disarm.

The receiver BIN measured a **2.0393 s accepted-visual-position packet gap**.
During the requested outage, both EKF cores remained on source set 2, GPS fix
status was 1 (no fix), and GUIDED remained selected. Each core logged 20 status
samples with zero faults and zero position/velocity timeout flags. This proves
one short-outage result, not unlimited inertial coasting or safe hardware behavior.

Against independent truth with pre-switch-only alignment, position RMSE during
the outage was 0.1283 m (maximum 0.1788 m). Over the following five seconds it
peaked at 0.2024 m and ended at 0.0479 m. The full GPS-disabled interval had
0.0898 m RMSE. All ten harness exit codes are zero; `outage-audit.json` reports
both the requested and receiver-observed intervals and successful completion.
See `flight-evaluation.png`, `flight-errors.csv`, `ekf-summary.json`, and BIN.

One telemetry ambiguity was found: the inherited precision-landing simulator
was enabled and also sets `SYS_STATUS`'s vision-health bit. Thus that bit stayed
healthy during the outage and is not independent VIO-health evidence in this
run. Receiver-side VISP timing supplies the evidence instead. Future harness
runs set `PLND_ENABLED=0` to isolate VIO reception and avoid unrelated precision-
landing behavior. Run `gazebo-coupled-20261206T212930Z` subsequently completed
the flight with this configuration; see the FC-IMU shadow results below.


### Live flight-controller IMU shadow: landing drift remains unresolved

Run `gazebo-coupled-20261206T212930Z` completed with all eleven process exit
codes zero. A second ROS-free OpenVINS estimator consumed HIGHRES_IMU from the
same companion MAVLink connection used to transmit odometry. It was a shadow:
the established simulator-direct IMU estimator still supplied navigation.
The FC stream had a median 9.997 ms interval, maximum 10.998 ms, and no gaps
above 20 ms. These are message timestamps, not proven acquisition timestamps.

The controlled flight completed an 18.001 s GPS-disabled interval with 0.06757 m
FC-position RMSE against independent truth. Both EKF cores logged 285 source-set-2
status samples with zero faults and zero position/velocity timeouts.

The shadow is **not yet validated for navigation across the full flight**.
Its standard early-30-second-alignment held-out RMSE was 2.1968 m, versus
0.06560 m for the direct-IMU estimator. A separate diagnostic, with a rigid
unit-scale fit frozen over simulation seconds 46.7–63.3, localized the problem:

| Evaluation interval (simulation seconds) | Direct IMU VIO RMSE | FC IMU VIO RMSE |
| --- | ---: | ---: |
| GPS-denied maneuver window, 69–86 | 0.05684 m | 0.05984 m |
| Landing window, 90–104 | 0.08000 m | 0.17037 m |
| Post-landing window, 105–130 | 0.12110 m | 3.04199 m |

These diagnostic windows differ from the flight-controller event-based metrics.
A gyro-motion timing fit suggested an effective -5 ms shift, but its held-out
residual was 0.1573 rad/s. An offline replay applying that shift still had
1.8052 m held-out trajectory RMSE. Therefore timing correction alone did not
resolve the failure; do not promote this shadow to control based on its good
maneuver-only result. Next isolate landing transients, sampled IMU behavior,
and visual-update support. Preserve the original inputs and failed outputs.

Evidence in this run: `fc-timing.json`, `fc-shadow-diagnosis.json`,
`fc-live-vio-evaluation/summary.json`, `live-vio-evaluation/summary.json`,
`fc-offset-replay/manifest.json`, `fc-offset-replay/evaluation/summary.json`,
`flight-evaluation.json`, and `ekf-summary.json`.


#### Landing replay diagnosis and stationary-update candidate

`simulation/replay_fc_landing.py RUN` now reproduces this failure and varies
one input/configuration factor per case. `simulation/check_landing_drift.py
RUN TRAJECTORY` returns nonzero when the 105–130 s tail exceeds 0.25 m error,
using only 46.7–63.3 s to fit the rigid coordinate transform. This criterion is
specific to this recorded experiment, not a general hardware acceptance test.

On `gazebo-coupled-20261206T212930Z`:

- Original FC offline replay exactly reproduced 7.113 m maximum tail error.
- Simulator measurements interpolated at the same FC timestamps worsened the
  maximum error to 17.615 m. Lower-rate point sampling does not preserve the
  touchdown impulse captured by the original 1 kHz stream.
- Changing only `zupt_only_at_beginning` to `false` reduced maximum tail error
  to 0.11872 m and passed the regression criterion. Whole-run SE3 RMSE was
  0.04491 m; early-window held-out RMSE was 0.08098 m.

Around 100–105 s the full-rate simulator acceleration peaked at 260.6 m/s²,
versus 37.05 m/s² in FC telemetry. The original FC estimator lost all reported
visual support; the direct-IMU estimator retained at least 26 features.
These observations identify a touchdown-sensitive failure, not a uniquely
proved filtering defect. Native HIGHRES_IMU uses `ins.get_accel()/get_gyro()`
and stamps the message with `AP_HAL::micros64()`, so it does not provide raw
sample acquisition timestamps.

The FC-shadow configuration now permits zero-velocity updates throughout the
run. OpenVINS uses image disparity to recognize stationary views in this
configuration; it does not read ground truth or vehicle armed state. This can
misclassify sufficiently slow/distant motion and requires further testing.
A new live shadow flight is the next validation step; the FC estimator still
does not supply flight-control navigation. Results and exact inputs/configs
are retained under `landing-ablations/` in the original run.


#### Live stationary-update validation and FC navigation selection

Run `gazebo-coupled-20261206T213840Z` completed with all eleven exit codes zero.
The FC-IMU shadow passed the same landing regression: maximum 0.13516 m over
simulation seconds 105–130 with pre-switch-only rigid alignment. Its standard
whole-run trajectory RMSE was 0.05168 m and early-window held-out RMSE was
0.10827 m. This validates the candidate on a second simulated flight; it does
not establish behavior during slow motion, weak texture or hardware vibration.

The harness now accepts `--vio-source fc` together with `--fc-imu-shadow` and
`--external-nav`. That option uses FC VIO for GPS-overlap alignment, sender
quality checks and odometry, and selects the matching FC IMU timestamp for the
age monitor. `navigation-source.json` records the choice. Source identity is
embedded in the frozen alignment; mismatches raise an error rather than falling
back to another estimator. The direct estimator remains available for comparison.
Twenty top-level tests pass with `MAVLINK20=1`, including source/frame safeguards.
The first FC-sourced controlled flight completed; see the evidence below.


### FC-IMU VIO controlled GPS-loss flight

Run `gazebo-coupled-20261206T214408Z` completed the requested vertical slice:
rigid camera images + FC HIGHRES_IMU → ROS-free OpenVINS → MAVLink ODOMETRY
→ ArduPilot EKF3 → GPS-disabled maneuver, GPS return, landing and disarm.

```sh
"$sitl_python" run_gazebo_smoke.py --record-seconds 300 --flight --live-vio --external-nav --fc-imu-shadow --vio-source fc
```

All eleven harness processes exited zero. The source audit reconstructed every
one of 1,893 transmitted estimates from `fc-live-vio.csv` with no mismatches;
the frozen alignment input was an exact prefix of that same estimator stream.
BIN logged `AHRS: EKF3 active`, AHRS_EKF_TYPE=3, source set 2 with horizontal
position/velocity configured as ExternalNav, and 1,833 accepted VISP/VISV
measurements. Both EKF cores logged 286 source-set-2 status records, zero faults,
zero position/velocity timeouts, and maximum velocity test ratio 0.13. The 91
GPS records during the evaluated GPS-loss interval all reported status 1 (no fix).

Against independent truth, with unit-scale rigid alignment fitted before the
source switch, FC position RMSE was **0.09823 m**, maximum **0.18371 m**, over
**18.2 seconds** without GPS. Barometer height and compass yaw remained enabled.
This is a short favorable-scene simulation, not a hardware or over-water claim.
The FC timestamp is still send time with an assumed zero sensor correction;
GPS-overlap alignment estimated a separate effective state-clock offset.

Evidence: `exit-codes.json`, `navigation-source-audit.json`, `alignment.json`,
`flight-evaluation.json/png`, `flight-stack-evidence.json`, `ekf-summary.json`,
`logs/00000001.BIN`, and the exact per-run source snapshot. After recording ended,
the stack reported VisOdom unhealthy; this is expected after the sender stops
and occurred after disarm. No claim of indefinite estimator availability follows.


### Visual degradation: recovery is not yet trustworthy

`simulation/replay_visual_degradation.py RUN` and
`simulation/analyze_visual_degradation.py RUN` preserve the FC-IMU recording
and replace images only during simulation seconds 80–85. Four replays of
`gazebo-coupled-20261206T214408Z` exited successfully. Evaluation freezes a
unit-scale rigid transform fitted over 46.7–63.3 s; no truth enters OpenVINS.

| Image case | Error RMSE during fault | Error RMSE in following 10 s | Gate accepts during fault |
| --- | ---: | ---: | ---: |
| Unmodified control | 0.0523 m | 0.0472 m | 100% |
| Intensity reduced to 4% | 0.0564 m | 0.0622 m | 100% |
| Uniform gray / no features | 0.0744 m | 2.4025 m | 0% |
| Moving textured foreground panel | 0.0542 m | 1.8620 m | 0% |

Neither feature-loss case regained a continuous 0.5 s interval of accepted
states below 0.25 m error by the evaluation end at 100 s. Worse, the existing
stateless quality gate later accepted 39 inaccurate states in the featureless
case and 36 in the moving-foreground case. Returning feature count does not
prove that the old pose/frame remains valid. A stateful loss/recovery policy
and validated re-alignment/reset behavior are required before relying on this
pipeline in degraded scenes. No claim of closed-loop recovery follows from
these offline tests.

The dim case preserves scene structure and has no physical sensor noise,
exposure or motion-blur model. The gray image and moving panel are image-space
proxies, not a physically simulated water surface. See the run's
`visual-degradation/summary.json`, `comparison.png`, exact image manifests,
per-case configurations and trajectory logs. The plotted comparison was reviewed.


### Sustained tracking-loss latch (initial replay checkpoint)

`tracking_health.py` now wraps the sender's existing numeric quality checks.
After a previously healthy estimator goes one second of sensor time without an
acceptable measurement, it enters a latched `lost` state. Returning features
cannot restore transmission in the same session. Short rejected intervals can
recover before that threshold; a timestamp reversal also latches loss. The
clock is advanced by measurement time, so rereading an old row cannot refresh
health. The one-second threshold is a simulation policy, not a flight guarantee.
Transport-only suppression occurs after this check and does not itself count
as estimator failure. State transitions are recorded in `tracking-health.json`
and the sender event log.

Re-evaluating the four preserved visual-degradation traces latched both
feature-loss cases at 80.95 s and eliminated all 39 and 36 inaccurate accepted
states respectively. The control and dim cases retained all 1,067 evaluated
accepted states and did not latch. Four focused tests exercise returning
features, brief loss, repeated stale rows and clock reversal. These results
verify output inhibition only: the estimator is not repaired or relocalized.
Automatic in-flight re-alignment, safe fallback under sustained loss, and a
sensor/wall-clock watchdog for frozen input clocks remain unfinished. A fresh
FC-sourced baseline flight with this sender has been started to check normal
operation before adding a live degraded-input scenario.


The sender now also observes IMU timestamp progress using the host monotonic
clock. Once tracking has started, two wall-clock seconds without an advancing
sensor timestamp latch loss even if the simulation clock freezes or input
rows disappear. Resuming input does not clear it. This intentionally treats a
long simulator pause as a lost session. Focused tests cover both frozen and
advancing input. This watchdog change is separate from the earlier live
tracking-latch baseline and still needs live fault validation.

The harness also supports `--camera-dropout-seconds 5` with FC ExternalNav.
After GPS loss it suppresses five seconds of camera rows only for the FC-IMU
estimator; original recordings and IMU delivery continue. On observed latched
loss, the scenario requests LAND and verifies disarm without restoring GPS.
This is a bounded fallback experiment, not automatic VIO relocalization. Exact
dropped timestamps are recorded in `fc-input/camera-outage-observed.json`.
The input-adapter test verifies half-open fault boundaries and preserved input.


Tracking-latch baseline `gazebo-coupled-20261207T070508Z` completed with all
eleven exit codes zero and no latched tracking loss. GPS-disabled duration was
18.001 s, FC-position RMSE 0.10118 m and maximum 0.18543 m. All 1,040 sent
estimates matched the FC-IMU trajectory under the frozen alignment. This run
used the tracking latch before the wall-clock watchdog was added. The subsequent
five-second camera-dropout/LAND experiment includes the watchdog and is pending.


### Live camera-loss fallback result

Run `gazebo-coupled-20261207T071028Z` exercised the FC-IMU pipeline with
`--camera-dropout-seconds 5`. All eleven harness processes exited zero.
`simulation/audit_camera_fallback.py RUN` verified exactly 100 missing camera
frames in the requested sensor-time interval [69.723036, 74.723036) s, original
recordings preserved, and camera delivery resumed afterward. The health latch
remained lost. No estimate was sent after the latch, and the receiver logged no
visual position packets after the loss-observation grace interval.

The scenario requested LAND after detecting loss, without restoring GPS.
Recorded GPS fix remained 1 (no fix); LAND was observed, followed by disarm
7.3 seconds after loss detection. Independent truth showed **0.8421 m maximum
horizontal displacement** from fault onset to disarm and final IMU world height
0.195 m, consistent with the simulator's grounded sensor position. This is a
completed bounded fallback, not precision landing, a safe clearance guarantee,
or VIO recovery. The command policy belongs to the test scenario; the sender
itself only inhibits odometry and reports health. Deployment needs an explicit
supervisor and validated operational limits. See `camera-fallback-audit.json`,
`fc-input/camera-outage-observed.json`, `tracking-health.json`, the flight event
log and BIN. A deliberately frozen-input live test is still needed to validate
the wall-clock watchdog beyond its unit tests.


### Calibration sensitivity on the FC-IMU recording

`simulation/replay_calibration_errors.py RUN` replays identical camera/IMU
measurements with fixed calibration optimization disabled. The three cases
completed on `gazebo-coupled-20261206T214408Z`:

| Assumed calibration | Held-out position RMSE | Held-out maximum |
| --- | ---: | ---: |
| Original configuration | 0.07696 m | 0.10392 m |
| Both focal lengths increased 5% | 0.34964 m | 0.40575 m |
| Camera axes rotated 5° about IMU Z | 0.72811 m | 0.76798 m |

These metrics use fixed-unit-scale alignment fitted over the first 30 seconds
starting at visual readiness; the later trajectory is held out. Principal point
and lever arm were unchanged. The injected errors apply from initialization,
not as a mid-flight sensor change. Fresh-state coverage was identical in all
three cases, demonstrating why timestamp freshness alone cannot establish
accuracy. These are offline sensitivity measurements, not live flight under
bad calibration or an assessment of a particular physical camera. Exact
configurations, manifests, trajectories and plots are in `calibration-errors/`.


### Actual-sender frozen-input watchdog verification

`simulation/check_sender_watchdog.py` runs the production sender with a
synthetic loopback MAVLink peer and synthetic valid VIO input. Run
`sender-watchdog-20261207T071817Z` received one encoded ODOMETRY packet, removed
the IMU input, observed latched loss after 1.938 s, restored fresh valid input,
and received no additional odometry. The sender exited zero after its bounded
seven-second run. `summary.json`, `received-odometry.json`, source hashes and
sender events retain the evidence. This validates the transport boundary and
wall-clock detection, not aircraft behavior under a frozen sensor.
