# Position / velocity control through attitude and thrust

This experiment replaces ArduPilot's outer position/velocity loop with a small,
commented controller. ArduPilot retains attitude/rate stabilization, motor mixing,
takeoff and landing. It runs only through the local Gazebo harness.

Measured flight results and retained run IDs: [RESULTS.md](RESULTS.md).

## Read the code in this order

1. `outer_loop.py`: trajectory, feedback, acceleration-to-attitude conversion.
2. `test_outer_loop.py`: hover, signs, force reconstruction and limits.
3. `fly_comparison.py`: telemetry, simulation-time scheduling and MAVLink messages.
4. `analyze_comparison.py`: scoring, held-out truth and camera clock alignment.

## The equations, in flight-loop order

### 1. A common reference for both controllers

A 1.5 m square at 2 m nominal altitude has four six-second legs, followed by
six seconds holding the start point. Each leg starts and ends at rest.
For normalized leg time `u = t / T`, use

```
s(u)   = 10u³ - 15u⁴ + 6u⁵
p_d    = p_start + s(u) Δp
v_d    = (30u² - 60u³ + 30u⁴) Δp / T
a_d    = (60u - 180u² + 120u³) Δp / T²
```

Both velocity and acceleration vanish at a corner. For a 1.5 m / 6 s leg,
the reference peak speed is 0.46875 m/s. This is a timed smooth reference,
unlike the original square that advanced whenever estimated arrival was within
20 cm. A timed reference lets us compare tracking lag at the same instant.

### 2. Close the position and velocity loop

All vectors are NED: north, east, **down**. Distances are meters and time is seconds.

```
e_p = p_d - p_estimated
e_v = v_d - v_estimated
a_cmd = a_d + Kp e_p + Kd e_v + [0, 0, Ki Iz]
```

`Kp = [1.44, 1.44, 2.25]` has units 1/s², `Kd = [2.4, 2.4, 3]` has
units 1/s. `Iz = integral(e_p,z dt)` has units m·s, `Ki = 0.6` has units
1/s³. Integral magnitude is limited to 1 m·s and frozen under saturation.

Ignoring inner-loop lag and saturation, the horizontal error follows
`e'' + 2.4 e' + 1.44 e = 0`: natural frequency 1.2 rad/s and damping ratio 1.
These gains are an educational starting point, not a globally optimal tuning.
The integral handles modest vertical hover-model mismatch. There is no XY
integral in this first controller.

### 3. Convert acceleration to a thrust direction

Let `e3=[0,0,1]`, `g=9.8 m/s²`, and `b3` be the body's down axis in NED.
Rotors push opposite that axis:

```
a = g e3 - (T/m) b3
f = g e3 - a_cmd                 # desired specific thrust, m/s²
b3 = f / ||f||
```

An upward acceleration is negative NED z. For a positive north acceleration,
`b3` leans south so the upward rotor force gains a northward component.
Vertical commanded acceleration is limited to ±3 m/s², and horizontal
acceleration is limited so required tilt is at most 20 degrees.

Choose the yaw captured after takeoff:

```
c1 = [cos(yaw), sin(yaw), 0]
b2 = normalize(b3 × c1)
b1 = b2 × b3
R_body_to_NED = [b1 b2 b3]
```

Convert this rotation to a unit quaternion in MAVLink `[w,x,y,z]` order.
The 20-degree tilt bound keeps this construction away from its singularity.

### 4. Convert physical thrust to ArduPilot's interface

```
u_thrust = u_hover * ||f|| / g
```

`u_hover` is the median reported `ATTITUDE_TARGET.thrust` during the final
three seconds of the native-controlled eight-second settling period. We require
low vertical velocity, near-level attitude and height near the target. The
nominal `MOT_THST_HOVER` is also recorded; its initial value caused a roughly
45 cm climb in the preliminary run. Hover learning is disabled in both runs.
This calibration uses controller telemetry, never simulator truth. This is a local
normalized-thrust model, **not a Newton-to-PWM calibration**. ArduPilot's motor
model and compensation remain downstream. Output is bounded to 0.1–0.8.

`GUID_OPTIONS` is explicitly 8 for the custom flight. Thus the `thrust` field
means normalized collective thrust, not the default normalized climb request.
`SET_ATTITUDE_TARGET` mask 7 enables quaternion + thrust and ignores body rates.
ArduPilot then runs its attitude and rate loops and motor mixer. During custom
control `ATC_ANGLE_BOOST=0`: our total-thrust calculation already compensates
tilt, so automatic angle boost would double-count it. Angle boost is restored
before native LAND; native comparison retains its normal angle boost.

### 5. Timing and failure behavior

Commands wait at least 50 ms in FC boot/simulation time, driven by
50 Hz requested position telemetry. This quantizes updates to about 60 ms
(16.7 Hz) in the recorded runs; the report measures the actual rate and maximum
gap. The 20 Hz setting is a target, not a claim of exact scheduling.
Wall-clock simulation can run slower.
The reference advances with simulation time, never with laptop wall time.

A telemetry stall, large control timestep, unexpected mode, or excursion beyond
the small experiment envelope aborts the comparison and requests LAND. The
script observes disarming before normal shutdown. Normal arming checks remain
active; the runner never uses force-arm. This is a bounded simulation tool,
not a validated hardware flight controller.

## What the comparison means

- Separate fresh simulator runs, same scene, normal takeoff and eight-second settling.
- Same 30-second timed reference and GPS/EKF3 navigation. No GPS dropout or VIO
  is enabled in this first controller-isolation experiment.
- Native baseline: position-only `SET_POSITION_TARGET_LOCAL_NED`, mask 3576,
  matching our existing command interface. Our custom controller uses analytic
  velocity and acceleration feedforward as well. This compares complete command
  strategies; it does not isolate the effect of PID gains alone.
- Primary diagnostic: reference versus estimated position/velocity, which are
  the states actually available to the controllers.
- Independent physical tracking: reference versus Gazebo truth, using known
  ENU→NED axes. Clock offset and translation are fitted on takeoff/settling only,
  then frozen. No rotation or scale fit, and no test-trajectory fitting.
- The effective timing fit includes EKF lag. It is not hardware timestamp
  calibration. Raw run folders, controller telemetry and provenance remain on SSD.
- One successful run per arm demonstrates operation, not statistical robustness
  or general superiority. Follow with repeated seeds, disturbance tests,
  native feedforward comparison and then VIO/GPS-denied navigation.

## Run and view

From the repository root:

```sh
sitl_python=/Volumes/Extreme-SSD-APFS/Development/vio-sitl/env/sitl-py312/bin/python
MAVLINK20=1 "$sitl_python" run_gazebo_smoke.py --flight --record-seconds 300 --controller native
MAVLINK20=1 "$sitl_python" run_gazebo_smoke.py --flight --record-seconds 300 --controller custom
"$sitl_python" control/analyze_comparison.py NATIVE_RUN CUSTOM_RUN NEW_REPORT_FOLDER
"$sitl_python" control/serve.py NEW_REPORT_FOLDER
```

Open http://127.0.0.1:8791. The comparison shows actual camera recordings,
physical trajectories, tracking errors, thrust commands and a scene map.
The scene map displays configured visual landmarks, **not a VIO-built map**.
Controller tests do not run VIO, so their raw camera views do not show feature
tracks; use the separate VIO replay at http://127.0.0.1:8790 for those.

## Can we fly 100 meters or higher?

MAVLink positions are in meters; the protocol does not impose our 1.5 m square.
`x=100` is 100 m north of the EKF origin, and `z=-100` is 100 m above it.
However, this comparison script deliberately keeps its small flight envelope.

The current ground is only 100×100 m, centered at zero, and the visual patches
are concentrated within roughly 10 m of the origin, at heights up to 5 m.
A 100 m translation or climb would leave the designed visual test area; camera
far clipping is also 100 m. Remaining within the ground is not sufficient to
keep useful visual texture, parallax, or observability.

A meaningful larger VIO test needs a larger ground/scene, distributed textured
structures, varied landmark depths, suitable camera clipping and longer run
budgets. Expand to 10 m then 25 m then 100 m, checking drift, feature support,
latency, saturation and physical tracking at each scale. This change does not
claim a completed 100 m or high-altitude flight.
