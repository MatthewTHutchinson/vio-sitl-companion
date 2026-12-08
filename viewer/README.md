# ROS-free replay viewer

The viewer runs locally without ROS, a JavaScript build step or remote assets.
It displays original camera frames, actual OpenVINS track-history overlays,
triangulated feature IDs/depths, orbitable 3D paths and synchronized charts.

## Build and export

Use the SSD Python environment from the project root. Build the updated native
runner once, then export each desired case to a **new** folder on the SSD:

```sh
sitl_python=/Volumes/Extreme-SSD-APFS/Development/vio-sitl/env/sitl-py312/bin/python
run=/Volumes/Extreme-SSD-APFS/Development/vio-sitl/runs/gazebo-coupled-20261206T214408Z
"$sitl_python" build_openvins_replay.py
"$sitl_python" viewer/export_replay.py "$run" --case baseline
"$sitl_python" viewer/export_replay.py "$run" --case featureless
"$sitl_python" viewer/serve.py "$run" --port 8790
```

Open **http://127.0.0.1:8790**. The server binds only to loopback. Restart it
after exporting additional cases. Existing exports are never overwritten;
their images, manifests and data stay in `RUN/replay-viewer/`, outside Git.
Feature-loss, dim-light and moving-foreground cases require their previously
generated `visual-degradation/` recordings. Export reruns OpenVINS; it does not
send MAVLink commands or fly the simulator.

## Controls and interpretation

- Play/pause, frame-step buttons, speed and the scrubber share one camera clock.
  Space plays/pauses; left/right arrows step when a form control is not focused.
- Click a chart or event button to jump. Drag the 3D scene to orbit; scroll to
  zoom. The grid spacing and scale bar are one meter.
- Toggle feature trails to compare with the raw image. Hover near a current
  triangulated feature to see its actual ID, camera depth and world coordinates.
  Only a subset of 2D tracks is triangulated; stale point sets are not displayed.
- The estimate and truth paths track the **IMU origin**, not the camera center.
  A rigid transform is fitted only on pre-ExternalNav motion; scale remains one.
  Feature positions and velocities use the same rotation/frame transformation.
- GPS and EKF source selection come from the original BIN log. The displayed
  quality/latch state is an offline diagnostic replay, not a claim that the
  original flight ran the latest policy. Degraded replays are counterfactual
  image-processing experiments, not newly controlled flights.
- Position error is replayed OpenVINS versus simulator truth. The published
  baseline 9.8 cm RMSE instead measures the **FC estimate** during GPS loss.
  Covariance bounds express modeled uncertainty; they do not guarantee accuracy.

The baseline command flies a 1.5 m square at about 2 m altitude with nearby
static features and idealized simulated camera imagery. Centimeter-scale error
there does not imply centimeter accuracy over long distances or on hardware.

`--viz-dir` is optional in `run_euroc_mono`. Visualization extraction is outside
the recorded camera-update processing timer. Rendering/export timing should not
be used as a live runtime benchmark. On the baseline recording, exported replay
positions and velocities were identical to the previous nonvisual replay.
