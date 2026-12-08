# Architecture and implementation field guide

`template.html` is a dependency-free interactive guide. `build.py` embeds
allowlisted source excerpts, source hashes and optional aiding-replay results
into one standalone HTML file. No external JavaScript or network fetch is needed.
The generated artifact stays on SSD rather than copying upstream code or run
data into this repository.

```sh
sitl_python=/Volumes/Extreme-SSD-APFS/Development/vio-sitl/env/sitl-py312/bin/python
"$sitl_python" guide/build.py /Volumes/Extreme-SSD-APFS/Development/vio-sitl/learning/system-guide/index.html \
  --aiding /Volumes/Extreme-SSD-APFS/Development/vio-sitl/runs/aiding-comparison-20261207-v3/comparison.json
"$sitl_python" -m http.server 8793 --bind 127.0.0.1 \
  --directory /Volumes/Extreme-SSD-APFS/Development/vio-sitl/learning/system-guide
```

Open http://127.0.0.1:8793 or open the generated HTML directly. Start with
**Current integration**, then **IMU paths**, **Timing**, and **Code tour**.
The previous diagrams and offline comparison remain labeled as historical.
Clicking a block shows its caller, inputs, outputs, exact source path,
line and excerpt. Caller relationships are curated, not a complete static call
graph; regenerate after code changes.

## Hardware facts and boundaries

- Current baseline: fixed camera **without an onboard IMU**, using FC IMU data.
- Gimbal camera: user reports an onboard IMU. It is not integrated or verified.
- Do not assume raw gimbal IMU access, synchronized exposure timestamps or known
  transforms until the actual hardware API is checked.
- A moving gimbal needs time-varying camera-to-body geometry. Its IMU does not
  remove the need for joint timing, rigid calibration and lever-arm correction.
- Ground-only markings and a 45-degree downward mount are proposed changes, not
  modifications already present in the recorded scene or its calibration.

The guide keeps flown configurations, offline experimental aiding and untested
combinations visibly separate. The timing sliders are hypothetical examples,
not measured system latency.
