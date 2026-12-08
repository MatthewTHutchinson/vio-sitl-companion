# First controller comparison — December 7, 2026

Two independently started Gazebo/ArduCopter 4.6.3 simulations completed the
same 30-second reference and landed/disarmed normally. GPS/EKF3 remained active;
this is controller validation, not a new GPS-denied result.

| Measurement | Native position targets | Custom attitude/thrust |
|---|---:|---:|
| Physical position tracking RMSE | 0.2667 m | 0.1118 m |
| Maximum physical position error | 0.4946 m | 0.2319 m |
| Estimated position tracking RMSE | 0.2756 m | 0.0841 m |
| Estimated velocity tracking RMSE | 0.1627 m/s | 0.0432 m/s |
| Observed command rate | 16.67 Hz | 16.67 Hz |
| Maximum command timestep | 61 ms | 61 ms |
| Custom-command saturation fraction | Not applicable | 0% |
| Measured hover-thrust calibration | 0.32704 | 0.32629 |

Physical errors use simulator truth, the known ENU-to-NED conversion, and a
translation/effective-clock fit on takeoff and settling only. No test-segment
rotation or scale fitting was used. Preflight fit residuals were 18.8 mm native
and 16.1 mm custom; effective time offsets were 0 and -10 ms respectively.
Those residuals and the effective-clock method limit fine-grained interpretation.

The native arm reproduces our previous position-only command interface. The
custom arm has analytic reference velocity/acceleration feedforward and tuned
PD feedback. This is not equal-feedforward tuning, a statistical comparison,
or evidence that our controller generally outperforms ArduPilot. Native
attitude/rate control and motor mixing remained active in both.

The custom arm disables automatic angle boost during the compared segment,
because its own total-thrust calculation already accounts for tilt; native
LAND restores angle boost. This custom-only addition was made after the native
run started. Exact source snapshots and hashes are retained in each run.

## Local evidence

Root: `/Volumes/Extreme-SSD-APFS/Development/vio-sitl/runs/`

- Native: `gazebo-coupled-20261207T170829Z`
- Calibrated custom: `gazebo-coupled-20261207T171344Z`
- Report: `controller-comparison-20261207T171344Z`
- Both harnesses recorded zero exit codes for probe, flight, recorder and
  post-flight camera/IMU/pose checks.
- 46 tests passed across the companion, simulation, controller and viewer suites.

Earlier attempts remain preserved:

- `gazebo-coupled-20261207T170011Z`: normal arming rejected before takeoff;
  readiness gating was corrected. Excluded from performance scores.
- `gazebo-coupled-20261207T170312Z`: completed the route and landing using the
  nominal 0.39 hover value. About 0.48 m physical tracking RMSE, dominated by a
  roughly 45 cm altitude offset. This motivated measured hover calibration.

Raw images, logs and build files remain on SSD, outside Git. No hardware flight,
100 m route, or GPS-denied test with VIO of the custom controller is claimed.
