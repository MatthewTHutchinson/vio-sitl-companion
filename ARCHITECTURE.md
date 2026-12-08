# Module ownership

The current launcher and historical experiment supervisor share numerical/output
contracts, but own different orchestration. Importing modules performs no flight,
process launch, argument parsing or recording writes.

```mermaid
flowchart TD
  CLI[integrate.py] --> Config[integration.config + schema]
  CLI --> Run[integration.runtime]
  Run --> Processes[integration.processes: owned service lifecycle]
  Run --> Sensors[integration.sensors: FC units and input clocks]
  Sensors --> CSV[Timestamped camera / IMU / auxiliary files]
  CSV --> Native[run_euroc_mono.cpp: OpenVINS API orchestration]
  Native --> Models[MeasurementModels.h: pose interpolation and Jacobians]
  Native --> Updater[FcAiding.h: shared-state covariance updates]
  Updater --> OV[Pinned upstream OpenVINS]
  Native --> States[Native state CSV]
  States --> Nav[integration.navigation: one-time frame registration]
  Nav --> Policy[integration.estimates: validation and latched health]
  Nav --> Frames[openvins_adapter: frame and covariance conversion]
  Frames --> MAV[odometry + integration.mavlink: MAVLink 2 output]
  Old[vio_sender + tracking_health + native_vio_adapter] --> Policy
```

| Boundary | Owns | Does not own |
|---|---|---|
| `schema.py`, `config.py` | Typed settings, source precedence, resolved copies/provenance | Running services or changing FC parameters |
| `processes.py` | Readiness and cleanup of session-owned resources | Estimation, navigation or flight decisions |
| `sensors.py` | MAVLink sensor decoding, units, clock mapping, buffered camera forwarding | Filtering or covariance |
| `Options.h`, `SampleTail.h` | Native option validation and complete timestamped rows | Measurement physics |
| `MeasurementModels.h` | Historical pose interpolation, height and magnetic Jacobians | Files, processes or MAVLink |
| `FcAiding.h` | OpenVINS state augmentation and measurement corrections | A second navigation filter |
| `estimates.py` | Shared freshness, support, uncertainty, quality and loss policy | Transport or initial frame alignment |
| `navigation.py` | Time-bracketed initial FC registration | GPS-overlap flight maneuvers |
| `simulation/`, `control/`, `aiding/`, `viewer/` | Experiments, controls, offline comparisons and presentation | Current runtime implementation ownership |

The native runner owns the CSV state schema. `NativeState` validates it at the
Python boundary before registration or output. Auxiliary CSV units are explicit:
nanoseconds on the input clock, hPa for pressure and microtesla for magnetism.
OpenVINS stays in its own world/IMU convention; the output adapter owns conversion
to the documented ArduPilot convention. Python configuration and native aiding
options are checked against common fixtures under `tests/fixtures/`.

The native build reads pristine OpenVINS sources. Application CMake, compiler
features, wrapper code and tests belong to this repository. Upstream pins belong
in `dependencies.json`; Python version constraints belong in `requirements/`.
