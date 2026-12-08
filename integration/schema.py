"""Typed configuration contracts, validated before any services are started.

The YAML reader owns syntax; these models own names, types and physical bounds.
Legacy consumers receive asdict(model), so their on-disk formats stay stable.
"""

import math
import re
from dataclasses import asdict, dataclass, field, fields, is_dataclass
from typing import Any, Literal, TypeVar, get_args, get_origin, get_type_hints

T = TypeVar("T")


def positive(default: Any = None) -> Any:
    return (
        field(metadata={"positive": True})
        if default is None
        else field(default=default, metadata={"positive": True})
    )


def bounded(low: float, high: float = math.inf) -> Any:
    return field(metadata={"low": low, "high": high})


def model(cls: type[T], value: Any, path: str = "config") -> T:
    """Reject typos and bool-as-int coercion, recursively, with a useful path."""
    if not isinstance(value, dict):
        raise ValueError(f"{path} must be a mapping")
    expected = {f.name for f in fields(cls)}  # type: ignore[arg-type]
    if set(value) != expected:
        raise ValueError(
            f"{path}: missing {sorted(expected - set(value))}; unknown {sorted(set(value) - expected)}"
        )
    types = get_type_hints(cls)
    result = {}
    for f in fields(cls):  # type: ignore[arg-type]
        item = validate_type(types[f.name], value[f.name], f"{path}.{f.name}")
        if f.metadata.get("positive") and item <= 0:
            raise ValueError(f"{path}.{f.name} must be positive")
        if "low" in f.metadata and not f.metadata["low"] <= item <= f.metadata["high"]:
            raise ValueError(f"{path}.{f.name} outside allowed bounds")
        result[f.name] = item
    instance = cls(**result)
    return instance


def validate_type(kind: Any, value: Any, path: str) -> Any:
    if isinstance(kind, type) and is_dataclass(kind):
        return model(kind, value, path)
    origin, args = get_origin(kind), get_args(kind)
    if origin is Literal:
        if not any(type(value) is type(v) and value == v for v in args):
            raise ValueError(f"{path} must be one of {args}")
    elif origin is list:
        if not isinstance(value, list):
            raise ValueError(f"{path} must be a list")
        return [validate_type(args[0], v, f"{path}[{i}]") for i, v in enumerate(value)]
    elif kind is float:
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f"{path} must be finite numeric")
        return float(value)
    elif type(value) is not kind:
        raise ValueError(f"{path} must be {kind.__name__}")
    return value


@dataclass(frozen=True, kw_only=True)
class Connection:
    endpoint: str
    baud: int = positive()
    source_system: int = bounded(1, 255)
    source_component: int = bounded(1, 255)
    target_system: int = bounded(1, 255)
    target_component: int = bounded(1, 255)
    heartbeat_timeout_s: float = positive()
    heartbeat_rate_hz: float = positive()
    poll_interval_s: float = positive()
    max_messages_per_cycle: int = positive()


@dataclass(frozen=True, kw_only=True)
class Sensors:
    imu_message: Literal["HIGHRES_IMU"]
    imu_id: int = bounded(0, 255)
    imu_rate_hz: float = positive()
    barometer_message: Literal["SCALED_PRESSURE"]
    barometer_rate_hz: float = positive()
    compass_message: Literal["RAW_IMU"]
    compass_rate_hz: float = positive()
    compass_imu_id: int = bounded(0, 255)
    pressure_min_hpa: float = positive()
    pressure_max_hpa: float = positive()
    fc_to_input_offset_s: float
    camera_to_input_offset_s: float
    barometer_time_offset_s: float
    compass_time_offset_s: float

    def __post_init__(self) -> None:
        if self.pressure_min_hpa >= self.pressure_max_hpa:
            raise ValueError("pressure limits are reversed")


@dataclass(frozen=True, kw_only=True)
class NavigationPolicy:
    output_enabled: bool
    output_rate_hz: float = positive()
    telemetry_rate_hz: float = positive()
    max_state_age_s: float = positive()
    minimum_visual_features: int = bounded(0)
    max_position_variance_m2: float = positive()
    max_velocity_variance_m2_s2: float = positive()
    max_orientation_variance_rad2: float = positive()
    quality_base: int = bounded(0, 100)
    quality_per_feature: float = bounded(0)
    tracking_loss_s: float = positive()
    input_timeout_s: float = positive()
    reset_counter: int = bounded(0, 255)


@dataclass(frozen=True, kw_only=True)
class Alignment:
    mode: Literal["initial_fc_pose"]
    history_s: float = positive()
    max_bracket_s: float = positive()
    q_body_imu_wxyz: list[float]
    p_body_imu_m: list[float]

    def __post_init__(self) -> None:
        q = self.q_body_imu_wxyz
        if len(q) != 4 or abs(sum(x * x for x in q) - 1) > 1e-5:
            raise ValueError("q_body_imu_wxyz must be a unit quaternion")
        if self.p_body_imu_m != [0, 0, 0]:
            raise ValueError("bridge currently requires coincident IMU/body origins")
        if self.history_s < self.max_bracket_s:
            raise ValueError("alignment history must cover its interpolation bracket")


@dataclass(frozen=True, kw_only=True)
class Parameters:
    verify_firmware_on_connect: bool
    verify_required_on_connect: bool
    timeout_s: float = positive()
    retry_interval_s: float = positive()
    tolerance: float = bounded(0)


@dataclass(frozen=True, kw_only=True)
class Bridge:
    connection: Connection
    sensors: Sensors
    navigation: NavigationPolicy
    alignment: Alignment
    parameters: Parameters


@dataclass(frozen=True, kw_only=True)
class Aiding:
    barometer_enabled: bool
    magnetometer_enabled: bool
    barometer_sigma_m: float = positive()
    barometer_gate_nis: float = positive()
    barometer_bias_walk_m_sqrt_s: float = bounded(0)
    pressure_reference_hpa: float = positive()
    magnetometer_sigma_ut: float = positive()
    magnetometer_gate_nis: float = positive()
    magnetometer_min_ut: float = bounded(0)
    magnetometer_max_ut: float = positive()
    magnetometer_max_fraction_change: float = bounded(0)
    max_pose_interpolation_s: float = positive()
    max_measurement_age_s: float = positive()

    def __post_init__(self) -> None:
        if self.magnetometer_min_ut >= self.magnetometer_max_ut:
            raise ValueError("magnetometer bounds are reversed")


@dataclass(frozen=True, kw_only=True)
class ArduPilot:
    firmware: Literal["Copter-4.6.3"]
    vehicle_file: str
    defaults_files: list[str]
    overrides_files: list[str]
    available_parameters: str
    unknown_parameter_policy: Literal["report", "error"]


@dataclass(frozen=True, kw_only=True)
class OpenVINS:
    binary: str
    source: str
    build: str
    cmake: str
    build_jobs: int = positive()
    prefix_paths: list[str]
    estimator: str
    aiding: str


@dataclass(frozen=True, kw_only=True)
class Camera:
    csv: str
    images: str
    done: str


@dataclass(frozen=True, kw_only=True)
class Runtime:
    input_wait_timeout_s: float = positive()
    input_poll_ms: int = positive()
    shutdown_timeout_s: float = positive()
    process_start_timeout_s: float = positive()
    process_poll_s: float = positive()
    session_limit_s: int = bounded(1, 3600)


@dataclass(frozen=True, kw_only=True)
class Service:
    name: str
    command: list[str]
    ready_command: list[str]
    ready_output: str
    cleanup: list[str]

    def __post_init__(self) -> None:
        if not re.fullmatch(r"[a-zA-Z0-9_-]+", self.name) or not self.command:
            raise ValueError("service requires a valid name and nonempty command")
        if any(not x for x in self.command + self.ready_command + self.cleanup):
            raise ValueError("service command arguments must not be empty")


@dataclass(frozen=True, kw_only=True)
class Project:
    schema_version: Literal[1]
    name: str
    workspace: str
    run_directory: str
    ardupilot: ArduPilot
    openvins: OpenVINS
    bridge: str
    camera: Camera
    runtime: Runtime
    services: list[Service]

    def __post_init__(self) -> None:
        if not re.fullmatch(r"[a-zA-Z0-9_-]+", self.name):
            raise ValueError("project name must contain letters, numbers, underscore or dash")
        names = [s.name for s in self.services]
        if len(names) != len(set(names)) or "openvins" in names:
            raise ValueError("service names must be unique; openvins is reserved")


def project_model(value: dict[str, Any]) -> Project:
    # Optional process probes are normalized here, with unknown keys still rejected.
    data = dict(value)
    for service in data.get("services", []) if isinstance(data.get("services"), list) else []:
        if (
            isinstance(service, dict)
            and service.get("ready_command")
            and "ready_output" not in service
        ):
            raise ValueError("service readiness probe requires ready_output")
    if isinstance(data.get("services"), list):
        data["services"] = [
            dict(ready_command=[], ready_output="", cleanup=[]) | s if isinstance(s, dict) else s
            for s in data["services"]
        ]
    return model(Project, data, "project")


def bridge_mapping(value: dict[str, Any]) -> dict[str, Any]:
    return asdict(model(Bridge, value, "bridge"))
