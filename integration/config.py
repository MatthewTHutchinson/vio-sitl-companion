"""Resolve configuration once, before starting any process or sending MAVLink.

The user's vehicle file is read-only. Defaults fill absent names; the base file
then wins; explicitly selected overlay files win last. Every change is recorded.
OpenVINS keeps its native YAML schema, separate from ArduPilot parameters.
"""

import copy
import csv
import hashlib
import json
import math
import re
from dataclasses import asdict
from pathlib import Path

import yaml

from integration.schema import Aiding, bridge_mapping, model, project_model


class UniqueLoader(yaml.SafeLoader):
    pass


def unique_mapping(loader, node, deep=False):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if key in result:
            raise ValueError(f"duplicate YAML key: {key}")
        result[key] = loader.construct_object(value_node, deep=deep)
    return result


UniqueLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, unique_mapping)


def read_yaml(path):
    text = Path(path).read_text()
    # OpenCV uses a nonstandard YAML version directive; the mapping is ordinary YAML.
    if text.startswith("%YAML:1.0"):
        text = text.split("\n", 1)[1]
    value = yaml.load(text, Loader=UniqueLoader)
    if not isinstance(value, dict):
        raise ValueError(f"expected YAML mapping: {path}")
    return value


class OpenCVDumper(yaml.SafeDumper):
    # OpenCV's YAML subset needs indented sequences; use flow rows for matrices.
    def increase_indent(self, flow=False, indentless=False):
        return super().increase_indent(flow, False)

    def ignore_aliases(self, data):
        return True


def opencv_sequence(dumper, value):
    flat = all(not isinstance(x, (dict, list)) for x in value)
    return dumper.represent_sequence("tag:yaml.org,2002:seq", value, flow_style=flat)


OpenCVDumper.add_representer(list, opencv_sequence)


def write_opencv(path, value):
    Path(path).write_text(
        "%YAML:1.0\n"
        + yaml.dump(value, Dumper=OpenCVDumper, sort_keys=False, default_flow_style=False)
    )


def expand(value, variables):
    if isinstance(value, str):

        def substitute(match):
            name = match.group(1)
            if name not in variables:
                raise ValueError(f"unknown path variable: {name}")
            return str(variables[name])

        return re.sub(r"\$\{([a-z_]+)\}", substitute, value)
    if isinstance(value, list):
        return [expand(x, variables) for x in value]
    if isinstance(value, dict):
        return {k: expand(v, variables) for k, v in value.items()}
    return value


def parameter_file(path):
    """Accept NAME VALUE, NAME,VALUE, or QGroundControl SYS COMP NAME VALUE TYPE."""
    values = {}
    for number, line in enumerate(Path(path).read_text().splitlines(), 1):
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        parts = re.split(r"[\s,]+", line)
        if len(parts) == 2:
            name, raw = parts
        elif len(parts) == 5:
            _, _, name, raw, _ = parts
        else:
            raise ValueError(f"invalid parameter row: {path}:{number}")
        if not re.fullmatch(r"[A-Z][A-Z0-9_]{0,15}", name):
            raise ValueError(f"invalid parameter name: {path}:{number}: {name}")
        value = float(raw)
        if not math.isfinite(value):
            raise ValueError(f"nonfinite parameter: {name}")
        if name in values and values[name] != value:
            raise ValueError(f"conflicting duplicate {name} within {path}")
        values[name] = value
    return values


def read_project(path):
    path = Path(path).expanduser().resolve()
    project = read_yaml(path)
    project = asdict(project_model(project))
    return path, project


def resolve(project_path, run, vehicle_override=None):
    source, original = read_project(project_path)
    run = Path(run).expanduser().resolve()
    workspace = Path(original["workspace"]).expanduser().resolve()
    variables = dict(
        workspace=str(workspace),
        project_dir=str(source.parent),
        run=str(run),
        session=run.name,
        session_limit_s=original["runtime"]["session_limit_s"],
    )
    try:
        variables["container_run"] = "/workspace/" + str(run.relative_to(workspace))
    except ValueError:
        variables["container_run"] = str(run)
    project = expand(copy.deepcopy(original), variables)
    fingerprints = {str(source): hashlib.sha256(source.read_bytes()).hexdigest()}

    def file(value, base=source.parent):
        p = Path(value).expanduser()
        p = (base / p if not p.is_absolute() else p).resolve()
        if not p.is_file():
            raise ValueError(f"configuration file does not exist: {p}")
        fingerprints[str(p)] = hashlib.sha256(p.read_bytes()).hexdigest()
        return p

    ap = project["ardupilot"]
    if ap["firmware"] != "Copter-4.6.3":
        raise ValueError("current bridge contract is pinned to Copter-4.6.3")
    base = file(
        vehicle_override if vehicle_override else ap["vehicle_file"],
        Path.cwd() if vehicle_override else source.parent,
    )
    defaults = [file(p) for p in ap["defaults_files"]]
    overlays = [file(p) for p in ap["overrides_files"]]
    values, origins, changes = {}, {}, []
    # Later default files fill only absent names. The base vehicle always wins.
    for layer, paths in [("default", defaults), ("vehicle", [base]), ("override", overlays)]:
        for p in paths:
            for name, value in parameter_file(p).items():
                if layer == "default" and name in values:
                    continue
                old = values.get(name)
                changes.append(
                    dict(
                        parameter=name,
                        previous=old,
                        value=value,
                        previous_source=origins.get(name),
                        source=str(p),
                        layer=layer,
                        action="added"
                        if old is None
                        else "unchanged"
                        if old == value
                        else "overridden",
                    )
                )
                values[name], origins[name] = value, str(p)
    catalog = file(ap["available_parameters"])
    available = {
        line.strip()
        for line in catalog.read_text().splitlines()
        if line.strip() and not line.startswith("#")
    }
    unknown = sorted(set(values) - available)
    if ap["unknown_parameter_policy"] not in ("report", "error"):
        raise ValueError("unknown_parameter_policy must be report or error")
    if unknown and ap["unknown_parameter_policy"] == "error":
        raise ValueError("parameters absent from selected catalog: " + ", ".join(unknown))

    bridge_path = file(project["bridge"])
    bridge = bridge_mapping(read_yaml(bridge_path))
    sensors = bridge["sensors"]
    ov = project["openvins"]
    for key in ("binary", "source", "build"):
        path = Path(ov[key]).expanduser()
        ov[key] = str((source.parent / path if not path.is_absolute() else path).resolve())
    for key in ("csv", "images", "done"):
        path = Path(project["camera"][key]).expanduser()
        project["camera"][key] = str(
            (source.parent / path if not path.is_absolute() else path).resolve()
        )
    estimator_path = file(ov["estimator"])
    estimator = read_yaml(estimator_path)
    imu_path = file(estimator["relative_config_imu"], estimator_path.parent)
    camera_path = file(estimator["relative_config_imucam"], estimator_path.parent)
    imu, camera = read_yaml(imu_path), read_yaml(camera_path)
    aiding = asdict(model(Aiding, read_yaml(file(ov["aiding"])), "aiding"))
    if estimator["max_cameras"] != 1 or estimator["use_stereo"]:
        raise ValueError("current camera adapter supports one monocular camera")
    if any(aiding[k] for k in ("barometer_enabled", "magnetometer_enabled")):
        if (
            estimator["calib_cam_timeoffset"]
            or estimator.get("multi_threading_pubs", True)
            or estimator.get("multi_threading_subs", False)
        ):
            raise ValueError(
                "FC aiding requires fixed time offset and synchronous OpenVINS updates"
            )
    # This metadata has one owner: requesting 100 Hz and describing 1000 Hz is wrong.
    imu["imu0"]["update_rate"] = sensors["imu_rate_hz"]
    estimator["relative_config_imu"] = "kalibr_imu_chain.yaml"
    estimator["relative_config_imucam"] = "kalibr_imucam_chain.yaml"
    required = {name: values[name] for p in overlays for name in parameter_file(p)}
    result = dict(
        project=project,
        bridge=bridge,
        aiding=aiding,
        required_parameters=required,
        parameter_origins=origins,
        parameter_file=str(base),
        sha256=fingerprints,
        parameters_absent_from_catalog=unknown,
    )
    resolved = run / "resolved"
    resolved.mkdir(parents=True, exist_ok=False)
    for name, data in [
        ("estimator_config.yaml", estimator),
        ("kalibr_imu_chain.yaml", imu),
        ("kalibr_imucam_chain.yaml", camera),
        ("fc_aiding.yaml", aiding),
        ("runtime.yaml", project["runtime"]),
    ]:
        write_opencv(resolved / name, data)
    (resolved / "ardupilot.parm").write_text(
        "# Resolved; edit source files, not this generated copy.\n"
        + "".join(f"{k} {v:.12g}\n" for k, v in sorted(values.items()))
    )
    with (resolved / "parameter-changes.csv").open("w") as f:
        w = csv.DictWriter(f, fieldnames=list(changes[0]) if changes else ["parameter"])
        w.writeheader()
        w.writerows(changes)
    (resolved / "configuration.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n"
    )
    return result
