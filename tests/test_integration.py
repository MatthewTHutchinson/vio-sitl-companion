"""Exercise configuration, live sensor transport, navigation and cleanup seams."""

import csv
import shutil
import subprocess
from dataclasses import asdict
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from integration.config import parameter_file, read_yaml, resolve, write_opencv
from integration.estimates import DEFAULT_POLICY
from integration.navigation import Navigation
from integration.processes import Processes, finish_cleanup
from integration.schema import project_model
from integration.sensors import CsvTail, FCStreams
from native_vio_adapter import convert_native

ROOT = Path(__file__).resolve().parents[1]


def profile(tmp_path):
    shutil.copytree(ROOT / "config", tmp_path / "config")
    return tmp_path / "config/project.yaml"


def bridge():
    return read_yaml(ROOT / "config/bridge.yaml")


def row(t=10.0):
    return dict(
        initialized="1",
        visual_ready="1",
        t_imu=str(t),
        msckf_features="20",
        slam_features="0",
        position_variance_bound=".01",
        orientation_variance_bound=".01",
        velocity_variance_bound=".01",
        x="0",
        y="0",
        z="0",
        vx="0",
        vy="0",
        vz="0",
        q_GtoI_w="1",
        q_GtoI_x="0",
        q_GtoI_y="0",
        q_GtoI_z="0",
    )


def navigation():
    nav = Navigation(bridge())
    nav.positions.extend([(9.95, [0, 0, 0]), (10.05, [0, 0, 0])])
    nav.attitudes.extend([(9.95, [1, 0, 0, 0]), (10.05, [1, 0, 0, 0])])
    nav.input_progress(10.05, 100.0)
    return nav


def test_parameter_layers_preserve_base_and_report_changes(tmp_path):
    config = profile(tmp_path)
    value = read_yaml(config)
    base = config.parent / "vehicle.parm"
    base.write_text("FRAME_TYPE 1\nTEST_GAIN 3\n")
    defaults = config.parent / "defaults.parm"
    defaults.write_text("TEST_GAIN 1\nOTHER_GAIN 2\n")
    overlay = config.parent / "override.parm"
    overlay.write_text("TEST_GAIN 4\n")
    value["ardupilot"].update(
        vehicle_file="vehicle.parm",
        defaults_files=["defaults.parm"],
        overrides_files=["override.parm"],
    )
    write_opencv(config, value)
    original = base.read_bytes()
    result = resolve(config, tmp_path / "run")
    merged = parameter_file(tmp_path / "run/resolved/ardupilot.parm")
    assert merged["TEST_GAIN"] == 4 and merged["OTHER_GAIN"] == 2 and merged["FRAME_TYPE"] == 1
    assert result["required_parameters"] == {"TEST_GAIN": 4}
    assert base.read_bytes() == original
    changes = list(csv.DictReader((tmp_path / "run/resolved/parameter-changes.csv").open()))
    assert [x["layer"] for x in changes if x["parameter"] == "TEST_GAIN"] == [
        "default",
        "vehicle",
        "override",
    ]
    with pytest.raises(FileExistsError):
        resolve(config, tmp_path / "run")


@pytest.mark.parametrize(
    "section,key,value",
    [
        ("runtime", "input_poll_ms", 0.5),
        ("runtime", "session_limit_s", True),
        ("openvins", "build_jobs", 0),
        ("camera", "typo", "x"),
        ("ardupilot", "unknown_parameter_policy", "ignore"),
    ],
)
def test_invalid_project_rejected_before_run_created(tmp_path, section, key, value):
    config = profile(tmp_path)
    data = read_yaml(config)
    data[section][key] = value
    write_opencv(config, data)
    with pytest.raises(ValueError):
        resolve(config, tmp_path / "run")
    assert not (tmp_path / "run").exists()


def test_duplicate_services_and_missing_probe_output_rejected():
    data = read_yaml(ROOT / "config/project.yaml")
    data["services"].append(data["services"][0])
    with pytest.raises(ValueError, match="unique"):
        project_model(data)


def test_duplicate_yaml_key_rejected(tmp_path):
    p = tmp_path / "bad.yaml"
    p.write_text("a: 1\na: 2\n")
    with pytest.raises(ValueError, match="duplicate"):
        read_yaml(p)


@pytest.mark.parametrize("text", ["A 1\nA 2\n", "A nan\n", "bad-name 1\n"])
def test_invalid_parameter_file(tmp_path, text):
    p = tmp_path / "bad.parm"
    p.write_text(text)
    with pytest.raises(ValueError):
        parameter_file(p)


def test_csv_waits_for_complete_line(tmp_path):
    path = tmp_path / "data.csv"
    path.write_text("#header\n1,2")
    tail = CsvTail(path)
    try:
        assert list(tail.rows()) == []
        with path.open("a") as f:
            f.write("\n")
        assert list(tail.rows()) == [["1", "2"]]
        assert list(tail.rows()) == []
    finally:
        tail.close()


def message(kind, **fields):
    obj = SimpleNamespace(**fields)
    obj.get_type = lambda: kind
    obj.to_dict = lambda: dict(mavpackettype=kind, **fields)
    return obj


def test_fc_units_offsets_camera_coverage_and_reversal(tmp_path):
    settings = bridge()
    settings["sensors"]["fc_to_input_offset_s"] = 0.25
    cam = tmp_path / "camera.csv"
    cam.write_text("#header\n1500000000,frame.png\n")
    images = tmp_path / "images"
    images.mkdir()
    streams = FCStreams(tmp_path / "run", settings, dict(csv=str(cam), images=str(images)))
    try:
        imu = message(
            "HIGHRES_IMU",
            id=0,
            time_usec=1000000,
            xgyro=1.0,
            ygyro=2.0,
            zgyro=3.0,
            xacc=4.0,
            yacc=5.0,
            zacc=6.0,
        )
        streams.accept(imu, 1)
        streams.forward_camera()
        assert streams.watermark == 1.25 and streams.pending_camera is not None
        streams.accept(message("RAW_IMU", id=0, time_usec=1000000, xmag=250, ymag=40, zmag=400), 2)
        streams.accept(message("SCALED_PRESSURE", time_boot_ms=1000, press_abs=1013.25), 3)
        imu.time_usec = 2000000
        streams.accept(imu, 4)
        streams.forward_camera()
        assert streams.pending_camera is None
        assert list(csv.reader((streams.root / "aux/compass.csv").open()))[1] == [
            "1250000000",
            "25.0",
            "4.0",
            "40.0",
        ]
        with pytest.raises(ValueError, match="reversed/repeated"):
            streams.accept(imu, 5)
    finally:
        streams.close()


def test_live_and_legacy_share_state_contract():
    nav = navigation()
    live = nav.convert(row())
    legacy = convert_native(row(), nav.alignment, 10.05)
    assert live == legacy
    assert asdict(DEFAULT_POLICY) == bridge()["navigation"]


def test_bad_first_quaternion_cannot_poison_alignment():
    nav = navigation()
    bad = row()
    bad["q_GtoI_w"] = "nan"
    with pytest.raises(ValueError):
        nav.convert(bad)
    assert nav.alignment is None
    assert nav.convert(row())["time_us"] == 10000000


@pytest.mark.parametrize("fault", ["freeze", "gap", "reverse"])
def test_live_loss_latches_even_after_data_returns(fault):
    nav = navigation()
    nav.convert(row())
    if fault == "freeze":
        nav.input_progress(10.05, 102.1)
    elif fault == "gap":
        nav.input_progress(11.1, 100.2)
    else:
        nav.input_progress(9.9, 100.2)
    nav.input_progress(11.2, 102.2)
    with pytest.raises(ValueError, match="new session"):
        nav.convert(row(11.2))


def test_cleanup_registered_before_readiness_failure(tmp_path, monkeypatch):
    processes = Processes(
        tmp_path, dict(process_start_timeout_s=0.01, process_poll_s=0.001, shutdown_timeout_s=0.01)
    )
    child = Mock()
    child.poll.return_value = None
    monkeypatch.setattr(processes, "start", lambda *_: child)
    monkeypatch.setattr(
        "integration.processes.subprocess.run",
        Mock(side_effect=subprocess.TimeoutExpired("probe", 0.01)),
    )
    service = dict(
        name="owned",
        command=["start"],
        ready_command=["probe"],
        ready_output="yes",
        cleanup=["remove-owned"],
    )
    with pytest.raises(subprocess.TimeoutExpired):
        processes.service(service)
    assert processes.cleanups == [["remove-owned"]]


def test_cleanup_preserves_primary_and_attempts_every_resource():
    seen = []

    def bad():
        seen.append("bad")
        raise OSError("cannot close")

    primary = ValueError("original failure")
    finish_cleanup([bad, lambda: seen.append("good")], primary)
    assert seen == ["bad", "good"] and "cannot close" in primary.__notes__[0]
    with pytest.raises(ExceptionGroup):
        finish_cleanup([bad, lambda: seen.append("again")])
    assert seen[-1] == "again"


def test_process_cleanup_continues_after_container_cleanup_failure(tmp_path, monkeypatch):
    processes = Processes(tmp_path, dict(process_start_timeout_s=0.01, shutdown_timeout_s=0.01))
    handle = Mock()
    processes.handles.append(handle)
    processes.cleanups.extend([["first"], ["second"]])
    execute = Mock(side_effect=[subprocess.TimeoutExpired("second", 0.01), Mock(returncode=0)])
    monkeypatch.setattr("integration.processes.subprocess.run", execute)
    with pytest.raises(ExceptionGroup):
        processes.close()
    assert execute.call_count == 2
    handle.close.assert_called_once()
    processes.close()
    assert execute.call_count == 2


def test_sensor_constructor_releases_partial_resources(tmp_path, monkeypatch):
    opened = []
    original = Path.open

    def recording_open(path, *args, **kwargs):
        if path.name == "fc-sensor-messages.jsonl":
            raise OSError("disk failure")
        f = original(path, *args, **kwargs)
        opened.append(f)
        return f

    monkeypatch.setattr(Path, "open", recording_open)
    with pytest.raises(OSError, match="disk failure"):
        FCStreams(
            tmp_path / "run",
            bridge(),
            dict(csv=str(tmp_path / "camera.csv"), images=str(tmp_path / "images")),
        )
    assert opened and all(f.closed for f in opened)


def test_service_probe_requires_expected_output():
    data = read_yaml(ROOT / "config/project.yaml")
    del data["services"][0]["ready_output"]
    with pytest.raises(ValueError, match="ready_output"):
        project_model(data)
