"""Both languages consume these cases. No duplicated expected-validity tables."""

import json
import os
import subprocess
from pathlib import Path

import pytest

from integration.config import read_yaml, write_opencv
from integration.schema import Aiding, model

ROOT = Path(__file__).resolve().parents[1]
CASES = json.loads((ROOT / "tests/fixtures/aiding-cases.json").read_text())


@pytest.mark.parametrize("case", CASES, ids=lambda c: c["name"])
def test_python_aiding_contract(case):
    value = read_yaml(ROOT / "config/openvins/fc_aiding.yaml") | case["patch"]
    value.pop(case.get("remove"), None)
    if case["valid"]:
        model(Aiding, value)
    else:
        with pytest.raises(ValueError):
            model(Aiding, value)


@pytest.mark.parametrize("case", CASES, ids=lambda c: c["name"])
def test_native_aiding_contract(case, tmp_path):
    binary = os.environ.get("VIO_NATIVE_TEST")
    if not binary:
        pytest.skip("native contract checks run with check.py --native-build")
    value = read_yaml(ROOT / "config/openvins/fc_aiding.yaml") | case["patch"]
    value.pop(case.get("remove"), None)
    path = tmp_path / "aiding.yaml"
    write_opencv(path, value)
    result = subprocess.run(
        [binary, "--config", str(path)], capture_output=True, text=True, timeout=10
    )
    assert (result.returncode == 0) == case["valid"], result.stderr
