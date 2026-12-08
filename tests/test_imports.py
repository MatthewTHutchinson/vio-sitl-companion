"""Importing a command module must not launch services, parse CLI or write data."""

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_all_command_modules_are_import_safe():
    script = r"""
import argparse, importlib, pathlib, socket, subprocess
root=pathlib.Path.cwd()
def forbidden(*args, **kwargs):
    raise AssertionError('side effect during import')
argparse.ArgumentParser.parse_args=forbidden
subprocess.Popen=forbidden
socket.socket.bind=forbidden
pathlib.Path.write_text=forbidden
pathlib.Path.write_bytes=forbidden
pathlib.Path.mkdir=forbidden
paths=list(root.glob('*.py'))
for folder in ['integration','simulation','control','aiding','viewer','guide']:
    paths.extend((root/folder).glob('*.py'))
for p in paths:
    if p.name.startswith(('test_', '__')):continue
    name='.'.join(p.relative_to(root).with_suffix('').parts)
    importlib.import_module(name)
"""
    result = subprocess.run(
        [sys.executable, "-c", script], cwd=ROOT, capture_output=True, text=True, timeout=45
    )
    assert result.returncode == 0, result.stderr


def test_local_guide_source_anchors_exist():
    from guide.build import ENTRIES, locate

    for _, file, anchor, *_ in ENTRIES:
        if not file.startswith("@"):
            excerpt = locate(file, anchor)
            assert excerpt["line"] > 0 and excerpt["code"].strip()
