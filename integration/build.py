"""Build repository-owned targets against an untouched, pinned OpenVINS tree."""

import subprocess
from pathlib import Path

from integration.config import expand, read_project


def build(project_file, reference=False):
    config, project = read_project(project_file)
    ov = expand(
        project["openvins"], {"workspace": project["workspace"], "project_dir": str(config.parent)}
    )
    repo = Path(__file__).resolve().parents[1]

    def absolute(value):
        path = Path(value).expanduser()
        return str((config.parent / path if not path.is_absolute() else path).resolve())

    source, destination = absolute(ov["source"]), absolute(ov["build"])
    command = [
        ov["cmake"],
        "-S",
        str(repo),
        "-B",
        destination,
        "-DCMAKE_BUILD_TYPE=Release",
        "-DBUILD_TESTING=ON",
        "-DOPENVINS_SOURCE=" + source,
        "-DCMAKE_PREFIX_PATH=" + ";".join(absolute(p) for p in ov["prefix_paths"]),
    ]
    if reference:
        from build_openvins_reference import generate

        Path(destination).mkdir(parents=True, exist_ok=True)
        generated = str(Path(destination) / "run_reference_logged.cpp")
        generate(source, generated)
        command.append("-DREFERENCE_LOGGED_SOURCE=" + generated)
    else:
        command.append("-DREFERENCE_LOGGED_SOURCE=")
    subprocess.run(command, check=True)
    subprocess.run(
        [ov["cmake"], "--build", destination, "--parallel", str(ov["build_jobs"])], check=True
    )
