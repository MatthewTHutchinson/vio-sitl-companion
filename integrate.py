#!/usr/bin/env python3
"""One entry point: resolve configuration, build OpenVINS, or start integration.

prepare writes a reviewable parameter merge without connecting to any FC.
run starts the configured services, sensor transport, and one OpenVINS estimator.
It does not arm, select a flight mode, switch EKF source sets, or disable GPS.
"""

import argparse
import uuid
from datetime import datetime, timezone
from pathlib import Path

from integration.config import expand, read_project, resolve


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["prepare", "build", "run"])
    parser.add_argument("--project", default=str(Path(__file__).parent / "config/project.yaml"))
    parser.add_argument(
        "--vehicle-params", help="use this base parameter file without modifying it"
    )
    parser.add_argument(
        "--output", help="new session/output directory; never overwrites an existing directory"
    )
    args = parser.parse_args()
    if args.action == "build":
        from integration.build import build

        build(args.project)
        return
    _, project = read_project(args.project)
    root = Path(expand(project["run_directory"], {"workspace": project["workspace"]}))
    name = (
        "vio-" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "-" + uuid.uuid4().hex[:8]
    )
    run = Path(args.output).expanduser().resolve() if args.output else root / name
    if run.exists():
        parser.error(f"output already exists: {run}")
    resolved = resolve(args.project, run, args.vehicle_params)
    print(f"Resolved configuration: {run / 'resolved'}", flush=True)
    unknown = resolved["parameters_absent_from_catalog"]
    if unknown:
        print("Parameters absent from selected catalog: " + ", ".join(unknown), flush=True)
    if args.action == "run":
        from integration.runtime import run_session

        run_session(run, resolved)


if __name__ == "__main__":
    main()
