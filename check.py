"""One quality gate for every Python suite, with optional native checks."""

import argparse
import os
import subprocess
import sys
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--native-build",
        type=Path,
        help="configured/built CMake directory; run CTest and cross-language fixtures",
    )
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    environment = dict(os.environ)
    if args.native_build:
        build = args.native_build.resolve()
        executable = build / "test_fc_aiding"
        if not executable.is_file():
            parser.error("native test binary missing; run integrate.py build first")
        environment["VIO_NATIVE_TEST"] = str(executable)
    commands = [
        [sys.executable, "-m", "ruff", "check", "."],
        [sys.executable, "-m", "ruff", "format", "--check", "."],
        [sys.executable, "-m", "mypy"],
        [sys.executable, "-m", "pytest", "-q"],
    ]
    if args.native_build:
        commands.append(
            [
                str(Path(sys.executable).parent / "ctest"),
                "--test-dir",
                str(build),
                "--output-on-failure",
            ]
        )
    for command in commands:
        subprocess.run(command, cwd=root, env=environment, check=True)


if __name__ == "__main__":
    main()
