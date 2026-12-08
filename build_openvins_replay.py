"""Compatibility command; the build definition lives in the repository root."""

import argparse
from pathlib import Path

from integration.build import build


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project", default=str(Path(__file__).parent / "config/project.yaml"))
    args = parser.parse_args()
    build(args.project)


if __name__ == "__main__":
    main()
