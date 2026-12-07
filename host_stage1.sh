#!/bin/bash
# Run from a normal macOS Terminal, outside the Codex sandbox.
# Stage 1: build pinned ArduCopter SITL and prepare a dedicated MAVLink probe.
set -euo pipefail

ssd=/Volumes/Extreme-SSD-APFS/Development/vio-sitl
source_dir="$ssd/src/ardupilot"
environment="$ssd/env/sitl-py312"
project=/Users/matthewhutchinson/dev/vio-sitl-companion

check() {
  printf 'Mac architecture: %s\n' "$(uname -m)"
  printf 'ArduPilot revision: %s\n' "$(git -C "$source_dir" rev-parse --short HEAD)"
  if [[ -w "$ssd" ]]; then echo 'SSD: writable'; else echo 'SSD: NOT writable'; fi
  if curl --silent --show-error --head --max-time 8 https://github.com >/dev/null; then
    echo 'Network: github.com reachable'
  else
    echo 'Network: unavailable'
  fi
  /opt/homebrew/bin/python3.12 - <<'PY'
import socket
try:
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        print('Loopback UDP/TCP socket binding: available')
except OSError as e:
    print(f'Loopback socket binding: unavailable ({e})')
PY
}

if [[ "${1:-}" == '--check' ]]; then check; exit 0; fi
if [[ "${1:-}" != '--install' && "${1:-}" != '--resume' ]]; then
  echo "Usage: bash $0 --check|--install|--resume" >&2
  exit 2
fi

check
[[ -w "$ssd" ]] || { echo 'SSD is not writable; stopping' >&2; exit 1; }
curl --silent --show-error --head --fail --max-time 8 https://github.com >/dev/null || {
  echo 'Network is unavailable; stopping before installation' >&2; exit 1;
}
/opt/homebrew/bin/python3.12 - <<'PY'
import socket
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
    s.bind(('127.0.0.1', 0))
PY
[[ "$(git -C "$source_dir" rev-parse HEAD)" == 92b0cd788e* ]] || {
  echo 'ArduPilot revision differs from pinned 4.6.3; stopping' >&2; exit 1;
}
[[ -z "$(git -C "$source_dir" status --porcelain)" ]] || {
  echo 'ArduPilot checkout has local edits; review before building' >&2; exit 1;
}
command -v xcode-select >/dev/null
xcode-select -p >/dev/null
export PATH="/opt/homebrew/bin:$PATH"
export HOMEBREW_CACHE="$ssd/cache/homebrew"
export PIP_CACHE_DIR="$ssd/cache/pip"
mkdir -p "$HOMEBREW_CACHE" "$PIP_CACHE_DIR"

if [[ "$1" == '--install' ]]; then
  # These are build utilities, not the ARM firmware toolchain or a GUI simulator.
  /opt/homebrew/bin/brew install gawk coreutils wget ccache
  mkdir -p "$ssd/env" "$ssd/runs/imu-probe"
  /opt/homebrew/bin/python3.12 -m venv "$environment"
  "$environment/bin/python" -m pip install --upgrade pip wheel
  "$environment/bin/python" -m pip install \
    'setuptools==80.9.0' future lxml pymavlink MAVProxy gnureadline pexpect geocoder 'empy==3.3.4' dronecan \
    pyserial junitparser psutil numpy pyyaml
fi

test -x "$environment/bin/python" || { echo 'SITL Python environment is missing' >&2; exit 1; }
"$environment/bin/python" -c 'import em; assert em.__version__ == "3.3.4"'
mkdir -p "$ssd/runs/imu-probe"
# waf uses /usr/bin/env python3 and also caches a Python interpreter at configure.
# Put the virtual environment first before BOTH configure and build.
export PATH="$environment/bin:/opt/homebrew/bin:$PATH"

cd "$source_dir"
./waf configure --board sitl
./waf copter -j4
test -x build/sitl/bin/arducopter

cat <<EOF

Built SITL: $source_dir/build/sitl/bin/arducopter
Next, run these in two normal Terminal windows.

Terminal 1 (SITL and a dedicated output for the companion):
  export PATH="$environment/bin:/opt/homebrew/bin:\$PATH"
  cd "$ssd/runs/imu-probe"
  "$environment/bin/python" "$source_dir/Tools/autotest/sim_vehicle.py" -v ArduCopter -f quad --no-rebuild --mavproxy-args='--out=udp:127.0.0.1:14551'

Terminal 2 (after SITL reports a heartbeat):
  cd "$ssd/runs/imu-probe"
  "$environment/bin/python" "$project/probe_imu.py" --endpoint udpin:127.0.0.1:14551 --duration 20 --rate 100 --output imu_probe.csv

Then share the probe summary and this run's BIN path. This stage does not install Gazebo or OpenVINS.
EOF
