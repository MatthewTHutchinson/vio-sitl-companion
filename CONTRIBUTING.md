# Development and verification

Use Python 3.12. Install into a dedicated environment on your development drive:

```sh
python3.12 -m venv /path/to/development/env/vio
source /path/to/development/env/vio/bin/activate
python -m pip install -r requirements/dev.txt
python -m pip install -e . --no-deps
python check.py
```

`requirements/constraints.txt` is the version owner for Python libraries and tools.
`runtime.txt`, `analysis.txt`, `dev.txt` and `host.txt` select subsets of those versions.
`host_stage1.sh --install` uses the same constraints. An editable install is required
for the historical scripts to resolve package imports when invoked by filename.
The normal `vio-integrate` entry point also works outside the repository directory.
Native builds and `vio-check` operate on this source checkout, so use the editable
installation for development rather than moving installed files independently.

## Native build without an inherited cache

The C++ runner uses OpenVINS source at the exact revision in `dependencies.json`,
plus Eigen >=3.4, OpenCV 4, Boost filesystem/thread/date_time and Ceres >=2.1.
The local verified versions are recorded in the build's `native-dependencies.txt`;
system C++ dependencies are not claimed to be bit-for-bit reproducible across OSes.

```sh
git clone https://github.com/rpng/open_vins.git /path/to/open_vins
revision=$(python -c 'import json; print(json.load(open("dependencies.json"))["open_vins"])')
git -C /path/to/open_vins checkout --detach "$revision"
cmake -S . -B /path/to/build \
  -DOPENVINS_SOURCE=/path/to/open_vins \
  -DCMAKE_PREFIX_PATH='/path/to/dependency/prefix' \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build /path/to/build --parallel 2
python check.py --native-build /path/to/build
```

On Ubuntu, the native CI job installs `libeigen3-dev`, `libopencv-dev`,
`libboost-filesystem-dev`, `libboost-thread-dev`, `libboost-date-time-dev` and
`libceres-dev`. On a Mac, point the prefix list at your existing installations.
CMake reports missing packages directly; no existing OpenVINS build cache is needed.
The build refuses a changed revision or dirty upstream checkout and never edits it.

Alternatively use `python integrate.py build --project /path/to/project.yaml`.
Set `openvins.source` to the OpenVINS repository root, `build` to a fresh build
directory, `binary` to that directory's `run_euroc_mono`, and `prefix_paths` to your
native dependency prefixes. The checked-in profile lists Matthew's installations
explicitly. A project profile is portable configuration, not a dependency installer.

`build_openvins_replay.py` delegates to that same build. The optional
`build_openvins_reference.py` generates the historical diagnostic into the build
directory and adds its target without editing upstream source.

## Checks and their scope

- `python check.py`: Ruff lint/format, strict typing for configuration and estimate
  contracts, and every Python test directory in one process. Native-only fixtures
  explicitly skip when the native test binary has not been supplied.
- `python check.py --native-build /path/to/build`: also runs the C++ updater tests
  and the same configuration acceptance/rejection cases in both languages.
- `.github/workflows/quality.yml`: Python checks on Linux/macOS and a Linux native
  build from the declared upstream revision. No simulator services or flights run.

Tests cover parameter precedence and preservation, malformed configuration,
measurement units and clocks, partial CSV rows, initial frame registration,
latched loss, shutdown failures and import-time side effects. Native checks cover
SO(3)/FEJ Jacobians, covariance initialization and cross-correlation, consuming a
sample once, future buffering, outlier gates and stale-data rejection. They are
regression checks, not flight certification or measured real-world accuracy.

When changing an input/output contract, update its typed model and boundary tests.
Keep process I/O out of numerical code and module imports. Prefer package-qualified
imports over changing `sys.path`. Add comments explaining frames, units, timing
and equations; use the formatter for layout. Extend typing beyond the initial
strict scope as modules acquire stable interfaces.

## Documentation and artifacts

The README and integration guide describe the current path; historical experiments
remain labeled separately. `guide/build.py` regenerates source excerpts and hashes.
The source-index test catches missing anchors after refactoring. Keep raw recordings,
personal vehicle settings, environments and compiled binaries outside Git. Store
personal profiles under ignored `config/local/`; paths inside those profiles are
resolved relative to the profile, so use absolute paths for shared config files.
