# CLAUDE.md — i2rt C++ Runtime Project

## Project overview
i2rt is a Python robotics SDK for YAM-family robot arms using DM series motors over CAN bus.
We are adding a C++ real-time runtime (`i2rt_rt`) to replace the Python control loop while preserving the existing Python API.

## Branch: feat/cpp-runtime
Following the plan in `.claude/docs/i2rt_cpp_runtime_plan.md` and task list in `.claude/docs/i2rt_codex_tasklist.md`.

## First principles
- **Safety first**: torque clips, joint limits, watchdogs — never skip safety checks.
- **No allocations in the servo loop**: all buffers preallocated at init.
- **Monotonic clock only**: never use wall clock in RT path.
- **Keep Python green**: existing `get_yam_robot()` usage must keep working unchanged.
- **Minimal complexity**: only build what the current task requires.

## Build system
- Current: `flit_core` (pure Python). C++ extension will use `scikit-build-core` + CMake.
- Python >=3.10, ruff for linting, mypy for type checking.
- Tests: `pytest` (with `pytest-xdist`). Run with `pytest tests/`.

## Key dependencies
- `mujoco==3.3.5` — gravity compensation via inverse dynamics
- `python-can==4.5.0` — CAN bus interface
- `numpy==2.2.6`

## Code style
- Max line length: 119 (ruff)
- Use type annotations
- No emojis in code

## Hardware constants
- DM motors: MIT mode, 8-byte CAN frames, 250 Hz control loop
- YAM arm: 6 DOF (3×DM4340 shoulder + 3×DM4310 wrist) + optional gripper (DM4310/DM3507)
- KP max=500, KD max=5 for all DM motors

## Directory layout for C++ extension
```
cpp/
  include/i2rt_rt/   — public headers
  src/               — implementation + pybind bindings
  tests/             — C++ unit tests (Catch2)
CMakeLists.txt       — top-level CMake
```

## Common commands
```bash
# Run tests (no hardware needed)
pytest tests/ -x

# Lint
ruff check i2rt/

# Build C++ extension (once scaffold exists)
pip install -e ".[dev]"
```
