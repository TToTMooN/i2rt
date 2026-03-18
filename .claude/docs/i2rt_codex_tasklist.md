# Codex / Claude Code Task List for i2rt C++ Runtime

## Task 1: Add native extension build scaffold

Implement a pybind11-based native extension named `i2rt_rt` inside the existing i2rt repo.

Requirements:
- Use `scikit-build-core` + CMake.
- Produce an importable module `i2rt_rt`.
- Add a trivial smoke-test function `version()`.
- Keep current pure-Python installation path working when the extension is unavailable.

Acceptance criteria:
- `import i2rt_rt` works.
- `pytest` passes without hardware.

## Task 2: Port DM frame codec to C++

Reimplement the current DM MIT command packing/parsing logic from the Python driver in C++.

Requirements:
- Support MIT command packing.
- Support motor on/off, clear error, save zero.
- Match current field ranges and integer conversions.
- Add round-trip tests against known fixtures.

Acceptance criteria:
- Encoded bytes match Python implementation for identical inputs.
- Parsed feedback matches Python output within float quantization tolerance.

## Task 3: Add SocketCAN transport

Implement a C++ SocketCAN transport layer.

Requirements:
- Open/close CAN socket.
- Send frame.
- Blocking receive with timeout.
- Support classic CAN 8-byte frames used by DM motors.
- Surface timeout / transport errors as structured diagnostics.

Acceptance criteria:
- Single-motor smoke test runs against a mocked or virtual CAN endpoint.

## Task 4: Add runtime core

Implement a single-threaded servo runtime that owns the hardware loop.

Requirements:
- One servo thread.
- Fixed-frequency loop.
- Lock-free or double-buffered command mailbox.
- State snapshot publication.
- Online gain/config updates.
- Torque clip and stale-command watchdog.

Acceptance criteria:
- Runtime can start/stop cleanly.
- State and command sequence counters advance correctly.

## Task 5: Add MuJoCo gravity model provider in C++

Implement a model provider that loads the same XML/MJCF used by the current Python path and returns gravity torques.

Requirements:
- Load model once.
- Preallocate state buffers.
- Provide `gravity(q)`.
- No allocations in steady-state servo loop.

Acceptance criteria:
- Gravity output matches current Python MuJoCo path within tolerance.

## Task 6: Expose Python API

Expose the runtime to Python with pybind11.

Requirements:
- `start()`, `stop()`, `get_state()`
- `set_mode()`
- `set_target(q, dq, tau_ff)`
- `set_gains(kp, kd, transition_s=0.0)`
- `set_runtime_config(...)`
- `get_diagnostics()`

Acceptance criteria:
- Python can update gains online while runtime is active.

## Task 7: Preserve MotorChainRobot compatibility

Refactor Python `MotorChainRobot` to delegate to the native runtime while preserving its public API.

Requirements:
- Existing methods still exist.
- Keep legacy fallback path.
- Add env var or constructor switch for backend selection.

Acceptance criteria:
- Existing examples using `get_yam_robot()` still run without code changes.

## Task 8: Add vcan protocol simulator

Implement a DM/CAN simulator that responds on `vcan0` using the same frame semantics as real motors.

Requirements:
- Support enable/disable.
- Support MIT command response.
- Maintain per-motor state.
- Return feedback frames.
- Add optional simple plant dynamics.

Acceptance criteria:
- C++ runtime can drive the simulator by changing only the CAN channel from `can0` to `vcan0`.

## Task 9: Add CI tests

Requirements:
- Pure codec tests.
- Runtime mailbox tests.
- vcan integration tests.
- Legacy/Python fallback tests.

Acceptance criteria:
- CI covers both no-hardware and virtual-hardware paths.
