# Progress Log — C++ Runtime Implementation

## Branch: `feat/cpp-runtime`

## Completed (2026-03-17)

### Task 1: Build scaffold
- scikit-build-core + CMake + nanobind (v2.4.0)
- `import i2rt_rt` works, `i2rt_rt.version()` returns `"0.1.0"`
- Existing pure-Python install still works via `NATIVE_AVAILABLE` flag
- C++20, fPIC, FetchContent for deps

### Task 2: DM frame codec in C++
- `dm_frame_codec.hpp/cpp` — MIT encode/decode matching Python exactly
- `float_to_uint` / `uint_to_float` quantization functions
- All motor types (DM4310, DM4340, DM6248, DM3507, DM8009, etc.)
- Special frames: motor on/off/clear_error/save_zero
- **41 assertions** in 8 C++ test cases
- **9 Python parity tests** comparing C++ vs Python codec

### Task 3: SocketCAN transport + SimulatedTransport
- `Transport` interface (abstract base)
- `SocketCanTransport` — Linux SocketCAN via raw sockets + `poll()` for timeout
- `SimulatedTransport` — in-process with configurable responder callback
- **19 assertions** in 5 C++ test cases

### Task 4: Runtime core
- `Runtime` class with servo thread (`std::jthread`)
- `TripleBuffer<T>` — SPSC lock-free mailbox (documented memory ordering)
- Control modes: ZeroTorque, GravityComp, JointHold, JointImpedance, MitPassthrough
- Torque clipping, joint limit enforcement, stale command watchdog
- Absolute position tracking with wrap-around detection
- Diagnostics: loop count, overrun detection, timing stats
- Busy-wait + sleep hybrid for precise timing
- **18 assertions** in 6 C++ test cases (including multithreaded tests)

### Task 5: MuJoCo gravity model provider
- `MujocoModelProvider` loads MJCF XML, preallocates buffers
- Uses `mj_inverse` with zero vel/acc (same as Python `MuJoCoKDL`)
- Disables collisions and joint limits for gravity-only computation
- **Zero diff** between C++ and Python gravity output (verified at 6 joint configs)
- Runtime RPATH set to find `libmujoco.so` from pip-installed package

### Task 6: Python bindings via nanobind
- Full API exposed: `Runtime`, `JointState`, `DiagnosticsSnapshot`, `RuntimeConfig`, `MotorDescriptor`, `MujocoModelProvider`
- Enums: `ControlMode`, `MotorType`
- `set_command()` accepts numpy arrays
- `get_state()` returns `JointState` with `get_q()`, `get_dq()`, etc.
- Factory constructor handles `"sim"` channel for simulated transport

### Task 7: CppMotorChainBackend compatibility
- `CppMotorChainBackend` implements `MotorChain` protocol
- Drop-in replacement for `DMChainCanInterface`
- `I2RT_BACKEND=python|cpp` env var override
- `i2rt.rt.get_backend()` auto-selects based on availability

## Test Summary
- **78 C++ assertions** across 19 test cases (codec, transport, runtime)
- **115 Python tests** passing, 1 skipped (89 original + 9 codec parity + 6 runtime + 12 backend selection)
- vcan integration tests auto-skip when vcan unavailable

### Task 8: vcan protocol simulator
- `DmMotorModel` — per-motor state machine (enable/disable, MIT commands, simple dynamics)
- `dm_sim_server` — standalone binary on vcan0 with configurable motors/frequency
- pytest fixture in `conftest.py` — auto-launches/stops simulator for tests
- vcan integration tests (auto-skipped when vcan unavailable)

### Task 9: CI (GitHub Actions)
- Extended existing `unit_tests.yml` with three jobs:
  - `python-tests` (required): all Python tests including C++ extension
  - `cpp-tests` (required): codec, transport, runtime C++ tests
  - `vcan-tests` (optional, `continue-on-error`): protocol-level integration
- vcan tests gracefully skip when kernel module unavailable

### Task 10: Wire get_yam_robot() to C++ backend
- `get_yam_robot()` now supports `I2RT_BACKEND=python|cpp|auto`
- Default: `python` (conservative, safe until hardware validation)
- `auto`: prefers C++ if available, falls back to Python with explicit log
- `cpp`: fails loudly if native extension unavailable
- Refactored into `_get_yam_robot_python()` and `_get_yam_robot_cpp()`
- C++ backend disables Python gravity comp (C++ runtime handles it internally)
- Backend selection logged clearly at startup
- 12 smoke tests for all backend modes

## All Tasks Complete

## Next steps for hardware validation
1. Set `I2RT_BACKEND=cpp` and test on real YAM arm
2. If stable, change default from `python` to `auto`
3. Set up vcan on CI runner for protocol-level tests

## Files Created/Modified

### New C++ files
```
CMakeLists.txt
cpp/include/i2rt_rt/version.hpp
cpp/include/i2rt_rt/types.hpp
cpp/include/i2rt_rt/dm_frame_codec.hpp
cpp/include/i2rt_rt/transport.hpp
cpp/include/i2rt_rt/socketcan_transport.hpp
cpp/include/i2rt_rt/simulated_transport.hpp
cpp/include/i2rt_rt/triple_buffer.hpp
cpp/include/i2rt_rt/diagnostics.hpp
cpp/include/i2rt_rt/model_provider.hpp
cpp/include/i2rt_rt/runtime.hpp
cpp/include/i2rt_rt/mujoco_model_provider.hpp
cpp/src/dm_frame_codec.cpp
cpp/src/socketcan_transport.cpp
cpp/src/simulated_transport.cpp
cpp/src/runtime.cpp
cpp/src/mujoco_model_provider.cpp
cpp/src/bindings/pybind_module.cpp
cpp/tests/test_dm_frame_codec.cpp
cpp/tests/test_transport.cpp
cpp/tests/test_runtime.cpp
```

### New Python files
```
i2rt/rt/__init__.py
i2rt/rt/api.py
tests/test_cpp_codec_parity.py
tests/test_cpp_runtime.py
```

### Modified
```
pyproject.toml (flit -> scikit-build-core, added mujoco build dep)
CLAUDE.md (new)
```
