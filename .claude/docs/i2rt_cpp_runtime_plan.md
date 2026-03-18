# i2rt C++ Runtime / Protocol-Sim Implementation Plan

## Goal

Replace the current Python-side `MotorChainRobot` control loop with a C++ real-time runtime while preserving the existing Python-facing API as much as possible. Add a protocol-level simulation path that exercises the same transport/control stack as real hardware.

## Current facts to preserve

- `MotorChainRobot` currently runs a Python server thread and calls `update()` in a loop with `time.sleep(0.004)`.
- `DMChainCanInterface` already runs its own motor control/update thread at `CONTROL_FREQ = 250` Hz (`CONTROL_PERIOD = 1.0 / 250`).
- `get_yam_robot()` builds a `DMChainCanInterface`, then returns `MotorChainRobot`.
- `sim=True` currently returns a `SimRobot` that bypasses CAN and DM protocol entirely.

## Product requirements

1. Existing usage should continue to work:
   - `from i2rt.robots.get_robot import get_yam_robot`
   - `robot = get_yam_robot(...)`
   - `robot.command_joint_pos(...)`
   - `robot.get_observations()`
   - `robot.update_kp_kd(...)`
2. New APIs must support online updates of:
   - `kp`, `kd`
   - torque feedforward
   - gravity compensation enable/scale
   - control mode
   - command target (`q`, `dq`, `tau_ff`)
   - safety limits (torque clip, soft-stop config)
3. Core runtime must be reusable by:
   - direct Python API
   - ros2_control adapter
   - alternative middleware bridge (ZeroMQ / gRPC / zenoh / shared memory)
4. Simulation must support the same command/feedback semantics as the real DM/CAN path.

## Recommended repository strategy

### Phase 1
Do this **inside the i2rt repo** to keep imports stable and make drop-in replacement possible.

### Phase 2
After stabilization, extract the backend-neutral runtime into a separate repo if Piper / YAM / other DM-based arms need to share the same C++ core.

## Proposed directory layout

```text
i2rt/
  pyproject.toml
  CMakeLists.txt
  cpp/
    include/i2rt_rt/
      types.hpp
      runtime.hpp
      config.hpp
      model_provider.hpp
      transport.hpp
      dm_frame_codec.hpp
      socketcan_transport.hpp
      simulated_transport.hpp
      diagnostics.hpp
      shared_memory.hpp
    src/
      runtime.cpp
      dm_frame_codec.cpp
      socketcan_transport.cpp
      simulated_transport.cpp
      mujoco_model_provider.cpp
      diagnostics.cpp
      bindings/pybind_module.cpp
      sim/dm_sim_server.cpp
      sim/dm_motor_model.cpp
      sim/arm_plant_bridge.cpp
  i2rt/
    rt/
      __init__.py
      api.py
      compatibility.py
    robots/
      motor_chain_robot.py
      get_robot.py
      sim_robot.py
```

## Architectural decisions

### 1. Collapse the two current loops into one C++ servo loop

The C++ runtime should own:
- reading feedback
- computing gravity compensation
- composing MIT command
- writing commands
- updating state snapshot
- safety checks

Do **not** keep the current Python `MotorChainRobot` loop once C++ runtime is enabled.

### 2. Keep Python as orchestration only

Python should:
- start/stop runtime
- read state snapshots
- update targets / gains / modes
- log / visualize / run policies

Python should **not** own timing-critical control.

### 3. Use lock-free or single-writer/single-reader mailboxes

Use double-buffered command/state mailboxes:
- RT thread reads latest command snapshot
- user thread writes desired command/config asynchronously
- state snapshots are published without blocking RT loop

### 4. Keep ROS2 out of the core

`ros2_control` should be an adapter around the runtime, not the owner of the hard real-time loop.

## Core C++ types

```cpp
enum class ControlMode {
  kZeroTorque,
  kGravityComp,
  kJointHold,
  kJointImpedance,
  kMitPassthrough,
};

struct JointState {
  std::vector<double> q;
  std::vector<double> dq;
  std::vector<double> tau_meas;
  std::vector<double> temp_mos;
  std::vector<double> temp_rotor;
  uint64_t seq;
  double monotonic_time_sec;
};

struct JointCommand {
  ControlMode mode;
  std::vector<double> q_des;
  std::vector<double> dq_des;
  std::vector<double> tau_ff;
  std::vector<double> kp;
  std::vector<double> kd;
};

struct RuntimeConfig {
  double servo_hz;
  bool gravity_enabled;
  double gravity_scale;
  double torque_clip;
  bool enforce_joint_limits;
  bool enable_thermal_checks;
};
```

## Phase 1 API target (Python)

```python
robot = get_yam_robot(channel="can0")

robot.get_joint_pos()
robot.get_observations()
robot.command_joint_pos(q)
robot.command_joint_state({"pos": q, "vel": dq, "kp": kp, "kd": kd})
robot.update_kp_kd(kp, kd)
robot.zero_torque_mode()
robot.close()

# new API
robot.set_mode("joint_impedance")
robot.set_gains(kp=kp, kd=kd, transition_s=0.05)
robot.set_target(q=q_des, dq=dq_des, tau_ff=tau_ff)
robot.set_gravity_comp(enabled=True, scale=1.3)
robot.set_runtime_config(servo_hz=250, torque_clip=6.0)
robot.get_diagnostics()
```

## Backward compatibility strategy

Keep `MotorChainRobot` as the Python class name, but make it a thin wrapper around either:
- `PythonMotorChainBackend` (legacy fallback)
- `CppMotorChainBackend` (new default)

Recommended switch logic:
- default: C++ backend if compiled/importable
- fallback: legacy Python backend
- explicit override via env var, e.g. `I2RT_BACKEND=python|cpp`

## Milestone 0: Baseline / parity harness

Create a parity harness before changing behavior.

### Deliverables
- Record current behavior of:
  - `get_joint_pos()`
  - `command_joint_pos()`
  - `command_joint_state()`
  - `update_kp_kd()`
  - `zero_torque_mode()`
  - `close()`
- Add tests that validate shape, units, clipping, and mode transitions.
- Add log capture for loop rate, state latency, and command latency.

### Acceptance
- Existing examples still run unchanged on the current Python implementation.

## Milestone 1: C++ frame codec + transport

Port DM packet encode/decode and CAN transport first.

### Deliverables
- `dm_frame_codec.hpp/cpp`
  - MIT command packing/unpacking
  - motor on/off
  - clear error
  - save zero
- `socketcan_transport.hpp/cpp`
  - send frame
  - blocking read / timeout
  - batch send-receive helpers
- unit tests against known Python codec values

### Acceptance
- Single motor control through C++ transport matches Python driver behavior.

## Milestone 2: C++ chain runtime

Implement one runtime thread that replaces both current loops.

### Deliverables
- `Runtime` class with `start()`, `stop()`, `set_command()`, `get_state()`
- one deterministic servo loop
- motor offset / direction handling
- joint limit enforcement
- torque clipping
- diagnostics counters
- optional CPU affinity / scheduling hook

### Acceptance
- YAM arm can be enabled, held, and gravity-compensated using C++ runtime only.
- No Python loop required for gravity compensation.

## Milestone 3: MuJoCo gravity model in C++

Use the same XML model path currently used by Python `MuJoCoKDL`.

### Deliverables
- `MujocoModelProvider`
- gravity-only inverse dynamics API
- optional future expansion to mass/coriolis/Jacobian

### Acceptance
- Gravity compensation numerically matches the current Python MuJoCo path within tolerance.

## Milestone 4: Python bindings + drop-in wrapper

### Deliverables
- pybind11 module `i2rt_rt`
- Python wrapper preserving `MotorChainRobot` surface
- new advanced methods for gain/mode/config updates
- fallback to legacy implementation when extension unavailable

### Acceptance
- Existing import path and common usage still work.
- New online gain updates work from Python without restarting runtime.

## Milestone 5: Protocol-level simulation

Build a DM/CAN simulator that uses the same transport semantics.

### Why
Current `SimRobot` bypasses CAN and DM protocol, so it does not test:
- CAN timing
- frame packing/parsing
- enable/disable semantics
- timeout recovery
- driver error handling

### Design
Use Linux `vcan` first.

#### Components
- `dm_sim_server`
  - binds to `vcan0`
  - receives DM frames
  - emulates motor state machine
  - returns feedback frames
- `DmMotorModel`
  - simple actuator-level dynamics first
  - later friction, saturation, thermal, faults
- `ArmPlantBridge`
  - optional MuJoCo whole-arm plant
  - maps per-joint commands to plant torques and plant state back to DM feedback

### Acceptance
- Runtime code talks to `vcan0` exactly as if it were real hardware.
- Existing high-level robot code runs unchanged except `channel="vcan0"`.

## Milestone 6: Fault injection

### Deliverables
- delayed frame response
- dropped replies
- thermal overlimit
- motor error codes
- timeout / recovery paths

### Acceptance
- CI can exercise safety and recovery code without hardware.

## Milestone 7: ros2_control adapter

### Design
Do not let ros2_control own the hard real-time loop.

Instead:
- C++ runtime keeps servo thread alive
- `SystemInterface::read()` copies latest state snapshot
- `SystemInterface::write()` posts latest command/gain target

### Acceptance
- Standard ros2_control controllers can drive the arm through the runtime.

## Middleware strategy

Keep three layers separate:

1. **Core runtime**
   - deterministic, local, in-process
2. **Direct Python API**
   - pybind11 wrapper
3. **External middleware adapters**
   - ros2_control
   - ZeroMQ / gRPC / zenoh
   - custom shared-memory bridge

## Control semantics to support in Phase 1

### Mode: `joint_impedance`

Per cycle:

```text
tau_cmd = tau_ff + gravity_scale * g(q)
MIT payload = {q_des, dq_des, kp, kd, tau_cmd}
```

### Mode: `gravity_comp`

```text
q_des = current q
kp = 0
kd = 0
tau_cmd = gravity_scale * g(q)
```

### Mode: `joint_hold`

```text
q_des = hold target
kp, kd as configured
tau_cmd = gravity_scale * g(q)
```

### Mode: `mit_passthrough`

Use user-supplied MIT fields directly after safety clipping.

## Safety features required from the start

- torque clip
- joint limit clip / soft-stop
- stale command watchdog
- motor timeout watchdog
- mode transition ramping
- gain ramping (do not step gains abruptly by default)
- emergency disable path
- diagnostics buffer for last N faults

## Why not chase 1 kHz immediately

The current DM transport is built around 1 Mbit/s CAN and 250 Hz control in `DMChainCanInterface`. For a multi-motor chain, trying to reproduce Franka-style 1 kHz end-to-end transport semantics on classic CAN is likely unrealistic. The right target is:
- deterministic local runtime architecture like libfranka-python
- protocol-level sim like libfranka-sim
- but with servo frequency chosen to match CAN bandwidth reality

## Recommended first implementation order for Codex / Claude Code

### Task A
Create the C++ extension skeleton and compile a trivial `i2rt_rt` module.

### Task B
Port the DM MIT frame codec and write round-trip unit tests.

### Task C
Implement `SocketCanTransport` and a single-motor smoke test.

### Task D
Implement `Runtime` with:
- state mailbox
- command mailbox
- one servo thread
- fixed-frequency scheduler

### Task E
Implement `MujocoModelProvider`.

### Task F
Wrap in pybind11 and build `CppMotorChainBackend`.

### Task G
Refactor `MotorChainRobot` into a thin compatibility wrapper.

### Task H
Implement `vcan`-based `dm_sim_server`.

### Task I
Add parity tests and CI for both:
- legacy python backend
- new cpp backend
- vcan protocol sim

## Suggested initial PR split

1. `infra/pybind-cmake-scaffold`
2. `cpp/dm-frame-codec`
3. `cpp/socketcan-transport`
4. `cpp/runtime-core`
5. `cpp/mujoco-model-provider`
6. `python/compat-wrapper`
7. `sim/vcan-dm-sim`
8. `ros2/adapter`

## Non-goals for the first pass

- full Cartesian impedance
- full operational-space dynamics
- distributed multi-process synchronization
- perfect actuator thermal model
- complete bus error emulation

## Immediate coding notes

- Keep all allocations out of the servo loop.
- Use monotonic clock only.
- Prefer `std::jthread` + stop tokens.
- Add a command sequence number and state sequence number.
- Always expose loop diagnostics to Python.
- Make gain updates optionally time-ramped.
- Keep the existing Python API green before adding new APIs.
