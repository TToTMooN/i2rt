# C++ Real-Time Runtime

The C++ runtime (`i2rt_rt`) replaces the Python control loop with a deterministic C++ servo thread. It provides lower latency, no GIL contention, and lock-free communication between the control loop and your Python code.

## Quick start

```bash
# Install (builds the C++ extension automatically)
pip install -e ".[dev]"

# Verify
python -c "import i2rt_rt; print(i2rt_rt.version(), '| MuJoCo:', i2rt_rt.has_mujoco())"
```

## Backend selection

The backend is controlled by the `I2RT_BACKEND` environment variable:

| Value | Behavior |
|-------|----------|
| `python` | Legacy Python control loop (current default) |
| `cpp` | Force C++ runtime; fails if extension unavailable |
| `auto` | Use C++ if available, fall back to Python with a log message |
| *(unset)* | Same as `python` |

```bash
# Use C++ backend
export I2RT_BACKEND=cpp
python your_script.py

# Or inline
I2RT_BACKEND=auto python your_script.py
```

The existing API is unchanged:

```python
from i2rt.robots.get_robot import get_yam_robot

robot = get_yam_robot(channel="can0")
robot.command_joint_pos(q)
obs = robot.get_observations()
robot.close()
```

The backend choice is logged at startup. Check which backend is active:

```python
from i2rt.rt import get_backend, native_version
print(get_backend())       # "python" or "cpp"
print(native_version())    # "0.1.0" or "unavailable"
```

## Headless testing (no hardware needed)

Yes — fully headless, no display needed.

### In-process MuJoCo simulation (recommended)

Use `channel="sim"` with the C++ backend. MuJoCo physics runs **in-process** inside the C++ runtime — no separate process, no vcan, no sockets. Same architecture as libfranka-sim.

```python
import os
os.environ["I2RT_BACKEND"] = "cpp"

from i2rt.robots.get_robot import get_yam_robot

robot = get_yam_robot(channel="sim")  # MuJoCo physics, in-process
robot.command_joint_pos([0.3, 0.5, 0.4, 0.2, -0.1, 0.05, 0.5])

import time; time.sleep(2.0)
print(robot.get_joint_pos())
robot.close()
```

Or use `--sim` for the legacy pure-Python SimRobot (no C++ runtime, no gravity dynamics):

```python
robot = get_yam_robot(sim=True)  # SimRobot, positions are set directly
```

### How in-process sim works

```
C++ Runtime (servo thread, 250 Hz)
    │
    ├── compute gravity compensation (MuJoCo inverse dynamics)
    ├── compose MIT command (motor space)
    │
    ▼
SimulatedTransport (in-process, synchronous)
    │
    ├── MuJoCo responder:
    │     decode MIT → motor PD → joint torque → MuJoCo step → feedback
    │
    ▼
Feedback returned instantly (no socket, no IPC)
```

The MuJoCo responder simulates what real DM motor firmware does:
- `tau = kp * (pos_des - pos) + kd * (vel_des - vel) + tau_ff`
- Transforms motor torque → joint torque via transmission (sign + offset)
- Steps MuJoCo with substeps for stability
- Adds joint damping to simulate motor friction/back-EMF

### vcan protocol simulator (for CAN protocol testing)

For testing the actual SocketCAN wire protocol, use `dm_sim_server` on vcan:

```bash
sudo modprobe vcan && sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0

./build/tests/dm_sim_server --channel vcan0 \
  --mujoco-xml i2rt/robot_models/combined/yam_linear_4310.xml \
  --motor-types DM4340,DM4340,DM4340,DM4310,DM4310,DM4310,DM4310
```

This is only needed when debugging CAN framing, timeouts, or transport issues. For normal development and testing, use `channel="sim"`.

### Transmission model

The motor ↔ joint mapping is:

| Direction | Joint → Motor | Motor → Joint |
|-----------|---------------|---------------|
| Position | `motor = joint * dir + offset` | `joint = (motor - offset) * dir` |
| Velocity | `motor = joint * dir` | `joint = motor * dir` |
| Torque | `motor = joint * dir` | `joint = motor * dir` |

Where `dir` is +1 or -1 per joint. For YAM: all +1. For BIG_YAM: joint 2 is -1.

No gear ratio at the protocol level — DM motors report post-gear values.

## Remote testing with visualization

All simulation modes are fully headless — no display, no GPU needed on the robot machine. Use the built-in **viser web viewer** to visualize and control the simulated robot from any browser.

### Quick start

```bash
# MuJoCo sim with web viewer (one command)
I2RT_BACKEND=cpp python examples/sim_with_viewer.py
# Open http://localhost:8080

# Remote
ssh robot-machine "cd /path/to/i2rt && I2RT_BACKEND=cpp python examples/sim_with_viewer.py"
# Open http://robot-machine:8080 (or ssh -L 8080:localhost:8080 if firewalled)
```

The viewer provides:
- Real-time 3D robot mesh rendering
- Joint slider control
- IK drag control
- PD gain tuning panel
- Gripper control

### No browser? Headless state logging

```python
import os, time, numpy as np
os.environ["I2RT_BACKEND"] = "cpp"
from i2rt.robots.get_robot import get_yam_robot

robot = get_yam_robot(channel="sim")
robot.command_joint_pos(np.array([0.3, 0.5, 0.4, 0.2, -0.1, 0.05, 0.5]))
time.sleep(2.0)
print("Position:", robot.get_joint_pos())
robot.close()
```

## Examples: controlling the robot

All examples below work identically on real hardware (`channel="can0"`) and simulation (`sim=True`). The API is the same — only the constructor changes.

### Hold position (gravity compensation)

```python
import time
import numpy as np
from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import GripperType

robot = get_yam_robot(sim=True, gripper_type=GripperType.NO_GRIPPER)

# Robot starts in zero-gravity mode by default — gravity compensation holds
# the current pose. The arm is backdrivable but won't fall.
print("Holding position with gravity comp...")
for _ in range(10):
    obs = robot.get_observations()
    print(f"  pos={np.round(obs['joint_pos'], 3)}")
    time.sleep(0.5)

robot.close()
```

### Move to a target position

```python
import time
import numpy as np
from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import GripperType

robot = get_yam_robot(sim=True, gripper_type=GripperType.NO_GRIPPER,
                      zero_gravity_mode=False)

# Command a joint position — the PD controller tracks it.
target = np.array([0.5, 1.0, 0.8, 0.3, -0.2, 0.1])
robot.command_joint_pos(target)

time.sleep(2.0)
print("Reached:", np.round(robot.get_joint_pos(), 3))
robot.close()
```

### Smooth trajectory (linear interpolation)

```python
import time
import numpy as np
from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import GripperType

robot = get_yam_robot(sim=True, gripper_type=GripperType.NO_GRIPPER,
                      zero_gravity_mode=False)

home = np.zeros(6)
target = np.array([0.5, 1.5, 1.0, 0.8, -0.3, 0.2])

# Linearly interpolate from home to target over 2 seconds.
n_steps = 100
for i in range(n_steps + 1):
    alpha = i / n_steps
    q = (1 - alpha) * home + alpha * target
    robot.command_joint_pos(q)
    time.sleep(2.0 / n_steps)

print("Final position:", np.round(robot.get_joint_pos(), 3))

# Return home
for i in range(n_steps + 1):
    alpha = i / n_steps
    q = (1 - alpha) * target + alpha * home
    robot.command_joint_pos(q)
    time.sleep(2.0 / n_steps)

robot.close()
```

### Sinusoidal joint motion

```python
import time
import numpy as np
from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import GripperType

robot = get_yam_robot(sim=True, gripper_type=GripperType.NO_GRIPPER,
                      zero_gravity_mode=False)

# Oscillate joint 1 sinusoidally for 5 seconds.
dt = 0.02  # 50 Hz command rate
duration = 5.0
amplitude = 0.8  # radians
freq = 0.5  # Hz

t = 0.0
while t < duration:
    q = np.zeros(6)
    q[0] = amplitude * np.sin(2 * np.pi * freq * t)
    q[1] = amplitude * np.sin(2 * np.pi * freq * t + np.pi / 3)
    q[2] = amplitude * 0.5 * np.sin(2 * np.pi * freq * 2 * t)
    robot.command_joint_pos(q)
    time.sleep(dt)
    t += dt

robot.command_joint_pos(np.zeros(6))
time.sleep(1.0)
robot.close()
```

### Waypoint sequence

```python
import time
import numpy as np
from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import GripperType

robot = get_yam_robot(sim=True, gripper_type=GripperType.NO_GRIPPER,
                      zero_gravity_mode=False)

waypoints = [
    np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),       # home
    np.array([0.5, 1.0, 0.5, 0.0, 0.0, 0.0]),         # reach forward
    np.array([0.5, 1.0, 0.5, 0.0, -0.5, 0.3]),         # rotate wrist
    np.array([-0.3, 0.8, 1.2, 0.5, 0.3, -0.2]),        # different pose
    np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),           # return home
]

for i, wp in enumerate(waypoints):
    print(f"Moving to waypoint {i}: {wp}")
    # Interpolate from current to waypoint
    start = robot.get_joint_pos().copy()
    for step in range(50):
        alpha = step / 49
        q = (1 - alpha) * start + alpha * wp
        robot.command_joint_pos(q)
        time.sleep(0.04)  # 2s per waypoint
    time.sleep(0.5)

robot.close()
```

### Record and replay a trajectory

```python
import time
import numpy as np
from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import GripperType

robot = get_yam_robot(sim=True, gripper_type=GripperType.NO_GRIPPER)

# Record: read joint positions while robot is in gravity comp mode.
print("Recording for 3 seconds...")
trajectory = []
for _ in range(150):  # 50 Hz for 3 seconds
    q = robot.get_joint_pos().copy()
    trajectory.append(q)
    time.sleep(0.02)

trajectory = np.array(trajectory)
print(f"Recorded {len(trajectory)} frames, shape={trajectory.shape}")

# Save and load (optional)
np.save("/tmp/recorded_trajectory.npy", trajectory)
trajectory = np.load("/tmp/recorded_trajectory.npy")

# Replay
print("Replaying...")
robot_replay = get_yam_robot(sim=True, gripper_type=GripperType.NO_GRIPPER,
                             zero_gravity_mode=False)
for q in trajectory:
    robot_replay.command_joint_pos(q)
    time.sleep(0.02)

robot.close()
robot_replay.close()
```

### Online PD gain tuning

This works with real hardware and the C++ backend. `SimRobot` does not support gain tuning.

```python
# Real hardware or C++ backend (not sim=True SimRobot)
# I2RT_BACKEND=cpp python this_script.py

import time
import numpy as np
from i2rt.robots.get_robot import get_yam_robot

robot = get_yam_robot(channel="can0")  # or channel="vcan0" for vcan sim

target = np.array([0.5, 1.0, 0.0, 0.0, 0.0, 0.0, 0.5])

# Start with low gains (compliant)
robot.update_kp_kd(
    kp=np.array([20.0, 20.0, 20.0, 10.0, 5.0, 5.0, 10.0]),
    kd=np.array([1.0, 1.0, 1.0, 0.5, 0.5, 0.5, 0.3]),
)
robot.command_joint_pos(target)
time.sleep(1.0)
print("Low gains:", np.round(robot.get_joint_pos(), 3))

# Increase gains (stiffer tracking)
robot.update_kp_kd(
    kp=np.array([150.0, 150.0, 150.0, 80.0, 40.0, 40.0, 20.0]),
    kd=np.array([8.0, 8.0, 8.0, 3.0, 2.0, 2.0, 0.5]),
)
time.sleep(1.0)
print("High gains:", np.round(robot.get_joint_pos(), 3))

robot.close()
```

### With gripper

```python
import time
import numpy as np
from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import GripperType

robot = get_yam_robot(sim=True, gripper_type=GripperType.LINEAR_4310,
                      zero_gravity_mode=False)

# 7 DOF: 6 arm joints + 1 gripper (index 6)
# Gripper uses normalized [0, 1] range: 0 = closed, 1 = open

# Move arm to a pose with gripper open
q = np.array([0.3, 0.8, 0.5, 0.2, -0.1, 0.0, 1.0])  # last element = gripper
robot.command_joint_pos(q)
time.sleep(1.0)

# Close gripper
q[6] = 0.0
robot.command_joint_pos(q)
time.sleep(1.0)

obs = robot.get_observations()
print("Arm pos:", np.round(obs["joint_pos"], 3))
print("Gripper pos:", obs["gripper_pos"])

robot.close()
```

### Remote testing procedure

```bash
# 1. SSH into the remote machine
ssh user@robot-machine

# 2. Start the viewer with MuJoCo sim (one command)
cd /path/to/i2rt
I2RT_BACKEND=cpp python examples/sim_with_viewer.py

# 3. Open http://robot-machine:8080 in your local browser
#    (If firewalled: ssh -L 8080:localhost:8080 user@robot-machine)

# 4. In the browser:
#    - Confirm alignment checkbox → click "Enable Robot"
#    - Switch to "Joint sliders" or "IK control"
#    - Drag joints / end-effector to control
#    - Tune PD gains in the gains panel
```

## Runtime API

### Control modes

```python
i2rt_rt.ControlMode.ZERO_TORQUE       # Motors compliant (backdrivable)
i2rt_rt.ControlMode.GRAVITY_COMP      # Gravity compensation only
i2rt_rt.ControlMode.JOINT_HOLD        # Hold position with PD + gravity
i2rt_rt.ControlMode.JOINT_IMPEDANCE   # Full impedance: pos, vel, gains, feedforward + gravity
i2rt_rt.ControlMode.MIT_PASSTHROUGH   # Raw MIT fields (after safety clip)
```

### Online parameter updates

All updates are "latest value wins" — no queuing.

```python
# Update gains at any time
rt.set_command(
    mode=i2rt_rt.ControlMode.JOINT_IMPEDANCE,
    q_des=target_pos,
    dq_des=np.zeros(n),
    tau_ff=np.zeros(n),
    kp=new_kp,
    kd=new_kd,
    seq=seq_counter,
)

# Update runtime config online
cfg = i2rt_rt.RuntimeConfig()
cfg.servo_hz = 250.0
cfg.gravity_scale = 1.5
cfg.torque_clip = 10.0
rt.set_config(cfg)
```

### Diagnostics

```python
diag = rt.get_diagnostics()
print(f"Loops: {diag.loop_count}")
print(f"Loop time: {diag.mean_loop_ms:.2f} ms (max {diag.max_loop_ms:.2f} ms)")
print(f"Overruns: {diag.overrun_count}")
print(f"Timeouts: {diag.timeout_count}")
print(f"Stale commands: {diag.stale_cmd_count}")
```

### Safety features

- **Torque clipping**: configurable via `RuntimeConfig.torque_clip`
- **Joint limit enforcement**: configurable via `RuntimeConfig.enforce_joint_limits`
- **Stale command watchdog**: falls back to gravity comp if no new command within `stale_command_timeout_s`
- **Overrun detection**: logged in diagnostics when loop exceeds 2x expected period

## Building from source

Requirements: C++20 compiler (GCC 11+ or Clang 14+), CMake 3.17+, Python 3.10+.

```bash
# Install with C++ extension
pip install -e ".[dev]"

# Build C++ tests separately
cmake -B build -DI2RT_BUILD_TESTS=ON -DPython_EXECUTABLE=$(which python3)
cmake --build build -j$(nproc)

# Run C++ tests
./build/test_dm_frame_codec
./build/test_transport
./build/test_runtime

# Run Python tests
pytest tests/ --ignore=tests/test_vcan_integration.py
```

## Architecture

```
Python (user thread)         C++ servo thread (250 Hz)
─────────────────────       ─────────────────────────────
set_command(q, kp, kd) ──→  TripleBuffer<JointCommand>
                                    │
                              read command
                              compute gravity (MuJoCo)
                              compose MIT frame
                              send via SocketCAN / SimulatedTransport
                              receive feedback
                              update absolute position
                              safety checks
                                    │
get_state() ←────────────  TripleBuffer<JointState>
```

The triple buffer is lock-free (SPSC). The Python thread never blocks the servo thread.

### Phase 2: MuJoCo simulation architecture

```
Your Python code
    │
    ├─ get_yam_robot(channel="can0")  ←── real hardware
    │       │
    │       ▼
    │   C++ Runtime (servo thread, 250 Hz)
    │       │
    │       ▼
    │   SocketCAN (can0) ──→ Real DM motors
    │
    └─ get_yam_robot(channel="vcan0") ←── MuJoCo sim
            │
            ▼
        C++ Runtime (identical code)
            │
            ▼
        SocketCAN (vcan0)
            │
            ▼
        dm_sim_server (MuJoCo backend)
            │
            ├─ Decode MIT command (motor space)
            ├─ Compute motor PD: tau = kp*(q_des-q) + kd*(dq_des-dq) + tau_ff
            ├─ Transmission: tau_joint = tau_motor * direction
            ├─ MuJoCo step (4 substeps)
            ├─ Transmission: motor_state = joint_state * direction + offset
            └─ Encode feedback frame → send on vcan0
```

Same code. Same runtime. Same protocol. Only the transport changes.
