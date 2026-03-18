# Phase 3 — Multi-Robot Support (Piper, ARX, and beyond)

## Context

The C++ runtime (`i2rt_rt`) was built for YAM arms using DM motors over CAN. Research confirms that other robot arms use the **same DM motor family and MIT CAN protocol**:

- **Piper (AgileX):** Uses DM-J4340, DM-J4310 motors. CAN at 1Mbit/s. MIT mode for joint control. Same protocol as YAM.
- **ARX5 (ARX Robotics):** CAN bus, 500Hz control loop, SLCAN adapter. Similar motor control approach.
- **Other DM-based arms:** Any arm using DAMIAO DM-J series motors (DM-J4310, DM-J4340, DM-J8009, DM-J6248, DM-J3507) shares the same MIT CAN protocol.

## What's already reusable

The entire C++ stack is robot-agnostic below the robot config layer:

| Layer | Reusable? | Notes |
|-------|-----------|-------|
| DM frame codec | Yes | Same MIT protocol for all DM motors |
| SocketCAN transport | Yes | Same CAN bus |
| SimulatedTransport | Yes | In-process, no CAN dependency |
| Runtime core | Yes | Motor-agnostic servo loop |
| Triple buffer / mailbox | Yes | |
| MuJoCo gravity model | Yes | Just needs a different XML |
| MuJoCo sim backend | Yes | Motor PD + physics, robot-agnostic |
| nanobind Python API | Yes | |

## What needs to change per robot

| Component | Per-robot config |
|-----------|-----------------|
| Motor list | CAN IDs, motor types, count |
| Transmission | Direction (±1), offset per joint |
| PD gains | kp, kd per joint |
| MJCF model | XML path (arm + gripper) |
| Joint limits | Per-joint ranges |
| Gripper config | Type, limits, calibration |
| Gravity comp factor | Scaling per arm type |

## Proposed architecture for Phase 3

### Robot config file

Replace hardcoded `_ArmHWConfig` with a data-driven config:

```python
@dataclass
class RobotConfig:
    name: str                          # "yam", "piper", "arx5"
    motor_list: list                   # [(can_id, motor_type), ...]
    directions: list                   # [+1, -1, ...] per joint
    kp: np.ndarray                     # default PD gains
    kd: np.ndarray
    gravity_comp_factor: float
    mjcf_path: str                     # path to combined MJCF
    joint_limits: np.ndarray           # [n_joints, 2]
    gripper: Optional[GripperConfig]   # gripper config if present
    servo_hz: float = 250.0
    torque_clip: float = 28.0
    receive_mode: str = "p16"
    channel: str = "can0"
```

### Factory function

```python
def get_robot(config: RobotConfig, **kwargs) -> Robot:
    """Universal robot factory. Replaces get_yam_robot."""
    ...
```

`get_yam_robot` becomes a thin wrapper:
```python
def get_yam_robot(**kwargs):
    return get_robot(YAM_CONFIG, **kwargs)

def get_piper_robot(**kwargs):
    return get_robot(PIPER_CONFIG, **kwargs)
```

### What to build

1. **`RobotConfig` dataclass** — standardize per-robot config
2. **Config registry** — `ROBOT_CONFIGS = {"yam": YAM_CONFIG, "piper": PIPER_CONFIG, ...}`
3. **`get_robot(config)` factory** — universal entry point
4. **Piper MJCF model** — obtain or build the MuJoCo XML for Piper
5. **Piper hardware config** — motor list, CAN IDs, directions, gains
6. **ARX5 config** — same, if ARX uses compatible protocol

### Piper-specific research needed

- [ ] Motor layout: which DM motor type at each joint? (DM-J4340 for shoulder, DM-J4310 for wrist — likely same as YAM)
- [ ] CAN ID assignment: what IDs does Piper use? (check piper_sdk)
- [ ] Joint directions: which joints are reversed?
- [ ] MJCF model: does AgileX publish URDF/MJCF? Check piper_sdk repo
- [ ] Gripper type: what gripper does Piper use?
- [ ] Receive mode: p16 or different? (likely p16 for DM motors)
- [ ] Servo frequency: 250 Hz like YAM or different?

### ARX5-specific research needed

- [ ] Does ARX5 use DM motors or a different actuator?
- [ ] If different motors: is the CAN protocol compatible (MIT mode)?
- [ ] Motor types and CAN IDs
- [ ] URDF/MJCF model availability

## Implementation order

1. **Extract `RobotConfig`** from existing `_ArmHWConfig` + `get_yam_robot` (refactor, no new features)
2. **Add `get_robot(config)` factory** (generalize the entry point)
3. **Add Piper config + MJCF** (first non-YAM robot)
4. **Validate on Piper hardware**
5. **Add ARX5** if protocol-compatible
6. **Extract `dmrt-core`** as standalone library (if warranted by usage)

## Non-goals for Phase 3

- ROS2 integration (Phase 4)
- Non-DM motor protocols (future)
- Multi-robot synchronization (future)
- Cartesian impedance control (future)
