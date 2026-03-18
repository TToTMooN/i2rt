# Phase 2 — MuJoCo-backed CAN Simulation (YAM)

## Goal

Upgrade the existing DM CAN protocol simulator into a **MuJoCo-backed full robot simulator**, such that:

```python
robot = get_yam_robot(channel="can0")   # real robot
robot = get_yam_robot(channel="vcan0")  # MuJoCo sim
```

works with **identical user code and control stack**.

---

## Core Idea

Replace the current **simple motor model** in `dm_sim_server` with:

DM CAN protocol  
↕  
dm_sim_server  
↕  
Transmission (motor ↔ joint)  
↕  
MuJoCo YAM robot  

This creates a **full-stack simulation**:

- same runtime  
- same CAN protocol  
- same control loop  
- only transport changes (`can0` vs `vcan0`)

---

## Design Principles

1. **Runtime is unchanged**
   - No MuJoCo inside runtime  
   - Runtime should not know sim vs real  

2. **MuJoCo lives inside `dm_sim_server`**
   - Simulator pretends to be CAN device  

3. **Joint space is ground truth**
   - MuJoCo runs joint dynamics  
   - DM protocol remains motor-space  

4. **Minimal Phase 2 scope**
   - No contact modeling  
   - No noise/fault injection yet  
   - Focus on correct kinematics + torque response  

---

## Architecture

C++ Runtime  
↓  
SocketCAN (vcan0)  
↓  
dm_sim_server  
↓  
YamMujocoBackend  
↓  
Transmission Model  
↓  
MuJoCo Plant  
↓  
Joint State → Motor Feedback → CAN frames  

---

## Milestones

### Milestone 2.1 — MuJoCo Plant

#### Task
Implement standalone MuJoCo robot wrapper:

```cpp
class YamMujocoPlant {
 public:
  void LoadModel(const std::string& mjcf_path);
  void Reset();
  void Step(const Eigen::VectorXd& tau, double dt);
  PlantState GetState();
};
```

#### Requirements
- Load YAM MJCF  
- Apply joint torque  
- Step simulation  
- Read `q`, `dq`  

#### Acceptance
- Constant torque moves joints correctly  
- Gravity compensation holds pose  
- Stable at ~250 Hz loop  

---

### Milestone 2.2 — Transmission Model

#### Task
Map between motor space and joint space:

```cpp
class YamTransmissionModel {
 public:
  Eigen::VectorXd MotorToJointTorque(const MotorCommand&);
  MotorState JointToMotorState(const JointState&);
};
```

#### Define per joint:
- gear ratio  
- sign  
- offset  
- limits  

#### Acceptance
- Correct direction/sign  
- No drift in round-trip mapping  
- Joint behavior matches expectations  

---

### Milestone 2.3 — MuJoCo Backend in dm_sim_server

#### Task
Add backend abstraction:

```cpp
class SimMotorBackend {
 public:
  virtual void ApplyCommand(...) = 0;
  virtual void Step(double dt) = 0;
  virtual Feedback GetFeedback(...) = 0;
};
```

Implement:
- `SimpleMotorBackend` (existing)  
- `YamMujocoBackend` (new)  

#### Acceptance
- `dm_sim_server` works unchanged  
- Runtime connects via `vcan0`  
- Commands affect MuJoCo robot  

---

### Milestone 2.4 — End-to-End Integration

#### Task
Ensure full compatibility:

```python
robot = get_yam_robot(channel="vcan0")
```

#### Acceptance
- No API changes  
- Same control code works  
- Supports:
  - enable/disable  
  - joint hold  
  - impedance control  
  - gain updates  

---

## Config

Add:

```yaml
yam_mujoco_sim.yaml:
  mjcf_path: ...
  joint:
    - name: joint1
      gear_ratio: ...
      sign: ...
      offset: ...
```

---

## Timing

- Runtime loop: ~250 Hz  
- MuJoCo:
  - same dt OR  
  - substeps (e.g. 4× smaller dt)  

---

## Testing

### Must pass:

1. enable / disable  
2. hold position with gravity comp  
3. step response  
4. gain update online  
5. watchdog timeout  

### Nice-to-have (later):
- delay injection  
- noise  
- fault simulation  

---

## Out of Scope (Phase 2)

- Cartesian impedance  
- contact simulation  
- RL integration  
- advanced motor physics  
- multi-robot support  

---

## Deliverable

At the end of Phase 2:

```python
# SAME CODE
robot = get_yam_robot(channel="can0")   # real
robot = get_yam_robot(channel="vcan0")  # sim
```

Both should:
- behave similarly  
- support impedance control  
- support gain tuning  

---

## Next Steps After Phase 2

### Phase 2.5 — Real Robot Validation
- Run same tests on real hardware  
- Compare:
  - tracking  
  - stability  
  - gain sensitivity  

---

### Phase 3 — Generalization

Extract reusable core:

dmrt-core/
  runtime
  transport
  protocol
  sim

Add support for:
- Piper  
- other DM CAN robots  

---

## Key Rule

> Phase 2 is successful when the simulator behaves like a robot, not like a physics demo.

---

## Notes for Implementation

- Keep everything deterministic first  
- Do not over-engineer physics  
- Focus on control loop correctness  
- Debug transmission mapping carefully (most common failure)

---

**End of Phase 2 Plan**
