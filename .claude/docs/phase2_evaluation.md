# Phase 2 Evaluation & Improvements

## First Principles

1. **The simulator IS a motor** — from the runtime's perspective, vcan frames come from real DM hardware. The sim must respond with the exact same frame semantics.
2. **Transmission is sign + offset only** — DM motors report post-gear position/torque. There is no gear ratio at the protocol level. The mapping is `motor = joint * direction + offset` (pos) and `motor = joint * direction` (vel/tau). Getting this wrong is the #1 failure mode.
3. **The motor does PD internally** — a real DM motor receives `(q_des, dq_des, kp, kd, tau_ff)` and computes `tau = kp*(q_des - q) + kd*(dq_des - dq) + tau_ff` on-board. The simulator must replicate this.
4. **MuJoCo runs in joint space** — the simulator must transform motor-space MIT commands → joint-space torques → MuJoCo step → joint-space state → motor-space feedback.
5. **No Eigen** — we've used `std::array`/`std::vector` throughout. Stay consistent.
6. **No YAML config** — the transmission params (direction, offset) are already in `_ArmHWConfig`. Pass them to the simulator at startup.

## Key Improvements Over the Plan

### 1. Transmission model is simpler than planned
The plan mentions gear_ratio per joint. DM motors are direct-drive with internal gearing transparent at the protocol level. The only transmission params are:
- `direction`: +1 or -1 (sign flip)
- `offset`: position offset (multi-turn wrap compensation)

No gear ratio needed. Simplifies implementation significantly.

### 2. Don't use Eigen
The plan shows `Eigen::VectorXd` in signatures. We've been using `std::array<double, kMaxJoints>` and `std::span<double>` throughout. Keep it consistent — no new dependency.

### 3. Don't use YAML config
The plan suggests a YAML config file. The transmission params are already defined in Python (`_ArmHWConfig` in get_robot.py). Pass them as CLI args to dm_sim_server. This avoids a YAML parser dependency.

### 4. Motor PD computation must match hardware
The real DM motor computes:
```
tau_motor = kp * (q_des - q_actual) + kd * (dq_des - dq_actual) + tau_ff
```
ALL in motor space. The sim must do the same, then convert the resulting torque to joint space for MuJoCo.

### 5. Transmission mapping — the critical chain

**Receive MIT command (motor space):**
```
(pos_des_motor, vel_des_motor, kp, kd, tau_ff_motor) = decode_mit(can_frame)
```

**Compute motor PD (motor space):**
```
tau_motor = kp * (pos_des_motor - pos_actual_motor) + kd * (vel_des_motor - vel_actual_motor) + tau_ff_motor
```

**Transform motor → joint torque:**
```
tau_joint[i] = tau_motor * direction[i]
```

**Step MuJoCo with joint torques.**

**Read joint state from MuJoCo:**
```
q_joint, dq_joint = mujoco.data.qpos, mujoco.data.qvel
```

**Transform joint → motor state:**
```
pos_motor[i] = q_joint[i] * direction[i] + offset[i]
vel_motor[i] = dq_joint[i] * direction[i]
tau_motor[i] = tau_measured_joint[i] * direction[i]
```

**Encode feedback frame and send.**

### 6. MuJoCo substeps
At 250 Hz servo rate, a single MuJoCo step with dt=4ms may be too coarse for stability. Use 4 substeps at dt=1ms (matching MuJoCo defaults).

## Implementation Order
1. `YamMujocoPlant` — MuJoCo wrapper (load model, apply torque, step, read state)
2. `TransmissionModel` — simple sign+offset transform per motor
3. `MujocoSimBackend` — pluggable backend for dm_sim_server
4. Wire into dm_sim_server with `--mujoco-xml` flag
5. End-to-end test: `get_yam_robot(channel="vcan0")` with MuJoCo backend
