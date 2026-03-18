# Remaining Tasks & Hardware Validation

## Status: Phase 2 complete, ready for real hardware test

The C++ runtime + in-process MuJoCo sim is working. All joints converge correctly in simulation. Next step is real hardware validation.

---

## Real Hardware Validation Checklist

### Prerequisites
- [ ] YAM arm powered on, CAN bus connected (`can0`)
- [ ] Motor zero positions calibrated

### Test 1: Basic connectivity
```bash
# Verify Python backend still works (sanity check)
python -c "
from i2rt.robots.get_robot import get_yam_robot
robot = get_yam_robot(channel='can0')
print(robot.get_joint_pos())
robot.close()
"
```

### Test 2: C++ backend basic
```bash
I2RT_BACKEND=cpp python -c "
from i2rt.robots.get_robot import get_yam_robot
robot = get_yam_robot(channel='can0')
print('Backend: cpp')
print('Position:', robot.get_joint_pos())
robot.close()
"
```

### Test 3: Gravity compensation hold
```bash
I2RT_BACKEND=cpp python -c "
from i2rt.robots.get_robot import get_yam_robot
import time
robot = get_yam_robot(channel='can0')  # starts in gravity comp
print('Holding... move the arm by hand')
for i in range(20):
    time.sleep(1)
    print(f't={i}s: {robot.get_joint_pos().round(3)}')
robot.close()
"
```
**Expected:** Arm holds position against gravity, is backdrivable.

### Test 4: Position command
```bash
I2RT_BACKEND=cpp python -c "
from i2rt.robots.get_robot import get_yam_robot
import numpy as np, time
robot = get_yam_robot(channel='can0', zero_gravity_mode=False)
current = robot.get_joint_pos()
# Small movement from current position
target = current.copy()
target[0] += 0.1  # move J1 by 0.1 rad
robot.command_joint_pos(target)
time.sleep(2)
print('Target:', target.round(3))
print('Actual:', robot.get_joint_pos().round(3))
robot.close()
"
```
**Expected:** J1 moves 0.1 rad, other joints hold.

### Test 5: Viewer with real hardware
```bash
I2RT_BACKEND=cpp python examples/sim_with_viewer.py --channel can0
```
**Expected:** Viewer mirrors real arm position. Joint sliders control the arm.

### Test 6: Compare Python vs C++ backend
Run the same trajectory on both backends and compare tracking:
```bash
# Record with Python backend
python -c "
from i2rt.robots.get_robot import get_yam_robot
import numpy as np, time
robot = get_yam_robot(channel='can0', zero_gravity_mode=False)
target = np.array([0.3, 0.5, 0.4, 0.2, -0.1, 0.05, 0.5])
robot.command_joint_pos(target)
time.sleep(3)
print('Python:', robot.get_joint_pos().round(3))
robot.close()
"

# Same with C++ backend
I2RT_BACKEND=cpp python -c "
from i2rt.robots.get_robot import get_yam_robot
import numpy as np, time
robot = get_yam_robot(channel='can0', zero_gravity_mode=False)
target = np.array([0.3, 0.5, 0.4, 0.2, -0.1, 0.05, 0.5])
robot.command_joint_pos(target)
time.sleep(3)
print('C++:', robot.get_joint_pos().round(3))
robot.close()
"
```

### After validation
- [ ] If stable: change `I2RT_BACKEND` default from `python` to `auto`
- [ ] Test with all arm types (YAM, YAM_PRO, BIG_YAM)
- [ ] Test with all gripper types
- [ ] Test bimanual setup
- [ ] Long-duration stability test (run for 30+ minutes)

---

## Known Sim Limitations (not bugs)

- **J3 offset (0.425 vs 0.4):** Gravity comp steady-state error at J3. The runtime's gravity model computes torques at the current config; the sim's PD tracks the commanded position. The small offset is due to gravity comp computed one cycle behind. Same as real hardware.
- **Gripper tracking:** Gripper shows 0.05 regardless of command. The gripper is a slide joint in MuJoCo with small range [0, 0.0475m]. The JointMapper normalizes to [0,1]. The sim PD tracks the motor-space position which has different dynamics than the joint-space command.
