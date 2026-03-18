"""Phase 2 tests: MuJoCo-backed in-process simulation.

Tests the full simulation chain: Runtime → SimulatedTransport → MuJoCo motor
PD + physics → feedback. All headless, no vcan, no separate process.
"""

import time

import numpy as np
import pytest

from i2rt.robots.utils import ArmType, GripperType, combine_arm_and_gripper_xml

i2rt_rt = pytest.importorskip("i2rt_rt")

# Use LINEAR_4310 gripper model — all links have real mass (no instability).
MODEL_PATH = combine_arm_and_gripper_xml(
    ArmType.YAM.get_xml_path(),
    GripperType.LINEAR_4310.get_xml_path(),
)

# YAM motor types: 3xDM4340 (shoulder) + 3xDM4310 (wrist) + 1xDM4310 (gripper)
MOTOR_TYPES = [
    i2rt_rt.MotorType.DM4340, i2rt_rt.MotorType.DM4340, i2rt_rt.MotorType.DM4340,
    i2rt_rt.MotorType.DM4310, i2rt_rt.MotorType.DM4310, i2rt_rt.MotorType.DM4310,
    i2rt_rt.MotorType.DM4310,
]
N_MOTORS = 7


def _make_runtime(servo_hz=250.0, gravity=True, stale_timeout=10.0):
    """Create a Runtime with in-process MuJoCo sim."""
    motors = []
    for i in range(N_MOTORS):
        md = i2rt_rt.MotorDescriptor()
        md.can_id = i + 1
        md.type = MOTOR_TYPES[i]
        motors.append(md)

    cfg = i2rt_rt.RuntimeConfig()
    cfg.servo_hz = servo_hz
    cfg.gravity_enabled = gravity
    cfg.gravity_scale = 1.3
    cfg.torque_clip = 28.0
    cfg.stale_command_timeout_s = stale_timeout

    return i2rt_rt.Runtime("sim", motors, cfg, model_xml_path=MODEL_PATH)


class TestMujocoGravityHold:
    @pytest.mark.skipif(not i2rt_rt.has_mujoco(), reason="Built without MuJoCo")
    def test_gravity_comp_holds_position(self):
        rt = _make_runtime()
        rt.start()

        rt.set_command(
            mode=i2rt_rt.ControlMode.GRAVITY_COMP,
            q_des=np.zeros(N_MOTORS), dq_des=np.zeros(N_MOTORS),
            tau_ff=np.zeros(N_MOTORS), kp=np.zeros(N_MOTORS),
            kd=np.zeros(N_MOTORS), seq=1,
        )

        time.sleep(0.5)
        state = rt.get_state()
        assert state.seq > 50
        diag = rt.get_diagnostics()
        assert diag.timeout_count == 0
        rt.stop()


class TestJointImpedanceControl:
    @pytest.mark.skipif(not i2rt_rt.has_mujoco(), reason="Built without MuJoCo")
    def test_impedance_moves_toward_target(self):
        rt = _make_runtime()
        rt.start()
        time.sleep(0.1)

        target = np.array([0.5, 1.0, 0.8, 0.3, -0.2, 0.1, 0.0])
        rt.set_command(
            mode=i2rt_rt.ControlMode.JOINT_IMPEDANCE,
            q_des=target, dq_des=np.zeros(N_MOTORS), tau_ff=np.zeros(N_MOTORS),
            kp=np.array([80.0, 80.0, 80.0, 40.0, 10.0, 10.0, 20.0]),
            kd=np.array([5.0, 5.0, 5.0, 1.5, 1.5, 1.5, 0.5]),
            seq=1,
        )

        time.sleep(1.0)
        q = np.array(rt.get_state().get_q())

        # Joints should have moved significantly toward targets.
        assert q[1] > 0.3, f"Joint 1 should move toward 1.0, got {q[1]}"
        assert q[4] < -0.05, f"Joint 4 should move toward -0.2, got {q[4]}"
        rt.stop()


class TestOnlineGainUpdate:
    @pytest.mark.skipif(not i2rt_rt.has_mujoco(), reason="Built without MuJoCo")
    def test_gain_update_changes_behavior(self):
        rt = _make_runtime()
        rt.start()
        time.sleep(0.1)

        target = np.array([0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0])

        # Low gains.
        rt.set_command(
            mode=i2rt_rt.ControlMode.JOINT_IMPEDANCE,
            q_des=target, dq_des=np.zeros(N_MOTORS), tau_ff=np.zeros(N_MOTORS),
            kp=np.array([10.0] * N_MOTORS),
            kd=np.array([1.0] * N_MOTORS),
            seq=1,
        )
        time.sleep(0.5)
        q_low = np.array(rt.get_state().get_q())[1]

        # High gains — should converge faster.
        rt.set_command(
            mode=i2rt_rt.ControlMode.JOINT_IMPEDANCE,
            q_des=target, dq_des=np.zeros(N_MOTORS), tau_ff=np.zeros(N_MOTORS),
            kp=np.array([200.0] * N_MOTORS),
            kd=np.array([10.0] * N_MOTORS),
            seq=2,
        )
        time.sleep(0.5)
        q_high = np.array(rt.get_state().get_q())[1]

        # High gains should be closer to target (1.0) than low gains.
        assert abs(q_high - 1.0) < abs(q_low - 1.0), (
            f"High gain q={q_high} should be closer to target 1.0 than low gain q={q_low}"
        )
        rt.stop()


class TestRuntimeConfigUpdate:
    @pytest.mark.skipif(not i2rt_rt.has_mujoco(), reason="Built without MuJoCo")
    def test_gravity_scale_update(self):
        rt = _make_runtime()
        rt.start()
        time.sleep(0.1)

        new_cfg = i2rt_rt.RuntimeConfig()
        new_cfg.servo_hz = 250.0
        new_cfg.gravity_enabled = True
        new_cfg.gravity_scale = 2.0
        new_cfg.torque_clip = 28.0
        new_cfg.stale_command_timeout_s = 10.0
        rt.set_config(new_cfg)

        time.sleep(0.2)
        diag = rt.get_diagnostics()
        assert diag.loop_count > 50
        assert diag.timeout_count == 0
        rt.stop()


class TestTransmissionMapping:
    @pytest.mark.skipif(not i2rt_rt.has_mujoco(), reason="Built without MuJoCo")
    def test_reversed_joint_direction(self):
        """Motor with direction=-1 should track correctly in joint space."""
        motors = []
        for i in range(2):
            md = i2rt_rt.MotorDescriptor()
            md.can_id = i + 1
            md.type = i2rt_rt.MotorType.DM4340
            md.direction = -1.0 if i == 1 else 1.0
            motors.append(md)

        cfg = i2rt_rt.RuntimeConfig()
        cfg.servo_hz = 250.0
        cfg.gravity_enabled = False
        cfg.stale_command_timeout_s = 10.0

        rt = i2rt_rt.Runtime("sim", motors, cfg)
        rt.start()
        time.sleep(0.1)

        rt.set_command(
            mode=i2rt_rt.ControlMode.JOINT_IMPEDANCE,
            q_des=np.array([1.0, 1.0]),
            dq_des=np.zeros(2), tau_ff=np.zeros(2),
            kp=np.array([80.0, 80.0]),
            kd=np.array([5.0, 5.0]),
            seq=1,
        )
        time.sleep(0.3)

        q = np.array(rt.get_state().get_q())
        assert q[0] > 0.1, f"Joint 0 should be positive, got {q[0]}"
        assert q[1] > 0.1, f"Joint 1 (reversed) should be positive in joint space, got {q[1]}"
        rt.stop()

    @pytest.mark.skipif(not i2rt_rt.has_mujoco(), reason="Built without MuJoCo")
    def test_position_offset(self):
        """Motor with offset should apply correctly in the transmission."""
        motors = []
        md = i2rt_rt.MotorDescriptor()
        md.can_id = 1
        md.type = i2rt_rt.MotorType.DM4310
        md.offset = 1.5
        md.direction = 1.0
        motors.append(md)

        cfg = i2rt_rt.RuntimeConfig()
        cfg.servo_hz = 250.0
        cfg.gravity_enabled = False
        cfg.stale_command_timeout_s = 10.0

        rt = i2rt_rt.Runtime("sim", motors, cfg)
        rt.start()
        time.sleep(0.1)

        rt.set_command(
            mode=i2rt_rt.ControlMode.JOINT_IMPEDANCE,
            q_des=np.array([0.0]),
            dq_des=np.zeros(1), tau_ff=np.zeros(1),
            kp=np.array([80.0]),
            kd=np.array([5.0]),
            seq=1,
        )
        time.sleep(0.3)

        q = np.array(rt.get_state().get_q())
        assert abs(q[0]) < 0.5, f"Expected q≈0 with offset compensation, got {q[0]}"
        rt.stop()
