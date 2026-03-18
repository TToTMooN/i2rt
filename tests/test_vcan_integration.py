"""vcan integration tests — require vcan0 interface and dm_sim_server.

These tests are OPTIONAL in CI. They are automatically skipped if:
- vcan0 interface is not available
- dm_sim_server binary is not found

To run locally:
    sudo modprobe vcan
    sudo ip link add dev vcan0 type vcan
    sudo ip link set up vcan0
    pytest tests/test_vcan_integration.py -v
"""

import time

import numpy as np
import pytest

i2rt_rt = pytest.importorskip("i2rt_rt")


class TestVcanRuntime:
    """Test C++ runtime against dm_sim_server on vcan0."""

    def test_runtime_start_stop_on_vcan(self, vcan_sim_server):
        """Runtime can start and stop on vcan0 with simulated motors."""
        motors = []
        for i in range(6):
            md = i2rt_rt.MotorDescriptor()
            md.can_id = i + 1
            md.type = i2rt_rt.MotorType.DM4310
            motors.append(md)

        cfg = i2rt_rt.RuntimeConfig()
        cfg.servo_hz = 100.0
        cfg.gravity_enabled = False
        cfg.stale_command_timeout_s = 10.0

        rt = i2rt_rt.Runtime("vcan0", motors, cfg)
        assert rt.start()
        assert rt.is_running()

        time.sleep(0.3)

        state = rt.get_state()
        assert state.seq > 0
        assert state.n_joints == 6

        diag = rt.get_diagnostics()
        assert diag.loop_count > 10
        assert diag.timeout_count == 0, f"Unexpected timeouts: {diag.timeout_count}"

        rt.stop()
        assert not rt.is_running()

    def test_position_command_on_vcan(self, vcan_sim_server):
        """Position command should cause simulated motor to move."""
        motors = []
        for i in range(3):
            md = i2rt_rt.MotorDescriptor()
            md.can_id = i + 1
            md.type = i2rt_rt.MotorType.DM4310
            motors.append(md)

        cfg = i2rt_rt.RuntimeConfig()
        cfg.servo_hz = 100.0
        cfg.gravity_enabled = False
        cfg.stale_command_timeout_s = 10.0

        rt = i2rt_rt.Runtime("vcan0", motors, cfg)
        rt.start()
        time.sleep(0.1)

        # Command a position
        rt.set_command(
            mode=i2rt_rt.ControlMode.JOINT_IMPEDANCE,
            q_des=np.array([2.0, -1.0, 0.5]),
            dq_des=np.zeros(3),
            tau_ff=np.zeros(3),
            kp=np.array([80.0, 80.0, 80.0]),
            kd=np.array([2.0, 2.0, 2.0]),
            seq=1,
        )

        time.sleep(0.5)

        state = rt.get_state()
        q = np.array(state.get_q())
        # Motor should have moved toward target
        assert q[0] > 0.5, f"Expected q[0] > 0.5, got {q[0]}"

        rt.stop()


class TestVcanCppBackend:
    """Test CppMotorChainBackend on vcan0."""

    def test_backend_on_vcan(self, vcan_sim_server):
        """CppMotorChainBackend should work on vcan0."""
        from i2rt.rt.api import CppMotorChainBackend

        motor_list = [[i + 1, "DM4310"] for i in range(6)]

        backend = CppMotorChainBackend(
            motor_list=motor_list,
            motor_offset=np.zeros(6),
            motor_direction=np.ones(6),
            channel="vcan0",
            start_thread=True,
        )

        time.sleep(0.2)

        states = backend.read_states()
        assert len(states) == 6

        backend.close()
