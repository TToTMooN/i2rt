"""Test the C++ runtime via the Python compatibility layer."""

import time

import numpy as np
import pytest

i2rt_rt = pytest.importorskip("i2rt_rt")


class TestCppRuntime:
    """Test the C++ Runtime directly from Python."""

    def _make_runtime(self, n_joints=3, servo_hz=100.0):
        motors = []
        for i in range(n_joints):
            md = i2rt_rt.MotorDescriptor()
            md.can_id = i + 1
            md.type = i2rt_rt.MotorType.DM4310
            motors.append(md)

        cfg = i2rt_rt.RuntimeConfig()
        cfg.servo_hz = servo_hz
        cfg.gravity_enabled = False
        cfg.stale_command_timeout_s = 10.0

        return i2rt_rt.Runtime("sim", motors, cfg)

    def test_start_stop(self):
        rt = self._make_runtime()
        assert not rt.is_running()
        assert rt.start()
        assert rt.is_running()
        time.sleep(0.1)
        rt.stop()
        assert not rt.is_running()

    def test_state_advances(self):
        rt = self._make_runtime()
        rt.start()
        time.sleep(0.15)
        state = rt.get_state()
        assert state.seq > 0
        assert state.n_joints == 3
        q = state.get_q()
        assert len(q) == 3
        rt.stop()

    def test_command_affects_state(self):
        rt = self._make_runtime()
        rt.start()
        time.sleep(0.1)

        rt.set_command(
            mode=i2rt_rt.ControlMode.JOINT_IMPEDANCE,
            q_des=np.array([2.0, -1.0, 0.5]),
            dq_des=np.zeros(3),
            tau_ff=np.zeros(3),
            kp=np.array([80.0, 80.0, 80.0]),
            kd=np.array([2.0, 2.0, 2.0]),
            seq=1,
        )

        time.sleep(0.3)
        state = rt.get_state()
        q = np.array(state.get_q())
        # Simulated transport moves 10% per cycle toward target.
        # After many cycles, should be significantly toward target.
        assert q[0] > 0.5, f"Expected q[0] > 0.5, got {q[0]}"
        assert q[1] < -0.2, f"Expected q[1] < -0.2, got {q[1]}"
        rt.stop()

    def test_diagnostics(self):
        rt = self._make_runtime(servo_hz=200.0)
        rt.start()
        time.sleep(0.2)
        diag = rt.get_diagnostics()
        assert diag.loop_count > 10
        assert diag.state_count > 0
        assert diag.mean_loop_ms > 0
        rt.stop()

    def test_config_update(self):
        rt = self._make_runtime(servo_hz=50.0)
        rt.start()
        time.sleep(0.2)

        cfg = i2rt_rt.RuntimeConfig()
        cfg.servo_hz = 200.0
        cfg.gravity_enabled = False
        cfg.stale_command_timeout_s = 10.0
        rt.set_config(cfg)

        time.sleep(0.2)
        diag = rt.get_diagnostics()
        # Should have run many loops
        assert diag.loop_count > 20
        rt.stop()


class TestCppMotorChainBackend:
    """Test the CppMotorChainBackend compatibility layer."""

    def test_import_and_basic_usage(self):
        from i2rt.rt.api import CppMotorChainBackend

        motor_list = [[1, "DM4310"], [2, "DM4310"], [3, "DM4310"]]
        offsets = np.zeros(3)
        directions = np.ones(3)

        backend = CppMotorChainBackend(
            motor_list=motor_list,
            motor_offset=offsets,
            motor_direction=directions,
            channel="sim",
            start_thread=True,
        )

        assert len(backend) == 3
        assert backend.running

        # Read states
        states = backend.read_states()
        assert len(states) == 3
        assert states[0].error_code == "0x1"

        # Set commands
        states = backend.set_commands(
            torques=np.zeros(3),
            pos=np.array([1.0, 0.5, -0.3]),
            kp=np.array([80.0, 80.0, 80.0]),
            kd=np.array([2.0, 2.0, 2.0]),
        )
        assert len(states) == 3

        time.sleep(0.2)

        # Check positions moved
        states = backend.read_states()
        positions = [s.pos for s in states]
        assert positions[0] > 0.1, f"Expected movement, got {positions[0]}"

        # Diagnostics
        diag = backend.get_diagnostics()
        assert diag["loop_count"] > 0

        backend.close()
        assert not backend.running
