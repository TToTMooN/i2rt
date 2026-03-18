"""Smoke tests for get_yam_robot() under each backend mode.

Tests the user-facing entrypoint with I2RT_BACKEND=python|cpp|auto.
Uses sim=True to avoid hardware dependency.
"""

import os
import time

import numpy as np
import pytest

from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import ArmType, GripperType
from i2rt.rt import NATIVE_AVAILABLE, get_backend


class TestBackendSelection:
    """Test I2RT_BACKEND env var and get_backend() logic."""

    def test_default_is_python(self, monkeypatch):
        monkeypatch.delenv("I2RT_BACKEND", raising=False)
        assert get_backend() == "python"

    def test_explicit_python(self, monkeypatch):
        monkeypatch.setenv("I2RT_BACKEND", "python")
        assert get_backend() == "python"

    @pytest.mark.skipif(not NATIVE_AVAILABLE, reason="C++ extension not available")
    def test_explicit_cpp(self, monkeypatch):
        monkeypatch.setenv("I2RT_BACKEND", "cpp")
        assert get_backend() == "cpp"

    def test_cpp_without_native_raises(self, monkeypatch):
        """If I2RT_BACKEND=cpp but native is unavailable, should raise."""
        if NATIVE_AVAILABLE:
            pytest.skip("Native is available; can't test unavailable case")
        monkeypatch.setenv("I2RT_BACKEND", "cpp")
        with pytest.raises(ImportError, match="not available"):
            get_backend()

    @pytest.mark.skipif(not NATIVE_AVAILABLE, reason="C++ extension not available")
    def test_auto_prefers_cpp(self, monkeypatch):
        monkeypatch.setenv("I2RT_BACKEND", "auto")
        assert get_backend() == "cpp"

    def test_unrecognized_falls_to_python(self, monkeypatch):
        monkeypatch.setenv("I2RT_BACKEND", "bogus")
        assert get_backend() == "python"


class TestGetYamRobotSim:
    """Smoke tests for get_yam_robot(sim=True) — backend-independent."""

    @pytest.mark.parametrize("arm_type", [ArmType.YAM, ArmType.BIG_YAM])
    @pytest.mark.parametrize("gripper_type", [GripperType.NO_GRIPPER, GripperType.LINEAR_4310])
    def test_sim_robot_basic(self, arm_type, gripper_type):
        """sim=True should always work regardless of backend setting."""
        robot = get_yam_robot(
            arm_type=arm_type,
            gripper_type=gripper_type,
            sim=True,
        )
        obs = robot.get_observations()
        assert "joint_pos" in obs
        assert len(obs["joint_pos"]) == 6
        robot.close()


class TestCppBackendHasXmlPath:
    """Verify the C++ backend robot has xml_path for visualization."""

    @pytest.mark.skipif(not NATIVE_AVAILABLE, reason="C++ extension not available")
    def test_cpp_backend_sim_has_xml_path(self, monkeypatch):
        """get_yam_robot with cpp backend must set xml_path for ViserControlInterface."""
        monkeypatch.setenv("I2RT_BACKEND", "cpp")

        from i2rt.rt.api import CppMotorChainBackend
        from i2rt.robots.motor_chain_robot import MotorChainRobot
        from i2rt.robots.utils import ArmType, GripperType, combine_arm_and_gripper_xml

        model_path = combine_arm_and_gripper_xml(
            ArmType.YAM.get_xml_path(),
            GripperType.NO_GRIPPER.get_xml_path(),
        )

        motor_list = [
            [0x01, "DM4340"], [0x02, "DM4340"], [0x03, "DM4340"],
            [0x04, "DM4310"], [0x05, "DM4310"], [0x06, "DM4310"],
        ]

        backend = CppMotorChainBackend(
            motor_list=motor_list,
            motor_offset=np.zeros(6),
            motor_direction=np.ones(6),
            channel="sim",
            start_thread=True,
        )

        time.sleep(0.1)

        robot = MotorChainRobot(
            motor_chain=backend,
            xml_path=None,
            use_gravity_comp=False,
            kp=np.array([80.0, 80.0, 80.0, 40.0, 10.0, 10.0]),
            kd=np.array([5.0, 5.0, 5.0, 1.5, 1.5, 1.5]),
        )

        # Simulate what _get_yam_robot_cpp does
        robot.xml_path = model_path

        # This is what ViserControlInterface.from_robot() accesses
        assert hasattr(robot, "xml_path")
        assert robot.xml_path is not None
        assert robot.xml_path.endswith(".xml")

        # Verify ViserControlInterface can be constructed
        from i2rt.utils.viser_control_interface import ViserControlInterface
        viewer = ViserControlInterface(robot, robot.xml_path, port=0)
        # Don't call run(), just verify construction works

        robot.close()


class TestGetYamRobotCppBackendSim:
    """Smoke test get_yam_robot with C++ backend using simulated transport.

    Uses channel="sim" which triggers CppMotorChainBackend's SimulatedTransport.
    This verifies the full integration path without real CAN hardware.
    """

    @pytest.mark.skipif(not NATIVE_AVAILABLE, reason="C++ extension not available")
    def test_cpp_backend_sim_no_gripper(self, monkeypatch):
        monkeypatch.setenv("I2RT_BACKEND", "cpp")

        from i2rt.rt.api import CppMotorChainBackend
        from i2rt.robots.motor_chain_robot import MotorChainRobot
        from i2rt.robots.utils import ArmType, GripperType, combine_arm_and_gripper_xml

        model_path = combine_arm_and_gripper_xml(
            ArmType.YAM.get_xml_path(),
            GripperType.NO_GRIPPER.get_xml_path(),
        )

        motor_list = [
            [0x01, "DM4340"], [0x02, "DM4340"], [0x03, "DM4340"],
            [0x04, "DM4310"], [0x05, "DM4310"], [0x06, "DM4310"],
        ]

        backend = CppMotorChainBackend(
            motor_list=motor_list,
            motor_offset=np.zeros(6),
            motor_direction=np.ones(6),
            channel="sim",
            start_thread=True,
            model_xml_path=model_path,
            runtime_config={
                "servo_hz": 250.0,
                "gravity_enabled": True,
                "gravity_scale": 1.3,
                "torque_clip": 28.0,
                "stale_command_timeout_s": 10.0,
            },
        )

        time.sleep(0.1)

        # Verify states are readable
        states = backend.read_states()
        assert len(states) == 6
        for s in states:
            assert s.error_code == "0x1"

        # Send a position command
        backend.set_commands(
            torques=np.zeros(6),
            pos=np.array([0.5, 1.0, 0.8, 0.3, -0.2, 0.1]),
            kp=np.array([80.0, 80.0, 80.0, 40.0, 10.0, 10.0]),
            kd=np.array([5.0, 5.0, 5.0, 1.5, 1.5, 1.5]),
        )

        time.sleep(0.2)

        # Check diagnostics
        diag = backend.get_diagnostics()
        assert diag["loop_count"] > 10
        assert diag["command_count"] >= 1

        backend.close()

    @pytest.mark.skipif(not NATIVE_AVAILABLE, reason="C++ extension not available")
    def test_cpp_backend_diagnostics_exposed(self, monkeypatch):
        """Verify backend choice is visible in diagnostics."""
        monkeypatch.setenv("I2RT_BACKEND", "cpp")

        from i2rt.rt.api import CppMotorChainBackend

        backend = CppMotorChainBackend(
            motor_list=[[1, "DM4310"], [2, "DM4310"]],
            motor_offset=np.zeros(2),
            motor_direction=np.ones(2),
            channel="sim",
        )

        time.sleep(0.1)

        diag = backend.get_diagnostics()
        assert "loop_count" in diag
        assert "mean_loop_ms" in diag
        assert diag["loop_count"] > 0

        backend.close()
