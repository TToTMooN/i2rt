"""i2rt.rt.api — High-level Python API for the C++ runtime.

Provides ``CppMotorChainBackend`` which implements the same ``MotorChain``
protocol as ``DMChainCanInterface``, delegating to the C++ runtime.
"""

from __future__ import annotations

import logging
import os
import threading
import time
from typing import TYPE_CHECKING, List, Optional

import numpy as np

from i2rt.rt import NATIVE_AVAILABLE

if TYPE_CHECKING:
    pass

logger = logging.getLogger(__name__)


def _get_native():
    """Import the native module, raising a clear error if unavailable."""
    if not NATIVE_AVAILABLE:
        raise ImportError(
            "i2rt_rt native extension is not available. "
            "Install with: pip install -e '.[dev]' (requires C++ compiler and CMake)"
        )
    import i2rt_rt
    return i2rt_rt


# Map Python motor type strings to C++ enum values.
_MOTOR_TYPE_MAP = None


def _motor_type_str_to_enum(motor_type_str: str):
    """Convert a Python motor type string to the C++ MotorType enum."""
    global _MOTOR_TYPE_MAP
    if _MOTOR_TYPE_MAP is None:
        rt = _get_native()
        _MOTOR_TYPE_MAP = {
            "DM4310": rt.MotorType.DM4310,
            "DM4310V": rt.MotorType.DM4310V,
            "DM4340": rt.MotorType.DM4340,
            "DM6248": rt.MotorType.DM6248,
            "DM3507": rt.MotorType.DM3507,
            "DM8009": rt.MotorType.DM8009,
        }
    return _MOTOR_TYPE_MAP[motor_type_str]


class CppMotorChainBackend:
    """Drop-in replacement for DMChainCanInterface using the C++ runtime.

    Implements the MotorChain protocol (set_commands, read_states, close, etc.)
    so MotorChainRobot can use it without changes.
    """

    def __init__(
        self,
        motor_list: list,
        motor_offset: np.ndarray,
        motor_direction: np.ndarray,
        channel: str = "can0",
        start_thread: bool = True,
        motor_chain_name: str = "default_motor_chain",
        model_xml_path: str = "",
        runtime_config: Optional[dict] = None,
        joint_limits: Optional[np.ndarray] = None,
    ) -> None:
        rt = _get_native()

        self.channel = channel
        self.motor_list = motor_list
        self.motor_offset = np.array(motor_offset)
        self.motor_direction = np.array(motor_direction)
        self._n_motors = len(motor_list)

        # Build motor descriptors for C++ runtime.
        motors = []
        for i, (can_id, motor_type_str) in enumerate(motor_list):
            md = rt.MotorDescriptor()
            md.can_id = can_id
            md.type = _motor_type_str_to_enum(motor_type_str)
            md.offset = float(motor_offset[i])
            md.direction = float(motor_direction[i])
            motors.append(md)

        # Build config.
        cfg = rt.RuntimeConfig()
        if runtime_config:
            for k, v in runtime_config.items():
                if hasattr(cfg, k):
                    setattr(cfg, k, v)

        # Joint limits.
        jl = []
        if joint_limits is not None:
            for row in joint_limits:
                jl.append([float(row[0]), float(row[1])])

        # Create runtime.
        self._runtime = rt.Runtime(
            channel=channel,
            motors=motors,
            config=cfg,
            joint_limits=jl,
            model_xml_path=model_xml_path,
        )

        self._rt_mod = rt
        self.running = False
        self.state = None
        self.state_lock = threading.Lock()
        self.command_lock = threading.Lock()
        self.start_thread_flag = start_thread
        self.same_bus_device_driver = None  # compatibility

        # Command sequence counter.
        self._cmd_seq = 0

        if start_thread:
            self.start_thread()

    def __len__(self) -> int:
        return self._n_motors

    def __repr__(self) -> str:
        return f"CppMotorChainBackend(channel={self.channel})"

    def start_thread(self) -> None:
        """Start the C++ servo loop."""
        if not self.running:
            self._runtime.start()
            self.running = True
            # Wait for first valid state from the servo loop.
            time.sleep(0.1)
            self._update_state_from_runtime()
            if self.state:
                logger.info("CppMotorChainBackend: started, positions=%s",
                            [f"{s.pos:.3f}" for s in self.state])

    def _update_state_from_runtime(self) -> None:
        """Pull latest state from C++ runtime into Python-compatible format."""
        from i2rt.motor_drivers.utils import MotorInfo

        state = self._runtime.get_state()
        q = np.array(state.get_q())
        dq = np.array(state.get_dq())
        tau = np.array(state.get_tau_meas())
        temp_mos = np.array(state.get_temp_mos())
        temp_rotor = np.array(state.get_temp_rotor())

        motor_infos = []
        timestamp = state.monotonic_time_sec
        for i in range(self._n_motors):
            motor_infos.append(
                MotorInfo(
                    id=self.motor_list[i][0],
                    error_code="0x1",
                    target_torque=0.0,
                    vel=float(dq[i]),
                    eff=float(tau[i]),
                    pos=float(q[i]),
                    temp_rotor=float(temp_rotor[i]),
                    temp_mos=float(temp_mos[i]),
                    timestamp=timestamp,
                )
            )

        with self.state_lock:
            self.state = motor_infos

    def read_states(self, torques: Optional[np.ndarray] = None) -> list:
        """Read current motor states (compatible with DMChainCanInterface)."""
        self._update_state_from_runtime()
        with self.state_lock:
            return list(self.state)

    def set_commands(
        self,
        torques: np.ndarray,
        pos: Optional[np.ndarray] = None,
        vel: Optional[np.ndarray] = None,
        kp: Optional[np.ndarray] = None,
        kd: Optional[np.ndarray] = None,
        get_state: bool = True,
    ) -> list:
        """Set motor commands (compatible with DMChainCanInterface)."""
        rt = self._rt_mod

        self._cmd_seq += 1

        q_des = pos if pos is not None else np.zeros(self._n_motors)
        dq_des = vel if vel is not None else np.zeros(self._n_motors)
        tau_ff = torques
        kp_arr = kp if kp is not None else np.zeros(self._n_motors)
        kd_arr = kd if kd is not None else np.zeros(self._n_motors)

        # Determine mode: if kp/kd are all zero and torque is zero, it's zero torque.
        # If kp/kd are non-zero, it's joint impedance.
        has_gains = np.any(kp_arr > 0) or np.any(kd_arr > 0)
        has_torque = np.any(np.abs(tau_ff) > 0)

        if has_gains:
            mode = rt.ControlMode.JOINT_IMPEDANCE
        elif has_torque:
            mode = rt.ControlMode.MIT_PASSTHROUGH
        else:
            mode = rt.ControlMode.ZERO_TORQUE

        self._runtime.set_command(
            mode=mode,
            q_des=q_des.astype(np.float64),
            dq_des=dq_des.astype(np.float64),
            tau_ff=tau_ff.astype(np.float64),
            kp=kp_arr.astype(np.float64),
            kd=kd_arr.astype(np.float64),
            seq=self._cmd_seq,
        )

        if get_state:
            return self.read_states(torques=torques)
        return []

    def get_same_bus_device_states(self):
        return None

    def close(self) -> None:
        """Stop the C++ runtime."""
        if self.running:
            self._runtime.stop()
            self.running = False

    def get_diagnostics(self) -> dict:
        """Get runtime diagnostics (new API, not in legacy interface)."""
        diag = self._runtime.get_diagnostics()
        return {
            "loop_count": diag.loop_count,
            "command_count": diag.command_count,
            "state_count": diag.state_count,
            "timeout_count": diag.timeout_count,
            "overrun_count": diag.overrun_count,
            "stale_cmd_count": diag.stale_cmd_count,
            "last_loop_ms": diag.last_loop_ms,
            "max_loop_ms": diag.max_loop_ms,
            "mean_loop_ms": diag.mean_loop_ms,
        }
