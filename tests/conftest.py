"""Shared test fixtures for i2rt tests."""

import os
import shutil
import subprocess
import time

import pytest


def _vcan_available() -> bool:
    """Check if vcan0 interface exists."""
    try:
        result = subprocess.run(["ip", "link", "show", "vcan0"],
                                capture_output=True, timeout=5)
        return result.returncode == 0
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return False


def _find_dm_sim_server() -> str | None:
    """Find the dm_sim_server binary in common build locations."""
    candidates = [
        os.path.join(os.path.dirname(__file__), "..", "build", "tests", "dm_sim_server"),
        os.path.join(os.path.dirname(__file__), "..", "build", "dm_sim_server"),
    ]
    for path in candidates:
        if os.path.isfile(path) and os.access(path, os.X_OK):
            return os.path.abspath(path)
    # Also try PATH.
    return shutil.which("dm_sim_server")


@pytest.fixture
def vcan_sim_server():
    """Fixture that launches dm_sim_server on vcan0 for the duration of the test.

    Yields the subprocess.Popen object. Automatically stops on teardown.
    Skips if vcan0 is not available or dm_sim_server binary not found.
    """
    if not _vcan_available():
        pytest.skip("vcan0 interface not available")

    binary = _find_dm_sim_server()
    if binary is None:
        pytest.skip("dm_sim_server binary not found (build with -DI2RT_BUILD_TESTS=ON)")

    proc = subprocess.Popen(
        [binary, "--channel", "vcan0", "--motors", "7", "--sim-hz", "1000"],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )

    # Give the server time to bind the socket.
    time.sleep(0.2)

    if proc.poll() is not None:
        stdout = proc.stdout.read().decode() if proc.stdout else ""
        stderr = proc.stderr.read().decode() if proc.stderr else ""
        pytest.skip(f"dm_sim_server failed to start: {stderr or stdout}")

    yield proc

    proc.terminate()
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()
