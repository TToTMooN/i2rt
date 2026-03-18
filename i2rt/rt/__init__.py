"""i2rt.rt — Python interface to the C++ real-time runtime.

The native extension ``i2rt_rt`` is optional.  When it is not installed
(e.g. pure-Python editable install without a C++ compiler), the
``NATIVE_AVAILABLE`` flag is ``False`` and the legacy Python backend is
used instead.
"""

import logging
import os

logger = logging.getLogger(__name__)

NATIVE_AVAILABLE: bool = False
_native_version: str = "unavailable"

try:
    import i2rt_rt as _native  # type: ignore[import-not-found]

    NATIVE_AVAILABLE = True
    _native_version = _native.version()
except ImportError:
    _native = None  # type: ignore[assignment]


def native_version() -> str:
    """Return the C++ extension version, or 'unavailable'."""
    return _native_version


def get_backend() -> str:
    """Return the backend selection: ``'python'`` or ``'cpp'``.

    Controlled by the ``I2RT_BACKEND`` environment variable:

    - ``python`` — force legacy Python backend.
    - ``cpp``    — force C++ backend; raises ImportError if unavailable.
    - ``auto``   — prefer C++ if available, fall back to Python with a log message.
    - (unset or empty) — **default is ``python``** until real hardware validation.
    """
    override = os.environ.get("I2RT_BACKEND", "").strip().lower()

    if override == "python":
        logger.info("I2RT_BACKEND=python — using legacy Python backend")
        return "python"

    if override == "cpp":
        if not NATIVE_AVAILABLE:
            raise ImportError(
                "I2RT_BACKEND=cpp requested but i2rt_rt native extension is not available. "
                "Install with: pip install -e '.[dev]' (requires C++ compiler and CMake)."
            )
        logger.info("I2RT_BACKEND=cpp — using C++ runtime backend (i2rt_rt %s)", _native_version)
        return "cpp"

    if override == "auto":
        if NATIVE_AVAILABLE:
            logger.info(
                "I2RT_BACKEND=auto — C++ runtime available (i2rt_rt %s), using cpp backend",
                _native_version,
            )
            return "cpp"
        else:
            logger.info(
                "I2RT_BACKEND=auto — C++ runtime NOT available, falling back to Python backend"
            )
            return "python"

    # Default (no env var set): use Python backend for safety.
    if override and override not in ("", "python", "cpp", "auto"):
        logger.warning("I2RT_BACKEND=%r not recognized; using default (python)", override)
    return "python"
