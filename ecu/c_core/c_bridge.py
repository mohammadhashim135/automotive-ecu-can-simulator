"""ctypes bridge for the Embedded C99 `ecu_core` library with pure-Python fallback."""

from __future__ import annotations

import ctypes
import platform
from pathlib import Path
from typing import Optional

from config.logging_config import get_logger

_LOGGER = get_logger("c_bridge")
_C_CORE_DIR = Path(__file__).resolve().parent


class FaultDebounceStateC(ctypes.Structure):
    """Mirror of C struct `FaultDebounceState` in `ecu_core.h`."""

    _fields_ = [
        ("counter", ctypes.c_int16),
        ("threshold_fail", ctypes.c_int16),
        ("threshold_pass", ctypes.c_int16),
        ("step_up", ctypes.c_int16),
        ("step_down", ctypes.c_int16),
        ("active", ctypes.c_uint8),
        ("confirmed", ctypes.c_uint8),
    ]


def _candidate_library_names() -> list[str]:
    system = platform.system()
    if system == "Darwin":
        return ["libecu_core.dylib", "libecu_core.so"]
    if system == "Windows":
        return ["ecu_core.dll"]
    return ["libecu_core.so", "libecu_core.dylib"]


def _load_c_library() -> Optional[ctypes.CDLL]:
    for lib_name in _candidate_library_names():
        lib_path = _C_CORE_DIR / lib_name
        if lib_path.exists():
            try:
                lib = ctypes.CDLL(str(lib_path))
                lib.ecu_crc8_sae_j1850.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t]
                lib.ecu_crc8_sae_j1850.restype = ctypes.c_uint8

                lib.ecu_debounce_init.argtypes = [
                    ctypes.POINTER(FaultDebounceStateC),
                    ctypes.c_int16,
                    ctypes.c_int16,
                    ctypes.c_int16,
                    ctypes.c_int16,
                ]
                lib.ecu_debounce_init.restype = None

                lib.ecu_debounce_update.argtypes = [
                    ctypes.POINTER(FaultDebounceStateC),
                    ctypes.c_uint8,
                ]
                lib.ecu_debounce_update.restype = ctypes.c_uint8

                lib.ecu_debounce_clear.argtypes = [ctypes.POINTER(FaultDebounceStateC)]
                lib.ecu_debounce_clear.restype = None

                _LOGGER.debug("Loaded Embedded C core library from %s", lib_path)
                return lib
            except OSError as exc:
                _LOGGER.warning("Failed to load C library %s: %s", lib_path, exc)
    return None


_C_LIB: Optional[ctypes.CDLL] = _load_c_library()


def is_c_backend_active() -> bool:
    """Return True if the compiled GCC C99 shared library is loaded."""
    return _C_LIB is not None


def crc8_sae_j1850_py(data: bytes) -> int:
    """Pure-Python reference implementation of SAE J1850 CRC-8 (poly 0x1D)."""
    if not data:
        return 0x00
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x1D) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc ^ 0xFF


def crc8_sae_j1850(data: bytes) -> int:
    """Calculate SAE J1850 CRC-8 using the compiled C99 core when available."""
    if not data:
        return 0x00
    if _C_LIB is not None:
        buf = (ctypes.c_uint8 * len(data))(*data)
        return int(_C_LIB.ecu_crc8_sae_j1850(buf, len(data)))
    return crc8_sae_j1850_py(data)


class DebounceController:
    """Counter-based fault debounce controller backed by Embedded C99 (or Python fallback)."""

    def __init__(
        self,
        threshold_fail: int = 3,
        threshold_pass: int = -3,
        step_up: int = 1,
        step_down: int = 1,
    ) -> None:
        self.threshold_fail = threshold_fail if threshold_fail > 0 else 1
        self.threshold_pass = threshold_pass if threshold_pass < 0 else -1
        self.step_up = step_up if step_up > 0 else 1
        self.step_down = step_down if step_down > 0 else 1
        self._c_state: Optional[FaultDebounceStateC] = None

        if _C_LIB is not None:
            self._c_state = FaultDebounceStateC()
            _C_LIB.ecu_debounce_init(
                ctypes.byref(self._c_state),
                self.threshold_fail,
                self.threshold_pass,
                self.step_up,
                self.step_down,
            )
        else:
            self._counter = 0
            self._active = False
            self._confirmed = False

    def update(self, test_failed: bool) -> bool:
        """Advance debounce state by one evaluation cycle; returns active fault state."""
        if _C_LIB is not None and self._c_state is not None:
            result = _C_LIB.ecu_debounce_update(
                ctypes.byref(self._c_state), 1 if test_failed else 0
            )
            return bool(result)

        if test_failed:
            next_val = self._counter + self.step_up
            if next_val >= self.threshold_fail:
                self._counter = self.threshold_fail
                self._active = True
                self._confirmed = True
            else:
                self._counter = next_val
        else:
            next_val = self._counter - self.step_down
            if next_val <= self.threshold_pass:
                self._counter = self.threshold_pass
                self._active = False
            else:
                self._counter = next_val
        return self._active

    def clear(self) -> None:
        """Reset debounce counter and clear active/confirmed flags."""
        if _C_LIB is not None and self._c_state is not None:
            _C_LIB.ecu_debounce_clear(ctypes.byref(self._c_state))
        else:
            self._counter = 0
            self._active = False
            self._confirmed = False

    @property
    def counter(self) -> int:
        if self._c_state is not None:
            return int(self._c_state.counter)
        return self._counter

    @property
    def active(self) -> bool:
        if self._c_state is not None:
            return bool(self._c_state.active)
        return self._active

    @property
    def confirmed(self) -> bool:
        if self._c_state is not None:
            return bool(self._c_state.confirmed)
        return self._confirmed
