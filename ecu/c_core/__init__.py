"""Embedded C99 core primitives (CRC-8 SAE J1850, fault debouncing)."""

from ecu.c_core.c_bridge import (
    DebounceController,
    crc8_sae_j1850,
    crc8_sae_j1850_py,
    is_c_backend_active,
)

__all__ = [
    "DebounceController",
    "crc8_sae_j1850",
    "crc8_sae_j1850_py",
    "is_c_backend_active",
]
