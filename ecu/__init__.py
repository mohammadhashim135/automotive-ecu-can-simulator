"""Virtual ECU implementations, DTC storage, and Embedded C99 core."""

from __future__ import annotations

import importlib
from typing import Any

_LAZY_EXPORTS = {
    "BaseECU": ("ecu.base_ecu", "BaseECU"),
    "CANPayloadCodec": ("ecu.base_ecu", "CANPayloadCodec"),
    "ECUState": ("ecu.base_ecu", "ECUState"),
    "PeerMonitor": ("ecu.base_ecu", "PeerMonitor"),
    "BMSECU": ("ecu.bms_ecu", "BMSECU"),
    "DTCRecord": ("ecu.dtc", "DTCRecord"),
    "DTCStatusBit": ("ecu.dtc", "DTCStatusBit"),
    "DTCStore": ("ecu.dtc", "DTCStore"),
    "encode_sae_dtc_bytes": ("ecu.dtc", "encode_sae_dtc_bytes"),
    "EngineECU": ("ecu.engine_ecu", "EngineECU"),
    "TransmissionECU": ("ecu.tcu_ecu", "TransmissionECU"),
}

__all__ = list(_LAZY_EXPORTS.keys())


def __getattr__(name: str) -> Any:
    if name in _LAZY_EXPORTS:
        module_name, attr_name = _LAZY_EXPORTS[name]
        module = importlib.import_module(module_name)
        return getattr(module, attr_name)
    raise AttributeError(f"module 'ecu' has no attribute {name!r}")
