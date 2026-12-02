"""Virtual CAN bus abstraction, frame validation, and traffic logging."""

from can_network.bus import CANBusBackendError, CANBusManager, CANEndpoint, LoggedCANFrame
from can_network.frame import (
    MAX_CLASSICAL_CAN_DLC,
    MAX_STANDARD_CAN_ID,
    CANFrame,
    CANValidationError,
    FrameValidationResult,
    attach_e2e_crc8,
    validate_classical_frame_fields,
    validate_e2e_crc8,
)

__all__ = [
    "CANBusBackendError",
    "CANBusManager",
    "CANEndpoint",
    "CANFrame",
    "CANValidationError",
    "FrameValidationResult",
    "LoggedCANFrame",
    "MAX_CLASSICAL_CAN_DLC",
    "MAX_STANDARD_CAN_ID",
    "attach_e2e_crc8",
    "validate_classical_frame_fields",
    "validate_e2e_crc8",
]
