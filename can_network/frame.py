"""Classical 11-bit CAN frame abstraction and Data Link validation helpers."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import can

from ecu.c_core import crc8_sae_j1850

MAX_STANDARD_CAN_ID = 0x7FF
MAX_CLASSICAL_CAN_DLC = 8


class CANValidationError(ValueError):
    """Raised when a CAN frame violates Classical 11-bit CAN constraints."""


@dataclass(frozen=True)
class FrameValidationResult:
    """Result of validating a Classical CAN frame and optional E2E protection."""

    valid: bool
    reason: str = "OK"
    crc_expected: Optional[int] = None
    crc_actual: Optional[int] = None


@dataclass(frozen=True)
class CANFrame:
    """Immutable representation of a Classical Standard-ID (11-bit) CAN frame."""

    arbitration_id: int
    data: bytes
    timestamp_ms: float = 0.0
    source: str = ""
    is_extended_id: bool = False
    is_fd: bool = False

    def __post_init__(self) -> None:
        validate_classical_frame_fields(
            arbitration_id=self.arbitration_id,
            data=self.data,
            is_extended_id=self.is_extended_id,
            is_fd=self.is_fd,
        )

    @property
    def dlc(self) -> int:
        return len(self.data)

    def to_python_can(self) -> can.Message:
        """Convert to a `python-can` `Message`."""
        return can.Message(
            arbitration_id=self.arbitration_id,
            data=self.data,
            dlc=self.dlc,
            is_extended_id=False,
            is_fd=False,
            timestamp=self.timestamp_ms / 1000.0,
        )

    @classmethod
    def from_python_can(
        cls, msg: can.Message, timestamp_ms: Optional[float] = None, source: str = ""
    ) -> "CANFrame":
        """Construct a `CANFrame` from a `python-can` `Message`, enforcing Classical CAN."""
        ts_ms = timestamp_ms if timestamp_ms is not None else float(msg.timestamp or 0.0) * 1000.0
        return cls(
            arbitration_id=int(msg.arbitration_id),
            data=bytes(msg.data),
            timestamp_ms=ts_ms,
            source=source,
            is_extended_id=bool(msg.is_extended_id),
            is_fd=bool(getattr(msg, "is_fd", False)),
        )

    def format_hex(self) -> str:
        """Format frame as `0xID [DLC] BB BB ...` for logging and UI."""
        payload = " ".join(f"{b:02X}" for b in self.data)
        return f"0x{self.arbitration_id:03X} [{self.dlc}] {payload}"


def validate_classical_frame_fields(
    arbitration_id: int,
    data: bytes,
    is_extended_id: bool = False,
    is_fd: bool = False,
) -> None:
    """Validate Standard 11-bit Classical CAN frame invariants."""
    if is_extended_id:
        raise CANValidationError(
            f"Extended 29-bit CAN IDs are not supported (got ID 0x{arbitration_id:X})."
        )
    if is_fd:
        raise CANValidationError("CAN FD frames are not supported; Classical CAN (<=8 bytes) only.")
    if not (0 <= arbitration_id <= MAX_STANDARD_CAN_ID):
        raise CANValidationError(
            f"Standard CAN ID out of 11-bit range [0x000, 0x7FF]: 0x{arbitration_id:X}"
        )
    if len(data) > MAX_CLASSICAL_CAN_DLC:
        raise CANValidationError(
            f"Classical CAN DLC exceeds {MAX_CLASSICAL_CAN_DLC} bytes: {len(data)}"
        )


def attach_e2e_crc8(payload: bytes, crc_byte_index: int = 7) -> bytes:
    """Compute SAE J1850 CRC-8 over bytes excluding `crc_byte_index` and write it into the 8-byte frame."""
    if len(payload) != MAX_CLASSICAL_CAN_DLC:
        raise CANValidationError(
            f"E2E CRC-8 requires an 8-byte Classical CAN payload, got {len(payload)} bytes."
        )
    if not (0 <= crc_byte_index < MAX_CLASSICAL_CAN_DLC):
        raise ValueError(f"crc_byte_index must be in 0..7, got {crc_byte_index}")

    buf = bytearray(payload)
    protected = bytes(b for idx, b in enumerate(buf) if idx != crc_byte_index)
    buf[crc_byte_index] = crc8_sae_j1850(protected)
    return bytes(buf)


def validate_e2e_crc8(
    frame: CANFrame, crc_byte_index: int = 7, expected_dlc: int = MAX_CLASSICAL_CAN_DLC
) -> FrameValidationResult:
    """Verify DLC and SAE J1850 CRC-8 integrity of an application CAN frame."""
    if frame.dlc != expected_dlc:
        return FrameValidationResult(
            valid=False,
            reason=f"Invalid DLC: expected {expected_dlc}, got {frame.dlc}",
        )
    protected = bytes(b for idx, b in enumerate(frame.data) if idx != crc_byte_index)
    expected_crc = crc8_sae_j1850(protected)
    actual_crc = frame.data[crc_byte_index]
    if actual_crc != expected_crc:
        return FrameValidationResult(
            valid=False,
            reason=f"CRC-8 mismatch: expected 0x{expected_crc:02X}, got 0x{actual_crc:02X}",
            crc_expected=expected_crc,
            crc_actual=actual_crc,
        )
    return FrameValidationResult(
        valid=True,
        reason="OK",
        crc_expected=expected_crc,
        crc_actual=actual_crc,
    )
