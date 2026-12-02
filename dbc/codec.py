"""DBC loading and CAN signal encoding/decoding powered by `cantools`."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List

import cantools

from can_network.frame import CANFrame
from config.logging_config import get_logger
from config.settings import DBC_DEFAULT_PATH

_LOGGER = get_logger("dbc_codec")


class DBCCodecError(ValueError):
    """Raised on DBC load failure, unknown CAN ID, or signal range violation."""


@dataclass(frozen=True)
class SignalSpec:
    """Metadata summary for a single DBC signal."""

    name: str
    start_bit: int
    length: int
    byte_order: str
    is_signed: bool
    scale: float
    offset: float
    minimum: float | None
    maximum: float | None
    unit: str


class DBCCodec:
    """Wraps `cantools.database.Database` for Classical CAN signal encoding/decoding."""

    def __init__(self, dbc_path: Path = DBC_DEFAULT_PATH) -> None:
        self.dbc_path = Path(dbc_path)
        if not self.dbc_path.exists():
            raise DBCCodecError(f"DBC file not found: {self.dbc_path}")
        try:
            self.db = cantools.database.load_file(str(self.dbc_path), strict=True)
        except Exception as exc:
            raise DBCCodecError(f"Failed to load DBC '{self.dbc_path}': {exc}") from exc
        _LOGGER.debug(
            "Loaded DBC '%s' with %d messages and %d nodes",
            self.dbc_path.name,
            len(self.db.messages),
            len(self.db.nodes),
        )

    def has_message(self, can_id: int) -> bool:
        try:
            self.db.get_message_by_frame_id(can_id)
            return True
        except KeyError:
            return False

    def encode_message(
        self,
        can_id: int,
        signals: Dict[str, float],
        validate_ranges: bool = True,
    ) -> bytes:
        """Encode physical signal values into an 8-byte Classical CAN payload."""
        try:
            message = self.db.get_message_by_frame_id(can_id)
        except KeyError as exc:
            raise DBCCodecError(f"Unknown CAN ID 0x{can_id:03X} in DBC.") from exc

        payload_signals: Dict[str, Any] = {}
        for sig in message.signals:
            val = signals.get(sig.name, 0.0)
            if validate_ranges:
                if sig.minimum is not None and val < sig.minimum:
                    raise DBCCodecError(
                        f"Signal '{sig.name}' value {val} below DBC minimum {sig.minimum}."
                    )
                if sig.maximum is not None and val > sig.maximum:
                    raise DBCCodecError(
                        f"Signal '{sig.name}' value {val} exceeds DBC maximum {sig.maximum}."
                    )
            payload_signals[sig.name] = val

        try:
            encoded = message.encode(payload_signals, scaling=True, padding=False, strict=True)
        except Exception as exc:
            raise DBCCodecError(
                f"Failed to encode CAN ID 0x{can_id:03X} ({message.name}): {exc}"
            ) from exc

        if len(encoded) != message.length:
            raise DBCCodecError(
                f"Encoded length mismatch for 0x{can_id:03X}: {len(encoded)} != {message.length}"
            )
        return bytes(encoded)

    def decode_message(self, can_id: int, data: bytes) -> Dict[str, float]:
        """Decode raw Classical CAN bytes into physical signal values."""
        try:
            message = self.db.get_message_by_frame_id(can_id)
        except KeyError as exc:
            raise DBCCodecError(f"Unknown CAN ID 0x{can_id:03X} in DBC.") from exc

        if len(data) != message.length:
            raise DBCCodecError(
                f"DLC mismatch for {message.name} (0x{can_id:03X}): expected {message.length}, got {len(data)}"
            )

        decoded = message.decode(data, decode_choices=False, scaling=True)
        return {name: round(float(val), 4) for name, val in decoded.items()}

    def decode_frame(self, frame: CANFrame) -> Dict[str, float]:
        """Convenience helper to decode a `CANFrame` directly."""
        return self.decode_message(frame.arbitration_id, frame.data)

    def get_message_specs(self, can_id: int) -> List[SignalSpec]:
        """Return signal specifications for documentation, testing, and UI display."""
        message = self.db.get_message_by_frame_id(can_id)
        return [
            SignalSpec(
                name=s.name,
                start_bit=s.start,
                length=s.length,
                byte_order=s.byte_order,
                is_signed=s.is_signed,
                scale=float(s.scale),
                offset=float(s.offset),
                minimum=float(s.minimum) if s.minimum is not None else None,
                maximum=float(s.maximum) if s.maximum is not None else None,
                unit=s.unit or "",
            )
            for s in message.signals
        ]

    def list_message_ids(self) -> List[int]:
        return [msg.frame_id for msg in self.db.messages]
