"""Diagnostic Trouble Code (DTC) records and ECU DTC storage (ISO 14229 concepts)."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntFlag
from typing import Dict, List, Optional

from ecu.c_core import DebounceController


class DTCStatusBit(IntFlag):
    """ISO 14229-1 DTC status byte bitmask definitions."""

    TEST_FAILED = 0x01
    TEST_FAILED_THIS_OP_CYCLE = 0x02
    PENDING_DTC = 0x04
    CONFIRMED_DTC = 0x08
    TEST_NOT_COMPLETED_SINCE_LAST_CLEAR = 0x10
    TEST_FAILED_SINCE_LAST_CLEAR = 0x20
    TEST_NOT_COMPLETED_THIS_OP_CYCLE = 0x40
    WARNING_INDICATOR_REQUESTED = 0x80


def encode_sae_dtc_bytes(dtc_code: str) -> bytes:
    """Convert an SAE J2012 DTC string (e.g., 'P0217', 'U0100') to 3 ISO 14229 bytes."""
    code = dtc_code.strip().upper()
    if len(code) != 5 or code[0] not in {"P", "C", "B", "U"}:
        raise ValueError(f"Invalid SAE DTC format '{dtc_code}'. Expected e.g. 'P0217' or 'U0100'.")
    system_nibble = {"P": 0x0, "C": 0x4, "B": 0x8, "U": 0xC}[code[0]]
    first_digit = int(code[1], 16)
    high_byte = (system_nibble << 4) | ((first_digit & 0x03) << 4)
    # Standard SAE J2012 mapping: bits 15..14 = P/C/B/U, bits 13..12 = 0..3, bits 11..0 = hex
    high_nibble = {"P": 0x0, "C": 0x4, "B": 0x8, "U": 0xC}[code[0]] | (first_digit & 0x03)
    mid_byte = (high_nibble << 4) | int(code[2], 16)
    low_byte = int(code[3:5], 16)
    # 3rd byte = Failure Type Byte (FTB), 0x00 for standard 2-byte SAE DTCs
    return bytes([mid_byte, low_byte, 0x00])


@dataclass
class DTCRecord:
    """Represents a stored DTC inside an ECU."""

    code: str
    description: str
    severity: str
    ecu_name: str
    status_mask: int = 0
    occurrence_count: int = 0
    first_detected_ms: Optional[float] = None
    last_updated_ms: Optional[float] = None
    dtc_bytes: bytes = field(init=False)

    def __post_init__(self) -> None:
        self.dtc_bytes = encode_sae_dtc_bytes(self.code)

    @property
    def is_active(self) -> bool:
        return bool(self.status_mask & DTCStatusBit.TEST_FAILED)

    @property
    def is_confirmed(self) -> bool:
        return bool(self.status_mask & DTCStatusBit.CONFIRMED_DTC)


class DTCStore:
    """Per-ECU DTC memory with AUTOSAR-style counter debouncing."""

    def __init__(self, ecu_name: str) -> None:
        self.ecu_name = ecu_name
        self._records: Dict[str, DTCRecord] = {}
        self._debouncers: Dict[str, DebounceController] = {}

    def register_monitor(
        self,
        code: str,
        threshold_fail: int = 2,
        threshold_pass: int = -2,
    ) -> None:
        if code not in self._debouncers:
            self._debouncers[code] = DebounceController(
                threshold_fail=threshold_fail,
                threshold_pass=threshold_pass,
            )

    def report_condition(
        self,
        code: str,
        description: str,
        severity: str,
        failed: bool,
        timestamp_ms: float,
        immediate: bool = False,
    ) -> DTCRecord | None:
        """Evaluate a fault condition; uses C99 debounce unless `immediate=True`."""
        if code not in self._debouncers:
            self.register_monitor(code)
        deb = self._debouncers[code]

        if immediate:
            if failed:
                while not deb.active:
                    deb.update(True)
            else:
                while deb.active:
                    deb.update(False)
            active = deb.active
        else:
            active = deb.update(failed)

        if active:
            record = self._records.get(code)
            if record is None:
                record = DTCRecord(
                    code=code,
                    description=description,
                    severity=severity,
                    ecu_name=self.ecu_name,
                    first_detected_ms=timestamp_ms,
                )
                self._records[code] = record
            was_active = record.is_active
            record.status_mask |= (
                DTCStatusBit.TEST_FAILED
                | DTCStatusBit.TEST_FAILED_THIS_OP_CYCLE
                | DTCStatusBit.CONFIRMED_DTC
                | DTCStatusBit.TEST_FAILED_SINCE_LAST_CLEAR
            )
            if severity in {"HIGH", "CRITICAL"}:
                record.status_mask |= DTCStatusBit.WARNING_INDICATOR_REQUESTED
            if not was_active:
                record.occurrence_count += 1
            record.last_updated_ms = timestamp_ms
            return record

        # Condition passed & healed -> clear current testFailed bit, keep confirmedDTC latched
        if code in self._records:
            record = self._records[code]
            record.status_mask &= ~int(DTCStatusBit.TEST_FAILED)
            record.last_updated_ms = timestamp_ms
            return record
        return None

    def get_all(self) -> List[DTCRecord]:
        return list(self._records.values())

    def get_active(self) -> List[DTCRecord]:
        return [rec for rec in self._records.values() if rec.is_active]

    def get_by_status_mask(self, mask: int) -> List[DTCRecord]:
        if mask == 0xFF:
            return list(self._records.values())
        return [rec for rec in self._records.values() if (rec.status_mask & mask) != 0]

    def clear_all(self) -> int:
        count = len(self._records)
        self._records.clear()
        for deb in self._debouncers.values():
            deb.clear()
        return count
