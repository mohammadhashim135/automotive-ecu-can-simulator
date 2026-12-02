"""Base virtual ECU state machine, periodic CAN TX/RX, timeout supervision, and DTC storage."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from enum import Enum
from typing import Any, Callable, Dict, List, Optional, Protocol

from can_network import CANEndpoint, CANFrame, attach_e2e_crc8, validate_e2e_crc8
from config.logging_config import get_logger
from config.settings import ECUConfig
from ecu.dtc import DTCRecord, DTCStore


class ECUState(str, Enum):
    """Configurable operating states for a virtual automotive ECU."""

    OFF = "OFF"
    INIT = "INIT"
    RUN = "RUN"
    DEGRADED = "DEGRADED"
    RESETTING = "RESETTING"


class CANPayloadCodec(Protocol):
    """Protocol for DBC-backed or fallback CAN message encoding/decoding."""

    def encode_message(self, can_id: int, signals: Dict[str, float]) -> bytes:
        ...

    def decode_message(self, can_id: int, data: bytes) -> Dict[str, float]:
        ...


@dataclass
class PeerMonitor:
    """Tracks expected periodic CAN reception from a peer ECU."""

    can_id: int
    peer_name: str
    timeout_ms: int
    dtc_code: str
    last_rx_ms: Optional[float] = None
    timed_out: bool = False
    invalid_frame_count: int = 0
    rx_count: int = 0


class BaseECU(ABC):
    """Abstract base class for independent virtual automotive ECUs."""

    def __init__(
        self,
        config: ECUConfig,
        endpoint: CANEndpoint,
        codec: Optional[CANPayloadCodec] = None,
        diag_handler: Optional[Callable[[CANFrame, float], None]] = None,
    ) -> None:
        self.config = config
        self.endpoint = endpoint
        self.codec = codec
        self.diag_handler = diag_handler
        self.diag_tick: Optional[Callable[[float], None]] = None
        self.logger = get_logger(f"ecu.{config.name}")

        self.state: ECUState = ECUState.INIT
        self.dtc_store = DTCStore(ecu_name=config.name)
        self.signals: Dict[str, float] = {}
        self.peer_signals: Dict[str, float] = {}
        self.peer_monitors: Dict[int, PeerMonitor] = {}

        self._alive_counter: int = 0
        self._last_tx_ms: Optional[float] = None
        self._start_ms: float = 0.0
        self._reset_until_ms: Optional[float] = None
        self._tx_count: int = 0
        self._rx_count: int = 0
        self._error_count: int = 0

        # Fault-injection hooks (controlled by Phase 7 FaultInjector or tests)
        self.tx_suppressed: bool = False
        self.corrupt_next_tx_crc: bool = False
        self.corrupt_tx_crc_continuous: bool = False

        self._init_signals()
        self._init_peer_monitors()
        self.state = ECUState.RUN

    @property
    def name(self) -> str:
        return self.config.name

    @property
    def ecu_id(self) -> int:
        return self.config.ecu_id

    @abstractmethod
    def _init_signals(self) -> None:
        """Initialize internal ECU signals to nominal defaults."""

    @abstractmethod
    def _init_peer_monitors(self) -> None:
        """Register expected peer CAN IDs and timeout thresholds."""

    @abstractmethod
    def _update_internal_model(self, dt_ms: float, now_ms: float) -> None:
        """Update internal physical/control signals over `dt_ms`."""

    @abstractmethod
    def _evaluate_internal_faults(self, now_ms: float) -> None:
        """Evaluate ECU-specific sensor/system fault conditions."""

    @abstractmethod
    def _encode_fallback_payload(self) -> bytes:
        """Pack 8-byte Classical CAN payload when no external DBC codec is attached."""

    @abstractmethod
    def _decode_fallback_payload(self, can_id: int, data: bytes) -> Dict[str, float]:
        """Unpack peer 8-byte Classical CAN payload when no external DBC codec is attached."""

    def register_peer_monitor(
        self, can_id: int, peer_name: str, timeout_ms: int, dtc_code: str
    ) -> None:
        self.peer_monitors[can_id] = PeerMonitor(
            can_id=can_id,
            peer_name=peer_name,
            timeout_ms=timeout_ms,
            dtc_code=dtc_code,
        )

    def set_state(self, new_state: ECUState) -> None:
        if self.state != new_state:
            self.logger.info("%s state transition: %s -> %s", self.name, self.state.value, new_state.value)
            self.state = new_state

    def trigger_reset(self, now_ms: float, reset_duration_ms: float = 40.0) -> None:
        """Simulate an ECU software/hardware reset without affecting the host OS."""
        self.logger.info("%s initiating simulated ECU reset at t=%.1f ms", self.name, now_ms)
        self.set_state(ECUState.RESETTING)
        self._alive_counter = 0
        self._last_tx_ms = None
        self._start_ms = now_ms
        self._reset_until_ms = now_ms + reset_duration_ms
        for mon in self.peer_monitors.values():
            mon.last_rx_ms = None
            mon.timed_out = False

    def step(self, dt_ms: float, now_ms: float) -> None:
        """Execute one deterministic ECU cycle: state, RX, model, faults, timeouts, TX."""
        if self.state == ECUState.OFF:
            # Drain queued frames silently while powered off
            self.endpoint.drain()
            return

        if self.state == ECUState.RESETTING:
            self.endpoint.drain()
            if self._reset_until_ms is not None and now_ms >= self._reset_until_ms:
                self._reset_until_ms = None
                self._start_ms = now_ms
                self.set_state(ECUState.INIT)
                self._init_signals()
                self.set_state(ECUState.RUN)
            return

        # 1. Process incoming CAN frames (application + diagnostic)
        self._process_rx(now_ms)
        if self.diag_tick is not None:
            self.diag_tick(now_ms)

        if self.state in (ECUState.OFF, ECUState.RESETTING):
            return

        # 2. Update internal control/physical simulation
        self._update_internal_model(dt_ms, now_ms)

        # 3. Evaluate internal & peer communication faults
        self._evaluate_internal_faults(now_ms)
        self._evaluate_peer_timeouts(now_ms)

        # 4. Update DEGRADED / RUN state based on active critical/high faults
        has_active_fault = len(self.dtc_store.get_active()) > 0
        if has_active_fault and self.state == ECUState.RUN:
            self.set_state(ECUState.DEGRADED)
        elif not has_active_fault and self.state == ECUState.DEGRADED:
            self.set_state(ECUState.RUN)

        # 5. Transmit periodic CAN frame if due
        self._process_tx(now_ms)

    def _process_rx(self, now_ms: float) -> None:
        frames = self.endpoint.drain()
        for frame in frames:
            if frame.arbitration_id in (self.config.diag_req_id, 0x7DF):
                if self.diag_handler is not None:
                    self.diag_handler(frame, now_ms)
                continue

            if frame.arbitration_id not in self.peer_monitors:
                continue

            self._rx_count += 1
            monitor = self.peer_monitors[frame.arbitration_id]
            validation = validate_e2e_crc8(frame)
            if not validation.valid:
                self._error_count += 1
                monitor.invalid_frame_count += 1
                self.logger.warning(
                    "%s rejected frame 0x%03X from %s: %s",
                    self.name,
                    frame.arbitration_id,
                    monitor.peer_name,
                    validation.reason,
                )
                self.dtc_store.report_condition(
                    code="U0401",
                    description=f"Invalid CAN payload received from {monitor.peer_name}",
                    severity="MEDIUM",
                    failed=True,
                    timestamp_ms=now_ms,
                    immediate=True,
                )
                continue

            # Valid frame heals invalid payload condition and refreshes timeout timer
            self.dtc_store.report_condition(
                code="U0401",
                description=f"Invalid CAN payload received from {monitor.peer_name}",
                severity="MEDIUM",
                failed=False,
                timestamp_ms=now_ms,
                immediate=True,
            )
            monitor.last_rx_ms = now_ms
            monitor.rx_count += 1
            monitor.timed_out = False

            decoded = self._decode_peer_frame(frame.arbitration_id, frame.data)
            self.peer_signals.update(decoded)

    def _evaluate_peer_timeouts(self, now_ms: float) -> None:
        for monitor in self.peer_monitors.values():
            ref_time = monitor.last_rx_ms if monitor.last_rx_ms is not None else self._start_ms
            elapsed = now_ms - ref_time
            if elapsed > monitor.timeout_ms:
                if not monitor.timed_out:
                    self.logger.warning(
                        "%s detected RX timeout on %s (0x%03X) after %.1f ms",
                        self.name,
                        monitor.peer_name,
                        monitor.can_id,
                        elapsed,
                    )
                    self._error_count += 1
                monitor.timed_out = True
                self.dtc_store.report_condition(
                    code=monitor.dtc_code,
                    description=f"Lost communication with {monitor.peer_name}",
                    severity="CRITICAL",
                    failed=True,
                    timestamp_ms=now_ms,
                    immediate=True,
                )
            else:
                monitor.timed_out = False
                self.dtc_store.report_condition(
                    code=monitor.dtc_code,
                    description=f"Lost communication with {monitor.peer_name}",
                    severity="CRITICAL",
                    failed=False,
                    timestamp_ms=now_ms,
                    immediate=True,
                )

    def _process_tx(self, now_ms: float) -> None:
        if self.tx_suppressed:
            return
        if self._last_tx_ms is not None and (now_ms - self._last_tx_ms) < self.config.tx_cycle_ms:
            return

        payload = self._build_tx_payload()
        if self.corrupt_next_tx_crc or self.corrupt_tx_crc_continuous:
            corrupted = bytearray(payload)
            corrupted[7] ^= 0xFF
            payload = bytes(corrupted)
            self.corrupt_next_tx_crc = False

        self.endpoint.send_raw(
            arbitration_id=self.config.tx_can_id,
            data=payload,
            timestamp_ms=now_ms,
        )
        self._last_tx_ms = now_ms
        self._tx_count += 1
        self._alive_counter = (self._alive_counter + 1) & 0x0F

    def _build_tx_payload(self) -> bytes:
        if self.codec is not None:
            raw = self.codec.encode_message(self.config.tx_can_id, self.get_tx_signals())
        else:
            raw = self._encode_fallback_payload()
        return attach_e2e_crc8(raw, crc_byte_index=7)

    def _decode_peer_frame(self, can_id: int, data: bytes) -> Dict[str, float]:
        if self.codec is not None:
            return self.codec.decode_message(can_id, data)
        return self._decode_fallback_payload(can_id, data)

    @abstractmethod
    def get_tx_signals(self) -> Dict[str, float]:
        """Return signal dictionary matching the ECU's DBC TX message."""

    def get_status_snapshot(self) -> Dict[str, Any]:
        """Return a UI/test-friendly snapshot of ECU health, signals, and DTCs."""
        dtcs: List[DTCRecord] = self.dtc_store.get_all()
        return {
            "ecu_id": self.ecu_id,
            "name": self.name,
            "state": self.state.value,
            "tx_can_id": f"0x{self.config.tx_can_id:03X}",
            "tx_cycle_ms": self.config.tx_cycle_ms,
            "diag_req_id": f"0x{self.config.diag_req_id:03X}",
            "diag_resp_id": f"0x{self.config.diag_resp_id:03X}",
            "software_version": self.config.software_version,
            "serial_number": self.config.serial_number,
            "vin": self.config.vin,
            "tx_count": self._tx_count,
            "rx_count": self._rx_count,
            "error_count": self._error_count,
            "signals": dict(self.signals),
            "peer_signals": dict(self.peer_signals),
            "active_dtcs": [d.code for d in dtcs if d.is_active],
            "all_dtcs": [
                {
                    "code": d.code,
                    "description": d.description,
                    "severity": d.severity,
                    "status_mask": f"0x{d.status_mask:02X}",
                    "active": d.is_active,
                    "confirmed": d.is_confirmed,
                    "occurrences": d.occurrence_count,
                }
                for d in dtcs
            ],
            "peer_timeouts": {
                m.peer_name: m.timed_out for m in self.peer_monitors.values()
            },
            "peer_monitor_details": [
                {
                    "peer": m.peer_name,
                    "can_id": f"0x{m.can_id:03X}",
                    "timeout_ms": m.timeout_ms,
                    "last_rx_ms": round(m.last_rx_ms, 1) if m.last_rx_ms is not None else None,
                    "rx_count": m.rx_count,
                    "invalid_frames": m.invalid_frame_count,
                    "timed_out": m.timed_out,
                    "dtc": m.dtc_code,
                }
                for m in self.peer_monitors.values()
            ],
        }
