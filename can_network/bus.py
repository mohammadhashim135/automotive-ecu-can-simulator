"""Virtual CAN and optional Linux SocketCAN bus manager built on `python-can`."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import platform
from pathlib import Path
from typing import Deque, Dict, List, Optional

import can

from can_network.frame import CANFrame, CANValidationError
from config.logging_config import get_logger
from config.settings import CANConfig

_LOGGER = get_logger("can_bus")


class CANBusBackendError(RuntimeError):
    """Raised when the configured CAN backend cannot be opened."""


@dataclass(frozen=True)
class LoggedCANFrame:
    """Captured bus event stored in the monitor ring buffer and optional log file."""

    seq: int
    timestamp_ms: float
    source: str
    arbitration_id: int
    dlc: int
    data: bytes

    def format_line(self) -> str:
        hex_data = " ".join(f"{b:02X}" for b in self.data)
        return (
            f"#{self.seq:06d} | t={self.timestamp_ms:10.2f} ms | "
            f"{self.source:<12s} | 0x{self.arbitration_id:03X} [{self.dlc}] {hex_data}"
        )


class CANEndpoint:
    """Per-node CAN interface attached to a shared `python-can` channel."""

    def __init__(
        self,
        name: str,
        bus: can.BusABC,
        manager: "CANBusManager",
    ) -> None:
        self.name = name
        self._bus = bus
        self._manager = manager
        self._closed = False

    def send(self, frame: CANFrame) -> None:
        """Transmit a validated Classical CAN frame onto the virtual/socketcan bus."""
        if self._closed:
            raise CANBusBackendError(f"CAN endpoint '{self.name}' is closed.")
        msg = frame.to_python_can()
        self._bus.send(msg)
        self._manager._record_tx(frame, source=self.name)

    def send_raw(
        self, arbitration_id: int, data: bytes, timestamp_ms: float = 0.0
    ) -> CANFrame:
        """Construct, validate, and transmit a Classical CAN frame."""
        frame = CANFrame(
            arbitration_id=arbitration_id,
            data=bytes(data),
            timestamp_ms=timestamp_ms,
            source=self.name,
        )
        self.send(frame)
        return frame

    def recv(self, timeout: float = 0.0) -> Optional[CANFrame]:
        """Receive one valid Classical CAN frame if available, else None."""
        if self._closed:
            return None
        msg = self._bus.recv(timeout=timeout)
        if msg is None:
            return None
        try:
            return CANFrame.from_python_can(msg)
        except CANValidationError as exc:
            _LOGGER.warning("Endpoint '%s' dropped invalid frame: %s", self.name, exc)
            return None

    def drain(self, max_frames: int = 256) -> List[CANFrame]:
        """Non-blocking drain of all currently queued RX frames."""
        frames: List[CANFrame] = []
        for _ in range(max_frames):
            frame = self.recv(timeout=0.0)
            if frame is None:
                break
            frames.append(frame)
        return frames

    def close(self) -> None:
        if not self._closed:
            self._bus.shutdown()
            self._closed = True


class CANBusManager:
    """Manages `python-can` endpoints, monitor capture, and optional file logging."""

    def __init__(
        self,
        config: Optional[CANConfig] = None,
        max_history: int = 2000,
        traffic_log_path: Optional[Path] = None,
    ) -> None:
        self.config = config or CANConfig()
        self._endpoints: Dict[str, CANEndpoint] = {}
        self._history: Deque[LoggedCANFrame] = deque(maxlen=max_history)
        self._seq = 0
        self._tx_count = 0
        self._error_count = 0
        self._traffic_log_path = traffic_log_path
        self._monitor_bus: Optional[can.BusABC] = None

        if self._traffic_log_path is not None:
            self._traffic_log_path.parent.mkdir(parents=True, exist_ok=True)

        # Open a passive monitor endpoint so bus traffic is observable even on external sends
        self._monitor_bus = self._open_raw_bus(receive_own_messages=False)

    def _open_raw_bus(self, receive_own_messages: bool) -> can.BusABC:
        interface = self.config.interface.lower()
        if interface == "virtual":
            return can.Bus(
                interface="virtual",
                channel=self.config.channel,
                receive_own_messages=receive_own_messages,
            )
        if interface == "socketcan":
            if platform.system() != "Linux":
                raise CANBusBackendError(
                    f"SocketCAN backend requires Linux (current OS: {platform.system()}). "
                    "Use interface='virtual' on Windows/macOS."
                )
            try:
                return can.Bus(
                    interface="socketcan",
                    channel=self.config.channel,
                    receive_own_messages=receive_own_messages,
                )
            except Exception as exc:
                raise CANBusBackendError(
                    f"Failed to open SocketCAN channel '{self.config.channel}': {exc}"
                ) from exc
        raise CANBusBackendError(
            f"Unsupported CAN interface '{self.config.interface}'. Expected 'virtual' or 'socketcan'."
        )

    def create_endpoint(
        self, name: str, receive_own_messages: Optional[bool] = None
    ) -> CANEndpoint:
        """Create (or return existing) named CAN endpoint connected to the bus."""
        if name in self._endpoints:
            return self._endpoints[name]
        own = (
            self.config.receive_own_messages
            if receive_own_messages is None
            else receive_own_messages
        )
        bus = self._open_raw_bus(receive_own_messages=own)
        endpoint = CANEndpoint(name=name, bus=bus, manager=self)
        self._endpoints[name] = endpoint
        _LOGGER.debug(
            "Opened CAN endpoint '%s' on %s:%s",
            name,
            self.config.interface,
            self.config.channel,
        )
        return endpoint

    def _record_tx(self, frame: CANFrame, source: str) -> None:
        self._seq += 1
        self._tx_count += 1
        entry = LoggedCANFrame(
            seq=self._seq,
            timestamp_ms=frame.timestamp_ms,
            source=source or frame.source or "UNKNOWN",
            arbitration_id=frame.arbitration_id,
            dlc=frame.dlc,
            data=frame.data,
        )
        self._history.append(entry)
        if self._traffic_log_path is not None:
            with self._traffic_log_path.open("a", encoding="utf-8") as fh:
                fh.write(entry.format_line() + "\n")

    def poll_monitor(self, max_frames: int = 256) -> List[CANFrame]:
        """Drain the passive monitor bus (useful when observing external SocketCAN frames)."""
        if self._monitor_bus is None:
            return []
        captured: List[CANFrame] = []
        for _ in range(max_frames):
            msg = self._monitor_bus.recv(timeout=0.0)
            if msg is None:
                break
            try:
                captured.append(CANFrame.from_python_can(msg))
            except CANValidationError:
                self._error_count += 1
        return captured

    def record_error(self) -> None:
        self._error_count += 1

    @property
    def history(self) -> List[LoggedCANFrame]:
        return list(self._history)

    @property
    def tx_count(self) -> int:
        return self._tx_count

    @property
    def error_count(self) -> int:
        return self._error_count

    def clear_history(self) -> None:
        self._history.clear()
        self._seq = 0
        self._tx_count = 0
        self._error_count = 0

    def close(self) -> None:
        for endpoint in self._endpoints.values():
            endpoint.close()
        self._endpoints.clear()
        if self._monitor_bus is not None:
            self._monitor_bus.shutdown()
            self._monitor_bus = None

    def __enter__(self) -> "CANBusManager":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()
