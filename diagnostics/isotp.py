"""ISO-TP (ISO 15765-2 concepts) segmentation, reassembly, and flow control over CAN.

Note: Implements core Single Frame (SF), First Frame (FF), Consecutive Frame (CF),
and Flow Control (FC) transport mechanics for Classical 8-byte CAN frames.
Does not claim full ISO 15765-2 conformance.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import Enum, IntEnum
from typing import Deque, List, Optional

from can_network import CANEndpoint, CANFrame
from config.logging_config import get_logger

_LOGGER = get_logger("isotp")

MAX_ISOTP_PDU_LENGTH = 4095


class IsoTpError(RuntimeError):
    """Base error for ISO-TP transport failures."""


class IsoTpTimeoutError(IsoTpError):
    """Raised when Flow Control (N_Bs) or Consecutive Frame (N_Cr) times out."""


class IsoTpProtocolError(IsoTpError):
    """Raised on malformed PCI headers, unexpected sequence numbers, or FC overflow."""


class IsoTpFrameType(IntEnum):
    SINGLE_FRAME = 0x0
    FIRST_FRAME = 0x1
    CONSECUTIVE_FRAME = 0x2
    FLOW_CONTROL = 0x3


class FlowStatus(IntEnum):
    CONTINUE_TO_SEND = 0x0
    WAIT = 0x1
    OVERFLOW = 0x2


class _TxState(str, Enum):
    IDLE = "IDLE"
    WAIT_FC = "WAIT_FC"
    SENDING_CF = "SENDING_CF"


@dataclass(frozen=True)
class IsoTpConfig:
    """ISO-TP transport parameters."""

    block_size: int = 0  # 0 = unlimited frames per CTS
    st_min_ms: int = 0   # Minimum separation time between CFs
    padding_byte: int = 0xAA
    n_bs_ms: float = 500.0  # Timeout waiting for Flow Control
    n_cr_ms: float = 500.0  # Timeout waiting for Consecutive Frame


class IsoTpChannel:
    """Bidirectional ISO-TP transport endpoint over a `CANEndpoint`."""

    def __init__(
        self,
        endpoint: CANEndpoint,
        tx_can_id: int,
        rx_can_id: int,
        config: Optional[IsoTpConfig] = None,
    ) -> None:
        self.endpoint = endpoint
        self.tx_can_id = tx_can_id
        self.rx_can_id = rx_can_id
        self.config = config or IsoTpConfig()

        # TX state
        self._tx_state: _TxState = _TxState.IDLE
        self._tx_buffer: bytes = b""
        self._tx_offset: int = 0
        self._tx_sn: int = 1
        self._tx_block_remaining: int = 0
        self._tx_peer_bs: int = 0
        self._tx_peer_st_min_ms: float = 0.0
        self._tx_next_cf_ms: float = 0.0
        self._tx_fc_deadline_ms: Optional[float] = None

        # RX state
        self._rx_active: bool = False
        self._rx_expected_len: int = 0
        self._rx_buffer: bytearray = bytearray()
        self._rx_expected_sn: int = 1
        self._rx_block_count: int = 0
        self._rx_cf_deadline_ms: Optional[float] = None
        self._completed_rx: Deque[bytes] = deque()

    def reset(self) -> None:
        """Reset active TX/RX multi-frame sessions."""
        self._tx_state = _TxState.IDLE
        self._tx_buffer = b""
        self._tx_offset = 0
        self._tx_sn = 1
        self._tx_fc_deadline_ms = None
        self._rx_active = False
        self._rx_expected_len = 0
        self._rx_buffer.clear()
        self._rx_expected_sn = 1
        self._rx_cf_deadline_ms = None

    @property
    def is_tx_busy(self) -> bool:
        return self._tx_state != _TxState.IDLE

    def _pad(self, raw: List[int] | bytes) -> bytes:
        buf = bytearray(raw)
        while len(buf) < 8:
            buf.append(self.config.padding_byte)
        return bytes(buf[:8])

    def _send_can(self, data: bytes, now_ms: float) -> None:
        frame = CANFrame(
            arbitration_id=self.tx_can_id,
            data=self._pad(data),
            timestamp_ms=now_ms,
            source=self.endpoint.name,
        )
        self.endpoint.send(frame)

    def send_pdu(self, pdu: bytes, now_ms: float) -> None:
        """Transmit an application PDU using SF (<=7 bytes) or FF/CF multi-frame (>7 bytes)."""
        if not pdu:
            raise ValueError("Cannot transmit empty ISO-TP PDU.")
        if len(pdu) > MAX_ISOTP_PDU_LENGTH:
            raise IsoTpProtocolError(
                f"PDU length {len(pdu)} exceeds Classical ISO-TP max {MAX_ISOTP_PDU_LENGTH}."
            )

        if len(pdu) <= 7:
            pci = (IsoTpFrameType.SINGLE_FRAME << 4) | len(pdu)
            self._send_can(bytes([pci]) + pdu, now_ms)
            return

        # Multi-frame First Frame (FF): 2-byte PCI + up to 6 payload bytes
        total_len = len(pdu)
        pci_hi = (IsoTpFrameType.FIRST_FRAME << 4) | ((total_len >> 8) & 0x0F)
        pci_lo = total_len & 0xFF
        first_chunk = pdu[:6]
        self._send_can(bytes([pci_hi, pci_lo]) + first_chunk, now_ms)

        self._tx_buffer = pdu
        self._tx_offset = 6
        self._tx_sn = 1
        self._tx_state = _TxState.WAIT_FC
        self._tx_fc_deadline_ms = now_ms + self.config.n_bs_ms

    def feed_frame(self, frame: CANFrame, now_ms: float) -> Optional[bytes]:
        """Process one incoming CAN frame; returns completed PDU when reassembled."""
        if frame.dlc == 0:
            raise IsoTpProtocolError("Received 0-byte CAN frame on ISO-TP channel.")

        pci_byte = frame.data[0]
        frame_type = (pci_byte >> 4) & 0x0F

        if frame_type == IsoTpFrameType.SINGLE_FRAME:
            sf_len = pci_byte & 0x0F
            if sf_len == 0 or sf_len > 7 or (1 + sf_len) > frame.dlc:
                raise IsoTpProtocolError(f"Invalid Single Frame length {sf_len} (DLC={frame.dlc}).")
            pdu = frame.data[1 : 1 + sf_len]
            self._completed_rx.append(pdu)
            return pdu

        if frame_type == IsoTpFrameType.FIRST_FRAME:
            if frame.dlc < 8:
                raise IsoTpProtocolError(f"First Frame must have DLC=8, got {frame.dlc}.")
            total_len = ((pci_byte & 0x0F) << 8) | frame.data[1]
            if total_len < 8 or total_len > MAX_ISOTP_PDU_LENGTH:
                raise IsoTpProtocolError(f"Invalid First Frame length {total_len}.")
            self._rx_active = True
            self._rx_expected_len = total_len
            self._rx_buffer = bytearray(frame.data[2:8])
            self._rx_expected_sn = 1
            self._rx_block_count = 0
            self._rx_cf_deadline_ms = now_ms + self.config.n_cr_ms
            self._send_flow_control(FlowStatus.CONTINUE_TO_SEND, now_ms)
            return None

        if frame_type == IsoTpFrameType.CONSECUTIVE_FRAME:
            if not self._rx_active:
                _LOGGER.debug("Ignoring unexpected CF when no RX session active.")
                return None
            sn = pci_byte & 0x0F
            if sn != self._rx_expected_sn:
                self._rx_active = False
                self._rx_buffer.clear()
                raise IsoTpProtocolError(
                    f"ISO-TP sequence error: expected SN={self._rx_expected_sn}, got {sn}."
                )
            remaining = self._rx_expected_len - len(self._rx_buffer)
            take = min(7, remaining)
            if (1 + take) > frame.dlc:
                raise IsoTpProtocolError("Truncated Consecutive Frame payload.")
            self._rx_buffer.extend(frame.data[1 : 1 + take])
            self._rx_expected_sn = (self._rx_expected_sn + 1) & 0x0F
            self._rx_block_count += 1

            if len(self._rx_buffer) >= self._rx_expected_len:
                pdu = bytes(self._rx_buffer[: self._rx_expected_len])
                self._rx_active = False
                self._rx_buffer.clear()
                self._rx_cf_deadline_ms = None
                self._completed_rx.append(pdu)
                return pdu

            self._rx_cf_deadline_ms = now_ms + self.config.n_cr_ms
            if self.config.block_size > 0 and self._rx_block_count >= self.config.block_size:
                self._rx_block_count = 0
                self._send_flow_control(FlowStatus.CONTINUE_TO_SEND, now_ms)
            return None

        if frame_type == IsoTpFrameType.FLOW_CONTROL:
            if self._tx_state not in (_TxState.WAIT_FC, _TxState.SENDING_CF):
                return None
            if frame.dlc < 3:
                raise IsoTpProtocolError("Flow Control frame shorter than 3 bytes.")
            fs = pci_byte & 0x0F
            if fs == FlowStatus.OVERFLOW:
                self._tx_state = _TxState.IDLE
                raise IsoTpProtocolError("Receiver reported ISO-TP Flow Control Overflow (0x32).")
            if fs == FlowStatus.WAIT:
                self._tx_fc_deadline_ms = now_ms + self.config.n_bs_ms
                return None
            if fs == FlowStatus.CONTINUE_TO_SEND:
                self._tx_peer_bs = frame.data[1]
                self._tx_peer_st_min_ms = self._decode_st_min(frame.data[2])
                self._tx_block_remaining = self._tx_peer_bs
                self._tx_fc_deadline_ms = None
                self._tx_next_cf_ms = now_ms
                self._tx_state = _TxState.SENDING_CF
                # Immediately emit ready CFs if STmin == 0
                self._pump_cf(now_ms)
                return None
            raise IsoTpProtocolError(f"Unknown Flow Control status 0x{fs:X}.")

        raise IsoTpProtocolError(f"Unknown ISO-TP PCI frame type 0x{frame_type:X}.")

    def _send_flow_control(self, status: FlowStatus, now_ms: float) -> None:
        pci = (IsoTpFrameType.FLOW_CONTROL << 4) | int(status)
        st_byte = max(0, min(127, int(self.config.st_min_ms)))
        bs_byte = max(0, min(255, int(self.config.block_size)))
        self._send_can(bytes([pci, bs_byte, st_byte]), now_ms)

    @staticmethod
    def _decode_st_min(st_byte: int) -> float:
        if st_byte <= 0x7F:
            return float(st_byte)
        if 0xF1 <= st_byte <= 0xF9:
            return (st_byte - 0xF0) * 0.1
        return 127.0

    def _pump_cf(self, now_ms: float) -> None:
        while self._tx_state == _TxState.SENDING_CF:
            if now_ms < self._tx_next_cf_ms:
                break
            chunk = self._tx_buffer[self._tx_offset : self._tx_offset + 7]
            pci = (IsoTpFrameType.CONSECUTIVE_FRAME << 4) | (self._tx_sn & 0x0F)
            self._send_can(bytes([pci]) + chunk, now_ms)

            self._tx_offset += len(chunk)
            self._tx_sn = (self._tx_sn + 1) & 0x0F

            if self._tx_offset >= len(self._tx_buffer):
                self._tx_state = _TxState.IDLE
                self._tx_buffer = b""
                break

            if self._tx_peer_bs > 0:
                self._tx_block_remaining -= 1
                if self._tx_block_remaining <= 0:
                    self._tx_state = _TxState.WAIT_FC
                    self._tx_fc_deadline_ms = now_ms + self.config.n_bs_ms
                    break

            self._tx_next_cf_ms = now_ms + self._tx_peer_st_min_ms
            if self._tx_peer_st_min_ms > 0:
                break

    def tick(self, now_ms: float) -> None:
        """Advance TX Consecutive Frames and evaluate N_Bs / N_Cr timeouts."""
        if self._tx_state == _TxState.WAIT_FC and self._tx_fc_deadline_ms is not None:
            if now_ms > self._tx_fc_deadline_ms:
                self._tx_state = _TxState.IDLE
                raise IsoTpTimeoutError("ISO-TP N_Bs timeout waiting for Flow Control frame.")

        if self._tx_state == _TxState.SENDING_CF:
            self._pump_cf(now_ms)

        if self._rx_active and self._rx_cf_deadline_ms is not None:
            if now_ms > self._rx_cf_deadline_ms:
                self._rx_active = False
                self._rx_buffer.clear()
                raise IsoTpTimeoutError("ISO-TP N_Cr timeout waiting for Consecutive Frame.")

    def pop_pdu(self) -> Optional[bytes]:
        """Pop the next completely reassembled PDU, if any."""
        if self._completed_rx:
            return self._completed_rx.popleft()
        return None
