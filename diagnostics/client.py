"""UDS Diagnostic Tester Client communicating over ISO-TP and virtual CAN."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

from can_network import CANEndpoint
from config.logging_config import get_logger
from config.settings import DiagnosticConfig, ECUConfig
from diagnostics.isotp import IsoTpChannel, IsoTpConfig, IsoTpError
from diagnostics.uds import NRC_DESCRIPTIONS
from ecu.dtc import encode_sae_dtc_bytes

_LOGGER = get_logger("uds_client")


class UDSTimeoutError(TimeoutError):
    """Raised when an ECU does not respond within P2 diagnostic timeout."""


@dataclass(frozen=True)
class UDSResponse:
    """Decoded result of a UDS request/response exchange."""

    ecu_name: str
    raw_request: bytes
    raw_response: bytes
    positive: bool
    service_id: int
    nrc: Optional[int] = None
    nrc_name: Optional[str] = None
    payload: bytes = b""
    elapsed_ms: float = 0.0


class UDSClient:
    """Tester-side UDS client supporting deterministic stepped execution."""

    def __init__(
        self,
        endpoint: CANEndpoint,
        ecu_configs: Dict[str, ECUConfig],
        diag_config: Optional[DiagnosticConfig] = None,
        step_callback: Optional[Callable[[float], float]] = None,
        clock_getter: Optional[Callable[[], float]] = None,
    ) -> None:
        self.endpoint = endpoint
        self.ecu_configs = ecu_configs
        self.diag_config = diag_config or DiagnosticConfig()
        self.step_callback = step_callback
        self.clock_getter = clock_getter
        self._now_ms: float = 0.0

        isotp_cfg = IsoTpConfig(
            block_size=self.diag_config.isotp_block_size,
            st_min_ms=self.diag_config.isotp_st_min_ms,
            padding_byte=self.diag_config.isotp_padding_byte,
        )
        self._channels: Dict[str, IsoTpChannel] = {
            name: IsoTpChannel(
                endpoint=endpoint,
                tx_can_id=cfg.diag_req_id,
                rx_can_id=cfg.diag_resp_id,
                config=isotp_cfg,
            )
            for name, cfg in ecu_configs.items()
        }
        self._rx_id_to_ecu: Dict[int, str] = {
            cfg.diag_resp_id: name for name, cfg in ecu_configs.items()
        }

    def set_step_callback(self, callback: Callable[[float], float]) -> None:
        self.step_callback = callback

    def _get_channel(self, ecu_name: str) -> IsoTpChannel:
        if ecu_name not in self._channels:
            raise KeyError(f"Unknown ECU '{ecu_name}'. Available: {list(self._channels.keys())}")
        return self._channels[ecu_name]

    def _poll_rx(self, now_ms: float) -> None:
        for frame in self.endpoint.drain():
            ecu_name = self._rx_id_to_ecu.get(frame.arbitration_id)
            if ecu_name is None:
                continue
            channel = self._channels[ecu_name]
            try:
                channel.feed_frame(frame, now_ms)
                channel.tick(now_ms)
            except IsoTpError as exc:
                _LOGGER.warning("Tester ISO-TP RX error for %s: %s", ecu_name, exc)

    def send_request(
        self,
        ecu_name: str,
        pdu: bytes,
        timeout_ms: Optional[float] = None,
        step_dt_ms: float = 10.0,
        expect_response: bool = True,
        now_ms: Optional[float] = None,
    ) -> Optional[UDSResponse]:
        """Send a UDS request PDU to `ecu_name` and wait deterministically for its response."""
        channel = self._get_channel(ecu_name)
        channel.reset()
        # Drain stale frames before initiating transaction
        self.endpoint.drain()

        start_ms = (
            now_ms
            if now_ms is not None
            else (self.clock_getter() if self.clock_getter is not None else self._now_ms)
        )
        timeout = timeout_ms if timeout_ms is not None else float(self.diag_config.p2_timeout_ms)

        channel.send_pdu(pdu, start_ms)

        if not expect_response:
            if self.step_callback is not None:
                self._now_ms = self.step_callback(step_dt_ms)
            return None

        elapsed = 0.0
        current_ms = start_ms
        while elapsed <= timeout:
            if self.step_callback is not None:
                current_ms = self.step_callback(step_dt_ms)
                self._now_ms = current_ms
            else:
                current_ms += step_dt_ms
            elapsed += step_dt_ms

            self._poll_rx(current_ms)
            channel.tick(current_ms)

            resp_pdu = channel.pop_pdu()
            if resp_pdu is not None:
                return self._parse_response(ecu_name, pdu, resp_pdu, elapsed)

        raise UDSTimeoutError(
            f"Diagnostic request to {ecu_name} (SID 0x{pdu[0]:02X}) timed out after {timeout:.0f} ms."
        )

    def send_functional(
        self, pdu: bytes, step_dt_ms: float = 10.0, now_ms: Optional[float] = None
    ) -> None:
        """Broadcast a functional request on 0x7DF (e.g., TesterPresent 0x3E 0x80)."""
        start_ms = (
            now_ms
            if now_ms is not None
            else (self.clock_getter() if self.clock_getter is not None else self._now_ms)
        )
        func_chan = IsoTpChannel(
            endpoint=self.endpoint,
            tx_can_id=self.diag_config.functional_req_id,
            rx_can_id=0x7E8,
        )
        func_chan.send_pdu(pdu, start_ms)
        if self.step_callback is not None:
            self._now_ms = self.step_callback(step_dt_ms)

    @staticmethod
    def _parse_response(
        ecu_name: str, req: bytes, resp: bytes, elapsed_ms: float
    ) -> UDSResponse:
        if len(resp) >= 3 and resp[0] == 0x7F:
            nrc = resp[2]
            return UDSResponse(
                ecu_name=ecu_name,
                raw_request=req,
                raw_response=resp,
                positive=False,
                service_id=resp[1],
                nrc=nrc,
                nrc_name=NRC_DESCRIPTIONS.get(nrc, "unknownNRC"),
                payload=resp[3:],
                elapsed_ms=elapsed_ms,
            )
        return UDSResponse(
            ecu_name=ecu_name,
            raw_request=req,
            raw_response=resp,
            positive=True,
            service_id=resp[0] - 0x40,
            payload=resp[1:],
            elapsed_ms=elapsed_ms,
        )

    # ---- High-level UDS service wrappers ----

    def diagnostic_session_control(
        self, ecu_name: str, session: int, suppress_positive: bool = False
    ) -> Optional[UDSResponse]:
        sub = session | (0x80 if suppress_positive else 0x00)
        return self.send_request(
            ecu_name, bytes([0x10, sub]), expect_response=not suppress_positive
        )

    def ecu_reset(
        self, ecu_name: str, reset_type: int = 0x01, suppress_positive: bool = False
    ) -> Optional[UDSResponse]:
        sub = reset_type | (0x80 if suppress_positive else 0x00)
        return self.send_request(
            ecu_name, bytes([0x11, sub]), expect_response=not suppress_positive
        )

    def read_data_by_identifier(self, ecu_name: str, did: int) -> UDSResponse:
        req = bytes([0x22, (did >> 8) & 0xFF, did & 0xFF])
        resp = self.send_request(ecu_name, req)
        assert resp is not None
        return resp

    def read_dtc_count(self, ecu_name: str, status_mask: int = 0xFF) -> Tuple[UDSResponse, int]:
        req = bytes([0x19, 0x01, status_mask & 0xFF])
        resp = self.send_request(ecu_name, req)
        assert resp is not None
        count = 0
        if resp.positive and len(resp.payload) >= 5:
            count = (resp.payload[3] << 8) | resp.payload[4]
        return resp, count

    def read_dtc_by_status_mask(
        self, ecu_name: str, status_mask: int = 0xFF
    ) -> Tuple[UDSResponse, List[Tuple[bytes, int]]]:
        req = bytes([0x19, 0x02, status_mask & 0xFF])
        resp = self.send_request(ecu_name, req)
        assert resp is not None
        dtcs: List[Tuple[bytes, int]] = []
        if resp.positive and len(resp.payload) >= 2:
            body = resp.payload[2:]  # skip subfn (0x02) + availabilityMask
            for i in range(0, len(body) - 3, 4):
                dtcs.append((body[i : i + 3], body[i + 3]))
        return resp, dtcs

    def clear_diagnostic_information(
        self, ecu_name: str, group_of_dtc: int = 0xFFFFFF
    ) -> UDSResponse:
        req = bytes(
            [
                0x14,
                (group_of_dtc >> 16) & 0xFF,
                (group_of_dtc >> 8) & 0xFF,
                group_of_dtc & 0xFF,
            ]
        )
        resp = self.send_request(ecu_name, req)
        assert resp is not None
        return resp

    def tester_present(
        self, ecu_name: str, suppress_positive: bool = False
    ) -> Optional[UDSResponse]:
        sub = 0x80 if suppress_positive else 0x00
        return self.send_request(
            ecu_name, bytes([0x3E, sub]), expect_response=not suppress_positive
        )

    @staticmethod
    def dtc_matches_sae(dtc_bytes: bytes, sae_code: str) -> bool:
        return dtc_bytes == encode_sae_dtc_bytes(sae_code)
