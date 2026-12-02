"""UDS (ISO 14229 concepts) diagnostic server attached to a virtual ECU.

Scope notice: Implements core diagnostic services (0x10, 0x11, 0x14, 0x19, 0x22,
0x3E) and Negative Response Codes (0x7F) over ISO-TP. Does not claim full ISO 14229
compliance.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
import struct
from typing import Dict, Optional, Tuple

from can_network import CANFrame
from config.logging_config import get_logger
from config.settings import DiagnosticConfig
from diagnostics.isotp import IsoTpChannel, IsoTpConfig, IsoTpError
from ecu.base_ecu import BaseECU, ECUState

_LOGGER = get_logger("uds_server")


class UDSSession(IntEnum):
    DEFAULT = 0x01
    PROGRAMMING = 0x02
    EXTENDED = 0x03


class UDSService(IntEnum):
    DIAGNOSTIC_SESSION_CONTROL = 0x10
    ECU_RESET = 0x11
    CLEAR_DIAGNOSTIC_INFORMATION = 0x14
    READ_DTC_INFORMATION = 0x19
    READ_DATA_BY_IDENTIFIER = 0x22
    TESTER_PRESENT = 0x3E


class UDSNegativeResponseCode(IntEnum):
    SERVICE_NOT_SUPPORTED = 0x11
    SUBFUNCTION_NOT_SUPPORTED = 0x12
    INCORRECT_MESSAGE_LENGTH_OR_INVALID_FORMAT = 0x13
    CONDITIONS_NOT_CORRECT = 0x22
    REQUEST_OUT_OF_RANGE = 0x31
    SUBFUNCTION_NOT_SUPPORTED_IN_ACTIVE_SESSION = 0x7E
    SERVICE_NOT_SUPPORTED_IN_ACTIVE_SESSION = 0x7F


NRC_DESCRIPTIONS: Dict[int, str] = {
    0x11: "serviceNotSupported",
    0x12: "subFunctionNotSupported",
    0x13: "incorrectMessageLengthOrInvalidFormat",
    0x22: "conditionsNotCorrect",
    0x31: "requestOutOfRange",
    0x7E: "subFunctionNotSupportedInActiveSession",
    0x7F: "serviceNotSupportedInActiveSession",
}


@dataclass
class _PendingResponse:
    pdu: bytes
    send_at_ms: float
    reset_after_tx: bool = False
    now_ms_for_reset: float = 0.0


class UDSServer:
    """Handles UDS requests over ISO-TP for one virtual ECU."""

    def __init__(
        self,
        ecu: BaseECU,
        diag_config: Optional[DiagnosticConfig] = None,
    ) -> None:
        self.ecu = ecu
        self.diag_config = diag_config or DiagnosticConfig()
        self.isotp = IsoTpChannel(
            endpoint=ecu.endpoint,
            tx_can_id=ecu.config.diag_resp_id,
            rx_can_id=ecu.config.diag_req_id,
            config=IsoTpConfig(
                block_size=self.diag_config.isotp_block_size,
                st_min_ms=self.diag_config.isotp_st_min_ms,
                padding_byte=self.diag_config.isotp_padding_byte,
            ),
        )
        self.session: UDSSession = UDSSession.DEFAULT
        self._s3_deadline_ms: Optional[float] = None
        self._pending_responses: list[_PendingResponse] = []

        # Fault-injection hooks for Phase 7 / timeout testing
        self.drop_responses: bool = False
        self.response_delay_ms: float = 0.0

        # Bind onto the host ECU
        self.ecu.diag_handler = self.on_can_frame
        self.ecu.diag_tick = self.tick

    def on_can_frame(self, frame: CANFrame, now_ms: float) -> None:
        """Process incoming physical or functional diagnostic CAN frame."""
        is_functional = frame.arbitration_id == self.diag_config.functional_req_id
        try:
            pdu = self.isotp.feed_frame(frame, now_ms)
        except IsoTpError as exc:
            _LOGGER.warning("%s ISO-TP RX error: %s", self.ecu.name, exc)
            return

        if pdu is not None:
            self._handle_uds_request(pdu, now_ms, is_functional=is_functional)

    def tick(self, now_ms: float) -> None:
        """Advance ISO-TP multi-frame TX, delayed responses, and S3 session timeout."""
        if (
            self.session != UDSSession.DEFAULT
            and self._s3_deadline_ms is not None
            and now_ms >= self._s3_deadline_ms
        ):
            _LOGGER.info("%s UDS S3Server timeout -> reverting to DEFAULT session", self.ecu.name)
            self.session = UDSSession.DEFAULT
            self._s3_deadline_ms = None

        # Dispatch any delayed UDS responses whose time has arrived
        still_pending: list[_PendingResponse] = []
        for item in self._pending_responses:
            if now_ms >= item.send_at_ms and not self.isotp.is_tx_busy:
                self.isotp.send_pdu(item.pdu, now_ms)
                if item.reset_after_tx:
                    self._execute_simulated_reset(item.now_ms_for_reset)
            else:
                still_pending.append(item)
        self._pending_responses = still_pending

        try:
            self.isotp.tick(now_ms)
        except IsoTpError as exc:
            _LOGGER.warning("%s ISO-TP tick error: %s", self.ecu.name, exc)

    def _refresh_s3(self, now_ms: float) -> None:
        if self.session != UDSSession.DEFAULT:
            self._s3_deadline_ms = now_ms + self.diag_config.s3_server_timeout_ms

    def _queue_response(
        self,
        pdu: bytes,
        now_ms: float,
        reset_after_tx: bool = False,
    ) -> None:
        if self.drop_responses:
            _LOGGER.warning("%s dropping UDS response (fault injected)", self.ecu.name)
            return

        if self.response_delay_ms <= 0.0 and not self.isotp.is_tx_busy:
            self.isotp.send_pdu(pdu, now_ms)
            if reset_after_tx:
                self._execute_simulated_reset(now_ms)
        else:
            self._pending_responses.append(
                _PendingResponse(
                    pdu=pdu,
                    send_at_ms=now_ms + self.response_delay_ms,
                    reset_after_tx=reset_after_tx,
                    now_ms_for_reset=now_ms,
                )
            )

    def _send_nrc(
        self, sid: int, nrc: UDSNegativeResponseCode, now_ms: float, is_functional: bool
    ) -> None:
        # Functional broadcast suppresses standard unsupported NRCs per ISO 14229
        if is_functional and nrc in (
            UDSNegativeResponseCode.SERVICE_NOT_SUPPORTED,
            UDSNegativeResponseCode.SUBFUNCTION_NOT_SUPPORTED,
            UDSNegativeResponseCode.REQUEST_OUT_OF_RANGE,
            UDSNegativeResponseCode.SUBFUNCTION_NOT_SUPPORTED_IN_ACTIVE_SESSION,
            UDSNegativeResponseCode.SERVICE_NOT_SUPPORTED_IN_ACTIVE_SESSION,
        ):
            return
        self._queue_response(bytes([0x7F, sid, int(nrc)]), now_ms)

    def _handle_uds_request(self, pdu: bytes, now_ms: float, is_functional: bool) -> None:
        if not pdu:
            return
        sid = pdu[0]
        self._refresh_s3(now_ms)

        if sid == UDSService.DIAGNOSTIC_SESSION_CONTROL:
            self._svc_session_control(pdu, now_ms, is_functional)
        elif sid == UDSService.ECU_RESET:
            self._svc_ecu_reset(pdu, now_ms, is_functional)
        elif sid == UDSService.READ_DATA_BY_IDENTIFIER:
            self._svc_read_did(pdu, now_ms, is_functional)
        elif sid == UDSService.READ_DTC_INFORMATION:
            self._svc_read_dtc(pdu, now_ms, is_functional)
        elif sid == UDSService.CLEAR_DIAGNOSTIC_INFORMATION:
            self._svc_clear_dtc(pdu, now_ms, is_functional)
        elif sid == UDSService.TESTER_PRESENT:
            self._svc_tester_present(pdu, now_ms, is_functional)
        else:
            self._send_nrc(sid, UDSNegativeResponseCode.SERVICE_NOT_SUPPORTED, now_ms, is_functional)

    def _svc_session_control(self, pdu: bytes, now_ms: float, is_functional: bool) -> None:
        sid = UDSService.DIAGNOSTIC_SESSION_CONTROL
        if len(pdu) != 2:
            self._send_nrc(sid, UDSNegativeResponseCode.INCORRECT_MESSAGE_LENGTH_OR_INVALID_FORMAT, now_ms, is_functional)
            return
        raw_sub = pdu[1]
        suppress = bool(raw_sub & 0x80)
        sub = raw_sub & 0x7F

        if sub not in (UDSSession.DEFAULT, UDSSession.EXTENDED):
            self._send_nrc(sid, UDSNegativeResponseCode.SUBFUNCTION_NOT_SUPPORTED, now_ms, is_functional)
            return

        self.session = UDSSession(sub)
        if self.session == UDSSession.DEFAULT:
            self._s3_deadline_ms = None
        else:
            self._refresh_s3(now_ms)

        if not suppress:
            p2 = self.diag_config.p2_timeout_ms
            p2_star_10ms = self.diag_config.p2_star_timeout_ms // 10
            resp = struct.pack(">BBHH", sid + 0x40, sub, p2, p2_star_10ms)
            self._queue_response(resp, now_ms)

    def _svc_ecu_reset(self, pdu: bytes, now_ms: float, is_functional: bool) -> None:
        sid = UDSService.ECU_RESET
        if len(pdu) != 2:
            self._send_nrc(sid, UDSNegativeResponseCode.INCORRECT_MESSAGE_LENGTH_OR_INVALID_FORMAT, now_ms, is_functional)
            return

        if self.session == UDSSession.DEFAULT:
            self._send_nrc(
                sid,
                UDSNegativeResponseCode.SERVICE_NOT_SUPPORTED_IN_ACTIVE_SESSION,
                now_ms,
                is_functional,
            )
            return

        raw_sub = pdu[1]
        suppress = bool(raw_sub & 0x80)
        sub = raw_sub & 0x7F
        if sub not in (0x01, 0x03):
            self._send_nrc(sid, UDSNegativeResponseCode.SUBFUNCTION_NOT_SUPPORTED, now_ms, is_functional)
            return

        if suppress:
            self._execute_simulated_reset(now_ms)
        else:
            self._queue_response(bytes([sid + 0x40, sub]), now_ms, reset_after_tx=True)

    def _execute_simulated_reset(self, now_ms: float) -> None:
        self.session = UDSSession.DEFAULT
        self._s3_deadline_ms = None
        self.ecu.trigger_reset(now_ms=now_ms, reset_duration_ms=40.0)

    def _svc_read_did(self, pdu: bytes, now_ms: float, is_functional: bool) -> None:
        sid = UDSService.READ_DATA_BY_IDENTIFIER
        if len(pdu) < 3 or (len(pdu) - 1) % 2 != 0:
            self._send_nrc(sid, UDSNegativeResponseCode.INCORRECT_MESSAGE_LENGTH_OR_INVALID_FORMAT, now_ms, is_functional)
            return

        out = bytearray([sid + 0x40])
        for idx in range(1, len(pdu), 2):
            did = (pdu[idx] << 8) | pdu[idx + 1]
            payload = self._resolve_did(did)
            if payload is None:
                self._send_nrc(sid, UDSNegativeResponseCode.REQUEST_OUT_OF_RANGE, now_ms, is_functional)
                return
            out.extend(pdu[idx : idx + 2])
            out.extend(payload)

        self._queue_response(bytes(out), now_ms)

    def _resolve_did(self, did: int) -> Optional[bytes]:
        if did == 0xF190:  # VIN (17 bytes -> multi-frame ISO-TP)
            return self.ecu.config.vin.encode("ascii")
        if did == 0xF194:  # Software version (multi-frame ISO-TP)
            return self.ecu.config.software_version.encode("ascii")
        if did == 0xF18C:  # Serial number (multi-frame ISO-TP)
            return self.ecu.config.serial_number.encode("ascii")
        if did == 0xF186:  # Active diagnostic session
            return bytes([int(self.session)])
        if did == 0x0101:  # Operating state ASCII
            return self.ecu.state.value.encode("ascii")
        if did == 0x0100:  # Live primary ECU measurement snapshot (4 bytes)
            sigs = self.ecu.signals
            if self.ecu.name == "EngineECU":
                rpm_raw = max(0, min(65535, int(round(sigs.get("EngineRPM", 0.0) * 4))))
                temp_raw = max(0, min(255, int(round(sigs.get("EngineCoolantTemp", 0.0) + 40))))
                thr_raw = max(0, min(255, int(round(sigs.get("ThrottlePos", 0.0) * 2))))
                return struct.pack(">HBB", rpm_raw, temp_raw, thr_raw)
            if self.ecu.name == "TCU":
                spd_raw = max(0, min(65535, int(round(sigs.get("VehicleSpeed", 0.0) * 100))))
                temp_raw = max(-40, min(127, int(round(sigs.get("TransOilTemp", 0.0)))))
                gear_raw = max(-1, min(6, int(round(sigs.get("CurrentGear", 0.0)))))
                return struct.pack(">Hbb", spd_raw, temp_raw, gear_raw)
            if self.ecu.name == "BMS":
                volt_raw = max(0, min(65535, int(round(sigs.get("BatteryVoltage", 0.0) * 100))))
                soc_raw = max(0, min(200, int(round(sigs.get("BatterySOC", 0.0) * 2))))
                state_code = 1 if self.ecu.state == ECUState.RUN else 2
                return struct.pack(">HBB", volt_raw, soc_raw, state_code)
        return None

    def _svc_read_dtc(self, pdu: bytes, now_ms: float, is_functional: bool) -> None:
        sid = UDSService.READ_DTC_INFORMATION
        if len(pdu) < 2:
            self._send_nrc(sid, UDSNegativeResponseCode.INCORRECT_MESSAGE_LENGTH_OR_INVALID_FORMAT, now_ms, is_functional)
            return

        sub = pdu[1] & 0x7F
        if sub not in (0x01, 0x02):
            self._send_nrc(sid, UDSNegativeResponseCode.SUBFUNCTION_NOT_SUPPORTED, now_ms, is_functional)
            return

        if len(pdu) != 3:
            self._send_nrc(sid, UDSNegativeResponseCode.INCORRECT_MESSAGE_LENGTH_OR_INVALID_FORMAT, now_ms, is_functional)
            return

        status_mask = pdu[2]
        matching = self.ecu.dtc_store.get_by_status_mask(status_mask)
        availability_mask = 0xFF

        if sub == 0x01:  # reportNumberOfDTCByStatusMask
            resp = struct.pack(">BBBBH", sid + 0x40, 0x01, availability_mask, 0x01, len(matching))
            self._queue_response(resp, now_ms)
            return

        # 0x02: reportDTCByStatusMask
        out = bytearray([sid + 0x40, 0x02, availability_mask])
        for rec in matching:
            out.extend(rec.dtc_bytes)
            out.append(rec.status_mask & 0xFF)
        self._queue_response(bytes(out), now_ms)

    def _svc_clear_dtc(self, pdu: bytes, now_ms: float, is_functional: bool) -> None:
        sid = UDSService.CLEAR_DIAGNOSTIC_INFORMATION
        if len(pdu) != 4:
            self._send_nrc(sid, UDSNegativeResponseCode.INCORRECT_MESSAGE_LENGTH_OR_INVALID_FORMAT, now_ms, is_functional)
            return

        group = (pdu[1] << 16) | (pdu[2] << 8) | pdu[3]
        if group != 0xFFFFFF:
            self._send_nrc(sid, UDSNegativeResponseCode.REQUEST_OUT_OF_RANGE, now_ms, is_functional)
            return

        # Conditions check: disallow clearing while vehicle speed is high (if known by TCU/Engine)
        speed = self.ecu.signals.get("VehicleSpeed", self.ecu.peer_signals.get("VehicleSpeed", 0.0))
        if speed > 10.0:
            self._send_nrc(sid, UDSNegativeResponseCode.CONDITIONS_NOT_CORRECT, now_ms, is_functional)
            return

        self.ecu.dtc_store.clear_all()
        if self.ecu.state == ECUState.DEGRADED:
            self.ecu.set_state(ECUState.RUN)
        self._queue_response(bytes([sid + 0x40]), now_ms)

    def _svc_tester_present(self, pdu: bytes, now_ms: float, is_functional: bool) -> None:
        sid = UDSService.TESTER_PRESENT
        if len(pdu) != 2:
            self._send_nrc(sid, UDSNegativeResponseCode.INCORRECT_MESSAGE_LENGTH_OR_INVALID_FORMAT, now_ms, is_functional)
            return

        raw_sub = pdu[1]
        suppress = bool(raw_sub & 0x80)
        sub = raw_sub & 0x7F
        if sub != 0x00:
            self._send_nrc(sid, UDSNegativeResponseCode.SUBFUNCTION_NOT_SUPPORTED, now_ms, is_functional)
            return

        self._refresh_s3(now_ms)
        if not suppress:
            self._queue_response(bytes([sid + 0x40, 0x00]), now_ms)
