"""Phase 6 tests: ISO-TP multi-frame transport and UDS diagnostic services (0x10..0x3E, 0x7F)."""

from __future__ import annotations

import struct

import pytest

from can_network import CANBusManager
from config.settings import CANConfig, get_default_config
from dbc import DBCCodec
from diagnostics import (
    UDSClient,
    UDSNegativeResponseCode,
    UDSServer,
    UDSSession,
    UDSTimeoutError,
)
from ecu import BMSECU, ECUState, EngineECU, TransmissionECU
from simulation.clock import SimulationClock


def _setup_diag_env(channel: str):
    cfg = get_default_config(interface="virtual", channel=channel)
    codec = DBCCodec()
    bus = CANBusManager(CANConfig(interface="virtual", channel=channel))
    eng = EngineECU(cfg.ecus["EngineECU"], bus.create_endpoint("EngineECU"), codec=codec)
    tcu = TransmissionECU(cfg.ecus["TCU"], bus.create_endpoint("TCU"), codec=codec)
    bms = BMSECU(cfg.ecus["BMS"], bus.create_endpoint("BMS"), codec=codec)

    servers = {
        "EngineECU": UDSServer(eng, cfg.diagnostics),
        "TCU": UDSServer(tcu, cfg.diagnostics),
        "BMS": UDSServer(bms, cfg.diagnostics),
    }

    clock = SimulationClock()

    def step_all(dt_ms: float) -> float:
        for ecu in (eng, tcu, bms):
            ecu.step(dt_ms, clock.now_ms)
        return clock.step(dt_ms)

    client = UDSClient(
        endpoint=bus.create_endpoint("Tester"),
        ecu_configs=cfg.ecus,
        diag_config=cfg.diagnostics,
        step_callback=step_all,
    )
    return bus, clock, step_all, (eng, tcu, bms), servers, client


def test_uds_session_control_tester_present_and_s3_timeout() -> None:
    bus, clock, step_all, (eng, _, _), servers, client = _setup_diag_env("phase6_bus_1")
    with bus:
        # Enter Extended Diagnostic Session (0x03)
        resp = client.diagnostic_session_control("EngineECU", UDSSession.EXTENDED)
        assert resp is not None and resp.positive
        assert resp.service_id == 0x10
        assert resp.payload[0] == 0x03
        assert servers["EngineECU"].session == UDSSession.EXTENDED

        # Tester Present (0x3E 0x00) positive response
        tp_resp = client.tester_present("EngineECU", suppress_positive=False)
        assert tp_resp is not None and tp_resp.positive
        assert tp_resp.raw_response == b"\x7E\x00"

        # Advance 4000 ms (< 5000 ms S3) then refresh silently via 0x3E 0x80
        for _ in range(400):
            step_all(10.0)
        assert servers["EngineECU"].session == UDSSession.EXTENDED
        assert client.tester_present("EngineECU", suppress_positive=True) is None

        # Advance another 3000 ms (still < 5000 ms since refresh) -> stays Extended
        for _ in range(300):
            step_all(10.0)
        assert servers["EngineECU"].session == UDSSession.EXTENDED

        # Advance past 5000 ms without TesterPresent -> reverts to Default
        for _ in range(250):
            step_all(10.0)
        assert servers["EngineECU"].session == UDSSession.DEFAULT


def test_uds_read_did_single_and_multiframe_isotp() -> None:
    bus, _, _, (eng, tcu, bms), _, client = _setup_diag_env("phase6_bus_2")
    with bus:
        # Multi-frame VIN (17 bytes -> 20-byte UDS response: 62 F1 90 + 17 ASCII)
        vin_resp = client.read_data_by_identifier("EngineECU", 0xF190)
        assert vin_resp.positive
        assert vin_resp.payload[:2] == b"\xF1\x90"
        assert vin_resp.payload[2:].decode("ascii") == eng.config.vin
        assert len(vin_resp.raw_response) == 20

        # Verify ISO-TP FF (0x10 0x14), FC (0x30), and CF (0x21, 0x22) appeared on the bus
        diag_frames = [h for h in bus.history if h.arbitration_id in (0x7E0, 0x7E8)]
        pci_types = [(f.data[0] >> 4) & 0x0F for f in diag_frames]
        assert 0x1 in pci_types  # First Frame
        assert 0x3 in pci_types  # Flow Control
        assert 0x2 in pci_types  # Consecutive Frame

        # Live telemetry DID 0x0100 on BMS
        bms_live = client.read_data_by_identifier("BMS", 0x0100)
        assert bms_live.positive
        volt_raw, soc_raw, _ = struct.unpack(">HBB", bms_live.payload[2:])
        assert volt_raw / 100.0 == pytest.approx(bms.signals["BatteryVoltage"], abs=0.05)
        assert soc_raw / 2.0 == pytest.approx(bms.signals["BatterySOC"], abs=0.5)

        # Software version DID 0xF194 on TCU (multi-frame)
        sw_resp = client.read_data_by_identifier("TCU", 0xF194)
        assert sw_resp.positive
        assert sw_resp.payload[2:].decode("ascii") == tcu.config.software_version


def test_uds_ecu_reset_session_gating_and_execution() -> None:
    bus, _, step_all, (eng, _, _), servers, client = _setup_diag_env("phase6_bus_3")
    with bus:
        # 0x11 in DEFAULT session must return NRC 0x7F
        nrc_resp = client.ecu_reset("EngineECU", reset_type=0x01)
        assert nrc_resp is not None and not nrc_resp.positive
        assert nrc_resp.nrc == UDSNegativeResponseCode.SERVICE_NOT_SUPPORTED_IN_ACTIVE_SESSION

        # Switch to EXTENDED session and execute 0x11 0x01
        assert client.diagnostic_session_control("EngineECU", UDSSession.EXTENDED).positive
        rst_resp = client.ecu_reset("EngineECU", reset_type=0x01)
        assert rst_resp is not None and rst_resp.positive
        assert rst_resp.raw_response == b"\x51\x01"
        assert eng.state == ECUState.RESETTING
        assert servers["EngineECU"].session == UDSSession.DEFAULT

        # Step past 40 ms reset duration -> recovers to RUN
        for _ in range(5):
            step_all(10.0)
        assert eng.state == ECUState.RUN


def test_uds_read_and_clear_dtc_including_multiframe() -> None:
    bus, clock, _, (eng, _, _), _, client = _setup_diag_env("phase6_bus_4")
    with bus:
        # Record 2 active DTCs on EngineECU so 0x19 0x02 response is 3 + 8 = 11 bytes (multi-frame!)
        eng.dtc_store.report_condition(
            "P0217", "Engine Coolant Overtemperature", "CRITICAL", True, clock.now_ms, immediate=True
        )
        eng.dtc_store.report_condition(
            "U0101", "Lost Communication with TCU", "CRITICAL", True, clock.now_ms, immediate=True
        )

        cnt_resp, count = client.read_dtc_count("EngineECU", status_mask=0xFF)
        assert cnt_resp.positive
        assert count == 2

        list_resp, dtcs = client.read_dtc_by_status_mask("EngineECU", status_mask=0xFF)
        assert list_resp.positive
        assert len(dtcs) == 2
        assert any(client.dtc_matches_sae(b, "P0217") for b, _ in dtcs)
        assert any(client.dtc_matches_sae(b, "U0101") for b, _ in dtcs)

        # Clear DTCs via 0x14 0xFFFFFF
        clr_resp = client.clear_diagnostic_information("EngineECU", 0xFFFFFF)
        assert clr_resp.positive
        assert clr_resp.raw_response == b"\x54"

        _, count_after = client.read_dtc_count("EngineECU", status_mask=0xFF)
        assert count_after == 0


def test_uds_negative_responses_and_request_timeout() -> None:
    bus, _, _, (_, tcu, _), servers, client = _setup_diag_env("phase6_bus_5")
    with bus:
        # 0x11: Service not supported (0x27 SecurityAccess not implemented)
        r1 = client.send_request("EngineECU", b"\x27\x01")
        assert not r1.positive and r1.nrc == UDSNegativeResponseCode.SERVICE_NOT_SUPPORTED

        # 0x12: Subfunction not supported (0x10 0x09)
        r2 = client.diagnostic_session_control("EngineECU", 0x09)
        assert not r2.positive and r2.nrc == UDSNegativeResponseCode.SUBFUNCTION_NOT_SUPPORTED

        # 0x13: Invalid message length (0x22 with 1 byte DID)
        r3 = client.send_request("EngineECU", b"\x22\xF1")
        assert not r3.positive
        assert r3.nrc == UDSNegativeResponseCode.INCORRECT_MESSAGE_LENGTH_OR_INVALID_FORMAT

        # 0x31: Unknown DID
        r4 = client.read_data_by_identifier("EngineECU", 0x9999)
        assert not r4.positive and r4.nrc == UDSNegativeResponseCode.REQUEST_OUT_OF_RANGE

        # 0x22: Conditions not correct when clearing DTCs while vehicle speed > 10 km/h
        tcu.signals["VehicleSpeed"] = 45.0
        r5 = client.clear_diagnostic_information("TCU", 0xFFFFFF)
        assert not r5.positive and r5.nrc == UDSNegativeResponseCode.CONDITIONS_NOT_CORRECT

        # Diagnostic request timeout fault
        servers["EngineECU"].drop_responses = True
        with pytest.raises(UDSTimeoutError):
            client.read_data_by_identifier("EngineECU", 0xF190)
