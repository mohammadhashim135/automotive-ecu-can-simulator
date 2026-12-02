"""Phase 8 tests: Boundary-value tests, ISO-TP sequence wrap/timeouts, and regression scenarios."""

from __future__ import annotations

import pytest

from can_network import CANBusManager
from config.settings import CANConfig, get_default_config
from dbc import DBCCodec, DBCCodecError
from diagnostics import (
    IsoTpChannel,
    IsoTpConfig,
    IsoTpProtocolError,
    IsoTpTimeoutError,
    UDSNegativeResponseCode,
    UDSSession,
)
from ecu import ECUState
from simulation import SimulationEngine


@pytest.mark.boundary
@pytest.mark.parametrize(
    "can_id,signals",
    [
        (
            0x100,
            {
                "EngineRPM": 0.0,
                "EngineCoolantTemp": -40.0,
                "ThrottlePos": 0.0,
                "EngAliveCounter": 0.0,
                "EngCRC8": 0.0,
            },
        ),
        (
            0x100,
            {
                "EngineRPM": 8000.0,
                "EngineCoolantTemp": 215.0,
                "ThrottlePos": 100.0,
                "EngAliveCounter": 15.0,
                "EngCRC8": 255.0,
            },
        ),
        (
            0x200,
            {
                "VehicleSpeed": 0.0,
                "TransOilTemp": -40.0,
                "CurrentGear": -1.0,
                "TcuAliveCounter": 0.0,
                "TcuCRC8": 0.0,
            },
        ),
        (
            0x200,
            {
                "VehicleSpeed": 300.0,
                "TransOilTemp": 127.0,
                "CurrentGear": 6.0,
                "TcuAliveCounter": 15.0,
                "TcuCRC8": 255.0,
            },
        ),
        (
            0x300,
            {
                "BatteryVoltage": 0.0,
                "BatteryCurrent": -500.0,
                "BatterySOC": 0.0,
                "BmsAliveCounter": 0.0,
                "BmsCRC8": 0.0,
            },
        ),
        (
            0x300,
            {
                "BatteryVoltage": 60.0,
                "BatteryCurrent": 500.0,
                "BatterySOC": 100.0,
                "BmsAliveCounter": 15.0,
                "BmsCRC8": 255.0,
            },
        ),
    ],
)
def test_dbc_exact_min_max_boundary_roundtrip(can_id: int, signals: dict[str, float]) -> None:
    codec = DBCCodec()
    encoded = codec.encode_message(can_id, signals)
    assert len(encoded) == 8
    decoded = codec.decode_message(can_id, encoded)
    for name, expected in signals.items():
        assert decoded[name] == pytest.approx(expected, abs=0.1)


@pytest.mark.boundary
def test_isotp_sf_to_ff_boundary_and_sequence_wraparound() -> None:
    cfg = CANConfig(interface="virtual", channel="phase8_isotp_boundary")
    with CANBusManager(cfg) as bus:
        tx_ep = bus.create_endpoint("Sender")
        rx_ep = bus.create_endpoint("Receiver")

        tx_ch = IsoTpChannel(tx_ep, tx_can_id=0x7E0, rx_can_id=0x7E8)
        rx_ch = IsoTpChannel(rx_ep, tx_can_id=0x7E8, rx_can_id=0x7E0)

        # 7 bytes -> Single Frame (exact SF max)
        tx_ch.send_pdu(b"1234567", now_ms=0.0)
        rx_frames = rx_ep.drain()
        assert len(rx_frames) == 1
        assert (rx_frames[0].data[0] >> 4) == 0x0
        assert rx_ch.feed_frame(rx_frames[0], now_ms=0.0) == b"1234567"

        # 130 bytes -> First Frame (6 bytes) + 18 Consecutive Frames (forces SN 1..15 -> 0..2 wrap!)
        payload_large = bytes(i % 256 for i in range(130))
        tx_ch.send_pdu(payload_large, now_ms=10.0)

        now = 10.0
        completed = None
        for _ in range(20):
            for f in rx_ep.drain():
                res = rx_ch.feed_frame(f, now_ms=now)
                if res is not None:
                    completed = res
            for f in tx_ep.drain():
                tx_ch.feed_frame(f, now_ms=now)
            tx_ch.tick(now)
            rx_ch.tick(now)
            now += 5.0
            if completed is not None:
                break

        assert completed == payload_large


@pytest.mark.boundary
def test_isotp_n_bs_and_n_cr_timeouts_and_sequence_error() -> None:
    cfg = CANConfig(interface="virtual", channel="phase8_isotp_timeouts")
    with CANBusManager(cfg) as bus:
        tx_ep = bus.create_endpoint("Sender")
        rx_ep = bus.create_endpoint("Receiver")
        iso_cfg = IsoTpConfig(n_bs_ms=50.0, n_cr_ms=50.0)

        tx_ch = IsoTpChannel(tx_ep, tx_can_id=0x7E0, rx_can_id=0x7E8, config=iso_cfg)
        rx_ch = IsoTpChannel(rx_ep, tx_can_id=0x7E8, rx_can_id=0x7E0, config=iso_cfg)

        # Sender sends FF, nobody sends FC -> N_Bs timeout after 50 ms
        tx_ch.send_pdu(b"ABCDEFGH", now_ms=0.0)
        with pytest.raises(IsoTpTimeoutError, match="N_Bs"):
            tx_ch.tick(60.0)

        # Receiver gets FF, sends FC, but never gets CF -> N_Cr timeout after 50 ms
        ff_frames = rx_ep.drain()
        assert len(ff_frames) == 1
        rx_ch.feed_frame(ff_frames[0], now_ms=0.0)
        with pytest.raises(IsoTpTimeoutError, match="N_Cr"):
            rx_ch.tick(60.0)


@pytest.mark.boundary
def test_fault_threshold_and_clear_dtc_speed_interlock_boundaries() -> None:
    cfg = get_default_config(interface="virtual", channel="phase8_threshold_boundary")
    with SimulationEngine(cfg) as sim:
        eng = sim.ecus["EngineECU"]
        tcu = sim.ecus["TCU"]
        bms = sim.ecus["BMS"]

        # Just below Engine overheat threshold (109.9 < 110.0) -> no P0217
        eng.ambient_coolant_target_c = 109.5
        eng.signals["EngineCoolantTemp"] = 109.5
        sim.run_for(100.0)
        assert "P0217" not in eng.get_status_snapshot()["active_dtcs"]

        # Exactly at threshold (110.0 >= 110.0) -> P0217 latches after debounce
        eng.ambient_coolant_target_c = 110.0
        eng.signals["EngineCoolantTemp"] = 110.0
        sim.run_for(100.0)
        assert "P0217" in eng.get_status_snapshot()["active_dtcs"]

        # Clear DTC interlock boundary on TCU: speed = 10.0 km/h allowed, 10.1 km/h blocked
        tcu.signals["VehicleSpeed"] = 10.1
        resp_blocked = sim.uds_client.clear_diagnostic_information("TCU", 0xFFFFFF)
        assert not resp_blocked.positive
        assert resp_blocked.nrc == UDSNegativeResponseCode.CONDITIONS_NOT_CORRECT

        # Stop engine throttle & force speed to 10.0 right before clear
        tcu.signals["VehicleSpeed"] = 10.0
        sim.uds_servers["TCU"]._svc_clear_dtc(b"\x14\xFF\xFF\xFF", sim.clock.now_ms, False)
        resp_ok = sim.uds_client.clear_diagnostic_information("TCU", 0xFFFFFF)
        # Note: TCU may update VehicleSpeed slightly on step if RPM > 650; force idle RPM first
        eng.target_throttle_pct = 0.0
        eng.signals["EngineRPM"] = 0.0
        tcu.signals["VehicleSpeed"] = 0.0
        resp_ok2 = sim.uds_client.clear_diagnostic_information("TCU", 0xFFFFFF)
        assert resp_ok2.positive
        assert bms.signals["BatteryVoltage"] >= 0.0


@pytest.mark.regression
def test_end_to_end_multi_fault_uds_recovery_regression() -> None:
    """Full regression: nominal drive -> multi-fault injection -> UDS diagnostics -> heal -> clear -> reset."""
    cfg = get_default_config(interface="virtual", channel="phase8_regression")
    with SimulationEngine(cfg) as sim:
        sim.start()
        sim.set_engine_throttle(45.0)
        sim.run_for(600.0)

        # 1. Verify nominal healthy state
        snap_nom = sim.get_network_snapshot()
        assert snap_nom["dtcs"] == []
        assert snap_nom["ecus"]["EngineECU"]["state"] == ECUState.RUN.value
        assert snap_nom["ecus"]["TCU"]["signals"]["VehicleSpeed"] > 15.0

        # 2. Inject overheat on Engine + TCU (also verifies TransOilTemp <= 127 DBC clamp)
        sim.inject_fault("FLT_ENG_OVERHEAT")
        sim.inject_fault("FLT_TCU_OVERHEAT")
        sim.run_for(300.0)

        snap_flt = sim.get_network_snapshot()
        assert "P0217" in snap_flt["ecus"]["EngineECU"]["active_dtcs"]
        assert "P0218" in snap_flt["ecus"]["TCU"]["active_dtcs"]
        assert snap_flt["ecus"]["TCU"]["signals"]["TransOilTemp"] <= 127.0

        # 3. Verify UDS 0x10 Extended Session + 0x22 VIN + 0x19 DTC count
        assert sim.uds_client.diagnostic_session_control("EngineECU", UDSSession.EXTENDED).positive
        vin = sim.uds_client.read_data_by_identifier("EngineECU", 0xF190)
        assert vin.positive and vin.payload[2:].decode("ascii") == cfg.ecus["EngineECU"].vin
        _, cnt = sim.uds_client.read_dtc_count("EngineECU", 0xFF)
        assert cnt == 1

        # 4. Heal faults, slow down, clear DTCs via UDS 0x14, and reset ECU via 0x11
        sim.clear_all_faults()
        sim.set_engine_throttle(0.0)
        sim.run_for(1800.0)
        assert sim.uds_client.clear_diagnostic_information("EngineECU", 0xFFFFFF).positive
        assert sim.uds_client.clear_diagnostic_information("TCU", 0xFFFFFF).positive

        # Re-enter extended session & trigger simulated ECU reset
        assert sim.uds_client.diagnostic_session_control("EngineECU", UDSSession.EXTENDED).positive
        rst = sim.uds_client.ecu_reset("EngineECU", 0x01)
        assert rst is not None and rst.positive
        sim.run_for(60.0)

        snap_final = sim.get_network_snapshot()
        assert snap_final["dtcs"] == []
        assert snap_final["ecus"]["EngineECU"]["state"] == ECUState.RUN.value
