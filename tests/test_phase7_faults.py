"""Phase 7 tests: All 7 configurable faults, DTC lifecycle, UDS retrieval, and engine reset."""

from __future__ import annotations

import pytest

from config.settings import get_default_config
from diagnostics import UDSTimeoutError
from ecu import ECUState
from faults import FAULT_CATALOG
from simulation import SimulationEngine, SimulationStatus


def _make_engine(channel: str) -> SimulationEngine:
    cfg = get_default_config(interface="virtual", channel=channel)
    return SimulationEngine(cfg)


def test_fault_catalog_has_all_seven_required_faults() -> None:
    expected = {
        "FLT_ENG_OVERHEAT",
        "FLT_BMS_LOW_VOLT",
        "FLT_TCU_OVERHEAT",
        "FLT_MISSING_CAN_MSG",
        "FLT_ECU_COMM_TIMEOUT",
        "FLT_INVALID_CAN_PAYLOAD",
        "FLT_DIAG_REQ_TIMEOUT",
    }
    assert set(FAULT_CATALOG.keys()) == expected
    for fid, fdef in FAULT_CATALOG.items():
        assert fdef.fault_id == fid
        assert fdef.description
        assert fdef.detection_condition
        assert fdef.associated_dtc


def test_thermal_and_voltage_fault_injection_and_dtc_clearing() -> None:
    with _make_engine("phase7_bus_1") as sim:
        sim.start()
        sim.run_for(100.0)

        # Inject Engine Overheat (P0217), Low Voltage (P0562), and TCU Overheat (P0218)
        sim.inject_fault("FLT_ENG_OVERHEAT")
        sim.inject_fault("FLT_BMS_LOW_VOLT")
        sim.inject_fault("FLT_TCU_OVERHEAT")
        sim.run_for(100.0)

        snap = sim.get_network_snapshot()
        assert "P0217" in snap["ecus"]["EngineECU"]["active_dtcs"]
        assert "P0562" in snap["ecus"]["BMS"]["active_dtcs"]
        assert "P0218" in snap["ecus"]["TCU"]["active_dtcs"]
        assert snap["ecus"]["EngineECU"]["state"] == ECUState.DEGRADED.value

        # Verify UDS 0x19 reads P0217 from EngineECU
        _, dtcs = sim.uds_client.read_dtc_by_status_mask("EngineECU", 0xFF)
        assert any(sim.uds_client.dtc_matches_sae(b, "P0217") for b, _ in dtcs)

        # Heal faults and clear DTCs via UDS 0x14
        sim.clear_all_faults()
        sim.run_for(150.0)

        # Ensure vehicle speed <= 10 km/h before clearing on TCU (set throttle=0 and settle)
        sim.set_engine_throttle(0.0)
        sim.run_for(1500.0)

        for ecu_name in ("EngineECU", "TCU", "BMS"):
            clr = sim.uds_client.clear_diagnostic_information(ecu_name, 0xFFFFFF)
            assert clr.positive

        snap_after = sim.get_network_snapshot()
        assert snap_after["dtcs"] == []
        assert snap_after["ecus"]["EngineECU"]["state"] == ECUState.RUN.value


def test_missing_can_msg_and_ecu_comm_timeout_faults() -> None:
    with _make_engine("phase7_bus_2") as sim:
        sim.run_for(100.0)

        # Missing TCU CAN message 0x200 -> EngineECU raises U0101
        sim.inject_fault("FLT_MISSING_CAN_MSG")
        sim.run_for(250.0)
        assert "U0101" in sim.get_network_snapshot()["ecus"]["EngineECU"]["active_dtcs"]

        sim.clear_fault("FLT_MISSING_CAN_MSG")
        sim.run_for(100.0)
        assert sim.get_network_snapshot()["ecus"]["EngineECU"]["active_dtcs"] == []

        # EngineECU communication timeout -> TCU and BMS raise U0100
        sim.inject_fault("FLT_ECU_COMM_TIMEOUT")
        sim.run_for(250.0)
        snap = sim.get_network_snapshot()
        assert "U0100" in snap["ecus"]["TCU"]["active_dtcs"]
        assert "U0100" in snap["ecus"]["BMS"]["active_dtcs"]


def test_invalid_can_payload_and_diag_timeout_faults() -> None:
    with _make_engine("phase7_bus_3") as sim:
        sim.run_for(60.0)

        sim.inject_fault("FLT_INVALID_CAN_PAYLOAD")
        sim.run_for(100.0)
        snap = sim.get_network_snapshot()
        assert "U0401" in snap["ecus"]["TCU"]["active_dtcs"]
        assert snap["ecus"]["TCU"]["error_count"] >= 1

        sim.clear_fault("FLT_INVALID_CAN_PAYLOAD")
        sim.inject_fault("FLT_DIAG_REQ_TIMEOUT")
        with pytest.raises(UDSTimeoutError):
            sim.uds_client.read_data_by_identifier("EngineECU", 0xF190)

        sim.clear_fault("FLT_DIAG_REQ_TIMEOUT")
        resp = sim.uds_client.read_data_by_identifier("EngineECU", 0xF190)
        assert resp.positive


def test_simulation_reset_clears_faults_and_clock() -> None:
    with _make_engine("phase7_bus_4") as sim:
        sim.start()
        sim.inject_fault("FLT_ENG_OVERHEAT")
        sim.run_for(200.0)
        assert sim.clock.now_ms >= 200.0
        assert sim.fault_injector.is_active("FLT_ENG_OVERHEAT") is True

        sim.reset()
        assert sim.status == SimulationStatus.RUNNING
        assert sim.clock.now_ms == 0.0
        assert sim.fault_injector.is_active("FLT_ENG_OVERHEAT") is False
        assert sim.get_network_snapshot()["dtcs"] == []
