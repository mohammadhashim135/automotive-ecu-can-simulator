"""Phase 4 tests: Three independent virtual ECUs, states, periodicity, and timeouts."""

from __future__ import annotations

from can_network import CANBusManager
from config.settings import CANConfig, get_default_config
from ecu import BMSECU, ECUState, EngineECU, TransmissionECU
from simulation.clock import SimulationClock


def _create_ecu_network(channel: str):
    cfg = get_default_config(interface="virtual", channel=channel)
    bus = CANBusManager(CANConfig(interface="virtual", channel=channel))
    eng = EngineECU(cfg.ecus["EngineECU"], bus.create_endpoint("EngineECU"))
    tcu = TransmissionECU(cfg.ecus["TCU"], bus.create_endpoint("TCU"))
    bms = BMSECU(cfg.ecus["BMS"], bus.create_endpoint("BMS"))
    return bus, eng, tcu, bms


def test_ecu_unique_ids_states_and_periodic_tx() -> None:
    bus, eng, tcu, bms = _create_ecu_network("phase4_bus_1")
    with bus:
        assert len({eng.ecu_id, tcu.ecu_id, bms.ecu_id}) == 3
        assert eng.state == ECUState.RUN
        assert tcu.state == ECUState.RUN
        assert bms.state == ECUState.RUN

        clock = SimulationClock()
        # Step 100 ms in 10 ms increments
        for _ in range(11):
            for ecu in (eng, tcu, bms):
                ecu.step(10.0, clock.now_ms)
            clock.step(10.0)

        # EngineECU period=20ms over t=0..100 -> 6 frames (0,20,40,60,80,100)
        assert eng.get_status_snapshot()["tx_count"] == 6
        # TCU period=50ms -> 3 frames (0,50,100)
        assert tcu.get_status_snapshot()["tx_count"] == 3
        # BMS period=100ms -> 2 frames (0,100)
        assert bms.get_status_snapshot()["tx_count"] == 2


def test_three_ecu_signal_exchange_over_virtual_can() -> None:
    bus, eng, tcu, bms = _create_ecu_network("phase4_bus_2")
    with bus:
        clock = SimulationClock()
        eng.target_throttle_pct = 60.0

        # Run 1.5 seconds of deterministic simulation (150 steps x 10 ms)
        for _ in range(150):
            for ecu in (eng, tcu, bms):
                ecu.step(10.0, clock.now_ms)
            clock.step(10.0)

        assert eng.signals["EngineRPM"] > 3000.0
        assert tcu.peer_signals["EngineRPM"] > 2800.0
        assert tcu.signals["VehicleSpeed"] > 40.0
        assert tcu.signals["CurrentGear"] >= 3.0
        assert bms.signals["BatteryVoltage"] > 13.0
        assert bms.signals["BatteryCurrent"] > 0.0
        assert eng.dtc_store.get_active() == []
        assert tcu.dtc_store.get_active() == []
        assert bms.dtc_store.get_active() == []


def test_communication_timeout_when_engine_ecu_stops() -> None:
    bus, eng, tcu, bms = _create_ecu_network("phase4_bus_3")
    with bus:
        clock = SimulationClock()
        for _ in range(20):
            for ecu in (eng, tcu, bms):
                ecu.step(10.0, clock.now_ms)
            clock.step(10.0)

        # Turn EngineECU OFF -> TCU and BMS should detect timeout after 150 ms
        eng.set_state(ECUState.OFF)
        for _ in range(25):  # +250 ms
            for ecu in (eng, tcu, bms):
                ecu.step(10.0, clock.now_ms)
            clock.step(10.0)

        assert tcu.state == ECUState.DEGRADED
        assert bms.state == ECUState.DEGRADED
        assert "U0100" in tcu.get_status_snapshot()["active_dtcs"]
        assert "U0100" in bms.get_status_snapshot()["active_dtcs"]

        # Recover EngineECU -> timeout clears
        eng.set_state(ECUState.RUN)
        for _ in range(10):
            for ecu in (eng, tcu, bms):
                ecu.step(10.0, clock.now_ms)
            clock.step(10.0)

        assert tcu.state == ECUState.RUN
        assert bms.state == ECUState.RUN
        assert tcu.get_status_snapshot()["active_dtcs"] == []


def test_corrupted_crc_payload_raises_u0401_and_error_count() -> None:
    bus, eng, tcu, bms = _create_ecu_network("phase4_bus_4")
    with bus:
        clock = SimulationClock()
        eng.corrupt_next_tx_crc = True

        for _ in range(3):
            for ecu in (eng, tcu, bms):
                ecu.step(10.0, clock.now_ms)
            clock.step(10.0)

        tcu_snap = tcu.get_status_snapshot()
        assert tcu_snap["error_count"] >= 1
        assert any(d["code"] == "U0401" for d in tcu_snap["all_dtcs"])


def test_simulated_ecu_reset_transitions_cleanly() -> None:
    bus, eng, tcu, bms = _create_ecu_network("phase4_bus_5")
    with bus:
        clock = SimulationClock()
        eng.trigger_reset(now_ms=clock.now_ms, reset_duration_ms=30.0)
        assert eng.state == ECUState.RESETTING

        for _ in range(4):
            eng.step(10.0, clock.now_ms)
            clock.step(10.0)

        assert eng.state == ECUState.RUN
