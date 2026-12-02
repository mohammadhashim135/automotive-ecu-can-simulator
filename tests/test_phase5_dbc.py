"""Phase 5 tests: DBC schema validation, endianness, signed/unsigned, scaling, and ECU integration."""

from __future__ import annotations

import struct

import pytest

from can_network import CANBusManager, attach_e2e_crc8, validate_e2e_crc8
from config.settings import CANConfig, get_default_config
from dbc import DBCCodec, DBCCodecError
from ecu import BMSECU, EngineECU, TransmissionECU
from simulation.clock import SimulationClock


def test_dbc_loads_all_three_ecus_and_messages() -> None:
    codec = DBCCodec()
    assert set(codec.list_message_ids()) == {0x100, 0x200, 0x300}

    eng_specs = {s.name: s for s in codec.get_message_specs(0x100)}
    assert eng_specs["EngineRPM"].byte_order == "little_endian"
    assert eng_specs["EngineRPM"].is_signed is False
    assert eng_specs["EngineCoolantTemp"].offset == -40.0

    tcu_specs = {s.name: s for s in codec.get_message_specs(0x200)}
    assert tcu_specs["VehicleSpeed"].byte_order == "big_endian"
    assert tcu_specs["TransOilTemp"].byte_order == "big_endian"
    assert tcu_specs["TransOilTemp"].is_signed is True
    assert tcu_specs["CurrentGear"].is_signed is True

    bms_specs = {s.name: s for s in codec.get_message_specs(0x300)}
    assert bms_specs["BatteryVoltage"].byte_order == "little_endian"
    assert bms_specs["BatteryCurrent"].byte_order == "big_endian"
    assert bms_specs["BatteryCurrent"].is_signed is True


def test_little_endian_and_offset_encoding_decoding() -> None:
    codec = DBCCodec()
    raw = codec.encode_message(
        0x100,
        {
            "EngineRPM": 2500.25,  # raw = 10001 = 0x2711 -> LE bytes: 11 27
            "EngineCoolantTemp": -25.0,  # raw = -25 + 40 = 15 = 0x0F
            "ThrottlePos": 42.5,  # raw = 85 = 0x55
            "EngAliveCounter": 9,
            "EngCRC8": 0,
        },
    )
    assert raw[0] == 0x11 and raw[1] == 0x27
    assert raw[2] == 0x0F
    assert raw[3] == 0x55

    decoded = codec.decode_message(0x100, raw)
    assert decoded["EngineRPM"] == pytest.approx(2500.25)
    assert decoded["EngineCoolantTemp"] == pytest.approx(-25.0)
    assert decoded["ThrottlePos"] == pytest.approx(42.5)
    assert decoded["EngAliveCounter"] == 9.0


def test_big_endian_and_signed_negative_signals() -> None:
    codec = DBCCodec()
    # TCU 0x200: VehicleSpeed BE unsigned, TransOilTemp BE signed, CurrentGear signed (-1 = Reverse)
    tcu_raw = codec.encode_message(
        0x200,
        {
            "VehicleSpeed": 123.45,  # raw = 12345 = 0x3039 -> BE bytes: 30 39
            "TransOilTemp": -15.0,  # signed int8: -15 = 0xF1
            "CurrentGear": -1.0,    # signed 4-bit: -1 = 0xF in low nibble
            "TcuAliveCounter": 5,
            "TcuCRC8": 0,
        },
    )
    assert tcu_raw[0] == 0x30 and tcu_raw[1] == 0x39
    assert tcu_raw[2] == 0xF1
    assert (tcu_raw[3] & 0x0F) == 0x0F

    tcu_decoded = codec.decode_message(0x200, tcu_raw)
    assert tcu_decoded["VehicleSpeed"] == pytest.approx(123.45)
    assert tcu_decoded["TransOilTemp"] == pytest.approx(-15.0)
    assert tcu_decoded["CurrentGear"] == -1.0

    # BMS 0x300: BatteryVoltage LE unsigned, BatteryCurrent BE signed (-125.4 A)
    bms_raw = codec.encode_message(
        0x300,
        {
            "BatteryVoltage": 12.64,   # raw = 1264 = 0x04F0 -> LE: F0 04
            "BatteryCurrent": -125.4,  # raw = -1254 = 0xFB1A -> BE: FB 1A
            "BatterySOC": 77.5,        # raw = 155 = 0x9B
            "BmsAliveCounter": 3,
            "BmsCRC8": 0,
        },
    )
    assert struct.unpack_from("<H", bms_raw, 0)[0] == 1264
    assert struct.unpack_from(">h", bms_raw, 2)[0] == -1254

    bms_decoded = codec.decode_message(0x300, bms_raw)
    assert bms_decoded["BatteryVoltage"] == pytest.approx(12.64)
    assert bms_decoded["BatteryCurrent"] == pytest.approx(-125.4)
    assert bms_decoded["BatterySOC"] == pytest.approx(77.5)


def test_dbc_range_and_error_validation() -> None:
    codec = DBCCodec()
    with pytest.raises(DBCCodecError, match="exceeds DBC maximum"):
        codec.encode_message(0x100, {"EngineRPM": 9500.0})

    with pytest.raises(DBCCodecError, match="below DBC minimum"):
        codec.encode_message(0x100, {"EngineCoolantTemp": -50.0})

    with pytest.raises(DBCCodecError, match="Unknown CAN ID"):
        codec.encode_message(0x456, {})

    with pytest.raises(DBCCodecError, match="DLC mismatch"):
        codec.decode_message(0x100, b"\x00\x01\x02")


def test_ecus_communicate_end_to_end_using_dbc_codec() -> None:
    codec = DBCCodec()
    cfg = get_default_config(interface="virtual", channel="phase5_dbc_bus")
    with CANBusManager(CANConfig(interface="virtual", channel="phase5_dbc_bus")) as bus:
        eng = EngineECU(cfg.ecus["EngineECU"], bus.create_endpoint("EngineECU"), codec=codec)
        tcu = TransmissionECU(cfg.ecus["TCU"], bus.create_endpoint("TCU"), codec=codec)
        bms = BMSECU(cfg.ecus["BMS"], bus.create_endpoint("BMS"), codec=codec)

        clock = SimulationClock()
        eng.target_throttle_pct = 50.0
        for _ in range(100):
            for ecu in (eng, tcu, bms):
                ecu.step(10.0, clock.now_ms)
            clock.step(10.0)

        # Verify every logged frame decodes cleanly with cantools and passes E2E CRC-8
        assert len(bus.history) > 10
        for entry in bus.history:
            decoded = codec.decode_message(entry.arbitration_id, entry.data)
            assert decoded
            # Verify CRC byte matches attach_e2e_crc8
            expected = attach_e2e_crc8(entry.data)
            assert entry.data == expected

        assert tcu.peer_signals["EngineRPM"] > 2000.0
        assert eng.peer_signals["VehicleSpeed"] > 20.0
        assert eng.peer_signals["BatteryVoltage"] > 13.0
