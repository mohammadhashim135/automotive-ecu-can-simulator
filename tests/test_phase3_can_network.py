"""Phase 3 tests: Virtual CAN bus routing, 11-bit/8-byte validation, and E2E CRC-8."""

from __future__ import annotations

from pathlib import Path
import platform

import pytest

from can_network import (
    CANBusBackendError,
    CANBusManager,
    CANFrame,
    CANValidationError,
    attach_e2e_crc8,
    validate_e2e_crc8,
)
from config.settings import CANConfig


def test_standard_11bit_id_and_classical_dlc_validation() -> None:
    valid = CANFrame(arbitration_id=0x7DF, data=b"\x02\x3E\x00\xAA\xAA\xAA\xAA\xAA")
    assert valid.dlc == 8
    assert "0x7DF [8]" in valid.format_hex()

    with pytest.raises(CANValidationError):
        CANFrame(arbitration_id=0x800, data=b"\x01\x02")

    with pytest.raises(CANValidationError):
        CANFrame(arbitration_id=-1, data=b"\x01")

    with pytest.raises(CANValidationError):
        CANFrame(arbitration_id=0x100, data=b"\x00" * 9)

    with pytest.raises(CANValidationError):
        CANFrame(arbitration_id=0x100, data=b"\x01", is_extended_id=True)

    with pytest.raises(CANValidationError):
        CANFrame(arbitration_id=0x100, data=b"\x01", is_fd=True)


def test_virtual_bus_multi_endpoint_delivery_and_isolation() -> None:
    cfg = CANConfig(interface="virtual", channel="phase3_test_bus_1")
    with CANBusManager(cfg) as bus_mgr:
        eng = bus_mgr.create_endpoint("EngineECU")
        tcu = bus_mgr.create_endpoint("TCU")
        bms = bus_mgr.create_endpoint("BMS")

        payload = attach_e2e_crc8(bytes([0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x01, 0x00]))
        eng.send_raw(arbitration_id=0x100, data=payload, timestamp_ms=20.0)

        # Sender should not receive its own frame when receive_own_messages=False
        assert eng.drain() == []

        tcu_rx = tcu.drain()
        bms_rx = bms.drain()
        assert len(tcu_rx) == 1
        assert len(bms_rx) == 1
        assert tcu_rx[0].arbitration_id == 0x100
        assert tcu_rx[0].data == payload
        assert validate_e2e_crc8(tcu_rx[0]).valid is True


def test_e2e_crc8_detects_corrupted_payload() -> None:
    good = attach_e2e_crc8(bytes([0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x07, 0x00]))
    frame_ok = CANFrame(arbitration_id=0x200, data=good)
    assert validate_e2e_crc8(frame_ok).valid is True

    corrupted = bytearray(good)
    corrupted[2] ^= 0xFF
    frame_bad = CANFrame(arbitration_id=0x200, data=bytes(corrupted))
    res = validate_e2e_crc8(frame_bad)
    assert res.valid is False
    assert "CRC-8 mismatch" in res.reason

    short_frame = CANFrame(arbitration_id=0x200, data=b"\x01\x02\x03")
    res_dlc = validate_e2e_crc8(short_frame)
    assert res_dlc.valid is False
    assert "Invalid DLC" in res_dlc.reason


def test_bus_history_and_traffic_file_logging(tmp_path: Path) -> None:
    log_path = tmp_path / "can_traffic.log"
    cfg = CANConfig(interface="virtual", channel="phase3_test_bus_2")
    with CANBusManager(cfg, traffic_log_path=log_path) as bus_mgr:
        eng = bus_mgr.create_endpoint("EngineECU")
        tcu = bus_mgr.create_endpoint("TCU")

        eng.send_raw(0x100, b"\x01\x02\x03\x04\x05\x06\x07\x08", timestamp_ms=10.0)
        tcu.send_raw(0x200, b"\xAA\xBB\xCC\xDD\xEE\xFF\x00\x11", timestamp_ms=20.0)

        assert bus_mgr.tx_count == 2
        assert len(bus_mgr.history) == 2
        assert bus_mgr.history[0].source == "EngineECU"
        assert bus_mgr.history[1].arbitration_id == 0x200

    text = log_path.read_text(encoding="utf-8")
    assert "0x100 [8] 01 02 03 04 05 06 07 08" in text
    assert "0x200 [8] AA BB CC DD EE FF 00 11" in text


def test_socketcan_validation_on_unsupported_os() -> None:
    if platform.system() == "Linux":
        pytest.skip("SocketCAN OS guard applies on non-Linux hosts.")
    cfg = CANConfig(interface="socketcan", channel="vcan0")
    with pytest.raises(CANBusBackendError, match="SocketCAN backend requires Linux"):
        CANBusManager(cfg)
