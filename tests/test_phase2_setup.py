"""Phase 2 verification tests: structure, config, logging, and C99 core parity."""

from __future__ import annotations

from pathlib import Path

from config import get_default_config, get_logger, setup_logging
from ecu.c_core import (
    DebounceController,
    crc8_sae_j1850,
    crc8_sae_j1850_py,
    is_c_backend_active,
)


def test_default_configuration_ecus() -> None:
    cfg = get_default_config()
    assert set(cfg.ecus.keys()) == {"EngineECU", "TCU", "BMS"}
    assert cfg.ecus["EngineECU"].tx_can_id == 0x100
    assert cfg.ecus["TCU"].tx_can_id == 0x200
    assert cfg.ecus["BMS"].tx_can_id == 0x300
    assert cfg.ecus["EngineECU"].diag_req_id == 0x7E0
    assert cfg.ecus["EngineECU"].diag_resp_id == 0x7E8


def test_logging_creates_log_file(tmp_path: Path) -> None:
    log_file = tmp_path / "test_platform.log"
    setup_logging(log_file=log_file, enable_console=False)
    logger = get_logger("phase2_test")
    logger.info("Phase 2 logging verification entry")
    assert log_file.exists()
    content = log_file.read_text(encoding="utf-8")
    assert "Phase 2 logging verification entry" in content


def test_embedded_c_library_loaded() -> None:
    assert is_c_backend_active() is True


def test_crc8_c_matches_python_reference() -> None:
    vectors = [
        b"",
        b"\x00\x00\x00\x00\x00\x00\x00",
        b"\x01\x02\x03\x04\x05\x06\x07",
        b"\xFF\xEE\xDD\xCC\xBB\xAA\x99",
        b"\x10\x20\x30\x40\x50\x60\x70",
    ]
    for vec in vectors:
        assert crc8_sae_j1850(vec) == crc8_sae_j1850_py(vec)


def test_debounce_controller_fail_heal_and_clear() -> None:
    deb = DebounceController(threshold_fail=3, threshold_pass=-2, step_up=1, step_down=1)
    assert deb.active is False
    assert deb.confirmed is False

    # 2 failures -> not yet active
    assert deb.update(True) is False
    assert deb.update(True) is False
    assert deb.counter == 2

    # 3rd failure -> active & confirmed latch
    assert deb.update(True) is True
    assert deb.active is True
    assert deb.confirmed is True

    # Heal after reaching threshold_pass (-2): takes 5 passing steps (3 -> 2 -> 1 -> 0 -> -1 -> -2)
    for _ in range(4):
        assert deb.update(False) is True
    assert deb.update(False) is False
    assert deb.active is False
    # Confirmed remains latched until explicit clear (UDS 0x14 semantics)
    assert deb.confirmed is True

    deb.clear()
    assert deb.counter == 0
    assert deb.active is False
    assert deb.confirmed is False
