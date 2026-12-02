"""Phase 9 tests: Streamlit dashboard decoupling, helpers, and AppTest verification."""

from __future__ import annotations

from pathlib import Path
import pytest
from streamlit.testing.v1 import AppTest

from dashboard.app import _format_uds_interpretation, parse_hex_pdu


def test_dashboard_hex_parser_and_uds_formatter() -> None:
    assert parse_hex_pdu("22 F1 90") == b"\x22\xF1\x90"
    assert parse_hex_pdu("0x10, 0x03") == b"\x10\x03"
    assert parse_hex_pdu("14FFFFFF") == b"\x14\xFF\xFF\xFF"

    with pytest.raises(ValueError):
        parse_hex_pdu("   ")

    assert "Negative Response" in _format_uds_interpretation(b"\x7F\x27\x11")
    assert "DID 0xF190" in _format_uds_interpretation(b"\x62\xF1\x90" + b"1HGCM82633A004352")
    assert "DTC Count = 2" in _format_uds_interpretation(b"\x59\x01\xFF\x01\x00\x02")


def test_streamlit_dashboard_renders_and_interacts_cleanly() -> None:
    app_path = Path(__file__).resolve().parent.parent / "dashboard" / "app.py"
    at = AppTest.from_file(str(app_path), default_timeout=20)
    at.run()
    assert not at.exception
    assert len(at.title) == 1
    assert "Automotive ECU Diagnostics" in at.title[0].value

    # Telemetry history seeded on initial render
    assert len(at.session_state["telemetry_history"]) >= 1
    assert at.session_state["sim_engine"].clock.now_ms >= 120.0

    # Trigger quick Read VIN button (multi-frame ISO-TP) and verify ISO-TP trace captured
    vin_btn = [b for b in at.button if "Read VIN (22 F1 90)" in b.label][0]
    vin_btn.click().run()
    assert not at.exception
    assert len(at.session_state["uds_history"]) == 1
    assert at.session_state["uds_history"][0]["Status"] == "POS"
    assert len(at.session_state["last_isotp_trace"]) >= 4  # SF + FF + FC + CF(s)

    # Trigger fault injection button and verify fault becomes active
    inj_btn = [b for b in at.button if b.key == "inj_FLT_ENG_OVERHEAT"][0]
    inj_btn.click().run()
    assert not at.exception
    assert at.session_state["sim_engine"].fault_injector.is_active("FLT_ENG_OVERHEAT") is True

    # Cleanly shut down VirtualBus instances created during AppTest
    at.session_state["sim_engine"].close()
