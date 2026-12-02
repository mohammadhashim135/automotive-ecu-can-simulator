"""Streamlit Automotive ECU Diagnostics & CAN Bus Monitoring Dashboard.

Styled as an OEM luxury-vehicle SIL diagnostic & telemetry engineering bench,
strictly decoupled from core ECU/CAN/UDS protocol modules via `SimulationEngine`
and `reports.test_runner`.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import time
from typing import Any, Dict, List

import pandas as pd
import streamlit as st

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config.settings import get_default_config
from diagnostics import UDSTimeoutError
from ecu import ECUState
from ecu.c_core import is_c_backend_active
from reports.test_runner import REPORTS_DIR, run_test_suite
from simulation import SimulationEngine, SimulationStatus

_CUSTOM_CSS = """
<style>
    /* Hide Streamlit top toolbar (Fork, GitHub, Menu, Deploy), footer & cloud badges */
    [data-testid="stToolbar"],
    [data-testid="stToolbarActions"],
    [data-testid="stAppDeployButton"],
    [data-testid="stDecoration"],
    [data-testid="stStatusWidget"],
    [data-testid="manage-app-button"],
    [data-testid="stHeaderActionElements"],
    #MainMenu,
    footer,
    .stDeployButton,
    div[class*="viewerBadge"],
    div[class*="StatusWidget"],
    a[href*="share.streamlit.io"],
    a[href*="streamlit.io/cloud"] {
        display: none !important;
        visibility: hidden !important;
    }

    /* Collapse header height for true full-screen cockpit while keeping sidebar expand button usable */
    header[data-testid="stHeader"] {
        background: transparent !important;
        border: none !important;
        height: 0 !important;
        min-height: 0 !important;
        padding: 0 !important;
        pointer-events: none !important;
    }
    header[data-testid="stHeader"] [data-testid="stExpandSidebarButton"],
    [data-testid="stSidebarCollapsedControl"] {
        pointer-events: auto !important;
        background: #171114 !important;
        border: 1px solid #3A2229 !important;
        color: #E4E4E7 !important;
        border-radius: 8px !important;
    }

    /* Full-screen Obsidian & Smoked Carbon Luxury Automotive Canvas */
    .stApp,
    [data-testid="stAppViewContainer"],
    [data-testid="stMain"] {
        background: radial-gradient(circle at 18% 0%, #260E15 0%, #0D090B 42%, #070506 100%) !important;
        color: #F5F3F4;
    }
    .block-container,
    [data-testid="stMainBlockContainer"] {
        max-width: 100% !important;
        width: 100% !important;
        padding: 0.7rem 1.85rem 1.5rem 1.85rem !important;
    }
    [data-testid="stSidebar"] {
        background: linear-gradient(180deg, #120D10 0%, #090708 100%) !important;
        border-right: 1px solid #2D1F25 !important;
    }
    [data-testid="stSidebar"] > div:first-child {
        padding-top: 1rem !important;
    }

    /* Compact Single-Line Title Integration */
    [data-testid="stHeadingWithActionElements"] h1,
    .block-container h1 {
        font-size: 1.55rem !important;
        font-weight: 650 !important;
        letter-spacing: 0.02em !important;
        color: #F5F3F4 !important;
        margin: 0 0 0.45rem 0 !important;
        padding: 0 !important;
        line-height: 1.2 !important;
    }

    /* Header Banner */
    .oem-header {
        background: linear-gradient(135deg, #1B1115 0%, #100B0E 65%, #170E12 100%);
        border: 1px solid #332128;
        border-top: 2px solid #C81E42;
        border-radius: 14px;
        padding: 0.9rem 1.3rem;
        margin-bottom: 0.85rem;
        display: flex;
        justify-content: space-between;
        align-items: center;
        flex-wrap: wrap;
        gap: 0.75rem;
        box-shadow: 0 10px 28px rgba(0, 0, 0, 0.45), inset 0 1px 0 rgba(255, 255, 255, 0.04);
    }
    .oem-kicker {
        color: #E03E5E;
        font-size: 0.72rem;
        font-weight: 700;
        letter-spacing: 0.16em;
        text-transform: uppercase;
        margin-bottom: 0.18rem;
    }
    .oem-title {
        color: #F5F3F4;
        font-size: 1.55rem;
        font-weight: 600;
        letter-spacing: 0.02em;
        margin: 0;
    }
    .oem-sub {
        color: #A89FA4;
        font-size: 0.84rem;
        margin-top: 0.15rem;
    }

    /* Instrument & ECU Cards */
    .gauge-panel {
        background: linear-gradient(160deg, #181114 0%, #0D090B 100%);
        border: 1px solid #2E2026;
        border-radius: 14px;
        padding: 0.85rem 1rem 0.6rem 1rem;
        text-align: center;
        box-shadow: 0 8px 20px rgba(0, 0, 0, 0.35), inset 0 1px 0 rgba(255, 255, 255, 0.04);
    }
    .gauge-label {
        color: #A89FA4;
        font-size: 0.72rem;
        letter-spacing: 0.14em;
        text-transform: uppercase;
        margin-bottom: 0.15rem;
    }
    .ecu-card {
        background: linear-gradient(155deg, #181115 0%, #0D0A0C 100%);
        border: 1px solid #2E2026;
        border-top: 2px solid #C81E42;
        border-radius: 12px;
        padding: 0.95rem 1.1rem;
        margin-bottom: 0.75rem;
        transition: border-color 0.2s ease;
        box-shadow: 0 6px 18px rgba(0, 0, 0, 0.3);
    }
    .ecu-card-degraded {
        border-top-color: #EA580C;
        border-color: rgba(234, 88, 12, 0.55);
        box-shadow: 0 0 16px rgba(234, 88, 12, 0.14);
    }
    .ecu-card-off {
        border-top-color: #52525B;
        border-color: #27272A;
        opacity: 0.82;
    }
    .ecu-domain {
        color: #E03E5E;
        font-size: 0.68rem;
        font-weight: 700;
        letter-spacing: 0.14em;
        text-transform: uppercase;
    }
    .ecu-name {
        color: #F5F3F4;
        font-size: 1.05rem;
        font-weight: 600;
        margin-top: 2px;
    }

    /* Status Pills (No Gold, No Blue) */
    .status-pill {
        display: inline-block;
        padding: 2px 10px;
        border-radius: 999px;
        font-size: 0.70rem;
        font-weight: 700;
        letter-spacing: 0.08em;
    }
    .pill-run { background: rgba(16, 185, 129, 0.14); color: #34D399; border: 1px solid rgba(16, 185, 129, 0.48); }
    .pill-degraded { background: rgba(234, 88, 12, 0.16); color: #FB923C; border: 1px solid rgba(234, 88, 12, 0.55); }
    .pill-off { background: rgba(113, 113, 122, 0.2); color: #A1A1AA; border: 1px solid #52525B; }
    .pill-reset { background: rgba(228, 228, 231, 0.14); color: #E4E4E7; border: 1px solid rgba(228, 228, 231, 0.45); }
    .pill-crit { background: rgba(225, 29, 72, 0.18); color: #FB7185; border: 1px solid rgba(225, 29, 72, 0.55); }
    .pill-high { background: rgba(234, 88, 12, 0.16); color: #FB923C; border: 1px solid rgba(234, 88, 12, 0.55); }
    .pill-med { background: rgba(192, 132, 252, 0.14); color: #D8B4FE; border: 1px solid rgba(192, 132, 252, 0.45); }

    .mono-badge {
        font-family: ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace;
        background: #1D1519;
        color: #E4E4E7;
        border: 1px solid #3A272E;
        padding: 2px 7px;
        border-radius: 6px;
        font-size: 0.76rem;
        font-variant-numeric: tabular-nums;
    }
    .topology-box {
        background: linear-gradient(180deg, #151013 0%, #0B080A 100%);
        border: 1px solid #2E2026;
        border-radius: 12px;
        padding: 0.75rem 1rem;
        margin-bottom: 1rem;
    }
    .fault-row {
        background: #140F12;
        border: 1px solid #2D1F25;
        border-radius: 10px;
        padding: 0.75rem 0.9rem;
        margin-bottom: 0.5rem;
    }

    /* Streamlit Widget & Typography Refinements */
    .stMarkdown code {
        color: #E4E4E7 !important;
        background: #1D1519 !important;
        border: 1px solid #35232A !important;
        border-radius: 5px !important;
        padding: 1px 5px !important;
    }
    [data-testid="stMetricValue"] {
        font-variant-numeric: tabular-nums;
        color: #F5F3F4 !important;
    }
    [data-testid="stMetricLabel"] {
        color: #A89FA4 !important;
    }
    button[kind="primary"] {
        background: linear-gradient(135deg, #C81E42 0%, #92122E 100%) !important;
        border: 1px solid #E11D48 !important;
        color: #FFFFFF !important;
        font-weight: 600 !important;
    }
    button[kind="primary"]:hover {
        background: linear-gradient(135deg, #DC264D 0%, #A91636 100%) !important;
        border-color: #FB7185 !important;
    }
    button[kind="secondary"] {
        background: #181215 !important;
        border: 1px solid #36252C !important;
        color: #F5F3F4 !important;
    }
    button[kind="secondary"]:hover {
        border-color: #C81E42 !important;
        color: #FFFFFF !important;
    }
    [data-baseweb="tab-list"] {
        border-bottom: 1px solid #2D1F25 !important;
        gap: 0.4rem;
    }
    [data-baseweb="tab"] {
        color: #A89FA4 !important;
    }
    [data-baseweb="tab"][aria-selected="true"] {
        color: #F5F3F4 !important;
    }
    [data-baseweb="tab-highlight"] {
        background-color: #C81E42 !important;
    }
</style>
"""


def parse_hex_pdu(hex_str: str) -> bytes:
    """Parse space/comma-separated hex bytes into raw UDS PDU bytes."""
    cleaned = hex_str.replace(",", " ").replace("0x", "").replace("0X", "").strip()
    if not cleaned:
        raise ValueError("Enter at least one hex byte (e.g., '22 F1 90').")
    tokens = cleaned.split()
    if len(tokens) == 1 and len(tokens[0]) > 2 and len(tokens[0]) % 2 == 0:
        return bytes.fromhex(tokens[0])
    return bytes(int(tok, 16) for tok in tokens)


def _format_uds_interpretation(raw_resp: bytes) -> str:
    if len(raw_resp) >= 3 and raw_resp[0] == 0x7F:
        return f"Negative Response (SID=0x{raw_resp[1]:02X}, NRC=0x{raw_resp[2]:02X})"
    if len(raw_resp) >= 3 and raw_resp[0] == 0x62:
        did = (raw_resp[1] << 8) | raw_resp[2]
        data = raw_resp[3:]
        if did in (0xF190, 0xF194, 0xF18C, 0x0101):
            return f"DID 0x{did:04X}: '{data.decode('ascii', errors='replace')}'"
        return f"DID 0x{did:04X}: {data.hex(' ').upper()}"
    if len(raw_resp) >= 6 and raw_resp[0] == 0x59 and raw_resp[1] == 0x01:
        cnt = (raw_resp[4] << 8) | raw_resp[5]
        return f"DTC Count = {cnt}"
    if len(raw_resp) >= 3 and raw_resp[0] == 0x59 and raw_resp[1] == 0x02:
        body = raw_resp[3:]
        records = [
            f"{body[i:i+3].hex().upper()} (status=0x{body[i+3]:02X})"
            for i in range(0, max(0, len(body) - 3), 4)
        ]
        return "DTCs: " + (", ".join(records) if records else "None")
    if raw_resp == b"\x54":
        return "DTC Memory Cleared"
    if raw_resp[:1] == b"\x50":
        return f"Active Session -> 0x{raw_resp[1]:02X}"
    if raw_resp[:1] == b"\x51":
        return f"Simulated ECU Reset Executed (type=0x{raw_resp[1]:02X})"
    if raw_resp[:1] == b"\x7E":
        return "TesterPresent Acknowledged"
    return raw_resp.hex(" ").upper()


def _record_telemetry_point(snapshot: Dict[str, Any]) -> None:
    history: List[Dict[str, Any]] = st.session_state.telemetry_history
    t_ms = snapshot["sim_time_ms"]
    if history and history[-1]["time_ms"] == t_ms:
        return
    eng = snapshot["ecus"]["EngineECU"]["signals"]
    tcu = snapshot["ecus"]["TCU"]["signals"]
    bms = snapshot["ecus"]["BMS"]["signals"]
    history.append(
        {
            "time_ms": t_ms,
            "EngineRPM": eng.get("EngineRPM", 0.0),
            "ThrottlePos": eng.get("ThrottlePos", 0.0),
            "EngineCoolantTemp": eng.get("EngineCoolantTemp", 0.0),
            "VehicleSpeed": tcu.get("VehicleSpeed", 0.0),
            "TransOilTemp": tcu.get("TransOilTemp", 0.0),
            "BatteryVoltage": bms.get("BatteryVoltage", 0.0),
            "BatterySOC": bms.get("BatterySOC", 0.0),
        }
    )
    if len(history) > 180:
        del history[: len(history) - 180]


def _init_session_state() -> None:
    if "sim_engine" not in st.session_state:
        cfg = get_default_config(interface="virtual", channel="dashboard_virtual_can")
        sim = SimulationEngine(
            config=cfg,
            traffic_log_path=cfg.log_dir / "dashboard_can_traffic.log",
        )
        sim.run_for(120.0)
        st.session_state.sim_engine = sim
    if "uds_history" not in st.session_state:
        st.session_state.uds_history = []
    if "last_isotp_trace" not in st.session_state:
        st.session_state.last_isotp_trace = []
    if "telemetry_history" not in st.session_state:
        st.session_state.telemetry_history = []
        _record_telemetry_point(st.session_state.sim_engine.get_network_snapshot())
    if "auto_run" not in st.session_state:
        st.session_state.auto_run = False


def _state_pill_html(state: str) -> str:
    cls = {
        "RUN": "pill-run",
        "DEGRADED": "pill-degraded",
        "OFF": "pill-off",
        "RESETTING": "pill-reset",
    }.get(state, "pill-reset")
    return f"<span class='status-pill {cls}'>{state}</span>"


def _render_arc_gauge(
    label: str,
    value: float,
    max_val: float,
    unit: str,
    accent: str = "#C81E42",
    subtext: str = "",
    decimals: int = 0,
) -> str:
    """Render a precision luxury-instrument SVG arc gauge."""
    ratio = max(0.0, min(1.0, value / max_val if max_val > 0 else 0.0))
    radius = 64
    cx, cy = 90, 82
    start_deg = 135.0
    sweep_deg = 270.0
    end_deg = start_deg + sweep_deg * ratio

    def _pt(deg: float) -> tuple[float, float]:
        rad = math.radians(deg)
        return cx + radius * math.cos(rad), cy + radius * math.sin(rad)

    sx, sy = _pt(start_deg)
    bx, by = _pt(start_deg + sweep_deg)
    ex, ey = _pt(end_deg)
    large_bg = 1
    large_fg = 1 if (sweep_deg * ratio) > 180.0 else 0
    val_str = f"{value:.{decimals}f}"

    return (
        f"<div class='gauge-panel'>"
        f"<div class='gauge-label'>{label}</div>"
        f"<svg viewBox='0 0 180 132' width='100%' height='135'>"
        f"<path d='M {sx:.1f} {sy:.1f} A {radius} {radius} 0 {large_bg} 1 {bx:.1f} {by:.1f}' "
        f"fill='none' stroke='#2B1E24' stroke-width='10' stroke-linecap='round'/>"
        f"<path d='M {sx:.1f} {sy:.1f} A {radius} {radius} 0 {large_fg} 1 {ex:.1f} {ey:.1f}' "
        f"fill='none' stroke='{accent}' stroke-width='10' stroke-linecap='round'/>"
        f"<text x='{cx}' y='{cy + 4}' text-anchor='middle' fill='#F5F3F4' "
        f"font-size='24' font-weight='600' font-family='ui-monospace, monospace'>{val_str}</text>"
        f"<text x='{cx}' y='{cy + 22}' text-anchor='middle' fill='#A89FA4' "
        f"font-size='11' letter-spacing='1.5'>{unit}</text>"
        f"<text x='{cx}' y='124' text-anchor='middle' fill='#D4D4D8' "
        f"font-size='10.5' font-weight='600'>{subtext}</text>"
        f"</svg></div>"
    )


def _render_topology_svg(snapshot: Dict[str, Any]) -> str:
    """Render an OEM chassis CAN-bus topology schematic with live node states."""
    color_map = {
        "RUN": "#10B981",
        "DEGRADED": "#EA580C",
        "OFF": "#71717A",
        "RESETTING": "#E4E4E7",
    }
    eng = snapshot["ecus"]["EngineECU"]
    tcu = snapshot["ecus"]["TCU"]
    bms = snapshot["ecus"]["BMS"]
    c_eng = color_map.get(eng["state"], "#C81E42")
    c_tcu = color_map.get(tcu["state"], "#C81E42")
    c_bms = color_map.get(bms["state"], "#C81E42")

    return (
        "<div class='topology-box'>"
        "<div style='display:flex;justify-content:space-between;align-items:center;margin-bottom:6px;'>"
        "<span style='color:#E03E5E;font-size:0.72rem;font-weight:700;letter-spacing:0.14em;text-transform:uppercase;'>"
        "Vehicle Powertrain &amp; Diagnostic Bus Topology (500 kbps Classical 11-bit CAN)</span>"
        "<span style='color:#A89FA4;font-size:0.75rem;'>Functional Broadcast: <code>0x7DF</code></span>"
        "</div>"
        "<svg viewBox='0 0 960 112' width='100%' height='108'>"
        "<line x1='90' y1='86' x2='870' y2='86' stroke='#C81E42' stroke-width='3' stroke-linecap='round'/>"
        "<text x='480' y='104' text-anchor='middle' fill='#A89FA4' font-size='11' "
        "font-family='ui-monospace, monospace'>VIRTUAL CAN BACKBONE (python-can VirtualBus / SocketCAN)</text>"
        # EngineECU
        f"<rect x='30' y='10' width='200' height='56' rx='10' fill='#171114' stroke='{c_eng}' stroke-width='1.8'/>"
        f"<circle cx='48' cy='28' r='5' fill='{c_eng}'/>"
        "<text x='62' y='32' fill='#F5F3F4' font-size='13' font-weight='600'>EngineECU (ECM)</text>"
        "<text x='48' y='52' fill='#A89FA4' font-size='11' font-family='ui-monospace, monospace'>0x100 · UDS 0x7E0/7E8</text>"
        f"<line x1='130' y1='66' x2='130' y2='86' stroke='{c_eng}' stroke-width='2'/>"
        # TCU
        f"<rect x='265' y='10' width='200' height='56' rx='10' fill='#171114' stroke='{c_tcu}' stroke-width='1.8'/>"
        f"<circle cx='283' cy='28' r='5' fill='{c_tcu}'/>"
        "<text x='297' y='32' fill='#F5F3F4' font-size='13' font-weight='600'>Transmission (TCU)</text>"
        "<text x='283' y='52' fill='#A89FA4' font-size='11' font-family='ui-monospace, monospace'>0x200 · UDS 0x7E1/7E9</text>"
        f"<line x1='365' y1='66' x2='365' y2='86' stroke='{c_tcu}' stroke-width='2'/>"
        # BMS
        f"<rect x='500' y='10' width='200' height='56' rx='10' fill='#171114' stroke='{c_bms}' stroke-width='1.8'/>"
        f"<circle cx='518' cy='28' r='5' fill='{c_bms}'/>"
        "<text x='532' y='32' fill='#F5F3F4' font-size='13' font-weight='600'>Battery Mgmt (BMS)</text>"
        "<text x='518' y='52' fill='#A89FA4' font-size='11' font-family='ui-monospace, monospace'>0x300 · UDS 0x7E2/7EA</text>"
        f"<line x1='600' y1='66' x2='600' y2='86' stroke='{c_bms}' stroke-width='2'/>"
        # UDS Tester
        "<rect x='735' y='10' width='195' height='56' rx='10' fill='#171114' stroke='#D4D4D8' stroke-width='1.5' stroke-dasharray='5 3'/>"
        "<circle cx='753' cy='28' r='5' fill='#C81E42'/>"
        "<text x='767' y='32' fill='#F5F3F4' font-size='13' font-weight='600'>OBD / UDS Tester</text>"
        "<text x='753' y='52' fill='#A89FA4' font-size='11' font-family='ui-monospace, monospace'>ISO-TP · ISO 14229</text>"
        "<line x1='832' y1='66' x2='832' y2='86' stroke='#D4D4D8' stroke-width='2'/>"
        "</svg></div>"
    )


def _render_ecu_card(
    col: Any,
    domain: str,
    title: str,
    short_name: str,
    snap: Dict[str, Any],
    sim: SimulationEngine,
) -> None:
    with col:
        state = snap["state"]
        card_cls = "ecu-card"
        if state == "DEGRADED":
            card_cls += " ecu-card-degraded"
        elif state == "OFF":
            card_cls += " ecu-card-off"

        st.markdown(
            f"<div class='{card_cls}'>"
            f"<div style='display:flex;justify-content:space-between;align-items:flex-start;'>"
            f"<div><div class='ecu-domain'>{domain}</div><div class='ecu-name'>{title}</div></div>"
            f"{_state_pill_html(state)}</div>"
            f"<div style='margin-top:8px;font-size:0.80rem;color:#A89FA4;'>"
            f"ID <span class='mono-badge'>0x{snap['ecu_id']:02X}</span> &nbsp;"
            f"TX <span class='mono-badge'>{snap['tx_can_id']}</span> @ {snap.get('tx_cycle_ms', '-')}ms &nbsp;"
            f"UDS <span class='mono-badge'>{snap.get('diag_req_id')}/{snap.get('diag_resp_id')}</span>"
            f"</div>"
            f"<div style='margin-top:6px;font-size:0.77rem;color:#8E8489;'>"
            f"Session: <b style='color:#F5F3F4;'>{snap.get('uds_session', 'DEFAULT')}</b> &nbsp;|&nbsp; "
            f"SW: <code>{snap.get('software_version', '')}</code>"
            f"</div></div>",
            unsafe_allow_html=True,
        )

        m1, m2, m3 = st.columns(3)
        m1.metric("TX", snap["tx_count"])
        m2.metric("RX", snap["rx_count"])
        m3.metric("Errors", snap["error_count"])

        unit_map = {
            "EngineRPM": "rpm",
            "EngineCoolantTemp": "°C",
            "ThrottlePos": "%",
            "VehicleSpeed": "km/h",
            "TransOilTemp": "°C",
            "CurrentGear": "gear",
            "BatteryVoltage": "V",
            "BatteryCurrent": "A",
            "BatterySOC": "%",
        }
        sig_rows = [
            {"Signal": k, "Physical Value": f"{v} {unit_map.get(k, '')}".strip()}
            for k, v in snap["signals"].items()
        ]
        st.dataframe(pd.DataFrame(sig_rows), width="stretch", hide_index=True)

        b1, b2 = st.columns(2)
        if state == "OFF":
            if b1.button("Power ON (RUN)", key=f"on_{short_name}", width="stretch"):
                sim.set_ecu_state(short_name, ECUState.RUN)
                sim.run_for(60.0)
                _record_telemetry_point(sim.get_network_snapshot())
                st.rerun()
        else:
            if b1.button("Power OFF", key=f"off_{short_name}", width="stretch"):
                sim.set_ecu_state(short_name, ECUState.OFF)
                sim.run_for(220.0)
                _record_telemetry_point(sim.get_network_snapshot())
                st.rerun()
        if b2.button("Sim Reset", key=f"rst_{short_name}", width="stretch"):
            sim.ecus[short_name].trigger_reset(sim.clock.now_ms, reset_duration_ms=40.0)
            sim.run_for(60.0)
            _record_telemetry_point(sim.get_network_snapshot())
            st.rerun()

        if snap["active_dtcs"]:
            st.error("Active DTCs: " + ", ".join(snap["active_dtcs"]))
        else:
            st.success("Nominal — No Active DTCs")


def _execute_uds_action(
    sim: SimulationEngine,
    target_ecu: str,
    pdu: bytes,
    raw_label: str = "",
) -> None:
    before_len = len(sim.bus_manager.history)
    try:
        resp = sim.uds_client.send_request(target_ecu, pdu)
        assert resp is not None
        status_txt = "POS" if resp.positive else f"NRC 0x{resp.nrc:02X} ({resp.nrc_name})"
        st.session_state.uds_history.insert(
            0,
            {
                "ECU": target_ecu,
                "Request": pdu.hex(" ").upper(),
                "Response": resp.raw_response.hex(" ").upper(),
                "Status": status_txt,
                "Interpretation": _format_uds_interpretation(resp.raw_response),
                "Elapsed (ms)": round(resp.elapsed_ms, 1),
            },
        )
    except UDSTimeoutError as exc:
        st.session_state.uds_history.insert(
            0,
            {
                "ECU": target_ecu,
                "Request": raw_label or pdu.hex(" ").upper(),
                "Response": "TIMEOUT",
                "Status": "P2 TIMEOUT",
                "Interpretation": str(exc),
                "Elapsed (ms)": sim.config.diagnostics.p2_timeout_ms,
            },
        )

    new_frames = sim.bus_manager.history[before_len:]
    st.session_state.last_isotp_trace = [
        {
            "seq": f.seq,
            "time_ms": round(f.timestamp_ms, 1),
            "source": f.source,
            "can_id": f"0x{f.arbitration_id:03X}",
            "isotp_type": {0: "SF (Single)", 1: "FF (First)", 2: "CF (Consec)", 3: "FC (FlowCtrl)"}.get(
                (f.data[0] >> 4) & 0x0F, "CAN"
            ),
            "payload": " ".join(f"{b:02X}" for b in f.data),
        }
        for f in new_frames
        if 0x7DF <= f.arbitration_id <= 0x7EF
    ]
    _record_telemetry_point(sim.get_network_snapshot())


def main() -> None:
    st.set_page_config(
        page_title="Automotive ECU Diagnostics & CAN Simulator",
        page_icon="🚘",
        layout="wide",
        initial_sidebar_state="expanded",
    )
    st.markdown(_CUSTOM_CSS, unsafe_allow_html=True)
    _init_session_state()
    sim: SimulationEngine = st.session_state.sim_engine

    # Preserve accessible st.title for AppTest & screen readers while styling bespoke OEM banner
    st.title("Automotive ECU Diagnostics & CAN Bus Simulation Platform")
    st.markdown(
        "<div class='oem-header'>"
        "<div>"
        "<div class='oem-kicker'>Bespoke Powertrain &amp; Diagnostics Engineering Bench</div>"
        "<div class='oem-sub'>3-ECU Software-in-the-Loop Network · Classical 11-bit CAN · DBC (cantools) · ISO-TP / UDS · Embedded C99 Core</div>"
        "</div>"
        "<div>"
        f"<span class='mono-badge'>CAN: {sim.config.can.interface.upper()}</span> &nbsp;"
        f"<span class='mono-badge'>C99 CORE: {'GCC ACTIVE' if is_c_backend_active() else 'PY FALLBACK'}</span>"
        "</div></div>",
        unsafe_allow_html=True,
    )

    # ---- Sidebar: Simulation Bench Controls ----
    with st.sidebar:
        st.markdown(
            "<div class='oem-kicker' style='margin-bottom:8px;'>Bench Control Unit</div>",
            unsafe_allow_html=True,
        )
        c1, c2, c3 = st.columns(3)
        if c1.button("▶ Start", width="stretch", type="primary"):
            sim.start()
            st.session_state.auto_run = True
        if c2.button("⏹ Stop", width="stretch"):
            sim.stop()
            st.session_state.auto_run = False
        if c3.button("🔄 Reset", width="stretch"):
            sim.reset()
            sim.run_for(120.0)
            st.session_state.uds_history.clear()
            st.session_state.last_isotp_trace.clear()
            st.session_state.telemetry_history.clear()
            _record_telemetry_point(sim.get_network_snapshot())

        step_ms = st.selectbox("Deterministic Step (ms)", [20, 50, 100, 250, 500], index=2)
        if st.button(f"⏭ Step +{step_ms} ms", width="stretch"):
            sim.run_for(float(step_ms))
            _record_telemetry_point(sim.get_network_snapshot())

        throttle = st.slider(
            "Driver Throttle Demand (%)",
            min_value=0,
            max_value=100,
            value=int(sim.ecus["EngineECU"].target_throttle_pct),
        )
        sim.set_engine_throttle(float(throttle))

        st.divider()
        st.markdown("**Bus & Protocol Specification**")
        st.markdown(
            f"- **Interface:** `{sim.config.can.interface}` (`{sim.config.can.channel}`)\n"
            f"- **Frame Format:** `11-bit Standard, 8B Classical`\n"
            f"- **Nominal Bitrate:** `{sim.config.can.bitrate:,} bps`\n"
            f"- **DBC Database:** `vehicle_network.dbc`\n"
            f"- **E2E Integrity:** `SAE J1850 CRC-8 (C99)`"
        )
        st.caption("VirtualBus simulation · ISO 14229 / 15765 diagnostics")
        st.markdown(
            "<div style='margin-top:18px; padding-top:10px; border-top:1px solid rgba(212,212,216,.18);'>"
            "<span class='oem-kicker' style='font-size:.66rem;'>Designed &amp; Engineered by</span><br>"
            "<span style='color:#F5F3F4; font-size:.82rem; font-weight:600;'>Mohammad Hashim</span>"
            "</div>",
            unsafe_allow_html=True,
        )

    if sim.status == SimulationStatus.RUNNING:
        sim.run_for(100.0)
        _record_telemetry_point(sim.get_network_snapshot())

    snapshot = sim.get_network_snapshot()

    # ---- Executive Telemetry KPI Strip ----
    active_faults = sum(1 for f in snapshot["faults"] if f["active"])
    active_dtcs_count = sum(1 for d in snapshot["dtcs"] if d["active"])
    k1, k2, k3, k4, k5, k6 = st.columns(6)
    k1.metric("Bench Mode", snapshot["status"])
    k2.metric("Sim Clock", f"{snapshot['sim_time_ms']:.0f} ms")
    k3.metric("CAN Frames TX", f"{snapshot['bus_tx_count']:,}")
    k4.metric("Bus/CRC Errors", sum(e["error_count"] for e in snapshot["ecus"].values()))
    k5.metric("Injected Faults", active_faults)
    k6.metric("Active / Stored DTCs", f"{active_dtcs_count} / {len(snapshot['dtcs'])}")

    tabs = st.tabs(
        [
            "🚘 Vehicle Cockpit & ECUs",
            "📈 Telemetry Analytics",
            "📡 CAN Bus Analyzer",
            "🛠️ UDS Diagnostic Suite",
            "⚠️ Fault & Watchdog Matrix",
            "✅ Verification Suite",
        ]
    )

    # ---- Tab 1: Luxury Instrument Cluster, Topology & 3 ECUs ----
    with tabs[0]:
        eng_sigs = snapshot["ecus"]["EngineECU"]["signals"]
        tcu_sigs = snapshot["ecus"]["TCU"]["signals"]
        bms_sigs = snapshot["ecus"]["BMS"]["signals"]

        gear_val = int(round(tcu_sigs.get("CurrentGear", 0)))
        gear_txt = "R" if gear_val == -1 else ("N" if gear_val == 0 else f"D{gear_val}")

        g1, g2, g3, g4 = st.columns(4)
        g1.markdown(
            _render_arc_gauge(
                "Engine Speed",
                eng_sigs.get("EngineRPM", 0.0),
                8000.0,
                "RPM",
                accent="#C81E42",
                subtext=f"THROTTLE {eng_sigs.get('ThrottlePos', 0.0):.0f}%",
            ),
            unsafe_allow_html=True,
        )
        g2.markdown(
            _render_arc_gauge(
                "Vehicle Speed",
                tcu_sigs.get("VehicleSpeed", 0.0),
                260.0,
                "KM/H",
                accent="#E4E4E7",
                subtext=f"GEAR {gear_txt}",
                decimals=1,
            ),
            unsafe_allow_html=True,
        )
        coolant = eng_sigs.get("EngineCoolantTemp", 0.0)
        g3.markdown(
            _render_arc_gauge(
                "Thermal Core",
                coolant,
                140.0,
                "°C COOLANT",
                accent="#EF4444" if coolant >= 110.0 else "#EA580C",
                subtext=f"TRANS OIL {tcu_sigs.get('TransOilTemp', 0.0):.0f}°C",
                decimals=1,
            ),
            unsafe_allow_html=True,
        )
        volt = bms_sigs.get("BatteryVoltage", 0.0)
        g4.markdown(
            _render_arc_gauge(
                "Electrical Bus",
                volt,
                16.0,
                "VOLTS",
                accent="#EA580C" if volt < 11.5 else "#10B981",
                subtext=f"SOC {bms_sigs.get('BatterySOC', 0.0):.1f}% · {bms_sigs.get('BatteryCurrent', 0.0):+.1f}A",
                decimals=2,
            ),
            unsafe_allow_html=True,
        )

        st.markdown(_render_topology_svg(snapshot), unsafe_allow_html=True)

        col1, col2, col3 = st.columns(3)
        _render_ecu_card(col1, "Powertrain Domain", "EngineECU", "EngineECU", snapshot["ecus"]["EngineECU"], sim)
        _render_ecu_card(col2, "Drivetrain Domain", "Transmission ECU", "TCU", snapshot["ecus"]["TCU"], sim)
        _render_ecu_card(col3, "Energy Domain", "Battery Mgmt (BMS)", "BMS", snapshot["ecus"]["BMS"], sim)

        st.subheader("Diagnostic Trouble Code (DTC) Ledger")
        if snapshot["dtcs"]:
            st.dataframe(pd.DataFrame(snapshot["dtcs"]), width="stretch", hide_index=True)
        else:
            st.info("All vehicle domains nominal — zero DTCs stored.")

    # ---- Tab 2: Live Telemetry Charts ----
    with tabs[1]:
        st.subheader("Real-Time Vehicle Telemetry Trends")
        hist_df = pd.DataFrame(st.session_state.telemetry_history)
        if not hist_df.empty:
            hist_idx = hist_df.set_index("time_ms")
            ch1, ch2 = st.columns(2)
            with ch1:
                st.markdown("**Powertrain: Engine RPM & Throttle (%)**")
                st.line_chart(hist_idx[["EngineRPM", "ThrottlePos"]], color=["#C81E42", "#D4D4D8"])
                st.markdown("**Drivetrain: Vehicle Speed (km/h)**")
                st.line_chart(hist_idx[["VehicleSpeed"]], color=["#E4E4E7"])
            with ch2:
                st.markdown("**Thermal: Coolant & Transmission Oil (°C)**")
                st.line_chart(hist_idx[["EngineCoolantTemp", "TransOilTemp"]], color=["#EA580C", "#FB7185"])
                st.markdown("**Energy: Battery Voltage (V) & SOC (%)**")
                st.line_chart(hist_idx[["BatteryVoltage", "BatterySOC"]], color=["#10B981", "#A1A1AA"])
        else:
            st.info("Start or step the simulation to record telemetry history.")

    # ---- Tab 3: CAN Bus Analyzer ----
    with tabs[2]:
        st.subheader("Live CAN Bus Analyzer (11-bit ID, DLC, Hex Payload & DBC Signals)")
        fcol1, fcol2, fcol3 = st.columns([2, 2, 1])
        id_filter = fcol1.selectbox(
            "Filter by Arbitration ID",
            [
                "All Frames",
                "0x100 (ENG_STATUS_1)",
                "0x200 (TCU_STATUS_1)",
                "0x300 (BMS_STATUS_1)",
                "Diagnostic (0x7DF-0x7EF)",
            ],
        )
        limit = fcol2.slider("Frames displayed", 10, 250, 50)
        fcol3.download_button(
            "⬇ Export CAN Log",
            data=sim.export_can_log_text(),
            file_name="can_bus_capture.log",
            mime="text/plain",
            width="stretch",
        )

        can_rows = sim.get_decoded_can_monitor(limit=limit)
        if id_filter != "All Frames":
            if id_filter.startswith("Diagnostic"):
                can_rows = [r for r in can_rows if r["can_id"].startswith("0x7")]
            else:
                target_id = id_filter.split()[0]
                can_rows = [r for r in can_rows if r["can_id"] == target_id]

        if can_rows:
            st.dataframe(pd.DataFrame(can_rows), width="stretch", hide_index=True)
        else:
            st.info("No matching CAN frames captured yet.")

    # ---- Tab 4: UDS Diagnostic Suite ----
    with tabs[3]:
        st.subheader("UDS Diagnostic Tester (ISO 14229 Concepts over ISO-TP)")
        dcol1, dcol2 = st.columns([1.1, 1.9])
        with dcol1:
            target_ecu = st.selectbox("Target ECU", ["EngineECU", "TCU", "BMS"])
            st.markdown("**Quick Service Actions**")
            q1, q2 = st.columns(2)
            if q1.button("Extended Session (10 03)", width="stretch"):
                _execute_uds_action(sim, target_ecu, b"\x10\x03")
            if q2.button("Read VIN (22 F1 90)", width="stretch"):
                _execute_uds_action(sim, target_ecu, b"\x22\xF1\x90")

            q3, q4 = st.columns(2)
            if q3.button("Read DTCs (19 02 FF)", width="stretch"):
                _execute_uds_action(sim, target_ecu, b"\x19\x02\xFF")
            if q4.button("Clear DTCs (14 FF FF FF)", width="stretch"):
                _execute_uds_action(sim, target_ecu, b"\x14\xFF\xFF\xFF")

            q5, q6 = st.columns(2)
            if q5.button("TesterPresent (3E 00)", width="stretch"):
                _execute_uds_action(sim, target_ecu, b"\x3E\x00")
            if q6.button("ECU Reset (11 01)", width="stretch"):
                _execute_uds_action(sim, target_ecu, b"\x11\x01")

            st.divider()
            preset_map = {
                "22 F1 90 — Read VIN (Multi-frame ISO-TP)": "22 F1 90",
                "22 F1 94 — Read SW Version (Multi-frame)": "22 F1 94",
                "22 F1 8C — Read Serial Number (Multi-frame)": "22 F1 8C",
                "22 01 00 — Read Live ECU Telemetry Snapshot": "22 01 00",
                "22 F1 86 — Read Active Diagnostic Session": "22 F1 86",
                "19 01 FF — Read DTC Count": "19 01 FF",
                "10 01 — Default Diagnostic Session": "10 01",
                "27 01 — Unsupported Service (NRC 0x11 Demo)": "27 01",
                "22 99 99 — Unknown DID (NRC 0x31 Demo)": "22 99 99",
            }
            preset = st.selectbox("Custom PDU Preset", list(preset_map.keys()))
            raw_hex = st.text_input("UDS Request PDU (Hex)", value=preset_map[preset])

            if st.button("Send UDS Request", type="primary", width="stretch"):
                try:
                    pdu = parse_hex_pdu(raw_hex)
                    _execute_uds_action(sim, target_ecu, pdu, raw_label=raw_hex)
                except Exception as exc:
                    st.error(f"Invalid UDS hex input: {exc}")

            with st.expander("Supported Services, DIDs & NRCs"):
                st.markdown(
                    "- **0x10** Session Control (`0x01` Default, `0x03` Extended, `0x80` SPR)\n"
                    "- **0x11** ECU Reset (`0x01` Hard, `0x03` Soft — requires Extended)\n"
                    "- **0x22** Read DID (`0xF190` VIN, `0xF194` SW, `0xF18C` Serial, `0xF186` Session, `0x0100` Live, `0x0101` State)\n"
                    "- **0x19** Read DTC (`0x01` Count, `0x02` List by Mask)\n"
                    "- **0x14** Clear DTC (`0xFFFFFF`, speed <= 10 km/h precondition)\n"
                    "- **0x3E** Tester Present (`0x00`, `0x80`)\n"
                    "- **0x7F** NRCs (`0x11`, `0x12`, `0x13`, `0x22`, `0x31`, `0x7E`, `0x7F`)"
                )

        with dcol2:
            st.markdown("**UDS Transaction Ledger**")
            if st.session_state.uds_history:
                st.dataframe(
                    pd.DataFrame(st.session_state.uds_history),
                    width="stretch",
                    hide_index=True,
                )
            else:
                st.info("Execute a Quick Action or send a UDS request to inspect protocol responses.")

            st.markdown("**ISO-TP Frame Segmentation Trace (Last UDS Transaction)**")
            if st.session_state.last_isotp_trace:
                st.dataframe(
                    pd.DataFrame(st.session_state.last_isotp_trace),
                    width="stretch",
                    hide_index=True,
                )
            else:
                st.caption("Multi-frame transfers (e.g. `22 F1 90`) display `SF / FF / FC / CF` CAN frames here.")

    # ---- Tab 5: Fault Injection & Watchdog Matrix ----
    with tabs[4]:
        st.subheader("Fault Injection Matrix (7 Configurable Faults)")
        top_f1, _ = st.columns([1.2, 4.8])
        if top_f1.button("Clear All Faults", width="stretch"):
            sim.clear_all_faults()
            sim.run_for(60.0)
            _record_telemetry_point(sim.get_network_snapshot())
            st.rerun()

        for fault in snapshot["faults"]:
            c_info, c_dtc, c_action = st.columns([4.2, 2.0, 1.1])
            sev = fault["severity"]
            sev_cls = {"CRITICAL": "pill-crit", "HIGH": "pill-high", "MEDIUM": "pill-med"}.get(sev, "pill-med")
            state_badge = "🔴 ACTIVE" if fault["active"] else "⚪ STANDBY"
            c_info.markdown(
                f"**{fault['name']}** <span class='mono-badge'>{fault['fault_id']}</span> — {state_badge}  \n"
                f"<span style='color:#A89FA4;font-size:0.85rem;'>{fault['description']} "
                f"(Trigger: <i>{fault['detection_condition']}</i>)</span>",
                unsafe_allow_html=True,
            )
            c_dtc.markdown(
                f"Target: `{fault['target_ecu']}` &nbsp;|&nbsp; DTC: <span class='mono-badge'>{fault['associated_dtc']}</span>  \n"
                f"<span class='status-pill {sev_cls}'>{sev}</span>",
                unsafe_allow_html=True,
            )
            if fault["active"]:
                if c_action.button("Clear", key=f"clr_{fault['fault_id']}", width="stretch"):
                    sim.clear_fault(fault["fault_id"])
                    sim.run_for(60.0)
                    _record_telemetry_point(sim.get_network_snapshot())
                    st.rerun()
            else:
                if c_action.button("Inject", key=f"inj_{fault['fault_id']}", width="stretch", type="primary"):
                    sim.inject_fault(fault["fault_id"])
                    sim.run_for(200.0)
                    _record_telemetry_point(sim.get_network_snapshot())
                    st.rerun()

        st.divider()
        st.subheader("Communication Timeout & CRC Integrity Watchdog Matrix")
        comm_rows: List[Dict[str, Any]] = []
        for ecu_name, esnap in snapshot["ecus"].items():
            for detail in esnap.get("peer_monitor_details", []):
                comm_rows.append(
                    {
                        "Receiver ECU": ecu_name,
                        "Monitored Peer": detail["peer"],
                        "CAN ID": detail["can_id"],
                        "Timeout (ms)": detail["timeout_ms"],
                        "Last RX (ms)": detail["last_rx_ms"],
                        "RX Count": detail["rx_count"],
                        "Invalid CRC/DLC": detail["invalid_frames"],
                        "Timed Out": detail["timed_out"],
                        "Comm DTC": detail["dtc"],
                    }
                )
        st.dataframe(pd.DataFrame(comm_rows), width="stretch", hide_index=True)

    # ---- Tab 6: Verification Suite ----
    with tabs[5]:
        st.subheader("Automated Verification Suite & PASS/FAIL Reports")
        b_col1, b_col2, _ = st.columns([1.4, 1.3, 3.3])
        if b_col1.button("▶ Run Full Pytest Suite", type="primary", width="stretch"):
            with st.spinner("Executing pytest suite and generating HTML/XML/JSON/MD reports..."):
                run_test_suite()
            st.rerun()

        json_report = REPORTS_DIR / "latest_results.json"
        md_report = REPORTS_DIR / "test_summary.md"
        if md_report.exists():
            b_col2.download_button(
                "⬇ Download Summary",
                data=md_report.read_text(encoding="utf-8"),
                file_name="test_summary.md",
                mime="text/markdown",
                width="stretch",
            )

        if json_report.exists():
            rep = json.loads(json_report.read_text(encoding="utf-8"))
            r1, r2, r3, r4 = st.columns(4)
            r1.metric("Overall Status", rep["overall_status"])
            r2.metric("Passed / Total", f"{rep['passed']} / {rep['total']}")
            r3.metric("Failed / Errors", f"{rep['failed']} / {rep['errors']}")
            r4.metric("Duration", f"{rep['duration_s']} s")
            st.caption(f"Last Generated: {rep['generated_at_utc']}")

            status_filter = st.radio("Filter Test Cases", ["ALL", "PASS", "FAIL"], horizontal=True)
            cases = rep["cases"]
            if status_filter != "ALL":
                cases = [c for c in cases if c["status"] == status_filter]
            st.dataframe(pd.DataFrame(cases), width="stretch", hide_index=True)
        else:
            st.info("No test report found yet. Click 'Run Full Pytest Suite'.")

    if sim.status == SimulationStatus.RUNNING and st.session_state.auto_run:
        time.sleep(0.5)
        st.rerun()


if __name__ == "__main__":
    main()
