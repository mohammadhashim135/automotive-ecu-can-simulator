"""Streamlit Automotive ECU Diagnostics & CAN Bus Monitoring Dashboard.

Strictly decoupled from core ECU/CAN/UDS protocol modules: interacts only via
the public `SimulationEngine` and `reports.test_runner` interfaces.
"""

from __future__ import annotations

import json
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
    .block-container {
        padding-top: 1.4rem;
        padding-bottom: 2rem;
    }
    .ecu-card {
        background: linear-gradient(145deg, #131C2B 0%, #0F1724 100%);
        border: 1px solid #23324A;
        border-radius: 12px;
        padding: 1rem 1.15rem;
        margin-bottom: 0.75rem;
    }
    .ecu-card-degraded {
        border-color: #F59E0B;
        box-shadow: 0 0 12px rgba(245, 158, 11, 0.14);
    }
    .ecu-card-off {
        border-color: #475569;
        opacity: 0.85;
    }
    .status-pill {
        display: inline-block;
        padding: 2px 10px;
        border-radius: 999px;
        font-size: 0.75rem;
        font-weight: 700;
        letter-spacing: 0.04em;
    }
    .pill-run { background: rgba(16, 185, 129, 0.18); color: #34D399; border: 1px solid #10B981; }
    .pill-degraded { background: rgba(245, 158, 11, 0.18); color: #FBBF24; border: 1px solid #F59E0B; }
    .pill-off { background: rgba(100, 116, 139, 0.22); color: #94A3B8; border: 1px solid #64748B; }
    .pill-reset { background: rgba(6, 182, 212, 0.18); color: #22D3EE; border: 1px solid #06B6D4; }
    .pill-crit { background: rgba(239, 68, 68, 0.2); color: #F87171; border: 1px solid #EF4444; }
    .pill-high { background: rgba(245, 158, 11, 0.2); color: #FBBF24; border: 1px solid #F59E0B; }
    .pill-med { background: rgba(59, 130, 246, 0.2); color: #60A5FA; border: 1px solid #3B82F6; }
    .mono-badge {
        font-family: ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace;
        background: #1B263B;
        color: #7DD3FC;
        padding: 2px 7px;
        border-radius: 6px;
        font-size: 0.78rem;
    }
    .bus-banner {
        background: #101927;
        border: 1px solid #223047;
        border-radius: 10px;
        padding: 0.75rem 1rem;
        margin-bottom: 1rem;
        font-family: ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace;
        font-size: 0.85rem;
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


def _render_ecu_card(col: Any, title: str, short_name: str, snap: Dict[str, Any], sim: SimulationEngine) -> None:
    with col:
        state = snap["state"]
        card_cls = "ecu-card"
        if state == "DEGRADED":
            card_cls += " ecu-card-degraded"
        elif state == "OFF":
            card_cls += " ecu-card-off"

        st.markdown(
            f"<div class='{card_cls}'>"
            f"<div style='display:flex;justify-content:space-between;align-items:center;'>"
            f"<strong>{title}</strong>{_state_pill_html(state)}"
            f"</div>"
            f"<div style='margin-top:6px;font-size:0.82rem;color:#9FB0C7;'>"
            f"ID <span class='mono-badge'>0x{snap['ecu_id']:02X}</span> &nbsp;"
            f"TX <span class='mono-badge'>{snap['tx_can_id']}</span> @ {snap.get('tx_cycle_ms', '-')}ms &nbsp;"
            f"UDS <span class='mono-badge'>{snap.get('diag_req_id')}/{snap.get('diag_resp_id')}</span>"
            f"</div>"
            f"<div style='margin-top:4px;font-size:0.78rem;color:#7D91AD;'>"
            f"Session: <b>{snap.get('uds_session', 'DEFAULT')}</b> | SW: <code>{snap.get('software_version', '')}</code>"
            f"</div></div>",
            unsafe_allow_html=True,
        )

        m1, m2, m3 = st.columns(3)
        m1.metric("TX Frames", snap["tx_count"])
        m2.metric("RX Frames", snap["rx_count"])
        m3.metric("Errors", snap["error_count"])

        # Key signals cleanly formatted with units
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

        # Operating State Control & DTC Indicator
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

    # Capture ISO-TP diagnostic CAN frames generated by this request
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
        page_icon="🚗",
        layout="wide",
    )
    st.markdown(_CUSTOM_CSS, unsafe_allow_html=True)
    _init_session_state()
    sim: SimulationEngine = st.session_state.sim_engine

    # ---- Header ----
    st.title("🚗 Automotive ECU Diagnostics & CAN Bus Simulation Platform")
    st.caption(
        "Software-in-the-Loop (SIL) Vehicle Network | EngineECU • TCU • BMS | Classical 11-bit CAN + "
        "DBC (cantools) + ISO-TP/UDS + Embedded C99 CRC-8/Debounce"
    )

    # ---- Sidebar: Simulation Controls & Driver Demand ----
    with st.sidebar:
        st.header("🎛️ Simulation Bench")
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
        st.subheader("System Stack")
        st.markdown(
            f"- **CAN Backend:** `{sim.config.can.interface}` (`{sim.config.can.channel}`)\n"
            f"- **Bitrate:** `{sim.config.can.bitrate:,} bps` (Classical 8B)\n"
            f"- **C99 Core (GCC):** `{'Active' if is_c_backend_active() else 'Python Fallback'}`\n"
            f"- **DBC:** `vehicle_network.dbc`"
        )
        st.info(
            "Simulation Notice: VirtualBus models software CAN routing and core ISO 14229/15765 "
            "concepts—not physical CAN hardware."
        )

    if sim.status == SimulationStatus.RUNNING:
        sim.run_for(100.0)
        _record_telemetry_point(sim.get_network_snapshot())

    snapshot = sim.get_network_snapshot()

    # ---- Top KPI Bar ----
    active_faults = sum(1 for f in snapshot["faults"] if f["active"])
    active_dtcs_count = sum(1 for d in snapshot["dtcs"] if d["active"])
    k1, k2, k3, k4, k5, k6 = st.columns(6)
    k1.metric("Bench Status", snapshot["status"])
    k2.metric("Sim Clock", f"{snapshot['sim_time_ms']:.0f} ms")
    k3.metric("CAN Frames TX", snapshot["bus_tx_count"])
    k4.metric("Bus Errors", sum(e["error_count"] for e in snapshot["ecus"].values()))
    k5.metric("Active Faults", active_faults)
    k6.metric("Active / Stored DTCs", f"{active_dtcs_count} / {len(snapshot['dtcs'])}")

    # ---- Virtual CAN Topology Banner ----
    eng_st = snapshot["ecus"]["EngineECU"]["state"]
    tcu_st = snapshot["ecus"]["TCU"]["state"]
    bms_st = snapshot["ecus"]["BMS"]["state"]
    st.markdown(
        f"<div class='bus-banner'>"
        f"<strong>VIRTUAL CAN BUS (500 kbps | 11-bit Classical)</strong> &nbsp;::&nbsp; "
        f"EngineECU [0x100/0x7E0] {_state_pill_html(eng_st)} &nbsp;◀══▶&nbsp; "
        f"TCU [0x200/0x7E1] {_state_pill_html(tcu_st)} &nbsp;◀══▶&nbsp; "
        f"BMS [0x300/0x7E2] {_state_pill_html(bms_st)} &nbsp;◀══▶&nbsp; "
        f"UDS Tester [0x7DF]"
        f"</div>",
        unsafe_allow_html=True,
    )

    tabs = st.tabs(
        [
            "🚘 Network & ECUs",
            "📈 Live Telemetry Charts",
            "📡 Live CAN Monitor",
            "🛠️ UDS Diagnostic Console",
            "⚠️ Fault Injection & Comm Errors",
            "✅ Automated Test Results",
        ]
    )

    # ---- Tab 1: Vehicle Network & 3 ECU Cards ----
    with tabs[0]:
        col1, col2, col3 = st.columns(3)
        _render_ecu_card(col1, "Engine Control Unit", "EngineECU", snapshot["ecus"]["EngineECU"], sim)
        _render_ecu_card(col2, "Transmission Control Unit", "TCU", snapshot["ecus"]["TCU"], sim)
        _render_ecu_card(col3, "Battery Management System", "BMS", snapshot["ecus"]["BMS"], sim)

        st.subheader("Stored & Active Diagnostic Trouble Codes (DTC Memory)")
        if snapshot["dtcs"]:
            st.dataframe(pd.DataFrame(snapshot["dtcs"]), width="stretch", hide_index=True)
        else:
            st.info("All three ECUs report clean DTC memory.")

    # ---- Tab 2: Live Telemetry Time-Series Charts ----
    with tabs[1]:
        st.subheader("Real-Time Vehicle Telemetry Trends")
        hist_df = pd.DataFrame(st.session_state.telemetry_history)
        if not hist_df.empty:
            hist_idx = hist_df.set_index("time_ms")
            ch1, ch2 = st.columns(2)
            with ch1:
                st.markdown("**Powertrain: Engine RPM & Throttle (%)**")
                st.line_chart(hist_idx[["EngineRPM", "ThrottlePos"]])
                st.markdown("**Vehicle Speed (km/h)**")
                st.line_chart(hist_idx[["VehicleSpeed"]])
            with ch2:
                st.markdown("**Thermal: Engine Coolant & Transmission Oil (°C)**")
                st.line_chart(hist_idx[["EngineCoolantTemp", "TransOilTemp"]])
                st.markdown("**Electrical: Battery Voltage (V) & SOC (%)**")
                st.line_chart(hist_idx[["BatteryVoltage", "BatterySOC"]])
        else:
            st.info("Step or start the simulation to plot live telemetry.")

    # ---- Tab 3: Live CAN Frame Monitor & DBC Decoded Signals ----
    with tabs[2]:
        st.subheader("Live CAN Bus Monitor (11-bit ID, DLC, Hex Payload & DBC-Decoded Signals)")
        fcol1, fcol2, fcol3 = st.columns([2, 2, 1])
        id_filter = fcol1.selectbox(
            "Filter by CAN ID",
            ["All Frames", "0x100 (ENG_STATUS_1)", "0x200 (TCU_STATUS_1)", "0x300 (BMS_STATUS_1)", "Diagnostic (0x7DF-0x7EF)"],
        )
        limit = fcol2.slider("Max rows displayed", 10, 250, 50)
        log_text = sim.export_can_log_text()
        fcol3.download_button(
            "⬇ Export Log",
            data=log_text,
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

    # ---- Tab 4: UDS Diagnostic Request Interface ----
    with tabs[3]:
        st.subheader("UDS Tester Console (ISO 14229 Concepts over ISO-TP)")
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
            st.markdown("**UDS Request / Response Log**")
            if st.session_state.uds_history:
                st.dataframe(
                    pd.DataFrame(st.session_state.uds_history),
                    width="stretch",
                    hide_index=True,
                )
            else:
                st.info("Use the Quick Actions or Send UDS Request to inspect responses.")

            st.markdown("**ISO-TP Frame Segmentation Trace (Last UDS Transaction)**")
            if st.session_state.last_isotp_trace:
                st.dataframe(
                    pd.DataFrame(st.session_state.last_isotp_trace),
                    width="stretch",
                    hide_index=True,
                )
            else:
                st.caption("Multi-frame transfers (e.g. `22 F1 90`) will display SF/FF/FC/CF frames here.")

    # ---- Tab 5: Fault Injection & Communication Error Monitoring ----
    with tabs[4]:
        st.subheader("Fault Injection Matrix (7 Configurable Automotive Faults)")
        top_f1, top_f2 = st.columns([1, 4])
        if top_f1.button("Clear All Faults", width="stretch"):
            sim.clear_all_faults()
            sim.run_for(60.0)
            _record_telemetry_point(sim.get_network_snapshot())
            st.rerun()

        for fault in snapshot["faults"]:
            c_info, c_dtc, c_action = st.columns([4.2, 2.0, 1.1])
            sev = fault["severity"]
            sev_cls = {"CRITICAL": "pill-crit", "HIGH": "pill-high", "MEDIUM": "pill-med"}.get(sev, "pill-med")
            state_badge = "🔴 ACTIVE" if fault["active"] else "⚪ INACTIVE"
            c_info.markdown(
                f"**{fault['name']}** <span class='mono-badge'>{fault['fault_id']}</span> — {state_badge}  \n"
                f"<span style='color:#9FB0C7;font-size:0.86rem;'>{fault['description']} "
                f"(Condition: <i>{fault['detection_condition']}</i>)</span>",
                unsafe_allow_html=True,
            )
            c_dtc.markdown(
                f"ECU: `{fault['target_ecu']}` | DTC: <span class='mono-badge'>{fault['associated_dtc']}</span>  \n"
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
                        "Peer ECU": detail["peer"],
                        "Monitored ID": detail["can_id"],
                        "Timeout (ms)": detail["timeout_ms"],
                        "Last RX (ms)": detail["last_rx_ms"],
                        "RX Count": detail["rx_count"],
                        "Invalid CRC/DLC": detail["invalid_frames"],
                        "Timed Out": detail["timed_out"],
                        "Comm DTC": detail["dtc"],
                    }
                )
        st.dataframe(pd.DataFrame(comm_rows), width="stretch", hide_index=True)

    # ---- Tab 6: Automated Pytest Results ----
    with tabs[5]:
        st.subheader("Automated Pytest Verification & PASS/FAIL Reports")
        b_col1, b_col2, b_col3 = st.columns([1.4, 1.2, 3])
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

            status_filter = st.radio(
                "Filter Test Cases", ["ALL", "PASS", "FAIL"], horizontal=True
            )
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
