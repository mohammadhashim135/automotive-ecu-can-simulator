"""Entry point CLI for the Automotive ECU Diagnostics & CAN Bus Simulation Platform."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

from config import get_default_config, get_logger, setup_logging
from diagnostics import UDSSession
from ecu.c_core import crc8_sae_j1850, is_c_backend_active
from reports.test_runner import run_test_suite
from simulation import SimulationEngine


def check_environment() -> int:
    """Verify runtime dependencies, configuration, and Embedded C99 library status."""
    cfg = get_default_config()
    setup_logging(log_file=cfg.log_dir / "platform.log")
    logger = get_logger("cli")

    logger.info("Automotive ECU Diagnostics & CAN Bus Simulation Platform")
    logger.info("CAN Backend: %s (channel=%s)", cfg.can.interface, cfg.can.channel)
    logger.info("Configured ECUs: %s", ", ".join(cfg.ecus.keys()))
    logger.info("Embedded C99 core active: %s", is_c_backend_active())

    sample = bytes([0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70])
    crc = crc8_sae_j1850(sample)
    logger.info("Sample SAE J1850 CRC-8 over %s -> 0x%02X", sample.hex(" ").upper(), crc)

    missing: list[str] = []
    for pkg in ("can", "cantools", "pytest", "streamlit"):
        try:
            __import__(pkg)
        except ImportError:
            missing.append(pkg)

    if missing:
        logger.warning("Missing Python packages: %s", ", ".join(missing))
        return 1

    logger.info("All required dependencies verified.")
    return 0


def run_demo_scenario(
    interface: str = "virtual",
    channel: str = "cli_demo_bus",
    log_path: Path | None = None,
) -> dict:
    """Execute a deterministic end-to-end simulation, fault injection, and UDS scenario."""
    cfg = get_default_config(interface=interface, channel=channel)
    setup_logging(log_file=cfg.log_dir / "platform.log")
    logger = get_logger("demo")

    traffic_log = log_path or (cfg.log_dir / "sample_can_traffic.log")
    if traffic_log.exists():
        traffic_log.unlink()

    uds_captures = []
    with SimulationEngine(cfg, traffic_log_path=traffic_log) as sim:
        sim.start()
        sim.set_engine_throttle(50.0)
        sim.run_for(500.0)

        # Inject Engine Overheat and Low Battery Voltage
        sim.inject_fault("FLT_ENG_OVERHEAT")
        sim.inject_fault("FLT_BMS_LOW_VOLT")
        sim.run_for(200.0)

        # Execute UDS exchanges over VirtualBus + ISO-TP
        r_ext = sim.uds_client.diagnostic_session_control("EngineECU", UDSSession.EXTENDED)
        r_vin = sim.uds_client.read_data_by_identifier("EngineECU", 0xF190)
        r_dtc_eng, dtcs_eng = sim.uds_client.read_dtc_by_status_mask("EngineECU", 0xFF)
        r_dtc_bms, _ = sim.uds_client.read_dtc_by_status_mask("BMS", 0xFF)
        r_nrc = sim.uds_client.send_request("EngineECU", b"\x27\x01")  # Unsupported service -> 0x7F

        for label, resp in [
            ("SessionControl_Extended", r_ext),
            ("ReadDID_VIN_MultiFrame", r_vin),
            ("ReadDTC_EngineECU", r_dtc_eng),
            ("ReadDTC_BMS", r_dtc_bms),
            ("UnsupportedService_NRC", r_nrc),
        ]:
            if resp is not None:
                uds_captures.append(
                    {
                        "label": label,
                        "ecu": resp.ecu_name,
                        "request_hex": resp.raw_request.hex(" ").upper(),
                        "response_hex": resp.raw_response.hex(" ").upper(),
                        "positive": resp.positive,
                        "nrc": f"0x{resp.nrc:02X} ({resp.nrc_name})" if resp.nrc else None,
                    }
                )

        fault_snapshot = sim.get_network_snapshot()

        # Heal, decelerate, and clear DTCs via UDS 0x14
        sim.clear_all_faults()
        sim.set_engine_throttle(0.0)
        sim.run_for(1500.0)
        r_clr = sim.uds_client.clear_diagnostic_information("EngineECU", 0xFFFFFF)
        uds_captures.append(
            {
                "label": "ClearDTC_EngineECU",
                "ecu": "EngineECU",
                "request_hex": r_clr.raw_request.hex(" ").upper(),
                "response_hex": r_clr.raw_response.hex(" ").upper(),
                "positive": r_clr.positive,
                "nrc": None,
            }
        )

        summary = {
            "can_backend": interface,
            "channel": channel,
            "sim_time_ms": sim.clock.now_ms,
            "total_can_frames": sim.bus_manager.tx_count,
            "traffic_log": str(traffic_log),
            "fault_snapshot_dtcs": fault_snapshot["dtcs"],
            "uds_exchanges": uds_captures,
            "final_ecus": sim.get_network_snapshot()["ecus"],
        }

        summary_path = cfg.log_dir / "sample_session_summary.json"
        summary_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
        logger.info(
            "Demo complete: %d CAN frames logged to %s",
            sim.bus_manager.tx_count,
            traffic_log,
        )
        return summary


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Automotive ECU Diagnostics & CAN Bus Simulation Platform"
    )
    parser.add_argument(
        "--check-env",
        action="store_true",
        help="Verify configuration, Python dependencies, and C99 core library.",
    )
    parser.add_argument(
        "--demo",
        action="store_true",
        help="Run a deterministic 3-ECU simulation, fault injection, and UDS demo.",
    )
    parser.add_argument(
        "--run-tests",
        action="store_true",
        help="Execute the full pytest verification suite and generate reports.",
    )
    parser.add_argument(
        "--interface",
        default="virtual",
        choices=["virtual", "socketcan"],
        help="CAN interface backend (default: virtual).",
    )
    parser.add_argument(
        "--channel",
        default="cli_demo_bus",
        help="CAN channel name (e.g., cli_demo_bus or vcan0).",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv if argv is not None else sys.argv[1:])
    if args.run_tests:
        res = run_test_suite()
        print(f"Test Run {res['overall_status']}: {res['passed']}/{res['total']} passed")
        return res["exit_code"]
    if args.demo:
        summary = run_demo_scenario(interface=args.interface, channel=args.channel)
        print(
            f"Demo complete: {summary['total_can_frames']} CAN frames, "
            f"{len(summary['uds_exchanges'])} UDS exchanges logged."
        )
        return 0
    return check_environment()


if __name__ == "__main__":
    raise SystemExit(main())
