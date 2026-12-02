"""Entry point CLI for the Automotive ECU Diagnostics & CAN Bus Simulation Platform."""

from __future__ import annotations

import argparse
import sys

from config import get_default_config, get_logger, setup_logging
from ecu.c_core import crc8_sae_j1850, is_c_backend_active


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

    logger.info("All required Phase 2 dependencies verified.")
    return 0


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Automotive ECU Diagnostics & CAN Bus Simulation Platform"
    )
    parser.add_argument(
        "--check-env",
        action="store_true",
        help="Verify configuration, Python dependencies, and C99 core library.",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv if argv is not None else sys.argv[1:])
    if args.check_env or True:
        return check_environment()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
