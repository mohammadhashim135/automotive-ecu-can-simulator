"""Centralized configuration models for the virtual CAN network, ECUs, and UDS."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict


PROJECT_ROOT = Path(__file__).resolve().parent.parent
DBC_DEFAULT_PATH = PROJECT_ROOT / "dbc" / "vehicle_network.dbc"
LOG_DIR_DEFAULT = PROJECT_ROOT / "logs"
REPORTS_DIR_DEFAULT = PROJECT_ROOT / "reports"


@dataclass(frozen=True)
class CANConfig:
    """Configuration for the CAN bus backend and timing."""

    interface: str = "virtual"  # 'virtual' (cross-platform) or 'socketcan' (Linux vcan)
    channel: str = "automotive_sim_bus"
    bitrate: int = 500_000
    receive_own_messages: bool = False
    dbc_path: Path = DBC_DEFAULT_PATH


@dataclass(frozen=True)
class ECUConfig:
    """Static identity and communication parameters for a virtual ECU."""

    ecu_id: int
    name: str
    tx_can_id: int
    tx_cycle_ms: int
    rx_timeout_ms: int
    diag_req_id: int
    diag_resp_id: int
    vin: str = "1HGCM82633A004352"
    software_version: str = "SW_v1.0.0"
    serial_number: str = "SN000001"


@dataclass(frozen=True)
class DiagnosticConfig:
    """ISO-TP and UDS timing configuration."""

    functional_req_id: int = 0x7DF
    p2_timeout_ms: int = 500
    p2_star_timeout_ms: int = 5000
    s3_server_timeout_ms: int = 5000
    isotp_block_size: int = 0  # 0 = send all consecutive frames without intermediate FC
    isotp_st_min_ms: int = 0
    isotp_padding_byte: int = 0xAA


@dataclass(frozen=True)
class PlatformConfig:
    """Top-level platform configuration."""

    can: CANConfig = field(default_factory=CANConfig)
    diagnostics: DiagnosticConfig = field(default_factory=DiagnosticConfig)
    ecus: Dict[str, ECUConfig] = field(default_factory=dict)
    tick_step_ms: int = 10
    log_dir: Path = LOG_DIR_DEFAULT
    reports_dir: Path = REPORTS_DIR_DEFAULT


def get_default_config(interface: str = "virtual", channel: str = "automotive_sim_bus") -> PlatformConfig:
    """Return the default deterministic configuration for all three ECUs."""
    ecus = {
        "EngineECU": ECUConfig(
            ecu_id=0x01,
            name="EngineECU",
            tx_can_id=0x100,
            tx_cycle_ms=20,
            rx_timeout_ms=150,
            diag_req_id=0x7E0,
            diag_resp_id=0x7E8,
            serial_number="ENG-2026-0001",
            software_version="ENG_SW_01.04.00",
        ),
        "TCU": ECUConfig(
            ecu_id=0x02,
            name="TCU",
            tx_can_id=0x200,
            tx_cycle_ms=50,
            rx_timeout_ms=200,
            diag_req_id=0x7E1,
            diag_resp_id=0x7E9,
            serial_number="TCU-2026-0002",
            software_version="TCU_SW_02.01.03",
        ),
        "BMS": ECUConfig(
            ecu_id=0x03,
            name="BMS",
            tx_can_id=0x300,
            tx_cycle_ms=100,
            rx_timeout_ms=350,
            diag_req_id=0x7E2,
            diag_resp_id=0x7EA,
            serial_number="BMS-2026-0003",
            software_version="BMS_SW_03.00.01",
        ),
    }
    return PlatformConfig(
        can=CANConfig(interface=interface, channel=channel),
        diagnostics=DiagnosticConfig(),
        ecus=ecus,
    )
