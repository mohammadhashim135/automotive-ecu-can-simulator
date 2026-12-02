"""Configuration package for the Automotive ECU & CAN Simulation Platform."""

from config.logging_config import get_logger, setup_logging
from config.settings import (
    CANConfig,
    DiagnosticConfig,
    ECUConfig,
    PlatformConfig,
    get_default_config,
)

__all__ = [
    "CANConfig",
    "DiagnosticConfig",
    "ECUConfig",
    "PlatformConfig",
    "get_default_config",
    "setup_logging",
    "get_logger",
]
