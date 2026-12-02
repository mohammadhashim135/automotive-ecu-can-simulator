"""Structured logging configuration for simulation, CAN traffic, and diagnostics."""

from __future__ import annotations

import logging
from pathlib import Path
from typing import Optional

from config.settings import LOG_DIR_DEFAULT


_DEFAULT_FORMAT = "%(asctime)s | %(levelname)-8s | %(name)-28s | %(message)s"


def setup_logging(
    level: int = logging.INFO,
    log_file: Optional[Path] = None,
    enable_console: bool = True,
) -> logging.Logger:
    """Configure root logger for the automotive simulation platform."""
    root_logger = logging.getLogger("automotive_platform")
    root_logger.setLevel(level)
    root_logger.handlers.clear()

    formatter = logging.Formatter(_DEFAULT_FORMAT, datefmt="%Y-%m-%d %H:%M:%S")

    if enable_console:
        console_handler = logging.StreamHandler()
        console_handler.setLevel(level)
        console_handler.setFormatter(formatter)
        root_logger.addHandler(console_handler)

    if log_file is not None:
        log_file.parent.mkdir(parents=True, exist_ok=True)
        file_handler = logging.FileHandler(log_file, mode="a", encoding="utf-8")
        file_handler.setLevel(level)
        file_handler.setFormatter(formatter)
        root_logger.addHandler(file_handler)

    root_logger.propagate = False
    return root_logger


def get_logger(name: str, default_log_dir: Path = LOG_DIR_DEFAULT) -> logging.Logger:
    """Return a namespaced logger under `automotive_platform`."""
    parent = logging.getLogger("automotive_platform")
    if not parent.handlers:
        setup_logging(level=logging.INFO, log_file=default_log_dir / "platform.log")
    return logging.getLogger(f"automotive_platform.{name}")
