"""Phase 10 integration tests: CLI entry points, sample log artifacts, and import isolation."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys

from main import check_environment, run_demo_scenario


PROJECT_ROOT = Path(__file__).resolve().parent.parent


def test_cli_check_env_returns_zero() -> None:
    assert check_environment() == 0


def test_cli_demo_generates_logs_and_uds_summary(tmp_path: Path) -> None:
    log_file = tmp_path / "demo_can.log"
    summary = run_demo_scenario(channel="phase10_demo_bus", log_path=log_file)
    assert summary["total_can_frames"] >= 150
    assert len(summary["uds_exchanges"]) == 6
    assert log_file.exists()
    log_text = log_file.read_text(encoding="utf-8")
    assert "0x100 [8]" in log_text
    assert "0x7E8 [8]" in log_text

    # Confirm VIN multi-frame UDS response in summary
    vin_ex = [u for u in summary["uds_exchanges"] if u["label"] == "ReadDID_VIN_MultiFrame"][0]
    assert vin_ex["positive"] is True
    assert "62 F1 90" in vin_ex["response_hex"]

    # Confirm final cleared state
    assert summary["final_ecus"]["EngineECU"]["active_dtcs"] == []


def test_deliverable_docs_and_sample_artifacts_exist() -> None:
    required_files = [
        PROJECT_ROOT / "README.md",
        PROJECT_ROOT / "dbc" / "vehicle_network.dbc",
        PROJECT_ROOT / "docs" / "architecture.md",
        PROJECT_ROOT / "docs" / "protocol_examples.md",
        PROJECT_ROOT / "docs" / "interview_guide.md",
        PROJECT_ROOT / "logs" / "sample_can_traffic.log",
        PROJECT_ROOT / "logs" / "sample_session_summary.json",
    ]
    for path in required_files:
        assert path.exists(), f"Missing deliverable: {path}"
        assert path.stat().st_size > 0

    summary = json.loads((PROJECT_ROOT / "logs" / "sample_session_summary.json").read_text())
    assert summary["total_can_frames"] > 100


def test_cross_package_import_order_independence() -> None:
    proc = subprocess.run(
        [
            sys.executable,
            "-c",
            "import diagnostics, can_network, dbc, ecu, faults, simulation, dashboard.app",
        ],
        cwd=str(PROJECT_ROOT),
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 0, proc.stderr
