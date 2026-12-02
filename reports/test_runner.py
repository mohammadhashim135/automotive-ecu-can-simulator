"""Automated pytest runner and PASS/FAIL report generator (HTML, JUnit XML, JSON, Markdown)."""

from __future__ import annotations

from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET
from typing import Any, Dict, List

PROJECT_ROOT = Path(__file__).resolve().parent.parent
REPORTS_DIR = PROJECT_ROOT / "reports"


def run_test_suite(reports_dir: Path = REPORTS_DIR) -> Dict[str, Any]:
    """Execute full pytest suite and persist HTML, XML, JSON, and Markdown PASS/FAIL reports."""
    reports_dir.mkdir(parents=True, exist_ok=True)
    xml_path = reports_dir / "test_results.xml"
    html_path = reports_dir / "test_report.html"
    json_path = reports_dir / "latest_results.json"
    md_path = reports_dir / "test_summary.md"

    cmd = [
        sys.executable,
        "-m",
        "pytest",
        "-v",
        f"--junitxml={xml_path}",
        f"--html={html_path}",
        "--self-contained-html",
    ]
    proc = subprocess.run(cmd, cwd=str(PROJECT_ROOT), capture_output=True, text=True)

    cases: List[Dict[str, Any]] = []
    passed = failed = skipped = errors = 0
    duration_s = 0.0

    if xml_path.exists():
        tree = ET.parse(xml_path)
        root = tree.getroot()
        for suite in root.iter("testsuite"):
            duration_s += float(suite.attrib.get("time", 0.0))
        for tc in root.iter("testcase"):
            name = tc.attrib.get("name", "")
            classname = tc.attrib.get("classname", "")
            time_s = float(tc.attrib.get("time", 0.0))
            if tc.find("failure") is not None:
                status = "FAIL"
                failed += 1
            elif tc.find("error") is not None:
                status = "ERROR"
                errors += 1
            elif tc.find("skipped") is not None:
                status = "SKIP"
                skipped += 1
            else:
                status = "PASS"
                passed += 1
            cases.append(
                {
                    "suite": classname,
                    "test": name,
                    "status": status,
                    "time_s": round(time_s, 4),
                }
            )

    summary: Dict[str, Any] = {
        "generated_at_utc": datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC"),
        "exit_code": proc.returncode,
        "total": len(cases),
        "passed": passed,
        "failed": failed,
        "errors": errors,
        "skipped": skipped,
        "duration_s": round(duration_s, 3),
        "overall_status": "PASS" if proc.returncode == 0 else "FAIL",
        "cases": cases,
        "raw_output": proc.stdout,
    }

    json_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")

    lines = [
        "# Automated Test Execution Report",
        "",
        f"- **Generated:** {summary['generated_at_utc']}",
        f"- **Overall Status:** **{summary['overall_status']}**",
        f"- **Total:** {summary['total']} | **Passed:** {passed} | **Failed:** {failed} | **Errors:** {errors} | **Skipped:** {skipped}",
        f"- **Duration:** {summary['duration_s']} s",
        "",
        "| Suite | Test Case | Status | Time (s) |",
        "| :--- | :--- | :---: | ---: |",
    ]
    for c in cases:
        lines.append(f"| `{c['suite']}` | `{c['test']}` | **{c['status']}** | {c['time_s']:.4f} |")

    md_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return summary


if __name__ == "__main__":
    result = run_test_suite()
    print(
        f"Test Run {result['overall_status']}: "
        f"{result['passed']}/{result['total']} passed in {result['duration_s']}s"
    )
    raise SystemExit(result["exit_code"])
