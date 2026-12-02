# Automotive ECU Diagnostics & CAN Bus Simulation Platform

A modular, deterministic software-in-the-loop (SIL) automotive simulation platform built with **Python 3**, **Embedded C99 (GCC)**, **`python-can`**, **`cantools`**, **ISO-TP / UDS (ISO 14229 concepts)**, **`pytest`**, and **Streamlit**.

> **Scope & Compliance Notice**
> - Communication runs over `python-can` `VirtualBus` (Windows/macOS/Linux) with optional Linux `SocketCAN` (`vcan0`)—it does **not** simulate physical CAN transceiver hardware or electrical bus timing.
> - Diagnostic services implement core **ISO 14229-1 (UDS)** and **ISO 15765-2 (ISO-TP)** concepts accurately for the documented scope without claiming full automotive standards compliance.

---

## Key Features

- **3 Independent Virtual ECUs**: `EngineECU` (`0x100`), `TransmissionECU` (`0x200`), and `BMSECU` (`0x300`) with configurable operating states (`OFF`, `INIT`, `RUN`, `DEGRADED`, `RESETTING`), closed-loop signal coupling, peer timeout supervision, and per-ECU DTC memory.
- **DBC-Driven Encoding/Decoding (`cantools`)**: [dbc/vehicle_network.dbc](dbc/vehicle_network.dbc) exercises both **Intel (little-endian)** and **Motorola (big-endian)** signals, **signed** and **unsigned** types, scaling, and non-zero offsets.
- **Embedded C99 Core (`GCC` + `ctypes`)**: [ecu/c_core/ecu_core.c](ecu/c_core/ecu_core.c) implements **SAE J1850 CRC-8** E2E frame integrity and **AUTOSAR-style counter fault debouncing** (with a parity-tested pure-Python fallback).
- **ISO-TP & UDS Diagnostics**: Supports Single Frame, First Frame, Consecutive Frame, and Flow Control (`SF/FF/CF/FC`) plus UDS `0x10` (Session Control), `0x11` (Simulated ECU Reset), `0x22` (Read DID, including multi-frame VIN `0xF190`), `0x19` (Read DTC Info), `0x14` (Clear DTCs), `0x3E` (Tester Present), and `0x7F` Negative Response Codes (`0x11`, `0x12`, `0x13`, `0x22`, `0x31`, `0x7E`, `0x7F`).
- **7 Configurable Faults**: Engine overheating (`P0217`), low battery voltage (`P0562`), high transmission oil temp (`P0218`), missing CAN message (`U0101`), ECU communication timeout (`U0100`), invalid CAN payload CRC (`U0401`), and diagnostic request timeout (`U0001`).
- **Automated Verification & Reporting**: `pytest` suite covering unit, protocol, boundary-value, timeout, fault-injection, UI `AppTest`, and regression tests with HTML, JUnit XML, JSON, and Markdown PASS/FAIL reports.
- **Streamlit Dashboard**: Start/Stop/Reset controls, 3-ECU telemetry cards, live CAN monitor, UDS tester console, fault injection panel, and live test runner.

---

## Project Structure

```text
automotive-ecu-can-simulator/
├── can_network/          # Classical 11-bit CANFrame, E2E CRC-8 checks, VirtualBus / SocketCAN manager
├── config/               # Centralized settings dataclasses & structured logging
├── dashboard/            # Decoupled Streamlit monitoring & diagnostic UI (app.py)
├── dbc/                  # vehicle_network.dbc & cantools DBCCodec
├── diagnostics/          # ISO-TP transport (SF/FF/CF/FC), UDSServer, UDSClient
├── docs/                 # Architecture diagram, protocol captures, interview Q&A
├── ecu/                  # BaseECU, EngineECU, TCU, BMS, DTCStore, and Embedded C99 core (ecu/c_core/)
├── faults/               # 7-fault catalog & FaultInjector controller
├── logs/                 # Generated CAN traffic logs & demo session summaries
├── reports/              # Automated pytest runner & generated PASS/FAIL reports
├── simulation/           # Deterministic SimulationClock & SimulationEngine
├── tests/                # Incremental phase & boundary/regression pytest suites
├── main.py               # CLI entry point (--check-env, --demo, --run-tests)
└── requirements.txt
```

---

## Installation & Setup

### 1. Clone & Create Virtual Environment
**macOS / Linux:**
```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

**Windows (PowerShell):**
```powershell
python -m venv .venv
.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

### 2. Build the Embedded C99 Core (`GCC`)
**macOS / Linux:**
```bash
make -C ecu/c_core
```
**Windows (MinGW-w64 / GCC):**
```powershell
gcc -std=c99 -O2 -Wall -Wextra -Werror -shared ecu\c_core\ecu_core.c -o ecu\c_core\ecu_core.dll
```
*(If GCC is not installed, `ecu/c_core/c_bridge.py` automatically uses its verified pure-Python fallback.)*

### 3. Optional: Linux SocketCAN (`vcan0`) Setup
```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
python main.py --demo --interface socketcan --channel vcan0
```

---

## Usage

### Verify Environment & C99 Core
```bash
python main.py --check-env
```

### Run Deterministic CLI Demo & Generate Sample Logs
```bash
python main.py --demo
```
Outputs CAN traffic to [logs/sample_can_traffic.log](logs/sample_can_traffic.log) and UDS/DTC summary to [logs/sample_session_summary.json](logs/sample_session_summary.json).

### Run Automated `pytest` Suite & Generate PASS/FAIL Reports
```bash
python main.py --run-tests
# Or directly:
python -m reports.test_runner
```
Generates `reports/test_report.html`, `reports/test_results.xml`, `reports/latest_results.json`, and [reports/test_summary.md](reports/test_summary.md).

### Launch the Streamlit Dashboard
```bash
streamlit run dashboard/app.py
```

---

## Documentation Index

- **Architecture & Layer Design**: [docs/architecture.md](docs/architecture.md)
- **Captured CAN, ISO-TP, UDS & DTC Examples**: [docs/protocol_examples.md](docs/protocol_examples.md)
- **Technical Interview Walkthrough & Q&A**: [docs/interview_guide.md](docs/interview_guide.md)
- **Latest Automated Test Summary**: [reports/test_summary.md](reports/test_summary.md)
