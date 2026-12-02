# Automotive ECU Diagnostics & CAN Bus Simulation Platform

Software-based simulation platform modeling three virtual automotive ECUs (**Engine ECU**, **Transmission Control Unit**, **Battery Management System**) communicating over a virtual CAN bus (`python-can`), DBC signal encoding/decoding (`cantools`), ISO-TP / UDS diagnostics (ISO 15765-2 / ISO 14229 concepts), configurable fault injection & DTC management, Embedded C99 core primitives (GCC), automated `pytest` verification, and a `streamlit` diagnostic dashboard.

> **Scope Notice**: This platform simulates CAN communication using `python-can` `VirtualBus` (and optional Linux `socketcan` `vcan0`) rather than physical CAN hardware, and implements a clearly documented subset of ISO 14229 / ISO 15765 concepts without claiming full standards compliance.

## Project Setup (Phase 2)

```bash
python3 -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate
pip install -r requirements.txt
make -C ecu/c_core               # Compile Embedded C99 CRC-8 & debounce core
python main.py --check-env
pytest -v
```
