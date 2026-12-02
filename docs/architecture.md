# System Architecture — Automotive ECU Diagnostics & CAN Bus Simulation Platform

## 1. Layered Architecture Diagram

```mermaid
flowchart TB
    subgraph UI["Presentation & Verification Layer"]
        ST["Streamlit Dashboard (dashboard/app.py)"]
        CLI["CLI Entry Point (main.py)"]
        PT["Automated pytest Suite (tests/ + reports/test_runner.py)"]
    end

    subgraph SIM["Simulation & Fault Orchestration Layer"]
        ENG["SimulationEngine (simulation/engine.py)"]
        CLK["SimulationClock (simulation/clock.py)"]
        FLT["FaultInjector & Catalog (faults/)"]
    end

    subgraph ECU["Virtual ECU & Diagnostics Layer"]
        E1["EngineECU (0x100 | 0x7E0/0x7E8)"]
        E2["TransmissionECU (0x200 | 0x7E1/0x7E9)"]
        E3["BMSECU (0x300 | 0x7E2/0x7EA)"]
        UDS_S["UDSServer per ECU (diagnostics/uds.py)"]
        UDS_C["UDSClient Tester (diagnostics/client.py)"]
        ISOTP["ISO-TP Transport SF/FF/CF/FC (diagnostics/isotp.py)"]
        CCORE["Embedded C99 Core via ctypes (ecu/c_core/ecu_core.c)"]
    end

    subgraph CAN["CAN Data Link & DBC Codec Layer"]
        DBC["DBCCodec + vehicle_network.dbc (cantools)"]
        BUS["CANBusManager & CANEndpoints (python-can VirtualBus / SocketCAN)"]
        LOG["Traffic Logger (logs/*.log)"]
    end

    ST --> ENG
    CLI --> ENG
    PT --> ENG
    ENG --> CLK
    ENG --> FLT
    ENG --> E1 & E2 & E3 & UDS_C
    E1 & E2 & E3 --> UDS_S
    UDS_S --> ISOTP
    UDS_C --> ISOTP
    E1 & E2 & E3 --> CCORE
    E1 & E2 & E3 --> DBC
    ISOTP --> BUS
    E1 & E2 & E3 --> BUS
    BUS --> LOG
```

## 2. Module Responsibilities & Decoupling

1. **Data Link Layer (`can_network/`)**:
   - Enforces Standard 11-bit CAN IDs (`0x000`–`0x7FF`) and Classical CAN DLC (`<= 8` bytes); rejects 29-bit extended IDs and CAN FD frames.
   - Wraps `python-can` `VirtualBus` (cross-platform Windows/macOS/Linux) and optional Linux `socketcan` (`vcan0`).
   - Attaches and verifies application-level SAE J1850 CRC-8 in byte 7 using the compiled C99 core.
2. **Database Codec (`dbc/`)**:
   - `vehicle_network.dbc` defines `ENG_STATUS_1` (`0x100`), `TCU_STATUS_1` (`0x200`), and `BMS_STATUS_1` (`0x300`), demonstrating both Intel (`@1`) and Motorola (`@0`) byte orders, signed and unsigned fields, physical scaling, and non-zero offsets.
3. **Virtual ECU & Embedded C99 Layer (`ecu/`)**:
   - `BaseECU` manages operating states (`OFF`, `INIT`, `RUN`, `DEGRADED`, `RESETTING`), periodic TX scheduling, RX peer timeout supervision (`U0100`, `U0101`, `U0111`), invalid payload detection (`U0401`), and `DTCStore`.
   - `ecu/c_core/ecu_core.c` implements SAE J1850 CRC-8 and AUTOSAR-style counter debouncing in C99 compiled via GCC (`libecu_core.dylib` / `.so` / `.dll`), loaded via `ctypes` with a verified pure-Python fallback.
4. **Transport & Diagnostic Application Layer (`diagnostics/`)**:
   - Strictly separates raw CAN frames from ISO-TP transport (`SF`, `FF`, `CF`, `FC`) and UDS services (`0x10`, `0x11`, `0x14`, `0x19`, `0x22`, `0x3E`, `0x7F` NRCs).
5. **Simulation, Faults & Presentation (`simulation/`, `faults/`, `dashboard/`)**:
   - `SimulationClock` provides deterministic millisecond stepping for repeatable `pytest` regression suites.
   - `dashboard/app.py` is strictly decoupled from ECU internals and interacts solely through `SimulationEngine`.

## 3. Explicit Scope & Compliance Boundaries

- **Simulated Network vs. Physical Hardware**: `python-can` `VirtualBus` and Linux `vcan0` route frames in software memory/kernel; physical transceiver electrical arbitration, bit-stuffing, bus-off error passive counters, and EMC effects are not physical hardware tests.
- **Standards Scope**: Implements core ISO 14229-1 (UDS) and ISO 15765-2 (ISO-TP) mechanics for the documented services and frame types without claiming full OEM/ISO compliance (out of scope: `0x27` Security Access PKI, `0x31` Routine Control, CAN FD, OBD-II).
