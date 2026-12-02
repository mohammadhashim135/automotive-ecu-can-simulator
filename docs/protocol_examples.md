# Captured CAN, ISO-TP, UDS & DTC Examples

All examples below are captured directly from running `python main.py --demo` against `python-can` `VirtualBus`.

---

## 1. Periodic Application CAN Frames (`logs/sample_can_traffic.log`)

```text
#000001 | t=      0.00 ms | EngineECU    | 0x100 [8] A2 0D 7A 21 00 00 00 F3
#000002 | t=      0.00 ms | TCU          | 0x200 [8] 00 0A 4B 01 00 00 00 47
#000003 | t=      0.00 ms | BMS          | 0x300 [8] 64 05 00 7E AA 00 00 60
#000004 | t=     20.00 ms | EngineECU    | 0x100 [8] 67 0E 7A 26 00 00 01 9B
#000006 | t=     50.00 ms | TCU          | 0x200 [8] 00 46 4B 01 00 00 01 05
```

### Frame Decoding Breakdown
- **Frame `#000001` (`0x100` `ENG_STATUS_1`)**:
  - `A2 0D` (Little-Endian uint16 = `0x0DA2 = 3490`, scale `0.25`) -> `EngineRPM = 872.50 rpm`
  - `7A` (`0x7A = 122`, offset `-40`) -> `EngineCoolantTemp = 82 °C`
  - `21` (`0x21 = 33`, scale `0.5`) -> `ThrottlePos = 16.5 %`
  - `00` (Byte 6 low nibble) -> `EngAliveCounter = 0`
  - `F3` (Byte 7) -> `EngCRC8 = 0xF3` (SAE J1850 CRC-8 over bytes `0..6`)
- **Frame `#000002` (`0x200` `TCU_STATUS_1`)**:
  - `00 0A` (Big-Endian/Motorola uint16 = `10`, scale `0.01`) -> `VehicleSpeed = 0.10 km/h`
  - `4B` (Big-Endian signed int8 = `75`) -> `TransOilTemp = 75 °C`
  - `01` (low nibble signed int4 = `1`) -> `CurrentGear = 1`
- **Frame `#000003` (`0x300` `BMS_STATUS_1`)**:
  - `64 05` (Little-Endian uint16 = `0x0564 = 1380`, scale `0.01`) -> `BatteryVoltage = 13.80 V`
  - `00 7E` (Big-Endian signed int16 = `126`, scale `0.1`) -> `BatteryCurrent = +12.6 A`
  - `AA` (`170`, scale `0.5`) -> `BatterySOC = 85.0 %`

---

## 2. UDS & Multi-Frame ISO-TP Exchanges (`0x7E0` / `0x7E8`, `0x7E2` / `0x7EA`)

### A. Diagnostic Session Control (`0x10 0x03` Extended Session)
```text
#000057 | t=    700.00 ms | Tester       | 0x7E0 [8] 02 10 03 AA AA AA AA AA
#000058 | t=    700.00 ms | EngineECU    | 0x7E8 [8] 06 50 03 01 F4 01 F4 AA
```
- Positive response `50 03 01 F4 01 F4` -> `P2 = 500 ms (0x01F4)`, `P2* = 5000 ms (0x01F4 * 10 ms)`.

### B. Read Data By Identifier — 17-Byte VIN (`0x22 0xF190`) via Multi-Frame ISO-TP
```text
#000062 | t=    710.00 ms | Tester       | 0x7E0 [8] 03 22 F1 90 AA AA AA AA   (SF: len=3)
#000063 | t=    710.00 ms | EngineECU    | 0x7E8 [8] 10 14 62 F1 90 31 48 47   (FF: total=0x014=20 bytes)
#000064 | t=    720.00 ms | Tester       | 0x7E0 [8] 30 00 00 AA AA AA AA AA   (FC: CTS, BS=0, STmin=0)
#000065 | t=    720.00 ms | EngineECU    | 0x7E8 [8] 21 43 4D 38 32 36 33 33   (CF: SN=1)
#000066 | t=    720.00 ms | EngineECU    | 0x7E8 [8] 22 41 30 30 34 33 35 32   (CF: SN=2)
```
- Reassembled UDS PDU: `62 F1 90 31 48 47 43 4D 38 32 36 33 33 41 30 30 34 33 35 32` -> VIN `"1HGCM82633A004352"`.

### C. Read DTC Information (`0x19 0x02 0xFF`)
```text
#000068 | t=    730.00 ms | Tester       | 0x7E0 [8] 03 19 02 FF AA AA AA AA
#000069 | t=    730.00 ms | EngineECU    | 0x7E8 [8] 07 59 02 FF 02 17 00 AB
#000070 | t=    740.00 ms | Tester       | 0x7E2 [8] 03 19 02 FF AA AA AA AA
#000072 | t=    740.00 ms | BMS          | 0x7EA [8] 07 59 02 FF 05 62 00 AB
```
- `02 17 00` = `P0217`, status `0xAB` (`testFailed | testFailedThisOpCycle | confirmedDTC | testFailedSinceLastClear | warningIndicatorRequested`).
- `05 62 00` = `P0562`, status `0xAB`.

### D. Negative Response Code (`0x7F`) & Clear DTC (`0x14`)
```text
#000073 | t=    750.00 ms | Tester       | 0x7E0 [8] 02 27 01 AA AA AA AA AA
#000074 | t=    750.00 ms | EngineECU    | 0x7E8 [8] 03 7F 27 11 AA AA AA AA   (NRC 0x11: serviceNotSupported)
#000196 | t=   2260.00 ms | Tester       | 0x7E0 [8] 04 14 FF FF FF AA AA AA
#000197 | t=   2260.00 ms | EngineECU    | 0x7E8 [8] 01 54 AA AA AA AA AA AA   (Positive ClearDTC)
```

---

## 3. Sample DTC Records (`logs/sample_session_summary.json`)

```json
[
  {
    "ecu": "EngineECU",
    "code": "P0217",
    "description": "Engine Coolant Overtemperature Condition",
    "severity": "CRITICAL",
    "status_mask": "0xAB",
    "active": true,
    "confirmed": true,
    "occurrences": 1
  },
  {
    "ecu": "BMS",
    "code": "P0562",
    "description": "System Voltage Low",
    "severity": "HIGH",
    "status_mask": "0xAB",
    "active": true,
    "confirmed": true,
    "occurrences": 1
  }
]
```

---

## 4. Supported UDS Services, Subfunctions, DIDs, NRCs & DTC Format

### Supported UDS Services & Subfunctions
| SID | Service Name | Supported Subfunctions | Session / Preconditions |
| :---: | :--- | :--- | :--- |
| `0x10` | Diagnostic Session Control | `0x01` (Default), `0x03` (Extended), `+0x80` (Suppress Positive Response) | Any session (`S3Server = 5000 ms`) |
| `0x11` | ECU Reset (Simulated) | `0x01` (Hard Reset), `0x03` (Soft Reset), `+0x80` | **Extended Session** (`0x7F` NRC in Default) |
| `0x22` | Read Data By Identifier | N/A (2-byte DIDs, single or chained) | Any session |
| `0x19` | Read DTC Information | `0x01` (`reportNumberOfDTCByStatusMask`), `0x02` (`reportDTCByStatusMask`) | Any session |
| `0x14` | Clear Diagnostic Information | Group `0xFFFFFF` (All DTCs) | Blocked (`0x22`) if `VehicleSpeed > 10 km/h` |
| `0x3E` | Tester Present | `0x00`, `0x80` (Suppress Positive Response); supports `0x7DF` broadcast | Any session |

### Supported DIDs (`0x22`)
| DID | Description | Length / Transport | Format |
| :---: | :--- | :--- | :--- |
| `0xF190` | Vehicle Identification Number (VIN) | 17 B (20 B PDU -> **ISO-TP Multi-Frame**) | ASCII |
| `0xF194` | ECU Software Version | 14 B (17 B PDU -> **ISO-TP Multi-Frame**) | ASCII |
| `0xF18C` | ECU Serial Number | 13 B (16 B PDU -> **ISO-TP Multi-Frame**) | ASCII |
| `0xF186` | Active Diagnostic Session | 1 B | `0x01` / `0x03` |
| `0x0100` | Live ECU Primary Signals Snapshot | 4 B | Big-endian packed raw values |
| `0x0101` | ECU Operating State | 3–9 B | ASCII (`RUN`, `DEGRADED`, etc.) |

### Negative Response Codes (`0x7F [SID] [NRC]`)
- `0x11` `serviceNotSupported`
- `0x12` `subFunctionNotSupported`
- `0x13` `incorrectMessageLengthOrInvalidFormat`
- `0x22` `conditionsNotCorrect`
- `0x31` `requestOutOfRange`
- `0x7E` `subFunctionNotSupportedInActiveSession`
- `0x7F` `serviceNotSupportedInActiveSession`

### DTC 3-Byte Format & Status Mask
- **3-Byte SAE J2012 + Failure Type Byte**: `[HighByte, LowByte, FTB=0x00]` where bits 15..14 encode `P=00, C=01, B=10, U=11` (e.g., `P0217 -> 02 17 00`, `P0562 -> 05 62 00`, `U0100 -> C1 00 00`).
- **Status Byte Bits**: `0x01 testFailed`, `0x02 testFailedThisOpCycle`, `0x08 confirmedDTC`, `0x20 testFailedSinceLastClear`, `0x80 warningIndicatorRequested`.

