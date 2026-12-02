# Technical Interview Guide & Walkthrough

## 1. Project Explanation (Interview-Ready Summary)

### 30-Second Elevator Pitch
> "I built a deterministic software-in-the-loop **Automotive ECU Diagnostics & CAN Bus Simulation Platform** in Python and Embedded C99. It models three independent ECUs—Engine, Transmission, and BMS—exchanging DBC-encoded signals over `python-can` `VirtualBus` (with optional Linux `SocketCAN`), protected by a GCC-compiled C99 SAE J1850 CRC-8 and AUTOSAR-style debounce core. On top of the CAN Data Link layer, I implemented ISO-TP multi-frame transport (`SF/FF/CF/FC`) and core UDS services (`0x10`, `0x11`, `0x14`, `0x19`, `0x22`, `0x3E`, `0x7F`), a 7-fault injection engine, 40+ deterministic `pytest` boundary and regression tests, and a decoupled Streamlit diagnostic dashboard."

### Architecture Highlights to Emphasize
1. **Strict Protocol Layering**: Application UDS PDUs (`diagnostics/uds.py`) are cleanly separated from ISO-TP segmentation/reassembly (`diagnostics/isotp.py`) and Classical 11-bit CAN frames (`can_network/frame.py`).
2. **Deterministic Clock (`SimulationClock`)**: Rather than relying on flaky `time.sleep()` loops, every periodic TX timer, RX watchdog, UDS `S3Server` timer, and ISO-TP `N_Bs`/`N_Cr` timer advances on explicit `step(dt_ms)` ticks—making `pytest` regression runs fast (~2s) and 100% repeatable.
3. **Embedded C99 Integration**: Safety-critical E2E CRC-8 calculation and counter-based fault debouncing run in C99 compiled via GCC (`ecu/c_core/ecu_core.c`) and are exercised via `ctypes` with parity tests against a Python reference implementation.
4. **Honest Engineering Boundaries**: The platform does not claim physical CAN transceiver testing or full ISO 14229/15765 certification; it clearly documents supported services, NRCs, and simulated virtual-bus assumptions.

---

## 2. Technical Interview Questions & Answers

**Q1. What is the difference between CAN frames, ISO-TP, and UDS?**
- **CAN (Data Link, ISO 11898-1)** defines arbitration IDs (11-bit `0x000–0x7FF` here) and up to 8-byte Classical payloads.
- **ISO-TP (Transport/Network, ISO 15765-2)** segments payloads longer than 7 bytes across multiple CAN frames using Single Frame (`0x0N`), First Frame (`0x1N`), Flow Control (`0x30`), and Consecutive Frames (`0x2N`).
- **UDS (Application, ISO 14229)** defines diagnostic services (`0x10`, `0x22`, `0x19`, `0x14`, `0x11`, `0x3E`, `0x7F`) carried inside ISO-TP PDUs.

**Q2. Why can't a 17-byte VIN fit in one Classical CAN frame, and how does your simulator transmit it?**
- A Classical CAN frame has 8 bytes max, and 1 byte is consumed by the ISO-TP Single Frame PCI (`0x0N`), leaving at most 7 bytes for UDS data. A `0x22 0xF190` positive response is 20 bytes (`62 F1 90` + 17 VIN bytes). My `IsoTpChannel` sends a First Frame (`10 14 62 F1 90 31 48 47`), waits for the tester's Flow Control CTS (`30 00 00`), and streams Consecutive Frames (`21 ...`, `22 ...`).

**Q3. Explain Intel (`@1`) vs. Motorola (`@0`) byte ordering in your DBC file.**
- In `dbc/vehicle_network.dbc`, `EngineRPM` (`0|16@1+`) is Intel (little-endian): byte 0 holds the LSB and byte 1 holds the MSB. `VehicleSpeed` (`7|16@0+`) is Motorola (big-endian): start bit `7` is the MSB of byte 0, so byte 0 holds the high byte and byte 1 holds the low byte. We also mix signed (`@0-`, `@1-`) and non-zero offset (`EngineCoolantTemp` offset `-40`) signals, verified with `cantools`.

**Q4. Why do automotive frames use both CAN hardware CRC and an application-level E2E CRC-8 + Alive Counter?**
- CAN's 15-bit hardware CRC only protects bit transmission over the wire between CAN controllers. Application-level E2E protection (SAE J1850 CRC-8 in byte 7 + 4-bit rolling alive counter in byte 6) detects software buffer corruption, gateway truncation, or frozen/stale TX tasks end-to-end.

**Q5. How does counter-based fault debouncing work in your C99 core?**
- Following AUTOSAR Dem concepts (`ecu/c_core/ecu_core.c`), each monitor has a signed counter starting at `0`. Failed cycles add `step_up` until `counter >= threshold_fail`, setting `active=1` and latching `confirmed=1`. Passing cycles subtract `step_down` until `counter <= threshold_pass`, clearing `active=0` (`testFailed`), while `confirmed` (`confirmedDTC`) stays latched in DTC memory until cleared by UDS `0x14`.

**Q6. What happens on `UDS 0x11` ECU Reset in your platform, and what bug did your regression test catch?**
- `0x11` is gated to `Extended Session` (returns `NRC 0x7F` in Default Session). When accepted, the ECU replies `0x51 0x01`, reverts session to `DEFAULT`, and enters `ECUState.RESETTING` for 40 ms before transitioning `INIT -> RUN`. Our Phase 8 regression test caught a subtle bug where `BaseECU.step()` continued evaluating peer RX timeouts on the same tick after `diag_handler` entered `RESETTING`, falsely latching `U0100`/`U0101`. Adding a post-diagnostic state guard resolved it.

**Q7. Explain Physical (`0x7E0–0x7E2`) vs. Functional (`0x7DF`) UDS addressing.**
- Physical IDs target one specific ECU and return explicit NRCs (e.g., `0x11`, `0x31`). Functional `0x7DF` broadcasts to all ECUs (e.g., `0x3E 0x80` TesterPresent to keep all ECUs in Extended Session) and suppresses unsupported-service/range NRCs per ISO 14229 to prevent bus collisions.

**Q8. Why is your ECU `0x14` ClearDTC blocked when `VehicleSpeed > 10 km/h`?**
- Real OEM ECUs enforce safety preconditions (`NRC 0x22 conditionsNotCorrect`) so fault memories or adaptive states cannot be cleared while driving at speed. Testing both `10.1 km/h` (blocked) and `0.0 km/h` (allowed) demonstrates precondition boundary verification.

**Q9. How do you make CAN/UDS tests deterministic instead of flaky?**
- All periodic TX schedulers, peer timeout watchdogs, ISO-TP `N_Bs`/`N_Cr` timers, and UDS `S3Server` timers read from `SimulationClock.now_ms` rather than wall-clock `time.monotonic()`. `UDSClient` accepts a `step_callback` that advances the simulation deterministically.

**Q10. How is the Streamlit dashboard decoupled from ECU logic?**
- `dashboard/app.py` has zero CAN/DBC/ISO-TP logic. It interacts solely with `SimulationEngine` snapshots and command methods (`start`, `stop`, `reset`, `inject_fault`, `uds_client.send_request`). Thus all 40+ core tests run headlessly in CI without Streamlit.
