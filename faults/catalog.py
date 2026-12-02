"""Structured catalog of configurable automotive faults and DTC mappings."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Dict


class FaultSeverity(str, Enum):
    LOW = "LOW"
    MEDIUM = "MEDIUM"
    HIGH = "HIGH"
    CRITICAL = "CRITICAL"


@dataclass(frozen=True)
class FaultDefinition:
    """Metadata and detection specification for a configurable fault."""

    fault_id: str
    name: str
    description: str
    target_ecu: str
    detection_condition: str
    severity: FaultSeverity
    associated_dtc: str


FAULT_CATALOG: Dict[str, FaultDefinition] = {
    "FLT_ENG_OVERHEAT": FaultDefinition(
        fault_id="FLT_ENG_OVERHEAT",
        name="Engine Overheating",
        description="Simulates cooling system failure driving EngineCoolantTemp >= 110 degC.",
        target_ecu="EngineECU",
        detection_condition="EngineCoolantTemp >= 110.0 degC (debounced 3 cycles)",
        severity=FaultSeverity.CRITICAL,
        associated_dtc="P0217",
    ),
    "FLT_BMS_LOW_VOLT": FaultDefinition(
        fault_id="FLT_BMS_LOW_VOLT",
        name="Low Battery Voltage",
        description="Simulates alternator/pack undervoltage dropping BatteryVoltage < 11.5 V.",
        target_ecu="BMS",
        detection_condition="BatteryVoltage < 11.5 V (debounced 2 cycles)",
        severity=FaultSeverity.HIGH,
        associated_dtc="P0562",
    ),
    "FLT_TCU_OVERHEAT": FaultDefinition(
        fault_id="FLT_TCU_OVERHEAT",
        name="High Transmission Temperature",
        description="Simulates transmission thermal overload pushing TransOilTemp >= 120 degC.",
        target_ecu="TCU",
        detection_condition="TransOilTemp >= 120.0 degC (debounced 3 cycles)",
        severity=FaultSeverity.HIGH,
        associated_dtc="P0218",
    ),
    "FLT_MISSING_CAN_MSG": FaultDefinition(
        fault_id="FLT_MISSING_CAN_MSG",
        name="Missing CAN Message",
        description="Suppresses TCU periodic CAN message 0x200 causing EngineECU RX loss.",
        target_ecu="TCU",
        detection_condition="EngineECU receives no 0x200 frame for > 200 ms",
        severity=FaultSeverity.HIGH,
        associated_dtc="U0101",
    ),
    "FLT_ECU_COMM_TIMEOUT": FaultDefinition(
        fault_id="FLT_ECU_COMM_TIMEOUT",
        name="ECU Communication Timeout",
        description="Stops EngineECU periodic TX 0x100 causing TCU and BMS communication timeouts.",
        target_ecu="EngineECU",
        detection_condition="TCU/BMS receive no 0x100 frame for > 150 ms",
        severity=FaultSeverity.CRITICAL,
        associated_dtc="U0100",
    ),
    "FLT_INVALID_CAN_PAYLOAD": FaultDefinition(
        fault_id="FLT_INVALID_CAN_PAYLOAD",
        name="Invalid CAN Payload",
        description="Corrupts SAE J1850 CRC-8 trailer on EngineECU 0x100 frames.",
        target_ecu="EngineECU",
        detection_condition="CRC-8 verification mismatch or invalid DLC on RX frame",
        severity=FaultSeverity.MEDIUM,
        associated_dtc="U0401",
    ),
    "FLT_DIAG_REQ_TIMEOUT": FaultDefinition(
        fault_id="FLT_DIAG_REQ_TIMEOUT",
        name="Diagnostic Request Timeout",
        description="Drops UDS diagnostic responses on EngineECU causing tester P2 timeout.",
        target_ecu="EngineECU",
        detection_condition="No UDS response received within P2 timeout (500 ms)",
        severity=FaultSeverity.MEDIUM,
        associated_dtc="U0001",
    ),
}
