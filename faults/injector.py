"""Fault injection controller applying and reverting faults on live virtual ECUs."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional

from config.logging_config import get_logger
from diagnostics.uds import UDSServer
from ecu import BMSECU, EngineECU, TransmissionECU
from ecu.base_ecu import BaseECU
from faults.catalog import FAULT_CATALOG, FaultDefinition

_LOGGER = get_logger("fault_injector")


@dataclass
class FaultRuntimeState:
    """Runtime status of a configurable fault."""

    definition: FaultDefinition
    active: bool = False
    injected_at_ms: Optional[float] = None
    cleared_at_ms: Optional[float] = None

    def to_dict(self) -> Dict[str, object]:
        return {
            "fault_id": self.definition.fault_id,
            "name": self.definition.name,
            "description": self.definition.description,
            "target_ecu": self.definition.target_ecu,
            "detection_condition": self.definition.detection_condition,
            "severity": self.definition.severity.value,
            "associated_dtc": self.definition.associated_dtc,
            "active": self.active,
            "injected_at_ms": self.injected_at_ms,
            "cleared_at_ms": self.cleared_at_ms,
        }


class FaultInjector:
    """Manages fault injection/clearing across EngineECU, TCU, BMS, and UDS servers."""

    def __init__(
        self,
        ecus: Dict[str, BaseECU],
        uds_servers: Dict[str, UDSServer],
    ) -> None:
        self.ecus = ecus
        self.uds_servers = uds_servers
        self._states: Dict[str, FaultRuntimeState] = {
            fid: FaultRuntimeState(definition=fdef) for fid, fdef in FAULT_CATALOG.items()
        }

    def list_faults(self) -> List[Dict[str, object]]:
        return [state.to_dict() for state in self._states.values()]

    def is_active(self, fault_id: str) -> bool:
        if fault_id not in self._states:
            raise KeyError(f"Unknown fault_id '{fault_id}'.")
        return self._states[fault_id].active

    def inject(self, fault_id: str, now_ms: float = 0.0) -> FaultRuntimeState:
        """Activate a fault condition on the target ECU or diagnostic server."""
        if fault_id not in self._states:
            raise KeyError(f"Unknown fault_id '{fault_id}'.")

        state = self._states[fault_id]
        if state.active:
            return state

        eng = self.ecus.get("EngineECU")
        tcu = self.ecus.get("TCU")
        bms = self.ecus.get("BMS")

        if fault_id == "FLT_ENG_OVERHEAT" and isinstance(eng, EngineECU):
            eng.ambient_coolant_target_c = 122.0
            eng.signals["EngineCoolantTemp"] = 115.0
        elif fault_id == "FLT_BMS_LOW_VOLT" and isinstance(bms, BMSECU):
            bms.nominal_voltage_v = 10.2
            bms.signals["BatteryVoltage"] = 10.2
        elif fault_id == "FLT_TCU_OVERHEAT" and isinstance(tcu, TransmissionECU):
            tcu.ambient_trans_temp_c = 125.0
            tcu.signals["TransOilTemp"] = 124.0
        elif fault_id == "FLT_MISSING_CAN_MSG" and tcu is not None:
            tcu.tx_suppressed = True
        elif fault_id == "FLT_ECU_COMM_TIMEOUT" and eng is not None:
            eng.tx_suppressed = True
        elif fault_id == "FLT_INVALID_CAN_PAYLOAD" and eng is not None:
            eng.corrupt_tx_crc_continuous = True
        elif fault_id == "FLT_DIAG_REQ_TIMEOUT":
            srv = self.uds_servers.get("EngineECU")
            if srv is not None:
                srv.drop_responses = True
            if eng is not None:
                eng.dtc_store.report_condition(
                    code="U0001",
                    description="Diagnostic Communication Bus Fault (Response Timeout Injected)",
                    severity="MEDIUM",
                    failed=True,
                    timestamp_ms=now_ms,
                    immediate=True,
                )

        state.active = True
        state.injected_at_ms = now_ms
        _LOGGER.warning("Injected fault %s (%s) at t=%.1f ms", fault_id, state.definition.associated_dtc, now_ms)
        return state

    def clear(self, fault_id: str, now_ms: float = 0.0) -> FaultRuntimeState:
        """Deactivate an injected fault and restore nominal physical/bus parameters."""
        if fault_id not in self._states:
            raise KeyError(f"Unknown fault_id '{fault_id}'.")

        state = self._states[fault_id]
        if not state.active:
            return state

        eng = self.ecus.get("EngineECU")
        tcu = self.ecus.get("TCU")
        bms = self.ecus.get("BMS")

        if fault_id == "FLT_ENG_OVERHEAT" and isinstance(eng, EngineECU):
            eng.ambient_coolant_target_c = 88.0
            eng.signals["EngineCoolantTemp"] = 88.0
        elif fault_id == "FLT_BMS_LOW_VOLT" and isinstance(bms, BMSECU):
            bms.nominal_voltage_v = 13.8
            bms.signals["BatteryVoltage"] = 13.8
        elif fault_id == "FLT_TCU_OVERHEAT" and isinstance(tcu, TransmissionECU):
            tcu.ambient_trans_temp_c = 78.0
            tcu.signals["TransOilTemp"] = 78.0
        elif fault_id == "FLT_MISSING_CAN_MSG" and tcu is not None:
            tcu.tx_suppressed = False
        elif fault_id == "FLT_ECU_COMM_TIMEOUT" and eng is not None:
            eng.tx_suppressed = False
        elif fault_id == "FLT_INVALID_CAN_PAYLOAD" and eng is not None:
            eng.corrupt_tx_crc_continuous = False
        elif fault_id == "FLT_DIAG_REQ_TIMEOUT":
            srv = self.uds_servers.get("EngineECU")
            if srv is not None:
                srv.drop_responses = False
            if eng is not None:
                eng.dtc_store.report_condition(
                    code="U0001",
                    description="Diagnostic Communication Bus Fault (Response Timeout Injected)",
                    severity="MEDIUM",
                    failed=False,
                    timestamp_ms=now_ms,
                    immediate=True,
                )

        state.active = False
        state.cleared_at_ms = now_ms
        _LOGGER.info("Cleared fault %s at t=%.1f ms", fault_id, now_ms)
        return state

    def clear_all(self, now_ms: float = 0.0) -> None:
        """Revert all active injected faults."""
        for fid in list(self._states.keys()):
            if self._states[fid].active:
                self.clear(fid, now_ms=now_ms)
