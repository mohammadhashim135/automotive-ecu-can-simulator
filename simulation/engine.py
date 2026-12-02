"""Integrated SimulationEngine coordinating CAN bus, ECUs, DBC, UDS, and FaultInjector."""

from __future__ import annotations

from enum import Enum
from pathlib import Path
import threading
from typing import Any, Dict, List, Optional

from can_network import CANBusManager
from config.logging_config import get_logger
from config.settings import CANConfig, PlatformConfig, get_default_config
from dbc import DBCCodec
from diagnostics import UDSClient, UDSServer
from ecu import BMSECU, ECUState, EngineECU, TransmissionECU
from ecu.base_ecu import BaseECU
from faults import FaultInjector
from simulation.clock import SimulationClock

_LOGGER = get_logger("sim_engine")


class SimulationStatus(str, Enum):
    STOPPED = "STOPPED"
    RUNNING = "RUNNING"


class SimulationEngine:
    """Thread-safe deterministic orchestrator for the 3-ECU virtual CAN platform."""

    def __init__(
        self,
        config: Optional[PlatformConfig] = None,
        traffic_log_path: Optional[Path] = None,
    ) -> None:
        self.config = config or get_default_config()
        self.traffic_log_path = traffic_log_path
        self._lock = threading.RLock()
        self.clock = SimulationClock()
        self.status: SimulationStatus = SimulationStatus.STOPPED
        self.codec = DBCCodec(self.config.can.dbc_path)

        self.bus_manager: CANBusManager
        self.ecus: Dict[str, BaseECU] = {}
        self.uds_servers: Dict[str, UDSServer] = {}
        self.uds_client: UDSClient
        self.fault_injector: FaultInjector

        self._initialize_network()

    def _initialize_network(self) -> None:
        can_cfg = CANConfig(
            interface=self.config.can.interface,
            channel=self.config.can.channel,
            bitrate=self.config.can.bitrate,
            receive_own_messages=self.config.can.receive_own_messages,
            dbc_path=self.config.can.dbc_path,
        )
        self.bus_manager = CANBusManager(
            config=can_cfg,
            traffic_log_path=self.traffic_log_path,
        )

        eng = EngineECU(
            config=self.config.ecus["EngineECU"],
            endpoint=self.bus_manager.create_endpoint("EngineECU"),
            codec=self.codec,
        )
        tcu = TransmissionECU(
            config=self.config.ecus["TCU"],
            endpoint=self.bus_manager.create_endpoint("TCU"),
            codec=self.codec,
        )
        bms = BMSECU(
            config=self.config.ecus["BMS"],
            endpoint=self.bus_manager.create_endpoint("BMS"),
            codec=self.codec,
        )
        self.ecus = {"EngineECU": eng, "TCU": tcu, "BMS": bms}
        self.uds_servers = {
            name: UDSServer(ecu, self.config.diagnostics) for name, ecu in self.ecus.items()
        }
        self.uds_client = UDSClient(
            endpoint=self.bus_manager.create_endpoint("Tester"),
            ecu_configs=self.config.ecus,
            diag_config=self.config.diagnostics,
            step_callback=self.step,
            clock_getter=lambda: self.clock.now_ms,
        )
        self.fault_injector = FaultInjector(self.ecus, self.uds_servers)

    def start(self) -> None:
        with self._lock:
            self.status = SimulationStatus.RUNNING
            _LOGGER.info("Simulation started at t=%.1f ms", self.clock.now_ms)

    def stop(self) -> None:
        with self._lock:
            self.status = SimulationStatus.STOPPED
            _LOGGER.info("Simulation stopped at t=%.1f ms", self.clock.now_ms)

    def reset(self) -> None:
        """Close current virtual CAN network and re-initialize all ECUs, faults, and clock."""
        with self._lock:
            was_running = self.status == SimulationStatus.RUNNING
            self.bus_manager.close()
            self.clock.reset()
            self._initialize_network()
            self.status = SimulationStatus.RUNNING if was_running else SimulationStatus.STOPPED
            _LOGGER.info("Simulation reset complete.")

    def step(self, dt_ms: Optional[float] = None) -> float:
        """Advance all ECUs and the virtual clock by one deterministic tick."""
        step_ms = float(dt_ms if dt_ms is not None else self.config.tick_step_ms)
        with self._lock:
            for ecu in self.ecus.values():
                ecu.step(step_ms, self.clock.now_ms)
            return self.clock.step(step_ms)

    def run_for(self, duration_ms: float, dt_ms: Optional[float] = None) -> float:
        """Run deterministic simulation steps covering `duration_ms`."""
        step_ms = float(dt_ms if dt_ms is not None else self.config.tick_step_ms)
        steps = max(1, int(round(duration_ms / step_ms)))
        for _ in range(steps):
            self.step(step_ms)
        return self.clock.now_ms

    def set_engine_throttle(self, throttle_pct: float) -> None:
        with self._lock:
            eng = self.ecus.get("EngineECU")
            if isinstance(eng, EngineECU):
                eng.target_throttle_pct = max(0.0, min(100.0, float(throttle_pct)))

    def set_ecu_state(self, ecu_name: str, state: ECUState) -> None:
        with self._lock:
            ecu = self.ecus.get(ecu_name)
            if ecu is None:
                raise KeyError(f"Unknown ECU '{ecu_name}'")
            ecu.set_state(state)

    def inject_fault(self, fault_id: str) -> None:
        with self._lock:
            self.fault_injector.inject(fault_id, now_ms=self.clock.now_ms)

    def clear_fault(self, fault_id: str) -> None:
        with self._lock:
            self.fault_injector.clear(fault_id, now_ms=self.clock.now_ms)

    def clear_all_faults(self) -> None:
        with self._lock:
            self.fault_injector.clear_all(now_ms=self.clock.now_ms)

    def get_decoded_can_monitor(self, limit: int = 50) -> List[Dict[str, Any]]:
        """Return recent CAN frames with DBC-decoded signals (for app frames) or ISO-TP label."""
        with self._lock:
            entries = self.bus_manager.history[-limit:]
        rows: List[Dict[str, Any]] = []
        for entry in reversed(entries):
            decoded_str = ""
            if self.codec.has_message(entry.arbitration_id):
                try:
                    sig_map = self.codec.decode_message(entry.arbitration_id, entry.data)
                    decoded_str = ", ".join(
                        f"{k}={v}" for k, v in sig_map.items() if not k.endswith("CRC8")
                    )
                except Exception:
                    decoded_str = "Decode error"
            elif 0x7DF <= entry.arbitration_id <= 0x7EF:
                pci = (entry.data[0] >> 4) & 0x0F if entry.data else 0
                pci_label = {0: "ISO-TP SF", 1: "ISO-TP FF", 2: "ISO-TP CF", 3: "ISO-TP FC"}.get(
                    pci, "ISO-TP"
                )
                decoded_str = f"Diagnostic ({pci_label})"

            rows.append(
                {
                    "seq": entry.seq,
                    "time_ms": round(entry.timestamp_ms, 1),
                    "source": entry.source,
                    "can_id": f"0x{entry.arbitration_id:03X}",
                    "dlc": entry.dlc,
                    "payload_hex": " ".join(f"{b:02X}" for b in entry.data),
                    "decoded": decoded_str,
                }
            )
        return rows

    def get_network_snapshot(self) -> Dict[str, Any]:
        """Return complete decoupled state snapshot for CLI, tests, and Streamlit UI."""
        with self._lock:
            ecu_snaps = {}
            for name, ecu in self.ecus.items():
                snap = ecu.get_status_snapshot()
                srv = self.uds_servers.get(name)
                snap["uds_session"] = srv.session.name if srv is not None else "DEFAULT"
                ecu_snaps[name] = snap
            all_dtcs: List[Dict[str, Any]] = []
            for name, snap in ecu_snaps.items():
                for dtc in snap["all_dtcs"]:
                    all_dtcs.append({"ecu": name, **dtc})

            return {
                "status": self.status.value,
                "sim_time_ms": round(self.clock.now_ms, 1),
                "bus_tx_count": self.bus_manager.tx_count,
                "bus_error_count": self.bus_manager.error_count,
                "ecus": ecu_snaps,
                "faults": self.fault_injector.list_faults(),
                "dtcs": all_dtcs,
            }

    def export_can_log_text(self) -> str:
        """Export current CAN ring-buffer frames in standard log format."""
        with self._lock:
            return "\n".join(entry.format_line() for entry in self.bus_manager.history)

    def close(self) -> None:
        with self._lock:
            self.status = SimulationStatus.STOPPED
            self.bus_manager.close()

    def __enter__(self) -> "SimulationEngine":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()
