"""Battery Management System (BMS) virtual implementation."""

from __future__ import annotations

import struct
from typing import Dict, Optional

from can_network import CANEndpoint
from config.settings import ECUConfig
from ecu.base_ecu import BaseECU, CANPayloadCodec


class BMSECU(BaseECU):
    """Simulates Battery Pack Voltage, Current, and State of Charge (CAN ID 0x300)."""

    LOW_VOLTAGE_THRESHOLD_V = 11.5

    def __init__(
        self,
        config: ECUConfig,
        endpoint: CANEndpoint,
        codec: Optional[CANPayloadCodec] = None,
    ) -> None:
        self.nominal_voltage_v: float = 13.8
        super().__init__(config=config, endpoint=endpoint, codec=codec)
        self.dtc_store.register_monitor("P0562", threshold_fail=2, threshold_pass=-2)

    def _init_signals(self) -> None:
        self.signals = {
            "BatteryVoltage": 13.8,
            "BatteryCurrent": 12.5,  # Positive = charging, negative = discharging
            "BatterySOC": 85.0,
        }

    def _init_peer_monitors(self) -> None:
        self.register_peer_monitor(
            can_id=0x100, peer_name="EngineECU", timeout_ms=150, dtc_code="U0100"
        )

    def _update_internal_model(self, dt_ms: float, now_ms: float) -> None:
        dt_s = dt_ms / 1000.0
        rpm = self.peer_signals.get("EngineRPM", 0.0)
        engine_running = rpm >= 500.0 and not self.peer_monitors[0x100].timed_out

        # Voltage tracks configured nominal (affected if alternator not charging)
        target_v = self.nominal_voltage_v if engine_running else min(self.nominal_voltage_v, 12.2)
        volt = self.signals["BatteryVoltage"]
        volt += (target_v - volt) * min(1.0, dt_s * 3.0)
        self.signals["BatteryVoltage"] = round(max(0.0, min(60.0, volt)), 2)

        # Positive current when charging above 13.0V, negative draw otherwise
        target_curr = 15.0 if (engine_running and self.signals["BatteryVoltage"] >= 13.0) else -18.0
        curr = self.signals["BatteryCurrent"]
        curr += (target_curr - curr) * min(1.0, dt_s * 4.0)
        self.signals["BatteryCurrent"] = round(max(-500.0, min(500.0, curr)), 2)

        # Subtle deterministic SOC integration
        soc = self.signals["BatterySOC"] + (self.signals["BatteryCurrent"] * dt_s * 0.002)
        self.signals["BatterySOC"] = round(max(0.0, min(100.0, soc)), 2)

    def _evaluate_internal_faults(self, now_ms: float) -> None:
        low_volt = self.signals["BatteryVoltage"] < self.LOW_VOLTAGE_THRESHOLD_V
        self.dtc_store.report_condition(
            code="P0562",
            description="System Voltage Low",
            severity="HIGH",
            failed=low_volt,
            timestamp_ms=now_ms,
        )

    def get_tx_signals(self) -> Dict[str, float]:
        return {
            "BatteryVoltage": self.signals["BatteryVoltage"],
            "BatteryCurrent": self.signals["BatteryCurrent"],
            "BatterySOC": self.signals["BatterySOC"],
            "BmsAliveCounter": float(self._alive_counter),
            "BmsCRC8": 0.0,
        }

    def _encode_fallback_payload(self) -> bytes:
        # Byte 0-1: BatteryVoltage (uint16 LE, scale 0.01)
        # Byte 2-3: BatteryCurrent (int16 BE, scale 0.1)
        # Byte 4:   BatterySOC (uint8, scale 0.5)
        # Byte 6:   BmsAliveCounter (low nibble)
        volt_raw = max(0, min(65535, int(round(self.signals["BatteryVoltage"] / 0.01))))
        curr_raw = max(-32768, min(32767, int(round(self.signals["BatteryCurrent"] / 0.1))))
        soc_raw = max(0, min(200, int(round(self.signals["BatterySOC"] / 0.5))))
        buf = bytearray(8)
        struct.pack_into("<H", buf, 0, volt_raw)
        struct.pack_into(">h", buf, 2, curr_raw)
        buf[4] = soc_raw
        buf[6] = self._alive_counter & 0x0F
        return bytes(buf)

    def _decode_fallback_payload(self, can_id: int, data: bytes) -> Dict[str, float]:
        if can_id == 0x100 and len(data) == 8:
            rpm_raw, temp_raw, thr_raw = struct.unpack_from("<HBB", data, 0)
            return {
                "EngineRPM": round(rpm_raw * 0.25, 2),
                "EngineCoolantTemp": float(temp_raw - 40),
                "ThrottlePos": round(thr_raw * 0.5, 2),
            }
        return {}
