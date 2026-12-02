"""Engine Control Unit (EngineECU) virtual implementation."""

from __future__ import annotations

import struct
from typing import Dict, Optional

from can_network import CANEndpoint
from config.settings import ECUConfig
from ecu.base_ecu import BaseECU, CANPayloadCodec


class EngineECU(BaseECU):
    """Simulates powertrain Engine RPM, Coolant Temp, and Throttle Position (CAN ID 0x100)."""

    COOLANT_OVERHEAT_THRESHOLD_C = 110.0

    def __init__(
        self,
        config: ECUConfig,
        endpoint: CANEndpoint,
        codec: Optional[CANPayloadCodec] = None,
    ) -> None:
        self.target_throttle_pct: float = 20.0
        self.ambient_coolant_target_c: float = 88.0
        super().__init__(config=config, endpoint=endpoint, codec=codec)
        self.dtc_store.register_monitor("P0217", threshold_fail=3, threshold_pass=-3)

    def _init_signals(self) -> None:
        self.signals = {
            "EngineRPM": 850.0,
            "EngineCoolantTemp": 82.0,
            "ThrottlePos": 15.0,
        }

    def _init_peer_monitors(self) -> None:
        # Monitor TCU (0x200) and BMS (0x300)
        self.register_peer_monitor(
            can_id=0x200, peer_name="TCU", timeout_ms=200, dtc_code="U0101"
        )
        self.register_peer_monitor(
            can_id=0x300, peer_name="BMS", timeout_ms=350, dtc_code="U0111"
        )

    def _update_internal_model(self, dt_ms: float, now_ms: float) -> None:
        dt_s = dt_ms / 1000.0
        # Smooth throttle tracking
        throttle = self.signals["ThrottlePos"]
        throttle += (self.target_throttle_pct - throttle) * min(1.0, dt_s * 4.0)
        self.signals["ThrottlePos"] = round(max(0.0, min(100.0, throttle)), 2)

        # RPM responds to throttle & battery voltage availability
        voltage = self.peer_signals.get("BatteryVoltage", 12.6)
        voltage_factor = 1.0 if voltage >= 10.5 else 0.75
        target_rpm = (750.0 + self.signals["ThrottlePos"] * 52.0) * voltage_factor
        rpm = self.signals["EngineRPM"]
        rpm += (target_rpm - rpm) * min(1.0, dt_s * 3.0)
        self.signals["EngineRPM"] = round(max(0.0, min(8000.0, rpm)), 2)

        # Coolant temperature approaches target smoothly
        coolant = self.signals["EngineCoolantTemp"]
        coolant += (self.ambient_coolant_target_c - coolant) * min(1.0, dt_s * 2.0)
        self.signals["EngineCoolantTemp"] = round(max(-40.0, min(150.0, coolant)), 2)

    def _evaluate_internal_faults(self, now_ms: float) -> None:
        overheat = self.signals["EngineCoolantTemp"] >= self.COOLANT_OVERHEAT_THRESHOLD_C
        self.dtc_store.report_condition(
            code="P0217",
            description="Engine Coolant Overtemperature Condition",
            severity="CRITICAL",
            failed=overheat,
            timestamp_ms=now_ms,
        )

    def get_tx_signals(self) -> Dict[str, float]:
        return {
            "EngineRPM": self.signals["EngineRPM"],
            "EngineCoolantTemp": self.signals["EngineCoolantTemp"],
            "ThrottlePos": self.signals["ThrottlePos"],
            "EngAliveCounter": float(self._alive_counter),
            "EngCRC8": 0.0,
        }

    def _encode_fallback_payload(self) -> bytes:
        # Matches DBC layout:
        # Byte 0-1: EngineRPM (uint16 LE, scale 0.25)
        # Byte 2:   EngineCoolantTemp (uint8, scale 1, offset -40)
        # Byte 3:   ThrottlePos (uint8, scale 0.5)
        # Byte 6:   EngAliveCounter (low nibble)
        rpm_raw = max(0, min(65535, int(round(self.signals["EngineRPM"] / 0.25))))
        temp_raw = max(0, min(255, int(round(self.signals["EngineCoolantTemp"] + 40.0))))
        thr_raw = max(0, min(200, int(round(self.signals["ThrottlePos"] / 0.5))))
        buf = bytearray(8)
        struct.pack_into("<HBB", buf, 0, rpm_raw, temp_raw, thr_raw)
        buf[6] = self._alive_counter & 0x0F
        return bytes(buf)

    def _decode_fallback_payload(self, can_id: int, data: bytes) -> Dict[str, float]:
        if can_id == 0x200 and len(data) == 8:
            spd_raw, temp_raw = struct.unpack_from(">Hb", data, 0)
            nibble = data[3] & 0x0F
            gear_raw = nibble - 16 if (nibble & 0x08) else nibble
            return {
                "VehicleSpeed": round(spd_raw * 0.01, 2),
                "TransOilTemp": float(temp_raw),
                "CurrentGear": float(gear_raw),
            }
        if can_id == 0x300 and len(data) == 8:
            volt_raw = struct.unpack_from("<H", data, 0)[0]
            curr_raw = struct.unpack_from(">h", data, 2)[0]
            soc_raw = data[4]
            return {
                "BatteryVoltage": round(volt_raw * 0.01, 2),
                "BatteryCurrent": round(curr_raw * 0.1, 2),
                "BatterySOC": round(soc_raw * 0.5, 2),
            }
        return {}
