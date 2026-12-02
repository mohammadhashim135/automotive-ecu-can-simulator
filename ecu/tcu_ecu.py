"""Transmission Control Unit (TCU) virtual implementation."""

from __future__ import annotations

import struct
from typing import Dict, Optional

from can_network import CANEndpoint
from config.settings import ECUConfig
from ecu.base_ecu import BaseECU, CANPayloadCodec


class TransmissionECU(BaseECU):
    """Simulates Vehicle Speed, Transmission Oil Temp, and Gear State (CAN ID 0x200)."""

    TRANS_OVERHEAT_THRESHOLD_C = 120.0

    def __init__(
        self,
        config: ECUConfig,
        endpoint: CANEndpoint,
        codec: Optional[CANPayloadCodec] = None,
    ) -> None:
        self.ambient_trans_temp_c: float = 78.0
        super().__init__(config=config, endpoint=endpoint, codec=codec)
        self.dtc_store.register_monitor("P0218", threshold_fail=3, threshold_pass=-3)

    def _init_signals(self) -> None:
        self.signals = {
            "VehicleSpeed": 0.0,
            "TransOilTemp": 75.0,
            "CurrentGear": 1.0,
        }

    def _init_peer_monitors(self) -> None:
        self.register_peer_monitor(
            can_id=0x100, peer_name="EngineECU", timeout_ms=150, dtc_code="U0100"
        )

    def _update_internal_model(self, dt_ms: float, now_ms: float) -> None:
        dt_s = dt_ms / 1000.0
        rpm = self.peer_signals.get("EngineRPM", 850.0)
        throttle = self.peer_signals.get("ThrottlePos", 15.0)

        # Compute gear from Engine RPM & throttle
        if throttle < 3.0 and rpm < 900.0:
            gear = 0  # Neutral/Idle coast
        elif rpm < 1500.0:
            gear = 1
        elif rpm < 2300.0:
            gear = 2
        elif rpm < 3200.0:
            gear = 3
        elif rpm < 4200.0:
            gear = 4
        elif rpm < 5200.0:
            gear = 5
        else:
            gear = 6

        self.signals["CurrentGear"] = float(gear)

        target_speed = 0.0 if gear == 0 else max(0.0, (rpm - 650.0) * 0.025 * (0.6 + 0.12 * gear))
        speed = self.signals["VehicleSpeed"]
        speed += (target_speed - speed) * min(1.0, dt_s * 2.5)
        self.signals["VehicleSpeed"] = round(max(0.0, min(300.0, speed)), 2)

        temp = self.signals["TransOilTemp"]
        temp += (self.ambient_trans_temp_c - temp) * min(1.0, dt_s * 2.0)
        self.signals["TransOilTemp"] = round(max(-40.0, min(180.0, temp)), 2)

    def _evaluate_internal_faults(self, now_ms: float) -> None:
        overheat = self.signals["TransOilTemp"] >= self.TRANS_OVERHEAT_THRESHOLD_C
        self.dtc_store.report_condition(
            code="P0218",
            description="Transmission Fluid Over Temperature Condition",
            severity="HIGH",
            failed=overheat,
            timestamp_ms=now_ms,
        )

    def get_tx_signals(self) -> Dict[str, float]:
        return {
            "VehicleSpeed": self.signals["VehicleSpeed"],
            "TransOilTemp": self.signals["TransOilTemp"],
            "CurrentGear": self.signals["CurrentGear"],
            "TcuAliveCounter": float(self._alive_counter),
            "TcuCRC8": 0.0,
        }

    def _encode_fallback_payload(self) -> bytes:
        # Byte 0-1: VehicleSpeed (uint16 BE, scale 0.01)
        # Byte 2:   TransOilTemp (int8 BE, scale 1)
        # Byte 3:   CurrentGear (int4 signed in low nibble, -1..6)
        # Byte 6:   TcuAliveCounter (low nibble)
        spd_raw = max(0, min(65535, int(round(self.signals["VehicleSpeed"] / 0.01))))
        temp_raw = max(-40, min(127, int(round(self.signals["TransOilTemp"]))))
        gear_raw = max(-1, min(6, int(round(self.signals["CurrentGear"])))) & 0x0F
        buf = bytearray(8)
        struct.pack_into(">HbB", buf, 0, spd_raw, temp_raw, gear_raw)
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
