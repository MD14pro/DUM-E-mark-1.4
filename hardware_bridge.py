"""
hardware_bridge.py
==================
Real-hardware bridge for Arduino UNO Q 2GB (Qualcomm QRB2210 Linux MPU -> STM32U585 MCU)
using official `arduino.app_utils.Bridge` over `/var/run/arduino-router.sock`.

Safe no-op when running on a PC/laptop in CoppeliaSim-only mode.
"""
from __future__ import annotations

import os
import config as C

try:
    from arduino.app_utils import Bridge as _UnoQBridge
except Exception:
    _UnoQBridge = None


class ArduinoUnoQBridge:
    def __init__(self, sock_path: str = C.ROUTER_SOCK_PATH):
        self.sock_path = sock_path
        self.connected = (_UnoQBridge is not None) and os.path.exists(sock_path)

    def _call(self, method: str, *args) -> bool:
        if not self.connected:
            return False
        try:
            _UnoQBridge.call(method, *args)
            return True
        except Exception:
            return False

    def set_mecanum_vel(self, vx: float, vy: float, wz: float) -> bool:
        return self._call(
            "set_mecanum_vel",
            round(float(vx), 3),
            round(float(vy), 3),
            round(float(wz), 3),
        )

    def set_zlift_mm(self, z_mm: float) -> bool:
        z_clamped = max(C.Z_LIFT_MIN * 1000.0, min(C.Z_LIFT_MAX * 1000.0, float(z_mm)))
        return self._call("set_zlift_mm", round(z_clamped, 1))

    def set_puller_deg(self, slide_deg: int, grip_deg: int) -> bool:
        return self._call(
            "set_puller_deg",
            max(0, min(180, int(slide_deg))),
            max(0, min(180, int(grip_deg))),
        )

    def emergency_stop(self) -> bool:
        return self._call("emergency_stop")
