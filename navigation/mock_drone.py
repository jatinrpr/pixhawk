"""Deterministic offline drone simulator matching the MAVSDK adapter contract."""

from __future__ import annotations

import asyncio

from .trajectory import NedState, VelocitySetpoint


class MockDroneAdapter:
    """First-order velocity-tracking quadcopter mock for dry runs and unit tests."""

    def __init__(
        self,
        tau_s: float = 0.25,
        wind_n_m_s: float = 0.0,
        wind_e_m_s: float = 0.0,
        battery_percent: float = 95.0,
        realtime: bool = False,
    ) -> None:
        self._tau_s = max(0.01, tau_s)
        self._wind_n = wind_n_m_s
        self._wind_e = wind_e_m_s
        self._battery = battery_percent
        self._realtime = realtime
        self._state = NedState(0.0, 0.0, 0.0)
        self._armed = False
        self._offboard = False
        self._yaw_deg = 0.0
        self.landed = False
        self.rtl_triggered = False
        self.commands_sent: list[VelocitySetpoint] = []

    async def connect(self, system_address: str, timeout_s: float) -> None:
        _ = (system_address, timeout_s)

    async def wait_until_ready(self, timeout_s: float) -> None:
        _ = timeout_s

    async def arm(self) -> None:
        self._armed = True
        self.landed = False

    async def takeoff(self, altitude_m: float) -> None:
        if not self._armed:
            raise RuntimeError("Cannot take off before arming")
        self._state = NedState(self._state.north_m, self._state.east_m, -altitude_m)

    async def start_offboard(self) -> None:
        self._offboard = True

    async def stop_offboard(self) -> None:
        self._offboard = False

    async def set_velocity_ned(self, setpoint: VelocitySetpoint, dt_s: float = 0.1) -> None:
        self.commands_sent.append(setpoint)
        self._yaw_deg = setpoint.yaw_deg
        if self._offboard:
            alpha = dt_s / (self._tau_s + dt_s)
            vn = self._state.vn_m_s + alpha * (setpoint.north_m_s + self._wind_n - self._state.vn_m_s)
            ve = self._state.ve_m_s + alpha * (setpoint.east_m_s + self._wind_e - self._state.ve_m_s)
            vd = self._state.vd_m_s + alpha * (setpoint.down_m_s - self._state.vd_m_s)
            self._state = NedState(
                north_m=self._state.north_m + vn * dt_s,
                east_m=self._state.east_m + ve * dt_s,
                down_m=self._state.down_m + vd * dt_s,
                vn_m_s=vn,
                ve_m_s=ve,
                vd_m_s=vd,
            )
            self._battery = max(0.0, self._battery - 0.02 * dt_s)
        if self._realtime:
            await asyncio.sleep(dt_s)

    async def get_ned_state(self) -> NedState:
        return self._state

    async def get_battery_percent(self) -> float:
        return self._battery

    async def land(self) -> None:
        self._offboard = False
        self._state = NedState(self._state.north_m, self._state.east_m, 0.0)
        self._armed = False
        self.landed = True

    async def return_to_launch(self) -> None:
        self._offboard = False
        self._state = NedState(0.0, 0.0, 0.0)
        self._armed = False
        self.rtl_triggered = True

    async def close(self) -> None:
        pass
