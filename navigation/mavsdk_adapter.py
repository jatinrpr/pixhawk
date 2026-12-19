"""Live MAVSDK adapter for PX4 / Pixhawk offboard velocity navigation."""

from __future__ import annotations

import asyncio
import contextlib
import logging
from typing import Any

from .trajectory import NedState, VelocitySetpoint

logger = logging.getLogger(__name__)


class MavsdkDroneAdapter:
    """Thin async wrapper around `mavsdk.System` for PX4 offboard control."""

    def __init__(self) -> None:
        self._drone: Any = None
        self._velocity_ned_yaw_cls: Any = None
        self._offboard_error_cls: Any = None
        self._latest_state = NedState(0.0, 0.0, 0.0)
        self._battery_percent = 100.0
        self._bg_tasks: list[asyncio.Task[None]] = []

    def _import_mavsdk(self) -> Any:
        try:
            from mavsdk import System
            from mavsdk.offboard import OffboardError, VelocityNedYaw
        except ImportError as exc:
            raise RuntimeError(
                "MAVSDK is not installed. Install it with `pip install -r navigation/requirements.txt` "
                "or run with `--dry-run` for offline simulation."
            ) from exc

        self._velocity_ned_yaw_cls = VelocityNedYaw
        self._offboard_error_cls = OffboardError
        return System

    async def connect(self, system_address: str, timeout_s: float) -> None:
        System = self._import_mavsdk()
        self._drone = System()
        logger.info("Connecting to PX4 vehicle at %s", system_address)
        await self._drone.connect(system_address=system_address)

        async def _wait_connected() -> None:
            async for state in self._drone.core.connection_state():
                if state.is_connected:
                    return

        await asyncio.wait_for(_wait_connected(), timeout=timeout_s)
        logger.info("Vehicle connected")

        self._bg_tasks.append(asyncio.create_task(self._stream_position()))
        self._bg_tasks.append(asyncio.create_task(self._stream_battery()))

    async def _stream_position(self) -> None:
        async for pv in self._drone.telemetry.position_velocity_ned():
            pos = pv.position
            vel = pv.velocity
            self._latest_state = NedState(
                north_m=pos.north_m,
                east_m=pos.east_m,
                down_m=pos.down_m,
                vn_m_s=vel.north_m_s,
                ve_m_s=vel.east_m_s,
                vd_m_s=vel.down_m_s,
            )

    async def _stream_battery(self) -> None:
        async for battery in self._drone.telemetry.battery():
            self._battery_percent = battery.remaining_percent * 100.0

    async def wait_until_ready(self, timeout_s: float) -> None:
        logger.info("Waiting for global/home/local position health checks...")

        async def _wait_health() -> None:
            async for health in self._drone.telemetry.health():
                if health.is_global_position_ok and health.is_home_position_ok and health.is_local_position_ok:
                    return

        await asyncio.wait_for(_wait_health(), timeout=timeout_s)
        logger.info("Vehicle health OK")

    async def arm(self) -> None:
        await self._drone.action.arm()

    async def takeoff(self, altitude_m: float) -> None:
        await self._drone.action.set_takeoff_altitude(altitude_m)
        await self._drone.action.takeoff()
        target_down = -altitude_m
        deadline = asyncio.get_running_loop().time() + 30.0
        while asyncio.get_running_loop().time() < deadline:
            if abs(self._latest_state.down_m - target_down) <= 0.4:
                return
            await asyncio.sleep(0.2)
        raise TimeoutError("Takeoff did not reach target altitude in time")

    async def start_offboard(self) -> None:
        try:
            await self._drone.offboard.start()
        except self._offboard_error_cls as exc:
            logger.error("Offboard start failed: %s", exc)
            raise

    async def stop_offboard(self) -> None:
        with contextlib.suppress(self._offboard_error_cls):
            await self._drone.offboard.stop()

    async def set_velocity_ned(self, setpoint: VelocitySetpoint, dt_s: float = 0.1) -> None:
        _ = dt_s
        await self._drone.offboard.set_velocity_ned(
            self._velocity_ned_yaw_cls(
                setpoint.north_m_s,
                setpoint.east_m_s,
                setpoint.down_m_s,
                setpoint.yaw_deg,
            )
        )

    async def get_ned_state(self) -> NedState:
        return self._latest_state

    async def get_battery_percent(self) -> float:
        return self._battery_percent

    async def land(self) -> None:
        await self._drone.action.land()

    async def return_to_launch(self) -> None:
        await self._drone.action.return_to_launch()

    async def close(self) -> None:
        for task in self._bg_tasks:
            task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await task
        self._bg_tasks.clear()
