"""CLI entry point for autonomous MAVSDK square-trajectory flight missions."""

from __future__ import annotations

import argparse
import asyncio
import logging
import signal
from typing import Protocol

from .config import EndAction, MissionConfig, YawMode
from .mavsdk_adapter import MavsdkDroneAdapter
from .mock_drone import MockDroneAdapter
from .telemetry import TelemetryRecorder, TrajectoryMetrics
from .trajectory import MissionPhase, NedState, SquareTrajectoryPlanner, VelocitySetpoint

logger = logging.getLogger("navigation.square_mission")


class DroneAdapter(Protocol):
    async def connect(self, system_address: str, timeout_s: float) -> None: ...
    async def wait_until_ready(self, timeout_s: float) -> None: ...
    async def arm(self) -> None: ...
    async def takeoff(self, altitude_m: float) -> None: ...
    async def start_offboard(self) -> None: ...
    async def stop_offboard(self) -> None: ...
    async def set_velocity_ned(self, setpoint: VelocitySetpoint, dt_s: float = 0.1) -> None: ...
    async def get_ned_state(self) -> NedState: ...
    async def get_battery_percent(self) -> float: ...
    async def land(self) -> None: ...
    async def return_to_launch(self) -> None: ...
    async def close(self) -> None: ...


async def run_square_mission(
    config: MissionConfig,
    adapter: DroneAdapter | None = None,
    stop_event: asyncio.Event | None = None,
) -> TrajectoryMetrics:
    """Execute a complete autonomous square mission with safe offboard teardown."""
    config.validate()
    drone: DroneAdapter = adapter if adapter is not None else (
        MockDroneAdapter() if config.dry_run else MavsdkDroneAdapter()
    )
    dt_s = 1.0 / config.control_rate_hz
    offboard_active = False

    try:
        await drone.connect(config.system_address, config.health_timeout_s)
        await drone.wait_until_ready(config.health_timeout_s)

        battery_pct = await drone.get_battery_percent()
        if battery_pct < config.min_battery_percent:
            raise RuntimeError(
                f"Battery too low for mission: {battery_pct:.1f}% < {config.min_battery_percent:.1f}%"
            )

        await drone.arm()
        await drone.takeoff(config.altitude_m)

        origin = await drone.get_ned_state()
        planner = SquareTrajectoryPlanner(config)
        planner.start(origin)
        recorder = TelemetryRecorder(planner.corners, config.altitude_m)

        # PX4 requires an active stream of setpoints prior to entering OFFBOARD mode.
        prime_steps = max(1, int(round(config.offboard_prime_s / dt_s)))
        zero_sp = VelocitySetpoint(0.0, 0.0, 0.0, 0.0, MissionPhase.START_HOLD, 0, 0)
        for _ in range(prime_steps):
            await drone.set_velocity_ned(zero_sp, dt_s)
            if not isinstance(drone, MockDroneAdapter):
                await asyncio.sleep(dt_s)

        await drone.start_offboard()
        offboard_active = True
        logger.info(
            "Offboard started: side=%.1f m, speed=%.1f m/s, alt=%.1f m, laps=%d",
            config.side_length_m,
            config.cruise_speed_m_s,
            config.altitude_m,
            config.laps,
        )

        sim_time_s = 0.0
        aborted = False
        while not planner.is_complete and sim_time_s < config.max_mission_duration_s:
            if stop_event is not None and stop_event.is_set():
                logger.warning("Abort signal received — stopping square mission safely")
                aborted = True
                break

            battery_pct = await drone.get_battery_percent()
            if battery_pct < config.min_battery_percent:
                logger.warning("Low battery failsafe (%.1f%%) — aborting mission", battery_pct)
                aborted = True
                break

            state = await drone.get_ned_state()
            setpoint = planner.step(state, dt_s)
            recorder.record(sim_time_s, state, setpoint)
            await drone.set_velocity_ned(setpoint, dt_s)
            sim_time_s += dt_s

            if not isinstance(drone, MockDroneAdapter):
                await asyncio.sleep(dt_s)

        # Zero velocity pulse before exiting offboard.
        await drone.set_velocity_ned(
            VelocitySetpoint(0.0, 0.0, 0.0, 0.0, MissionPhase.COMPLETE, config.laps, 0),
            dt_s,
        )
        await drone.stop_offboard()
        offboard_active = False

        if aborted or config.end_action == EndAction.RTL:
            await drone.return_to_launch()
        elif config.end_action == EndAction.LAND:
            await drone.land()

        if config.log_csv_path:
            recorder.write_csv(config.log_csv_path)
            logger.info("Telemetry CSV written to %s", config.log_csv_path)

        return recorder.compute_metrics()

    except BaseException:
        if offboard_active:
            try:
                await drone.set_velocity_ned(
                    VelocitySetpoint(0.0, 0.0, 0.0, 0.0, MissionPhase.COMPLETE, 0, 0),
                    dt_s,
                )
                await drone.stop_offboard()
            except Exception:
                logger.exception("Failed stopping offboard cleanly during abort")
            try:
                await drone.land()
            except Exception:
                logger.exception("Emergency land command failed during abort")
        raise
    finally:
        await drone.close()


def _parse_args(argv: list[str] | None = None) -> MissionConfig:
    parser = argparse.ArgumentParser(
        description="Autonomous PX4 square-trajectory navigation via MAVSDK offboard velocity control."
    )
    parser.add_argument("--config", type=str, help="Optional JSON mission config file")
    parser.add_argument("--system", type=str, default="udp://:14540", help="MAVSDK connection URL")
    parser.add_argument("--side", type=float, default=10.0, help="Square side length in meters")
    parser.add_argument("--speed", type=float, default=2.5, help="Cruise speed in m/s")
    parser.add_argument("--altitude", type=float, default=5.0, help="Flight altitude AGL in meters")
    parser.add_argument("--laps", type=int, default=1, help="Number of square laps")
    parser.add_argument("--rate", type=float, default=10.0, help="Control loop rate in Hz (>= 4)")
    parser.add_argument(
        "--yaw-mode",
        choices=[m.value for m in YawMode],
        default=YawMode.FOLLOW_PATH.value,
        help="Heading alignment strategy",
    )
    parser.add_argument(
        "--end-action",
        choices=[a.value for a in EndAction],
        default=EndAction.LAND.value,
        help="Action after completing final lap",
    )
    parser.add_argument("--log-csv", type=str, default=None, help="Output CSV path for telemetry")
    parser.add_argument("--dry-run", action="store_true", help="Run against offline kinematic mock drone")
    parser.add_argument("-v", "--verbose", action="store_true", help="Enable debug logging")
    args = parser.parse_args(argv)

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )

    if args.config:
        return MissionConfig.from_json(args.config)

    cfg = MissionConfig(
        system_address=args.system,
        side_length_m=args.side,
        cruise_speed_m_s=args.speed,
        altitude_m=args.altitude,
        laps=args.laps,
        control_rate_hz=args.rate,
        yaw_mode=YawMode(args.yaw_mode),
        end_action=EndAction(args.end_action),
        log_csv_path=args.log_csv,
        dry_run=args.dry_run,
    )
    cfg.validate()
    return cfg


def main(argv: list[str] | None = None) -> int:
    cfg = _parse_args(argv)
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    stop_event = asyncio.Event()

    def _handle_sig(_signum: int, _frame: object) -> None:
        loop.call_soon_threadsafe(stop_event.set)

    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            signal.signal(sig, _handle_sig)
        except (ValueError, OSError):
            pass

    try:
        metrics = loop.run_until_complete(run_square_mission(cfg, stop_event=stop_event))
    finally:
        loop.close()

    print(
        "Square mission summary: "
        f"samples={metrics.samples}, duration={metrics.duration_s:.1f}s, "
        f"rms_xte={metrics.rms_cross_track_m:.3f}m, max_xte={metrics.max_cross_track_m:.3f}m, "
        f"rms_alt={metrics.rms_altitude_err_m:.3f}m, return_err={metrics.final_return_err_m:.3f}m, "
        f"bounds_N=[{metrics.min_north_m:.2f}, {metrics.max_north_m:.2f}]m, "
        f"bounds_E=[{metrics.min_east_m:.2f}, {metrics.max_east_m:.2f}]m"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
