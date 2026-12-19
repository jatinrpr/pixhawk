"""Pure NED offboard velocity trajectory generator for autonomous square flights."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum

from .config import MissionConfig, YawMode


class MissionPhase(str, Enum):
    START_HOLD = "START_HOLD"
    EDGE = "EDGE"
    CORNER_HOLD = "CORNER_HOLD"
    COMPLETE = "COMPLETE"


@dataclass(frozen=True)
class NedState:
    """Vehicle position and velocity in local North-East-Down (NED) coordinates."""

    north_m: float
    east_m: float
    down_m: float
    vn_m_s: float = 0.0
    ve_m_s: float = 0.0
    vd_m_s: float = 0.0


@dataclass(frozen=True)
class VelocitySetpoint:
    """Command passed to MAVSDK `offboard.set_velocity_ned(VelocityNedYaw(...))`."""

    north_m_s: float
    east_m_s: float
    down_m_s: float
    yaw_deg: float
    phase: MissionPhase
    lap: int
    edge_index: int  # 0=North, 1=East, 2=South, 3=West


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


class SquareTrajectoryPlanner:
    """Generates closed-loop NED velocity commands tracking a square flight path.

    The square starts at the origin recorded when `start()` is called (typically
    hover position after takeoff) and traverses:
      Edge 0: +North (yaw 0 deg)
      Edge 1: +East  (yaw 90 deg)
      Edge 2: -North (yaw 180 deg)
      Edge 3: -East  (yaw 270 deg)
    """

    def __init__(self, config: MissionConfig) -> None:
        config.validate()
        self.config = config
        self._origin: tuple[float, float, float] = (0.0, 0.0, -config.altitude_m)
        self._corners: list[tuple[float, float]] = []
        self._phase: MissionPhase = MissionPhase.START_HOLD
        self._phase_elapsed_s: float = 0.0
        self._lap: int = 0
        self._edge_index: int = 0
        self._started: bool = False

    def start(self, origin: NedState) -> None:
        """Anchor the square corners to the takeoff hover origin."""
        target_down = -self.config.altitude_m
        self._origin = (origin.north_m, origin.east_m, target_down)
        n0, e0, _ = self._origin
        s = self.config.side_length_m
        self._corners = [
            (n0, e0),
            (n0 + s, e0),
            (n0 + s, e0 + s),
            (n0, e0 + s),
        ]
        self._phase = MissionPhase.EDGE if self.config.start_hold_s <= 0.0 else MissionPhase.START_HOLD
        self._phase_elapsed_s = 0.0
        self._lap = 0
        self._edge_index = 0
        self._started = True

    @property
    def corners(self) -> list[tuple[float, float]]:
        return list(self._corners)

    @property
    def is_complete(self) -> bool:
        return self._phase == MissionPhase.COMPLETE

    def active_segment(self) -> tuple[tuple[float, float], tuple[float, float]]:
        start_pt = self._corners[self._edge_index]
        end_pt = self._corners[(self._edge_index + 1) % 4]
        return start_pt, end_pt

    def _compute_yaw_deg(self, edge_index: int) -> float:
        if self.config.yaw_mode == YawMode.FIXED_NORTH:
            return 0.0
        if self.config.yaw_mode == YawMode.FIXED_CUSTOM:
            return self.config.fixed_yaw_deg % 360.0
        return float((edge_index * 90) % 360)

    def _altitude_velocity(self, state: NedState) -> float:
        target_down = self._origin[2]
        vz = self.config.k_altitude * (target_down - state.down_m)
        return _clamp(vz, -self.config.max_vertical_speed_m_s, self.config.max_vertical_speed_m_s)

    def step(self, state: NedState, dt_s: float) -> VelocitySetpoint:
        if not self._started:
            self.start(state)

        safe_dt = max(0.0, dt_s)
        self._phase_elapsed_s += safe_dt
        vz = self._altitude_velocity(state)

        if self._phase == MissionPhase.COMPLETE:
            return VelocitySetpoint(0.0, 0.0, vz, self._compute_yaw_deg(0), MissionPhase.COMPLETE, self._lap, 0)

        if self._phase == MissionPhase.START_HOLD:
            if self._phase_elapsed_s >= self.config.start_hold_s:
                self._phase = MissionPhase.EDGE
                self._phase_elapsed_s = 0.0
            return VelocitySetpoint(0.0, 0.0, vz, self._compute_yaw_deg(0), MissionPhase.START_HOLD, self._lap, 0)

        if self._phase == MissionPhase.CORNER_HOLD:
            hold_yaw = self._compute_yaw_deg(self._edge_index)
            if self._phase_elapsed_s >= self.config.corner_hold_s:
                self._phase = MissionPhase.EDGE
                self._phase_elapsed_s = 0.0
            return VelocitySetpoint(
                0.0, 0.0, vz, hold_yaw, MissionPhase.CORNER_HOLD, self._lap, self._edge_index
            )

        # EDGE tracking with smooth corner deceleration and proportional cross-track correction.
        (sn, se), (en, ee) = self.active_segment()
        seg_n = en - sn
        seg_e = ee - se
        seg_len = math.hypot(seg_n, seg_e)
        ux = seg_n / seg_len
        uy = seg_e / seg_len

        # Unit normal pointing right of travel direction.
        nx = uy
        ny = -ux

        rel_n = state.north_m - sn
        rel_e = state.east_m - se
        along = rel_n * ux + rel_e * uy
        cross_track = rel_n * nx + rel_e * ny
        remaining = seg_len - along
        dist_to_corner = math.hypot(en - state.north_m, ee - state.east_m)

        if remaining <= self.config.corner_tolerance_m or dist_to_corner <= self.config.corner_tolerance_m:
            self._advance_edge()
            phase = self._phase
            yaw = self._compute_yaw_deg(self._edge_index)
            return VelocitySetpoint(0.0, 0.0, vz, yaw, phase, self._lap, self._edge_index)

        speed = self.config.cruise_speed_m_s
        if self.config.decel_distance_m > 0.0 and remaining < self.config.decel_distance_m:
            ratio = _clamp(remaining / self.config.decel_distance_m, 0.0, 1.0)
            speed = self.config.min_approach_speed_m_s + ratio * (
                self.config.cruise_speed_m_s - self.config.min_approach_speed_m_s
            )

        corr = -self.config.k_cross_track * cross_track
        vn = speed * ux + corr * nx
        ve = speed * uy + corr * ny

        horiz_speed = math.hypot(vn, ve)
        if horiz_speed > self.config.max_speed_m_s:
            scale = self.config.max_speed_m_s / horiz_speed
            vn *= scale
            ve *= scale

        return VelocitySetpoint(
            vn,
            ve,
            vz,
            self._compute_yaw_deg(self._edge_index),
            MissionPhase.EDGE,
            self._lap,
            self._edge_index,
        )

    def _advance_edge(self) -> None:
        self._edge_index += 1
        self._phase_elapsed_s = 0.0
        if self._edge_index >= 4:
            self._edge_index = 0
            self._lap += 1
            if self._lap >= self.config.laps:
                self._phase = MissionPhase.COMPLETE
                return
        self._phase = MissionPhase.CORNER_HOLD if self.config.corner_hold_s > 0.0 else MissionPhase.EDGE
