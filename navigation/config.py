"""Mission configuration and validation for autonomous square trajectories."""

from __future__ import annotations

import json
from dataclasses import dataclass
from enum import Enum
from pathlib import Path


class YawMode(str, Enum):
    FOLLOW_PATH = "follow_path"
    FIXED_NORTH = "fixed_north"
    FIXED_CUSTOM = "fixed_custom"


class EndAction(str, Enum):
    LAND = "land"
    RTL = "rtl"
    HOLD = "hold"


@dataclass(frozen=True)
class MissionConfig:
    """Parameters governing offboard square-trajectory execution in NED frame."""

    system_address: str = "udp://:14540"
    side_length_m: float = 10.0
    cruise_speed_m_s: float = 2.5
    altitude_m: float = 5.0
    laps: int = 1
    control_rate_hz: float = 10.0
    start_hold_s: float = 1.5
    corner_hold_s: float = 1.0
    decel_distance_m: float = 2.0
    min_approach_speed_m_s: float = 0.6
    corner_tolerance_m: float = 0.35
    k_cross_track: float = 0.8
    k_altitude: float = 1.0
    max_speed_m_s: float = 5.0
    max_vertical_speed_m_s: float = 1.5
    yaw_mode: YawMode = YawMode.FOLLOW_PATH
    fixed_yaw_deg: float = 0.0
    end_action: EndAction = EndAction.LAND
    min_battery_percent: float = 20.0
    health_timeout_s: float = 30.0
    offboard_prime_s: float = 0.8
    max_mission_duration_s: float = 300.0
    log_csv_path: str | None = None
    dry_run: bool = False

    def validate(self) -> None:
        if self.side_length_m <= 0.0:
            raise ValueError("side_length_m must be positive")
        if self.cruise_speed_m_s <= 0.0:
            raise ValueError("cruise_speed_m_s must be positive")
        if self.altitude_m <= 0.0:
            raise ValueError("altitude_m must be positive")
        if self.laps < 1:
            raise ValueError("laps must be >= 1")
        if self.control_rate_hz < 4.0:
            # PX4 requires offboard setpoints faster than 2 Hz; enforce >= 4 Hz margin.
            raise ValueError("control_rate_hz must be >= 4.0 Hz for safe PX4 offboard control")
        if self.cruise_speed_m_s > self.max_speed_m_s:
            raise ValueError("cruise_speed_m_s cannot exceed max_speed_m_s")
        if self.corner_tolerance_m <= 0.0 or self.corner_tolerance_m >= self.side_length_m:
            raise ValueError("corner_tolerance_m must be in (0, side_length_m)")
        if self.decel_distance_m < 0.0:
            raise ValueError("decel_distance_m cannot be negative")
        if self.min_approach_speed_m_s <= 0.0:
            raise ValueError("min_approach_speed_m_s must be positive")
        if self.start_hold_s < 0.0 or self.corner_hold_s < 0.0:
            raise ValueError("hold durations cannot be negative")
        if not (0.0 <= self.min_battery_percent <= 100.0):
            raise ValueError("min_battery_percent must be in [0, 100]")

    @classmethod
    def from_json(cls, path: str | Path) -> "MissionConfig":
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        if "yaw_mode" in raw:
            raw["yaw_mode"] = YawMode(raw["yaw_mode"])
        if "end_action" in raw:
            raw["end_action"] = EndAction(raw["end_action"])
        cfg = cls(**raw)
        cfg.validate()
        return cfg
