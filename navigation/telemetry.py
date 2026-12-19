"""Telemetry CSV logging and geometric trajectory quality evaluation."""

from __future__ import annotations

import csv
import math
from dataclasses import dataclass
from pathlib import Path

from .trajectory import MissionPhase, NedState, VelocitySetpoint


@dataclass(frozen=True)
class TelemetrySample:
    t_s: float
    phase: str
    lap: int
    edge_index: int
    north_m: float
    east_m: float
    down_m: float
    cmd_vn_m_s: float
    cmd_ve_m_s: float
    cmd_vd_m_s: float
    cmd_yaw_deg: float
    cross_track_err_m: float
    alt_err_m: float


@dataclass(frozen=True)
class TrajectoryMetrics:
    samples: int
    duration_s: float
    rms_cross_track_m: float
    max_cross_track_m: float
    rms_altitude_err_m: float
    final_return_err_m: float
    min_north_m: float
    max_north_m: float
    min_east_m: float
    max_east_m: float


def _point_to_segment_distance(
    pn: float, pe: float, an: float, ae: float, bn: float, be: float
) -> float:
    dx = bn - an
    dy = be - ae
    denom = dx * dx + dy * dy
    if denom <= 1e-12:
        return math.hypot(pn - an, pe - ae)
    t = max(0.0, min(1.0, ((pn - an) * dx + (pe - ae) * dy) / denom))
    proj_n = an + t * dx
    proj_e = ae + t * dy
    return math.hypot(pn - proj_n, pe - proj_e)


class TelemetryRecorder:
    """Collects mission samples, evaluates tracking metrics, and optionally exports CSV."""

    def __init__(self, corners: list[tuple[float, float]], target_altitude_m: float) -> None:
        self._corners = corners
        self._target_down_m = -target_altitude_m
        self.samples: list[TelemetrySample] = []

    def record(self, t_s: float, state: NedState, setpoint: VelocitySetpoint) -> None:
        a = self._corners[setpoint.edge_index]
        b = self._corners[(setpoint.edge_index + 1) % 4]
        if setpoint.phase == MissionPhase.EDGE:
            xte = _point_to_segment_distance(state.north_m, state.east_m, a[0], a[1], b[0], b[1])
        else:
            xte = min(math.hypot(state.north_m - c[0], state.east_m - c[1]) for c in self._corners)

        alt_err = state.down_m - self._target_down_m
        self.samples.append(
            TelemetrySample(
                t_s=t_s,
                phase=setpoint.phase.value,
                lap=setpoint.lap,
                edge_index=setpoint.edge_index,
                north_m=state.north_m,
                east_m=state.east_m,
                down_m=state.down_m,
                cmd_vn_m_s=setpoint.north_m_s,
                cmd_ve_m_s=setpoint.east_m_s,
                cmd_vd_m_s=setpoint.down_m_s,
                cmd_yaw_deg=setpoint.yaw_deg,
                cross_track_err_m=xte,
                alt_err_m=alt_err,
            )
        )

    def compute_metrics(self) -> TrajectoryMetrics:
        if not self.samples:
            return TrajectoryMetrics(0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

        edge_samples = [s for s in self.samples if s.phase == MissionPhase.EDGE.value] or self.samples
        rms_xte = math.sqrt(sum(s.cross_track_err_m ** 2 for s in edge_samples) / len(edge_samples))
        max_xte = max(s.cross_track_err_m for s in edge_samples)
        rms_alt = math.sqrt(sum(s.alt_err_m ** 2 for s in self.samples) / len(self.samples))

        origin_n, origin_e = self._corners[0]
        last = self.samples[-1]
        final_err = math.hypot(last.north_m - origin_n, last.east_m - origin_e)

        return TrajectoryMetrics(
            samples=len(self.samples),
            duration_s=last.t_s - self.samples[0].t_s,
            rms_cross_track_m=rms_xte,
            max_cross_track_m=max_xte,
            rms_altitude_err_m=rms_alt,
            final_return_err_m=final_err,
            min_north_m=min(s.north_m for s in self.samples),
            max_north_m=max(s.north_m for s in self.samples),
            min_east_m=min(s.east_m for s in self.samples),
            max_east_m=max(s.east_m for s in self.samples),
        )

    def write_csv(self, path: str | Path) -> None:
        out_path = Path(path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        with out_path.open("w", newline="", encoding="utf-8") as fh:
            writer = csv.writer(fh)
            writer.writerow(
                [
                    "t_s",
                    "phase",
                    "lap",
                    "edge_index",
                    "north_m",
                    "east_m",
                    "down_m",
                    "cmd_vn_m_s",
                    "cmd_ve_m_s",
                    "cmd_vd_m_s",
                    "cmd_yaw_deg",
                    "cross_track_err_m",
                    "alt_err_m",
                ]
            )
            for s in self.samples:
                writer.writerow(
                    [
                        f"{s.t_s:.3f}",
                        s.phase,
                        s.lap,
                        s.edge_index,
                        f"{s.north_m:.4f}",
                        f"{s.east_m:.4f}",
                        f"{s.down_m:.4f}",
                        f"{s.cmd_vn_m_s:.4f}",
                        f"{s.cmd_ve_m_s:.4f}",
                        f"{s.cmd_vd_m_s:.4f}",
                        f"{s.cmd_yaw_deg:.2f}",
                        f"{s.cross_track_err_m:.4f}",
                        f"{s.alt_err_m:.4f}",
                    ]
                )
