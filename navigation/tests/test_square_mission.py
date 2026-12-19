"""Unit and simulation tests for MAVSDK offboard square trajectory navigation."""

from __future__ import annotations

import asyncio
import csv
import tempfile
import unittest
from pathlib import Path

from navigation.config import EndAction, MissionConfig, YawMode
from navigation.mock_drone import MockDroneAdapter
from navigation.square_mission import run_square_mission
from navigation.trajectory import MissionPhase, NedState, SquareTrajectoryPlanner


class TestMissionConfig(unittest.TestCase):
    def test_rejects_unsafe_control_rate(self) -> None:
        cfg = MissionConfig(control_rate_hz=2.0)
        with self.assertRaises(ValueError):
            cfg.validate()

    def test_rejects_speed_above_max(self) -> None:
        cfg = MissionConfig(cruise_speed_m_s=6.0, max_speed_m_s=5.0)
        with self.assertRaises(ValueError):
            cfg.validate()


class TestSquareTrajectoryPlanner(unittest.TestCase):
    def test_corners_anchored_to_origin(self) -> None:
        cfg = MissionConfig(side_length_m=8.0, altitude_m=4.0)
        planner = SquareTrajectoryPlanner(cfg)
        planner.start(NedState(north_m=2.0, east_m=-1.0, down_m=-4.0))
        self.assertEqual(
            planner.corners,
            [(2.0, -1.0), (10.0, -1.0), (10.0, 7.0), (2.0, 7.0)],
        )

    def test_cross_track_correction_pulls_back_to_edge(self) -> None:
        cfg = MissionConfig(side_length_m=10.0, start_hold_s=0.0, k_cross_track=1.0)
        planner = SquareTrajectoryPlanner(cfg)
        planner.start(NedState(0.0, 0.0, -5.0))
        # Drifted 1.5 m East of the Northbound edge (edge 0).
        sp = planner.step(NedState(north_m=3.0, east_m=1.5, down_m=-5.0), 0.1)
        self.assertEqual(sp.phase, MissionPhase.EDGE)
        self.assertGreater(sp.north_m_s, 0.0)
        self.assertLess(sp.east_m_s, 0.0)  # Must steer West back toward line
        self.assertAlmostEqual(sp.yaw_deg, 0.0, places=3)

    def test_fixed_north_yaw_mode(self) -> None:
        cfg = MissionConfig(side_length_m=10.0, start_hold_s=0.0, corner_hold_s=0.0, yaw_mode=YawMode.FIXED_NORTH)
        planner = SquareTrajectoryPlanner(cfg)
        planner.start(NedState(0.0, 0.0, -5.0))
        # Advance past first corner to Eastbound edge.
        planner.step(NedState(north_m=10.0, east_m=0.0, down_m=-5.0), 0.1)
        sp = planner.step(NedState(north_m=10.0, east_m=2.0, down_m=-5.0), 0.1)
        self.assertEqual(sp.edge_index, 1)
        self.assertAlmostEqual(sp.yaw_deg, 0.0, places=3)


class TestSquareMissionSimulation(unittest.TestCase):
    def test_full_square_flight_accuracy_and_csv_export(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            csv_path = Path(tmpdir) / "square_log.csv"
            cfg = MissionConfig(
                side_length_m=10.0,
                cruise_speed_m_s=2.5,
                altitude_m=5.0,
                laps=1,
                control_rate_hz=10.0,
                log_csv_path=str(csv_path),
                dry_run=True,
                end_action=EndAction.LAND,
            )
            mock = MockDroneAdapter(tau_s=0.2, wind_n_m_s=0.15, wind_e_m_s=-0.2)
            metrics = asyncio.run(run_square_mission(cfg, adapter=mock))

            self.assertTrue(mock.landed)
            self.assertGreater(metrics.samples, 50)
            self.assertLess(metrics.rms_cross_track_m, 0.35)
            self.assertLess(metrics.final_return_err_m, 0.5)
            self.assertGreater(metrics.max_north_m, 9.5)
            self.assertGreater(metrics.max_east_m, 9.5)

            self.assertTrue(csv_path.exists())
            with csv_path.open("r", encoding="utf-8") as fh:
                rows = list(csv.DictReader(fh))
            self.assertEqual(len(rows), metrics.samples)

    def test_low_battery_preflight_blocks_arming(self) -> None:
        cfg = MissionConfig(min_battery_percent=30.0, dry_run=True)
        mock = MockDroneAdapter(battery_percent=25.0)
        with self.assertRaises(RuntimeError):
            asyncio.run(run_square_mission(cfg, adapter=mock))

    def test_low_battery_inflight_triggers_rtl(self) -> None:
        cfg = MissionConfig(side_length_m=20.0, min_battery_percent=94.9, dry_run=True, end_action=EndAction.LAND)
        mock = MockDroneAdapter(battery_percent=95.0)
        asyncio.run(run_square_mission(cfg, adapter=mock))
        self.assertTrue(mock.rtl_triggered)

    def test_abort_signal_triggers_rtl_cleanly(self) -> None:
        cfg = MissionConfig(side_length_m=20.0, dry_run=True, end_action=EndAction.LAND)
        stop = asyncio.Event()
        stop.set()
        mock = MockDroneAdapter()
        asyncio.run(run_square_mission(cfg, adapter=mock, stop_event=stop))
        self.assertTrue(mock.rtl_triggered)


if __name__ == "__main__":
    unittest.main()
