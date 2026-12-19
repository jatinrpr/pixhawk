# Autonomous Square Trajectory Navigation (MAVSDK)

This document describes the Python offboard velocity controller implemented under `navigation/`.

## 1. Coordinate Frame (NED)

PX4 offboard velocity setpoints via MAVSDK (`VelocityNedYaw`) operate in the **local North–East–Down (NED)** frame:

- `+North` (`vx > 0`): toward local North
- `+East` (`vy > 0`): toward local East
- `+Down` (`vz > 0`): downward (so negative `vz` climbs, positive `vz` descends)
- `yaw_deg`: heading angle clockwise from North (`0°` = North, `90°` = East, `180°` = South, `270°` = West)

## 2. Square Trajectory State Machine

The planner (`navigation/trajectory.py`) generates velocity commands at a fixed control rate (default `10 Hz` — well above PX4's `2 Hz` offboard heartbeat requirement):

```mermaid
stateDiagram-v2
    [*] --> Takeoff
    Takeoff --> HoldStart: Altitude reached
    HoldStart --> EdgeNorth: Dwell complete
    EdgeNorth --> CornerHold0: Distance >= side_m
    CornerHold0 --> EdgeEast: Corner settle
    EdgeEast --> CornerHold1: Distance >= side_m
    CornerHold1 --> EdgeSouth: Corner settle
    EdgeSouth --> CornerHold2: Distance >= side_m
    CornerHold2 --> EdgeWest: Corner settle
    EdgeWest --> CornerHold3: Distance >= side_m
    CornerHold3 --> EdgeNorth: Next lap remaining
    CornerHold3 --> LandOrRTL: All laps complete
    LandOrRTL --> [*]
```

### Velocity Shaping & Drift Correction
Open-loop timed edges accumulate wind and tracking drift. `SquareTrajectoryPlanner` combines two improvements:
1. **Smooth corner deceleration**: Within the final `decel_distance_m` of each corner, forward speed tapers linearly down to `min_approach_speed_m_s` before entering a short zero-velocity corner settle phase.
2. **Closed-loop cross-track & altitude hold**: Using live `position_velocity_ned` feedback, a proportional correction (`k_cross_track`, `k_alt`) keeps the drone locked to the nominal square edge and target cruise altitude while saturating total speed to `max_speed_m_s`.

### Yaw Modes
- `follow_path`: Aligns nose along the active edge (`0° → 90° → 180° → 270°`).
- `fixed_north`: Locks heading at `0°` (North) for all four edges.
- `fixed_custom`: Holds a user-specified yaw angle.

## 3. Offboard Safety Lifecycle (`square_mission.py`)

1. **Connect & health gate**: Waits for MAVLink heartbeat and checks position/home estimate health before arming (configurable timeout).
2. **Prime offboard stream**: Sends zero-velocity `VelocityNedYaw(0, 0, 0, yaw)` setpoints for `>= 0.5 s` before calling `offboard.start()`, as required by PX4.
3. **Controlled loop at `control_rate_hz`**: Streams velocity setpoints continuously; monitors position telemetry, battery threshold, and `KeyboardInterrupt`/cancellation.
4. **Graceful shutdown**: Always exits offboard mode with a zero-velocity pulse, commands `LAND` or `RETURN_TO_LAUNCH`, and writes CSV telemetry + accuracy metrics (`RMS cross-track error`, `max cross-track error`, `side length error`, `final return error`).

## 4. Offline Dry-Run Mode vs. Live/SITL

Because `mavsdk_adapter.py` and `mock_drone.py` share the same async `DroneAdapter` interface:
- Run `--dry-run` anywhere with standard Python 3 (no PX4, no Gazebo, no MAVSDK install required).
- Run `--system udp://:14540` (after `pip install -r navigation/requirements.txt`) against PX4 SITL or a Pixhawk companion link.
