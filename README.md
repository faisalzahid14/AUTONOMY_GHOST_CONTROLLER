# Official run

- **Package:** `faisal_ghost_stage3` (version 8.1.0)
- **Entry point (no arguments):**

  ```bash
  ros2 run faisal_ghost_stage3 controller
  ```

- **Time to start moving:** the first drive command is published on the first 20 ms control tick after `/scan` and `/ego_racecar/odom` arrive. Node start-up, including the controller gain tables, takes about 1–2 s.
- **Modes:** reads `F1TENTH_MODE` (`practice` or `race`; unset means race with no data), `F1TENTH_DATA_DIR` and `F1TENTH_TMP_DIR`. Default parameters are the race settings. The launch starts no simulator and no other tools, and sets no ROS networking.

## Build

```bash
colcon build --symlink-install
source install/setup.bash
```

Dependencies: `rclpy`, `sensor_msgs`, `nav_msgs`, `std_msgs`, `ackermann_msgs`, NumPy and SciPy, all declared in `package.xml`. Nothing is downloaded and nothing runs at build time. Without SciPy the controller still drives, using reactive driving only.

## What the controller does

1. **Practice, lap 1 (exploration):** a footprint-aware reactive driver steers through the largest gap, after extending every obstacle edge by the car's width. It checks each planned arc for body clearance before using it. Meanwhile an occupancy map of wall hits is built from this run's own LiDAR and odometry.
2. **Loop closure (about 1 s of computation, in a background thread):**
   - The centreline is found by sliding an elastic band onto the ridge of the map's distance-to-wall field.
   - A **minimum-curvature racing line** is solved as a bounded quadratic programme inside the measured free space, with a body-clearance margin.
   - A **time-optimal speed profile** is computed from the car's own dynamics. It accounts for lateral and steering limits, the drive-acceleration curve, braking, and a braking/acceleration window in corners.
3. **Finding the limit (practice only):** the first racing lap uses the *safe* speed profile. If it is clean, the next lap tries the *fast* profile. A clean fast lap (no contact, enough body clearance, small tracking error) marks *fast* for the official run. A tight but contact-free fast lap marks a *medium* profile. Anything else keeps *safe*. In the official run, any contact or near-miss drops the car to the safe profile at once.
4. The line is **saved immediately** to `F1TENTH_DATA_DIR` with an atomic write: temporary file, then rename. Laps 2–3 are raced on it. After each lap, sections with contact, small body clearance or large tracking error are slowed, and the file is re-saved.
5. **Official run:** the saved line is loaded read-only and validated. Nothing is ever written to `F1TENTH_DATA_DIR` in race mode. If the file is missing or invalid, the car explores and builds its line in `F1TENTH_TMP_DIR` during the run, so it still drives.

### Tracking control

- **Lateral:** a delay-aware LQR, with gains scheduled over speed and acceleration, built on the single-track model of the car. The model includes load transfer, the steering servo and input delay. Steady-state steering for the line's curvature is the feedforward.
- **Longitudinal:** inverts the simulator's speed loop and anticipates latency.
- **Corner technique:** hard braking only in a straight line, then a limited braking and acceleration window in corners. In this car, braking while turning reduces steering response and can spin it.
- **Safety:** a LiDAR supervisor slows the car if anything blocks the line ahead. The car rejoins the line reactively if it is far off it, and reverses briefly after a stall. It keeps driving after contacts and never exits on its own. When it is stopped (Ctrl+C), it keeps steering while braking to a standstill before exiting.

## Files written

| Mode | Location | Content |
|---|---|---|
| practice | `F1TENTH_DATA_DIR/v8_raceline.npz` | own racing line, safe/medium/fast speed profiles, chosen profile, learned speed scale (well under 1 MB) |
| race, no usable data | `F1TENTH_TMP_DIR/v8_raceline.npz` | same, learned during the run |

The repository contains **no map, track, centreline or racing-line data**. Every line is generated during the event from the car's own sensors. The controller does not subscribe to `/map`. It publishes only `/drive`, from this single node.

## Topics

- **Subscribed:** `/scan`, `/ego_racecar/odom`, `/ego_racecar/collision`, `/competition/race_status`, `/competition/lap_count`
- **Published:** `/drive`
