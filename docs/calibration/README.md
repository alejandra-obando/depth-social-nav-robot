# Odometry calibration

Measurements taken with `ros2 run bringup calib_moves` on the real robot (see
`docs/robot_test_plan.md`, step 2b). One row per move; distances in cm, angles in degrees.

| Column | Meaning |
|---|---|
| `cmd_cm`, `cmd_deg` | move typed at the prompt |
| `odom_cm`, `odom_side_cm`, `odom_deg` | what `odometry/filtered` (EKF) measured: forward, sideways (+ left), turn |
| `raw_cm`, `raw_deg` | the wheels alone (`/odom` of wallens_driver) |
| `lidar_cm`, `lidar_deg` | LiDAR estimate (empty when not available) |
| `real_cm`, `real_deg` | tape measure |

## 2026-11-29 · distances (`calib_20261129_distances.csv`)

18 straight moves of 20, 50 and 100 cm, forward and backwards, all measured with tape.
Cleaned: one tape value typed with the wrong sign was fixed, and two LiDAR estimates spoiled
by someone moving in front of the robot were removed.

- **Straight line:** drift 0.0 deg/m and 0.0 cm/m over 10.3 m -> `k_left` 1.000 stays.
- **Distance:** the robot travels **3.4 % more** than the odometry says (real = 1.034 x odometry,
  rms 0.7 cm): 20 cm moves ~0 %, 50 cm ~4.5 %, 100 cm ~3.2 %. Proposed `wheel_radius`
  0.0360 -> 0.0372 in wallens_driver.yaml, **not applied yet**: to be confirmed with 2-2.5 m moves.
- **LiDAR estimate:** within 1-5 cm of the tape on the 5 moves where it was available.
- **Turns:** not measured yet (`wheel_separation` unchecked).
