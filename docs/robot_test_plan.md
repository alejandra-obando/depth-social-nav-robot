# Test plan on the real robot

> This step-by-step plan was written for the first version of the software (v1: ROS camera drivers and
> `social_nav_node`). The final system (v2, [`architecture_v2.md`](architecture_v2.md)) is tested with
> `software/scripts/run_test.sh` and the [A–D protocol with capture](../robot_tests/README.md). Steps 2–4
> (base, LiDAR, camera poses) still apply to both.

The base diagnostic steps that publish directly on /cmd_vel are run separately, with the controller stopped.

How to check, step by step, that the conventional controller works on the robot: first each piece alone (each
camera separately), then joining them, up to the full exam run. **Do not go to the next step until the
previous one meets its criterion.** At the end there is a table to write down the results.

What each piece does: [`conventional_control.md`](conventional_control.md). Installation and reference
commands: [`../software/README.md`](../software/README.md).

## Before starting

**Safety (same as in the second exam):** there is no physical emergency stop. In every test with the robot on
the floor, one person next to the battery switch, clear space and low speeds. Software stop from any shell on
the Pi:

```bash
ros2 topic pub --once --qos-durability transient_local /parada std_msgs/msg/Bool "{data: true}"    # stop
ros2 topic pub --once --qos-durability transient_local /parada std_msgs/msg/Bool "{data: false}"   # resume
```

(`/parada` is the stop topic of the base robot, which lives in another repository; its name stays as is.)

**Material:** tape measure, masking tape to mark the floor, the printed tags (`docs/tags/`), a cardboard box,
a 10 cm stack (or something that low), the speaker connected to the Pi.

**Two terminals on the laptop:**
- **Laptop:** in the repo folder (`~/depth-social-nav-robot`).
- **Pi:** `ssh wallens@<Pi ip>` and then, in every new shell, `source ~/wallens/scripts/ros-env.sh`.

On the Pi, to avoid repeating the parameter file path:

```bash
P=~/ros_ws/install/bringup/share/bringup/config/social_nav.yaml
```

Parameters are changed on the laptop (`software/src/bringup/config/social_nav.yaml`) and taken to the Pi with
`software/scripts/deploy.sh`. That way what is measured stays in the repo.

---

## Step 0 · On the laptop: the code is fine

```bash
cd software/src && ../../.venv/bin/python -m pytest -q && cd ../..
.venv/bin/python -m simulation.run_conventional --scenario full --seed 0
```

**Passes if:** all tests pass and the run ends with `phase1_completed` and `phase2_completed` set to `true`.

## Step 1 · Install on the Pi

Only the first time (details in `software/README.md`, "On the robot"):

```bash
# Laptop
WALLENS_IP=<ip> software/scripts/deploy.sh --no-tests
# Pi
sudo ~/social_nav/scripts/install-pi.sh deps
~/social_nav/scripts/install-pi.sh
```

**Passes if:** `ros2 pkg executables bringup` lists `social_nav_node`, `speaker_node`, `sensor_check` and
`make_voice`; `ls -l /dev/cam_rear` exists with the C270 plugged in; `ls ~/.config/social_nav/voice/` has the
`.wav` files.

## Step 2 · The base from the second exam

### 2a. Service and topics

```bash
systemctl is-active wallens                   # active
ros2 topic hz /scan                           # >= 5 Hz
ros2 topic hz /odometry/filtered              # >= 20 Hz
```

### 2b. Footprint without the gripper in the brake

Copy the `footprint` from `software/config/footprint_no_gripper.yaml` to
`ros/wallens_safety/config/wallens_safety.yaml` **and** to `ros/wallens_nav/config/nav2.yaml` in the wallens
repo (its test compares the two), deploy with its own deploy script and restart `wallens`.

**Passes if:** with a box 0.5 m ahead, this command does **not** touch it (it brakes ~15 cm before):

```bash
ros2 topic pub -r 10 --times 100 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"
```

### 2c. Odometry (phase 0 of the exam plan)

Mark the starting point on the floor. Drive 2 m (0.10 m/s for 20 s) and measure with the tape; then a 180°
turn (0.5 rad/s for ~6.3 s). Repeat 3 times.

```bash
ros2 topic echo --once /odometry/filtered | grep -A3 "position:"      # before and after
ros2 topic pub -r 10 --times 200 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.10}}"
ros2 topic pub -r 10 --times 63 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"
```

**Passes if:** in all 3 runs the difference between the tape and odometry is ≤ 5 cm and ≤ 3°. If the turn
slips, lower the turning speed (`omega_max`) and the driver acceleration.

## Step 2d · Calibrate the odometry (if step 2c fails)

```bash
# Pi, with the wallens service active; robot on the floor facing a wall 1-5 m away, nobody in front
ros2 run bringup calib_moves --ros-args --params-file $P -r __node:=social_nav_node
```

At `move>` type the movement and the robot does it by itself, slowly, until odometry says it arrived:
`50` (50 cm forward), `-50` (backwards), `g 90` (turn 90° left), `g -90` (right), `50 90` (both). Then it asks
what the **tape** says: type the number, **Enter** to use what the LiDAR measured, or `-` to skip it. `r` shows
the summary, `q` quits. Everything is stored in `~/calib/calib_<date>.csv`.

A useful batch (10 min): `20`, `50`, `100`, `150` forward and backwards; `g 45`, `g 90`, `g 180`, `g 360` to each
side. For turns, Enter (LiDAR) is usually enough; with tape: a line on the floor along the side of the robot and
measure the final angle with a protractor or a phone level app.

The summary says how wrong odometry is and proposes new values for `wallens_driver.yaml` in the wallens repo
(`wheel_radius`, `k_left` so it drives straight, `wheel_separation`). If the `odometry/filtered` angle is wrong,
the problem is the inertial unit, not the wheels. Review the CSV and the summary before changing anything; the
values are copied to the Pi like the footprint (scp + colcon build of `wallens_driver` + restart wallens).

## Step 3 · The LiDAR as seen by our code

```bash
ros2 run bringup sensor_check --ros-args -p check:=lidar --params-file $P -r __node:=social_nav_node
```

1. Box 0.5 m **ahead** → the `front:` line gives the closest point at ~0.5 m and **~0°**.
2. Box on the **left** → **positive** angle (~+90°); on the right, negative.
3. Robot ~1 m from a room **corner**, facing it → `corners:` shows a corner at ~1.4 m with walls at ~90°.

**Passes if:** all three match. If the angle comes out reversed or rotated, check `lidar.yaw` / `lidar.reversed`
in the YAML (they must match the `base_link -> base_laser` TF from the second exam).

## Step 4 · Measure and write down the camera poses

With the tape, from the **centre of the wheel axle** (x forward, y to the left) and the **height above the
floor**; the tilt with a protractor or a phone level. Write in `social_nav.yaml`: `front_camera`, `depth_camera`
(D415, same mount) and `rear_camera` (C270, `yaw: 3.14159` because it looks backwards; positive `pitch` = looks
up). Also measure `start_to_corner`: distance from the robot's start position to the start corner, and
`corner_tag_inset`: from the corner to the centre of its tag (~0.13 m with the tag on a cardboard across the
corner). Deploy (`software/scripts/deploy.sh`).

## Step 5 · D415 colour alone (back tag)

```bash
# Pi, terminal 1: only the camera drivers, no controller
ros2 launch bringup social_nav.launch.py controller:=false
# Pi, terminal 2
ros2 topic hz /d415/color/image_raw                             # ~15 Hz
ros2 run bringup sensor_check --ros-args -p check:=front --params-file $P -r __node:=social_nav_node
```

It must say `calibrated` at start-up: the D415 comes with its factory calibration. A person with the back tag
**~0.30 m above the floor** stands in front, with their back to the robot, and the distance is measured with the
tape from the robot's **front edge**:

| Real distance to the edge | 0.7 m | 1.0 m | 1.5 m | 2.0 m |
|---|---|---|---|---|
| `from the front edge` | | | | |

Then, at 1 m: a step to the left → positive `bearing`; to the right → negative. Also try walking slowly and
turning the tag a little (±30°).

**Passes if:** error ≤ 5 cm up to 1.5 m and ≤ 10 cm at 2 m; the sign of the angle is right; the tag is still seen
while walking. If the distance has a fixed error, correct `front_camera.x`; if the height (`height`) is very
different from 0.30 m, check `z` and `pitch`.

**Corner tags, with the same camera.** Stick the tag in its corner (cardboard across the corner, facing the
diagonal, centre ~0.30 m above the floor) and put the robot facing it at 4, 3, 2 and 1 m.
**Passes if:** the corner ID comes out with the right distance (±10 cm up to 2 m); write down from what distance
it is detected. At ~0.8 m it may stop seeing it because it leaves the image: that is normal, the robot has
already stored where it is.

## Step 6 · C270 alone (chest tag)

```bash
# with the launch from step 5 still running
ros2 topic hz /c270/image_raw                                    # ~15-30 Hz
ros2 run bringup sensor_check --ros-args -p check:=rear --params-file $P -r __node:=social_nav_node
```

The person stands **behind** the robot, facing it, with the chest tag **~1.10 m above the floor**:

| Real distance to the rear edge | 0.7 m | 1.0 m | 1.2 m | 1.5 m |
|---|---|---|---|---|
| `from the rear edge` | | | | |

The C270 has no calibration: the node uses `rear_camera.fovy_deg` (34.7°, the nominal value). If all distances
have the same percentage error, adjust that value: if the program measures `d_prog` when the tape says `d_real`,
the new value is `2·atan(tan(fovy/2) · d_prog / d_real)`. Example: it measures 1.10 m when it is 1.00 m with
34.7° → `2·atan(tan(17.35°) · 1.10) ≈ 37.9°`.

**Passes if:** error ≤ 5 cm between 0.7 and 1.5 m, and correct `bearing` signs (for the rear camera, the robot's
left).

## Step 7 · D415 depth: low obstacles

```bash
ros2 run bringup sensor_check --ros-args -p check:=depth --params-file $P -r __node:=social_nav_node
```

1. Nothing in front → `no low obstacle points` (the floor must not show up as an obstacle).
2. 10 cm stack 0.6 m ahead → points at ~0.6 m and ~0°.
3. The same stack in step 3 (`check:=lidar`) → the LiDAR does **not** see it (it sits at 16 cm). That is why this camera is needed.

**Passes if:** all three hold. If the floor shows up as an obstacle, check `depth_camera.z` and `pitch`.

## Step 8 · Both cameras at once: CPU and temperature

With the launch from step 5 and one `sensor_check` per camera running:

```bash
top -b -n 1 | head -15
cat /sys/class/thermal/thermal_zone0/temp            # thousandths of °C
```

**Passes if:** the images keep their rate (`ros2 topic hz`), total CPU < ~80 % and temperature < 75 °C.
If deadlines are missed, check the load before allowing motion. The integrated controller needs current depth data.

## Step 9 · The speaker alone

```bash
aplay -L                                              # speaker on the Pi jack: plughw:CARD=Headphones,DEV=0 (speaker_node.device)
aplay -D plughw:CARD=Headphones,DEV=0 ~/.config/social_nav/voice/corner.wav
# or with the node:
ros2 run bringup speaker_node --ros-args --params-file $P
ros2 topic pub --once /social_nav/alert std_msgs/msg/String "{data: start}"     # and lost, found, corner, guide, wait, done, obstacle
```

**Passes if:** all phrases are heard and understood with the motors turning (robot lifted, step 10) at 2 m. If
the espeak-ng voice cannot be understood, record your own phrases with the same file name (`arecord -f S16_LE
-r 22050 -c 1 lost.wav`). In v2 the phrases play on the laptop (`software/pc/pc_voice.py`), because playing audio
on the Pi caused USB over-current drops.

## Step 10 · Everything together, dry: the wheels do not move

```bash
# Pi, terminal 1: cameras + controller + speaker; the velocity goes to cmd_vel_dry, which nobody listens to
ros2 launch bringup social_nav.launch.py dry_run:=true
# Pi, terminals 2 and 3
ros2 topic echo /social_nav/state
ros2 topic echo /cmd_vel_dry
```

With the robot still and a person wearing the tags:

| What the person does | What must happen |
|---|---|
| Nothing visible at first | State `FOLLOW`, `v = 0`: waits for the tag. |
| Stands with their back to the robot at 1.5 m | Speaks the start phrase; `linear.x > 0`. |
| At 0.9 m from the robot centre (~0.75 m from the edge) | `linear.x` ≈ 0. |
| Moves to the left | `angular.z > 0`. |
| Covers the tag for 1 s | Goes to `LOST`, `v = 0`; when uncovered, "Te encontré" (Found you) and `FOLLOW`. |
| Keeps the tag covered for 10 s | The final output keeps `linear.x = angular.z = 0` while the tag is missing. |

**Passes if:** the whole table holds. Phase 2 cannot be tested dry: odometry does not change if the robot does
not move.

## Step 11 · Following in a corridor (real phase 1)

Robot on the floor, a person next to the switch. From the laptop:

```bash
software/scripts/start.sh            # starts and stores the start pose
ssh wallens@<ip> journalctl -u social-nav -f
software/scripts/stop.sh             # stops
```

1. The person walks straight along a 5 m corridor at a slow pace, stops, goes on.
2. Turns gently to one side and the other.
3. Covers the tag with a hand for 2 s while walking.
4. Another person crosses between the robot and them.

**Passes if:** the robot follows at ~0.9 m without touching them, brakes when it does not see the tag and finds
them again on its own, the distance never exceeds 1.5 m from the edge and no loss lasts more than 5 s. This is
the exit condition of phase 1 of the exam plan.

## Step 12 · Far corner and phase change

In a corner with two walls and the far corner tag: the person walks towards the corner and stops near it,
**to one side of the tag**, not right in front (if they hide it, only the LiDAR recognises the corner). Repeat
without the tag to test the LiDAR fallback.

**Passes if:** with the robot closer than 1.8 m to the corner it says "Llegamos a la esquina. Hazte a un lado,
por favor" (We reached the corner. Please step aside); the person moves ~1 m aside, next to a wall, and the
robot drives by itself towards the corner. With the **front edge ~0.7 m from the corner** (measure with the
tape; ≤ 0.8 m is required) it says "Fase uno completa. Ahora te guío de regreso" (Phase one complete. Now I'll
guide you back), waits 3 s, turns towards the exit (the person stands behind it), and **does not move** until it
sees the chest tag with the C270; then it says "Sígueme" (Follow me). Two boxes placed at an angle in the middle
of the path must not be mistaken for a corner.

## Step 13 · Guiding back (phase 2)

From step 12, the person walks behind the robot to the exit, with the start corner tag in place. The robot
corrects the accumulated odometry error with that tag.

1. Once the person stands still for 3 s and falls more than 1.2 m behind → the robot waits and goes on when they
   come closer.
2. The robot reaches the exit area → "Llegamos. Fin del recorrido" (We arrived. End of the route).

**Passes if:** it never leaves the person more than 1.5 m behind and finishes in the start corner area (write
down the distance to the start mark). If it finishes far away, measure `start_to_corner` and `corner_tag_inset`
better (step 4).

## Step 14 · Obstacles

Repeat steps 11 to 13 with: two 10 cm stacks on the path, a bag, and another person crossing.

**Passes if:** no collisions; the guided person can walk around the obstacles and the robot avoids them too.

## Step 15 · Full timed rehearsal

In 7×7 m or the closest possible (long corridor + corner with two walls), with obstacles and other people
walking, **as in the exam**: a single start with `start.sh`, without touching the laptop afterwards.

**Passes if:** out and back complete in under 20 min, no collisions, no losses longer than 5 s, distance
≤ 1.5 m, audible end-of-phase signal. Repeat at least 3 times in a row.

---

## Results log

| Step | Date | Passes? | Measured values / what was changed |
|---|---|---|---|
| 0 · Code on the laptop | | | |
| 1 · Installation | | | |
| 2 · Base (brake, odometry) | | | |
| 3 · LiDAR | | | |
| 4 · Camera poses | | | |
| 5 · D415 colour | | | |
| 6 · C270 | | | |
| 7 · Depth | | | |
| 8 · CPU and temperature | | | |
| 9 · Speaker | | | |
| 10 · Dry | | | |
| 11 · Following | 2026-11-29 | PASSES (operator observation) | Five autonomous recoveries, the longest 2.49 s in LOST. Before the side exit, 0.81–0.82 m to the front edge were measured. When the person left the field of view, the robot stayed 11.9 s in LOST until the service was stopped, with a commanded forward speed of 0 m/s during the loss. During that interval the camera could not measure the maximum separation. |
| 12 · Corner and phase change | | | |
| 13 · Guiding back | | | |
| 14 · Obstacles | | | |
| 15 · Full rehearsal | 2026-12-01 | Run 1 reached DONE (v2) | Follow → Done in 157 s over the hotspot, recorded with `run_test.sh --cloud` (see the root README). |

## If something fails

| Symptom | Where to look |
|---|---|
| `sensor_check` stays at "waiting for data" | `ros2 topic list`: the camera topic name does not match `topics.*` in the YAML. |
| The tag is not detected | Crumpled tag or reflections; white margin cut off; beyond ~2.5 m; too much tilt. |
| The tag distance has a fixed error | Camera position (`x`) measured wrong. |
| The tag distance has a percentage error | Calibration: `fovy_deg` (C270) or `tag_size` (does the black square have the configured size?). |
| The robot does not move although the state is `FOLLOW` | `/parada` active; the brake sees something (`/freno_obstaculo`); low battery (`/battery_state`). |
| Nothing is heard | `speaker_node.device` empty or wrong (`aplay -L`); `journalctl -u social-nav` says "aplay not found". |
| The robot turns the wrong way | LiDAR sign (step 3) or camera `yaw` (step 4). |
