# Software

Two generations of the robot software live here:

- **v2 (final system, used in the exam):** person tracking on the laptop, navigation and safety on the
  robot. Contract: [`../docs/architecture_v2.md`](../docs/architecture_v2.md).
- **v1 (first version):** a ROS 2 Jazzy workspace with the conventional controller running entirely on the
  Pi. Design: [`../docs/conventional_control.md`](../docs/conventional_control.md). It is kept because the
  MuJoCo simulation and the neural experiments reuse its pure-Python packages.

| Folder | Runs on | What it is |
|---|---|---|
| [`pc/`](pc) | laptop | v2 tracking: AprilTag detection, person Kalman filter, follow/search control, voice, recording and replay, point-cloud video |
| [`robot_core/`](robot_core) | Pi | v2 robot process: global state, state machine, arbiter, social navigation, A-star planner, TCP server |
| [`cam_streamer/`](cam_streamer) | Pi | v2 camera reader in C++ (D415 + C270 → JPEG to the laptop, depth to `robot_core`) |
| [`systemd/user/`](systemd/user) | Pi | v2 user services `cam-streamer`, `robot-core` and the `social-nav-v2` target |
| [`scripts/`](scripts) | laptop | deploy, start/stop, one-command tests, hotspot, trial runner, tag printing |
| [`src/`](src) | Pi / any | v1 ROS 2 packages: `perception`, `corners`, `navigation` (pure Python) and `bringup` (ROS nodes) |
| [`config/`](config) | Pi | udev rule for the rear C270, footprint without the gripper |

## v2: the final system

```
 Pi:     cam_streamer (C++) ──JPEG, TCP 5600──►  laptop: follow.py
                │ depth (Unix socket)                 │ AprilTags → person Kalman → (vx, w) + events
                ▼                                     │
         robot_core ◄──────── CMD / EVENT, TCP 5601 ──┘
           state machine · arbiter · social navigation · planner
                │ cmd_vel
                ▼
         freno_lidar ──► cmd_vel_safe ──► wallens_driver          (base robot, wallens repository)
```

### Tests (laptop, no robot)

```bash
cd software && pc/.venv/bin/python -m pytest        # 214 tests: tracking, protocol, state machine, arbiter, navigation, full loop
```

The laptop environment needs Python 3.12 with `numpy`, `opencv-python`, `pupil-apriltags`, `pyyaml` and
`pytest`, plus `aplay` to play the phrases.

### Deploy and run

```bash
WALLENS_IP=<pi ip> software/scripts/deploy.sh --v2-only     # tests → rsync → build cam_streamer → install user services
software/scripts/run_test.sh dry                            # starts the robot side, opens the debug window, wheels still
software/scripts/run_test.sh real --cloud                   # THE ROBOT MOVES; also records the 3D point cloud
software/scripts/run_test.sh replay                         # replays the last recording, no robot
```

`run_test.sh` starts `social-nav-v2` on the Pi (`v2.sh start`), runs `pc/follow.py --show --voice --record`
and stops the robot when you quit (`q` in the window or Ctrl+C). Recordings go to `pc/recordings/`.
Without the university network, run `software/scripts/hotspot.sh on` first (the Pi makes its own 5 GHz
Wi-Fi; `install` once beforehand, `exam` for a room without any Wi-Fi).

Other commands: `v2.sh start|stop|status|log|fetch-cloud`, `pi-services.sh` (switches off Ubuntu services
that steal CPU; `revert` undoes it), `pc/calibrate.py` (tag calibration on the transmitted image),
`pc/streamer_simulator.py` (fake robot camera from a webcam, a folder or a drawn scene).

### Point-cloud video

```bash
cd software/pc
.venv/bin/python cloud_video.py recordings/<run>/cloud_<date> --cameras recordings/<run> --speed 4
```

It builds an MP4 with the accumulated D415 cloud (coloured by height), the LiDAR in red, the trajectory, the
person as a cylinder, the synchronised camera images and a final orbit around the whole map.

### Voice

The robot never plays sound: a speaker powered by the Pi tripped its USB over-current and brought down the
cameras and the base. The state machine puts the phrase in the `STATE` message and the laptop plays it
(`pc/pc_voice.py`, files in `pc/voice/`). Phrases are spoken in Spanish:

| Name | File | Phrase (Spanish) | Meaning | When |
|---|---|---|---|---|
| `ready_follow` | `start.wav` | "Ya estoy listo, te sigo" | I'm ready, I'll follow you | the back tag is seen for the first time |
| `found` | `found.wav` | "Te encontré" | Found you | LOST → FOLLOW |
| `lost` | `lost_you.wav` | "Te perdí, acércate por favor" | I lost you, please come closer | long LOST; every 5 s |
| `too_far` | `slow_down.wav` | "Más despacio, por favor" | Slower, please | person farther than 1.2 m and growing |
| `no_link` | `no_link.wav` | "Sin conexión" | No connection | laptop link down for 2 s |
| `step_aside` | `aside.wav` | "Llegamos a la esquina. Hazte a un lado, por favor" | We reached the corner. Please step aside | far corner recognised |
| `corner` | `corner.wav` | "Fase uno completa. Ahora te guío de regreso" | Phase one complete. Now I'll guide you back | end of phase 1 (the signal) |
| `get_behind` | `get_behind.wav` | "Ponte detrás de mí, por favor" | Please stand behind me | WAIT_PERSON; every 6 s |
| `follow_me` | `guide.wav` | "Sígueme" | Follow me | GUIDE starts |
| `arrived` | `done.wav` | "Llegamos. Fin del recorrido" | We arrived. End of the route | DONE |
| `excuse_me` | `excuse_me.wav` | "Permiso, por favor" | Excuse me, please | dynamic blocking |

Older voice folders with Spanish file names (`te_perdi.wav`, `permiso.wav`, …) still work.

### After this rename

The code and file names were translated into English on 2026-12-01. A Pi that still runs an older deploy
must be redeployed (`deploy.sh --v2-only`) so that `robot_core --record-cloud`, the `cam_streamer` flags and
the file names match, and the hotspot helper must be reinstalled (`hotspot.sh install`; the old `CLAVE=`
password file is still read).

## v1: the ROS 2 conventional controller

| Package | Contents | Depends on ROS? |
|---------|----------|-----------------|
| [`perception/`](src/perception) | AprilTag detection (tag36h11), person tracking with a Kalman filter, obstacle points from the LiDAR and the depth camera | no |
| [`corners/`](src/corners) | Wall segments (split-and-merge) and room-corner recognition from the LiDAR | no |
| [`navigation/`](src/navigation) | State machine, follow and go-to-goal controllers, vector field histogram avoidance, differential-drive kinematics, and `Navigator`, which joins everything | no |
| [`bringup/`](src/bringup) | ROS 2 nodes (`social_nav_node`, `speaker_node`), launch file, parameters and test tools | yes |

The first three are plain Python, so the MuJoCo simulation (`../simulation/run_conventional.py`) runs exactly
the code the robot ran, and they can be tested on any computer:

```bash
pip install numpy pupil-apriltags pytest
cd software/src && python -m pytest
```

### On the robot

v1 runs on the Pi of the second term, **on top of its base robot** (repository `wallens-fruit-picker-robot`,
systemd service `wallens`, `launch/robot.launch.py`):

```
D415 colour / C270 -> tracking -> /social_nav/tracking -> social_nav_node
D415 depth / LD19 / odometry / parada -----------------> social_nav_node
operator (bounded trials) -> /social_nav/enable -------> social_nav_node
social_nav_node -> cmd_vel -> freno_lidar -> cmd_vel_safe -> wallens_driver
social_nav_node -> social_nav/alert -> speaker_node
```

- **`cmd_vel` always goes through the LiDAR brake** (`freno_lidar` → `cmd_vel_safe` → driver). The driver also
  caps the speed (0.19 m/s, 1 rad/s) and stops 0.25 s after the last command, or while `/parada` (the base
  robot's stop topic) is true.
- **Pose:** `odometry/filtered` (extended Kalman filter: wheels + BNO055 gyro), not the raw `/odom`. If the
  filter is respawned it restarts at 0; the node notices the jump and keeps the pose continuous.
- **LiDAR:** the LD19 node of `robot.launch.py` (frame `base_laser`, 89 mm in front of the axle, yaw −90°). The
  node uses the same conversion as `freno_lidar` (`lidar.*` in the YAML must match `wallens_safety.yaml`).
- **Network:** the same `config/ros-red.env` of the wallens repository (`ROS_DOMAIN_ID=37`, discovery only on
  the Pi plus `ROS_STATIC_PEERS`).
- Code style taken from the second term: ROS-free logic plus a node that only translates messages, relative
  topic names, respawn for the drivers, no respawn for the node that moves the robot, Ctrl+C publishes a zero
  `cmd_vel` before exiting.

Install once on the Pi (the wallens installation already there), from the laptop:

```bash
WALLENS_IP=<pi ip> software/scripts/deploy.sh --no-tests    # copies software/ to ~/social_nav
ssh wallens@<pi ip>
sudo ~/social_nav/scripts/install-pi.sh deps     # realsense2_camera, v4l2_camera, aplay, pupil-apriltags, udev /dev/cam_rear,
                                                 # systemd unit social-nav, sudoers rule
~/social_nav/scripts/install-pi.sh               # links the 4 packages into ~/ros_ws/src and builds them
```

**The gripper is gone**, so the brake's footprint must change: copy the `footprint` of
[`config/footprint_no_gripper.yaml`](config/footprint_no_gripper.yaml) (computed from the MuJoCo model) into
`ros/wallens_safety/config/wallens_safety.yaml` **and** `nav2.yaml` of the wallens repository (its test compares
them), deploy it with that repository's deploy script, and restart `wallens`.

Step-by-step checks with pass criteria: [`../docs/robot_test_plan.md`](../docs/robot_test_plan.md). Tools:
`ros2 run bringup calib_moves` (drive typed distances and angles, compare odometry with the tape, suggest wheel
parameters), `ros2 run bringup sensor_check` (`check:=front|rear|depth|lidar`),
`social_nav.launch.py controller:=false` (only the camera drivers) and `dry_run:=true` (velocity goes to
`cmd_vel_dry`, the wheels never move).

Run: `software/scripts/start.sh` (starts `social-nav` and stores the start pose) and `software/scripts/stop.sh`.
On the Pi: `sudo systemctl restart social-nav`, `journalctl -u social-nav -f`, `ros2 topic echo /social_nav/state`.

v1 plays its phrases on the Pi with espeak-ng files in `~/.config/social_nav/voice/` (`ros2 run bringup make_voice`).
Its phrase list is in [`../docs/conventional_control.md`](../docs/conventional_control.md).

The neural models in `../neural` can replace pieces of the controller one at a time; the conventional version
stays as the fallback.
