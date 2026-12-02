# depth-social-nav-robot

A social guide robot with a depth camera, built for the final exam (third term) of Neurocontrol 2 at the
Universidad Autónoma de Occidente. The robot follows a person across a 7 × 7 m room full of boxes and
walking people, recognises the far corner, turns around and guides the person back to the start, never
letting them fall more than 1.5 m behind.

<p align="center">
  <img src="docs/media/robot_following_person.gif" width="440" alt="The real robot following a person between cardboard boxes, with the laptop showing the tracking window">
  <img src="docs/media/point_cloud_orbit.gif" width="440" alt="Orbit around the 3D map recorded by the robot: walls, boxes and the outbound and return trajectory">
</p>
<p align="center"><sub>Left: the real robot on 2026-12-01, sped up ×7, with the laptop's tracking window in front.
Right: the 3D map the robot recorded during run 1 (D415 depth coloured by height, trajectory in cyan).</sub></p>

## Results

- **Real robot, 2026-12-01:** a full run, Follow → Approach → Signal → Turn around → Guide → Done, in
  **157 s** on the robot's own Wi-Fi hotspot, with the 3D point cloud recorded on the Pi
  (`software/scripts/run_test.sh real --cloud`).
- **Simulation (MuJoCo):** the conventional controller completes both phases in 30 of 30 runs with no
  collisions (maximum separation 1.41 m); the neural architecture completes 7 of 8 seeds.
- **Tests:** 214 automatic tests (173 unit + 41 integration) for the laptop and robot software, all run
  without the robot.

### The point cloud of the run

<p align="center">
  <img src="docs/media/point_cloud_run.gif" width="560" alt="Point-cloud replay of the real run: accumulated D415 cloud, LiDAR in red, the robot's path and the front and rear camera images">
</p>
<p align="center"><sub>Replay of the real run built from what the robot recorded: accumulated D415 cloud, LiDAR in red,
the person as a green cylinder, the robot's path, and the synchronised camera and depth images. Sped up ×12.</sub></p>

### Make this point-cloud video with your own robot

The video needs no ROS bag, no RViz and no GPU: the robot only saves raw data, and the laptop draws
everything afterwards with NumPy and OpenCV. Any robot with a depth camera, wheel odometry and
(optionally) a 2-D LiDAR can do the same.

1. **Record on the robot without slowing the control loop.**
   [`software/robot_core/cloud_recorder.py`](software/robot_core/cloud_recorder.py) is called from the
   20 Hz loop with each new depth frame. It only puts a reference into a short queue and returns; a
   separate thread writes to disk, and if it falls behind the frame is dropped instead of blocking.
   Each record is the raw Z16 depth (424 × 240), the odometry pose (x, y, yaw), the state of the state
   machine and the LiDAR ranges, about 1.2 MB/s at 6 fps. An `info.json` keeps the camera and LiDAR mounting.
2. **Turn each depth pixel into a point in the room.** With the camera's field of view (65° × 40° for
   the D415) each pixel becomes a 3-D point in the camera frame, then the mounting (height 9.8 cm,
   small tilt) puts it in the robot frame, and the odometry pose puts it in the room frame. Points below 5 cm (the floor)
   and above 1.9 m are removed.
3. **Accumulate a voxel map that forgets what moves.** Points fall into 4 cm voxels. A voxel the camera
   later sees *through* (there is something farther away on that pixel) loses weight and disappears,
   so people walking by do not leave ghost trails, while walls and boxes stay.
4. **Render it.** A virtual camera behind the robot projects the voxels coloured by height, the LiDAR
   in red, the path in cyan and the current state (FOLLOW, GUIDE, ...). Next to it go the camera and depth
   images of the same instant. At the end, the camera orbits the whole map.

```bash
software/scripts/run_test.sh real --cloud          # run and record; the cloud is copied to the laptop at the end
cd software/pc && .venv/bin/python cloud_video.py recordings/<run>/cloud_<date> \
    --cameras recordings/<run> --speed 4           # --no-orbit to skip the final 360° view
```

The geometry is in [`software/pc/cloud_video.py`](software/pc/cloud_video.py) (`frame_points`,
`lidar_points` and the `VoxelMap` class). To check the camera pose, record the floor: it must come out at
z = 0 ([`visualization/README.md`](visualization/README.md#the-two-checks)).

### The neural architecture (simulation)

<p align="center">
  <img src="docs/media/neural_network_sim.gif" width="760" alt="Neural architecture driving the simulated robot: the room with the path, the dynamic neural field of the person's direction, the winner-take-all behaviour units and the link neurons">
</p>
<p align="center"><sub>The hand-written neural architecture driving the robot through both exam phases in simulation:
the dynamic neural field that remembers where the person is, the winner-take-all behaviour units with the
bistable phase neuron, and the leaky-integrator link neurons for the front (D415) and rear (C270) cameras.</sub></p>

## Challenge

The robot shares a 7 m × 7 m room with people and obstacles and travels along its diagonal:

- **Phase 1 – Follow:** the robot follows a person from the start corner to the opposite corner, staying within 1.5 m of them.
- **Phase 2 – Guide:** the robot guides the person back to the start corner, checking that they keep following it.

The link with the person is visual: AprilTags worn on the back and on the chest. The robot must avoid static
and moving obstacles, handle people crossing its path, recognise the corner by itself, signal the end of
phase 1, and recover the link if the person is briefly hidden. Full rules, faults and grading:
[`docs/exam_rules.md`](docs/exam_rules.md).

## The robot

The differential robot from the second term (Raspberry Pi 4, ROS 2 Jazzy, two Dynamixel XM430 wheels, LD19
LiDAR, BNO055 inertial measurement unit) plus two cameras:

| Camera | Where | What it is for |
|--------|-------|----------------|
| **Intel RealSense D415** (depth) | Front, 9.8 cm above the floor | Phase 1: sees the tags on the person's back and measures the distance. Records the depth for the 3D map and sees low obstacles the LiDAR misses. |
| **Logitech C270** (webcam) | Rear | Phase 2: the person walks **behind** the robot, so this camera checks that the chest tag is still there and how far they are. |

Parts list: [`hardware/bill_of_materials.md`](hardware/bill_of_materials.md).

## Architecture

```
 Raspberry Pi 4                                               Laptop
 ┌──────────────────────────────────────────┐   video TCP    ┌───────────────────────────────┐
 │ cam_streamer (C++): D415 + C270 → JPEG   ├───────────────►│ follow.py                     │
 │        │ depth                           │                │  AprilTags by role            │
 │        ▼                                 │  control TCP   │  person Kalman filter (odom)  │
 │ robot_core (Python)                      │◄──────────────►│  follow / search control      │
 │  global state · state machine · arbiter  │  STATE ↔ CMD,  │  voice (Spanish phrases)      │
 │  grid · dynamic blocking · histogram     │  EVENT         │  recording and replay         │
 │  A-star path back · corner manoeuvre     │                └───────────────────────────────┘
 │        │ cmd_vel                         │
 │        ▼                                 │
 │ freno_lidar → cmd_vel_safe → driver      │  (base robot, unchanged)
 └──────────────────────────────────────────┘
```

Tracking runs on the laptop; navigation and safety run on the Pi. The arbiter puts navigation above
tracking, and the base robot's LiDAR brake is always the last word before the motors. Details:
[`docs/architecture_v2.md`](docs/architecture_v2.md). The neural version of the controller (dynamic neural
field, leaky integrators, Reichardt detectors, winner-take-all behaviour selection, attractor dynamics) is in
[`neural/`](neural) and [`docs/neural_architecture.md`](docs/neural_architecture.md).

## How to run

```bash
# tests, no robot needed
cd software && pc/.venv/bin/python -m pytest

# deploy to the Pi and run a test from the laptop
WALLENS_IP=<pi ip> software/scripts/deploy.sh --v2-only
software/scripts/hotspot.sh on                       # optional: the Pi's own Wi-Fi
software/scripts/run_test.sh dry                     # wheels still
software/scripts/run_test.sh real --cloud            # the robot moves; also records the 3D point cloud
software/scripts/run_test.sh replay                  # replay the last recording without the robot

# build the point-cloud video of a run
cd software/pc && .venv/bin/python cloud_video.py recordings/<run>/cloud_<date> --cameras recordings/<run> --speed 4

# simulation
.venv/bin/python -m simulation.run_conventional --scenario full --seed 0
.venv/bin/python -m simulation.animate_neural --scenario full --seed 0 --out docs/media/neural_network_sim.gif
```

More in [`software/README.md`](software/README.md) and [`simulation/README.md`](simulation/README.md).

## Repository structure

| Folder | Contents |
|--------|----------|
| [`software/`](software) | Robot and laptop software: v2 (`pc/`, `robot_core/`, `cam_streamer/`) and the v1 ROS 2 workspace (`src/`) |
| [`neural/`](neural) | Hand-written neural models (NumPy only) and their experiments |
| [`simulation/`](simulation) | MuJoCo room, robot model and exam scenarios |
| [`visualization/`](visualization) | Bag replay, point cloud and simulation frames |
| [`robot_tests/`](robot_tests) | Field-trial protocol, scripts and evidence |
| [`hardware/`](hardware) | CAD, electronics and bill of materials |
| [`docs/`](docs) | Rules, architecture, test plans, references and the final presentation |

## Team

- Alejandra Obando Cortés – Mechatronics Engineering
- María Alejandra Bocanegra Jaramillo – Mechatronics Engineering
- Eduardo Galeano – Mechanical Engineering

Universidad Autónoma de Occidente.
