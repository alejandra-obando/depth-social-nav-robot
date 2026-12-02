# Architecture v2: tracking + navigation

Plan agreed on 2026-11-30 for the final exam (see `docs/exam_rules.md`).
This document is the **contract** between the two sides of the software: tracking (runs on the
laptop) and navigation (runs on the robot). Each side is built against it without depending on the
inside of the other.

## 1. Overview

Two processes produce velocity commands `(vx, w)`. An **arbiter** decides which one reaches the
motors, with **navigation above tracking**. A **global state**, independent of ROS, always says
what the robot is doing, and a **finite state machine** (FSM) handles the transitions from events.

ROS is used **only where needed**: the driver, the extended Kalman filter, the LiDAR, `freno_lidar`
(the laser brake node of the base robot) and the `cmd_vel` output.

```
            ROBOT (Raspberry Pi 4)                                LAPTOP
 ┌──────────────────────────────────────────────┐       ┌──────────────────────────┐
 │ robot_core  (one process, pure Python)       │       │ tracking                 │
 │                                              │  TCP  │  - AprilTag (tags.yaml)  │
 │  cameras (direct, no ROS) ──► sender ────────┼──────►│  - person Kalman (odom)  │
 │                                FRAME/STATE   │       │  - FOLLOW/LOST control   │
 │  TCP server ◄────────────────────────────────┼───────┤  CMD / EVENT             │
 │       │                                      │       └──────────────────────────┘
 │       ▼                                      │
 │  GlobalState ◄── FSM ◄── events              │
 │       │                                      │
 │  Navigation.tick() ──► mode/v_max/cmd/events │
 │       │                                      │
 │  Arbiter ──► ROS adapter ──► cmd_vel ────────┼──► freno_lidar ──► cmd_vel_safe ──► wallens_driver
 │       ▲                                      │
 │  ROS adapter ◄── scan, odometry/filtered, D415 depth
 └──────────────────────────────────────────────┘
```

## 2. Infrastructure that always runs (left untouched)

- `wallens_driver` (limits 0.19 m/s and 1 rad/s; stops 0.25 s after the last command).
- Extended Kalman filter (`odometry/filtered`), LD19 LiDAR and `freno_lidar`.
- The odometry calibration (`docs/calibration/`) is still valid. Pending: measure turns
  (`wheel_separation`) and confirm `wheel_radius` 0.0360 → 0.0372.

## 3. Robot: the `robot_core` process

- A single Python process with **a minimal ROS adapter** (`robot_core/ros_adapter.py`):
  - Subscribes to `scan` and `odometry/filtered`; the D415 depth comes from `cam_streamer`.
  - Publishes `cmd_vel`.
- Code in `software/robot_core/` (see its README).
- The domain (`core/`) is pure Python **without `rclpy` imports**: global state, FSM, arbiter
  and the navigation interface. It can be tested without the robot.
- `robot_core` does **not** open the cameras: `cam_streamer` (C++, §4) does, passes it the D415
  depth over a local Unix socket and receives which camera to send.
- Main loop at **20 Hz**.

## 4. C++ streamer and robot ↔ laptop protocol

There are **two processes** on the robot:
- **`cam_streamer` (C++)**: sole owner of the cameras. No ROS, no OpenCV.
  - librealsense2 for the D415, colour in **YUYV** (the Y plane is the grey image, no conversion).
  - **Direct V4L2** (mmap) for the C270, also in YUYV.
  - **libturbojpeg** (NEON) to compress in grey.
  - Built on the Pi with CMake as part of `deploy.sh`.
- **`robot_core` (Python)**: FSM, state, arbiter, navigation and control.

There are two TCP connections to the laptop, plus a local Unix socket between the two robot processes:

| Channel | Ends | Messages |
|---|---|---|
| **video** (TCP 5600) | `cam_streamer` → laptop | `HELLO` (camera intrinsics), `FRAME` |
| **control** (TCP 5601) | `robot_core` ↔ laptop | `STATE`, `CMD`, `EVENT` |
| **local** (Unix socket) | `cam_streamer` ↔ `robot_core` | D415 depth (424×240 at 6 fps) to `robot_core`; `CAM_SELECT` (camera and fps according to the FSM) to the streamer |

With two connections, a large frame in transit never delays a `CMD`.
Every message has a `[type:u8][len:u32]` header followed by the payload.

| Type | Channel | Content |
|---|---|---|
| `HELLO` | video | camera intrinsics and version |
| `FRAME` | video | `cam_id`, `frame_id`, `t_capture` (the Pi's `CLOCK_MONOTONIC`), grey JPEG |
| `STATE` | control | snapshot of the global state (see §5) plus the **odometry history** of the last ~1 s (20 Hz, stamped with the same monotonic clock) |
| `CMD` | control | `vx`, `w`, `t_capture` of the frame used |
| `EVENT` | control | tracking event (see §6) |

The laptop **interpolates** the `odom` pose at each frame's `t_capture` from the `STATE` history.
That way the C++ side needs neither odometry nor ROS.

### Control channel format (TCP **5601**, `robot_core` is the server)

Twins: `software/pc/protocol.py` and `software/robot_core/protocol.py` (a test checks that they
match). Little-endian header `[type:u8][len:u32]`; **UTF-8 JSON** payload without `NaN` or
infinities. The `t_*_ns` fields are the Pi's `CLOCK_MONOTONIC` in nanoseconds.

`STATE` (3), robot → laptop, 20 Hz:

```json
{"v": 1, "seq": 812, "t_ns": 3991687094862,
 "fsm": {"state": "FOLLOW", "previous": "LOST", "t_in_state": 3.2, "frozen": false},
 "authority": "TRACKING",
 "person": {"x": 1.21, "y": 0.05, "vx": 0.1, "vy": 0.0, "age": 0.05, "role": "person_back", "predicted": false},
 "corners": {"start": null, "far": null, "start_seen": false, "far_seen": false, "phase": 1},
 "safety": {"mode": "PASS", "v_max": null, "reason": ""},
 "health": {"cmd_age": 0.03, "odom_age": 0.06, "scan_age": 0.02, "depth_age": 0.09,
            "nav_age": 0.0, "latency_ms": 27.9, "link_down": false},
 "final_cmd": {"vx": 0.12, "w": -0.05, "source": "TRACKING"},
 "odom": [[3991637094862, 0.0002, 0.0, -1.80122], ["... ~1.2 s, newest last"]]}
```

- `person` is `null` until the laptop sees them. `age` is seconds since the last detection.
- `final_cmd.source`: `TRACKING`, `NAVIGATION`, `FSM`, `OVERRIDE`, `STOP`, `link`, `no_odom`
  or `navigation_silent`.

`CMD` (4), laptop → robot, **one per received frame** (also `(0, 0)`: it is the link's heartbeat):

```json
{"vx": 0.12, "w": -0.05, "t_capture_ns": 3991650000000, "person": null}
```

`person` (same object as in `STATE`) is how `state.person` reaches navigation.

`EVENT` (5), laptop → robot:

```json
{"event": "PERSON_LOST", "t_capture_ns": 3991650000000, "data": {}}
```

For `CORNER_SEEN`, `data` = `{"role": "far_corner", "x": 4.9, "y": 0.1}` (in `odom`).

Rejections on the robot: a `CMD` more than **500 ms** after capture (or stamped in the future)
moves nothing and does not count as a live link; an `EVENT` older than **1 s** is ignored; only
tracking events are accepted. The laptop repeats an event while the FSM state does not match what
it sees, so an event lost during a cut is recovered.

Old recordings (before 2026-12-01) use Spanish keys; `software/pc/video_receiver.py`
(`from_legacy`) translates them when they are replayed.

Rules:
- Image in **grey, 640×480, JPEG quality 50**. If latency stays high, drop to 320×240.
- **Latest frame only**: if the socket is busy, the sender drops the old frame. Nothing is queued.
- **No clock synchronisation**: the robot computes the age of a `CMD` as `now − t_capture`
  with its own clock.
- The laptop uses the `odom` pose interpolated at `t_capture` to put the person in the `odom`
  frame, so the robot's motion while the frame travels does not pollute the Kalman filter.
- Depth **never** leaves the robot (except in the optional cloud recording, §15).
- `--record` on the laptop stores frames, odometry and state on disk to replay scenarios offline.

### Active camera per state

| FSM state | Main | Secondary |
|---|---|---|
| FOLLOW, LOST, APPROACH, SIGNAL, DYNAMIC_BLOCKED (phase 1) | D415 at 25 fps | — |
| TURN_AROUND | D415 and C270 at ~12 fps each | — |
| GUIDE, WAIT_PERSON, DONE | C270 at 25 fps | D415 at 3 fps (start corner tag) |

The robot picks the camera from `state.fsm`; the laptop does not ask for it.

## 5. Global state

Immutable `dataclass` (`robot_core/core/state.py`). Each tick produces a new snapshot, which is
logged and sent to the laptop.

| Field | Content |
|---|---|
| `fsm` | current state, previous state, time in state, frozen |
| `authority` | `TRACKING`, `NAVIGATION` or `FSM` |
| `person` | pose and velocity in `odom`, age, role of the tag seen, whether it is predicted |
| `corners` | poses of the start and far corners, which ones have been seen, and phase |
| `safety` | navigation mode (`PASS/LIMIT/STOP/OVERRIDE`), `v_max`, reason |
| `health` | age of the last message from each source, TCP link latency |
| `final_cmd` | applied `(vx, w)` and its source |

## 6. FSM and events

- Processes **emit events**, they never set the state. The FSM decides with its rule table.
- If navigation and tracking events arrive in the same tick, **navigation wins**.
- On-entry actions (voice) are run by the FSM.

States: `FOLLOW, LOST, APPROACH, APPROACH_BLOCKED, SIGNAL, TURN_AROUND, GUIDE,
WAIT_PERSON, DONE, DYNAMIC_BLOCKED`.

Events (`robot_core/core/events.py`):
- Tracking: `PERSON_SEEN`, `PERSON_LOST`, `PERSON_FAR`, `PERSON_NEAR`,
  `CORNER_SEEN(role, pose)`, `PERSON_BEHIND` (the rear camera sees the person behind),
  `PERSON_NOT_BEHIND`.
- Navigation: `DYNAMIC_OBSTACLE`, `OBSTACLE_CLEAR`, `CORNER_LIDAR(pose)`,
  `CORNER_REACHED`, `START_REACHED`, `TURN_COMPLETE`.
- Robot: `LINK_DOWN`, `LINK_OK`.

### Motion authority per state

| State | Who sends `(vx, w)` |
|---|---|
| FOLLOW, LOST | Tracking |
| SIGNAL | FSM (voice; the robot stands still) |
| APPROACH, APPROACH_BLOCKED, TURN_AROUND, GUIDE, WAIT_PERSON, DYNAMIC_BLOCKED | Navigation |
| DONE | nobody (0, 0) |

## 7. Arbiter: two layers

1. **Safety (always active, outside the FSM).** The navigation mode is applied in the same tick:
   - `PASS`: lets through the command of whoever has authority.
   - `LIMIT`: `vx = min(vx, v_max)`.
   - `STOP`: `(0, 0)`.
   - `OVERRIDE`: the navigation `cmd` is used (for example, vector field histogram avoidance towards the person).
2. **Mission (FSM).** The state decides which source has authority (table in §6).

Per-source timeouts of **300 ms**:
- If tracking goes silent, its command becomes `(0, 0)`.
- If navigation goes silent, the robot stops: without a supervisor it does not move.

Resuming after `OBSTACLE_CLEAR`: after **1 s clear**, it returns to the previous state, or to
LOST if the person is no longer seen.

TCP link down:
- After 300 ms the robot stops.
- After 2 s it says "Sin conexión" ("No connection") and the FSM **freezes** the state (it does not jump to LOST).
- When the link comes back, it resumes where it was.

The link's heartbeat is the last valid `CMD`, so a video cut (the laptop stops sending `CMD`) is
treated the same way. Before the laptop connects there is neither voice nor motion. Also, without
odometry younger than 500 ms the arbiter stops the robot.

## 8. Tracking (laptop)

- **Tag dictionary by role** (`software/pc/tags.yaml`). The code uses roles, never bare IDs:
  ```yaml
  roles:
    person_back:   {ids: [0, 4], size: 0.0755, camera: d415}
    person_chest:  {ids: [1, 5], size: 0.0755, camera: c270}
    start_corner:  {ids: [3],    size: 0.141,  camera: d415}
    far_corner:    {ids: [6],    size: 0.140,  camera: d415}
  ```
  At start-up it checks that no ID is in two roles. They are printed with `software/scripts/make_tags.py`.
- **Detection filter**: `hamming == 0` and `decision_margin >= threshold` (the threshold comes from the calibration).
  If several tags of the same role are seen, the one with the best margin wins, except for the person:
  they wear a tag on each leg (IDs 0 and 4) and the **midpoint between the two** is tracked; if one
  hides, the other is corrected with the last separation seen.
- **Kalman filter** of the person in the `odom` frame, constant velocity.
- **FOLLOW**: target distance 0.9 m, maximum 1.5 m (exam rule).
  If the distance exceeds 1.2 m and keeps growing, it says "Más despacio, por favor" ("Slower, please").
- **LOST**:
  1. From 0 to 1.5 s: moves at 50 % towards the predicted position.
  2. From 1.5 s: stops, says "Te perdí, acércate por favor" ("I lost you, please come closer", every 5 s)
     and turns to search **first towards the side the person left by** (100°), then 60° to the other
     side and then alternates ±150°. The side comes from how the heading predicted by the Kalman filter
     was turning when the person was lost; if that is not enough, from the side of the image where they
     were. With evidence, stage 1 already looks 20° beyond the prediction.
  3. Recovers the person with 3 frames in a row, or with a tag less than 1 m from the prediction.
     Says "Te encontré" ("Found you") and returns to FOLLOW.
- **Corner**: `CORNER_SEEN(role, x, y)` when a corner tag (3 frames in a row) is closer than
  1.8 m and the person has been seen at least once. It locks on the first tag (the closest if there
  are two) and reports its position every 0.2 s while it is seen. Which corners are reported:
  `corner.roles` in `tracking.yaml` (for the full exam only `far_corner`). `CORNER_LIDAR` from
  navigation also counts.
- **Person behind** (WAIT_PERSON): `PERSON_BEHIND` when the C270 sees the chest tag (IDs 1 or 5)
  closer than `corner.behind` (1.0 estimated, ~1.6 m real) for 1 s. Calibration
  `20261130_194216`: detected in 100 % of frames up to 2 m; the distance comes out ~1.6 times
  smaller (the printed size of the chest tag still had to be confirmed).
- In phase 2 tracking **only watches** the person from behind (C270) and emits
  `PERSON_FAR`, `PERSON_NEAR` and `PERSON_LOST`.

Implementation details (`software/pc/tracking.py`, parameters in `tracking.yaml`):

- Distances are measured from `base_link` (centre of the wheel axle) to the tag.
- Having never seen the person, `(0, 0)`: it neither moves nor searches. The person is acquired with
  3 frames in a row; the first time the FSM says "Ya estoy listo, te sigo" ("I'm ready, I'll follow you").
- `PERSON_LOST` is declared after **0.4 s** of frames without a tag. A video gap does not count.
- `PERSON_FAR`: more than 1.2 m and growing, or more than 1.5 m. The phrase repeats at most every 5 s.
  `PERSON_NEAR` when dropping below 1.1 m.
- In LOST it does not move forward if the prediction is closer than 0.6 m. The predicted velocity is
  only extrapolated for 1.5 s.
- "Te encontré" plays on **every** return from LOST to FOLLOW, also after a short occlusion.
- It never reverses.

## 9. Navigation (robot)

Contract (pure Python, `software/robot_core/core/navigation.py`):

```python
class Navigation:
    def tick(self, scan, depth, odom, state: GlobalState) -> NavOutput: ...

@dataclass(frozen=True)
class NavOutput:
    mode: Mode               # PASS | LIMIT | STOP | OVERRIDE
    v_max: float | None      # for LIMIT
    cmd: tuple[float, float] | None  # (vx, w) for OVERRIDE or when navigation has the authority
    events: list[Event]
```

To plug in another navigation, change what `make_navigation()` returns. `tick` receives `Scan`,
`Depth` (raw Z16) and `Pose` (the latest one, even if old: check `t_ns`). Navigation state
transitions live in the tables of `core/fsm.py`.

### Corner manoeuvre (`core/manoeuvre.py`)

Spoken phrases are in Spanish; the English meaning is in brackets.

| State | What the robot does | Voice | Leaves with |
|---|---|---|---|
| FOLLOW or LOST | follows or searches for the person | | `CORNER_SEEN` |
| APPROACH | 5 s still; drives to 0.5 m (`base_link` to the tag) and faces it | "Llegamos a la esquina. Hazte a un lado, por favor" [We reached the corner. Please step aside] (repeated after 22 s) | `CORNER_REACHED` |
| SIGNAL | still for 3 s | "Fase uno completa…" [Phase one complete…] | time |
| TURN_AROUND | turns 180° to the left and moves 0.5 m forward (odometry) | | `TURN_COMPLETE` |
| WAIT_PERSON | still, rear camera | "Ponte detrás de mí, por favor" [Please stand behind me] every 6 s | `PERSON_BEHIND` |
| GUIDE | drives the phase 1 route backwards (odometry, loops removed) at 0.15 m/s; within 1 m of the start it raises the D415 rate and, if it sees the arrival tag, stops 0.5 m from it | "Sígueme" [Follow me] | `START_REACHED`; `PERSON_NOT_BEHIND` (2 s without seeing them) → WAIT_PERSON |
| DONE | still | "Llegamos. Fin del recorrido" [We arrived. End of the route] | |

Up to 0.12 m/s and 0.5 rad/s. The 5 s APPROACH wait happens only once: returning from DYNAMIC_BLOCKED does not repeat it.

### Grid and dynamic blocking (`core/social_navigation.py`)

LiDAR grid of 0.10 m cells in a 4×4 m window; static cells (occupied ≥ 1 s outside the corridor)
and dynamic cells (they appear where free space had been seen). In FOLLOW, APPROACH and GUIDE, ≥ 2
dynamic cells in the front corridor (0.6 m × 0.466 m; in FOLLOW it points at the person) emit
`DYNAMIC_OBSTACLE` and STOP → `DYNAMIC_BLOCKED` ("Permiso, por favor" [Excuse me, please] on entry and
after 4 s). It leaves with `OBSTACLE_CLEAR` after 0.5 s of clear corridor, or after 8 s
(`reason: static`, the cells become static); the FSM returns to the previous state and, for safety,
after 10 s. Tracking events are ignored meanwhile.

### Vector field histogram avoidance and GUIDE (`core/social_navigation.py` and `core/vfh.py`)

VFH+ in pure Python on the occupied grid cells (base_link), robot radius 0.163 m + 0.10 m margin.
- **FOLLOW**: ≥ 2 STATIC cells in the corridor towards the person (including those reclassified after 8 s)
  → `OVERRIDE` with the histogram towards `state.person` at ≤ 0.12 m/s; back to `PASS` after 0.5 s without
  static cells in the corridor. Without a fresh person there is no override; with no gap: STOP (the FSM
  stays in FOLLOW).
- **APPROACH**: the same with the corridor towards the corner; the histogram command replaces the
  manoeuvre's (not during the 5 s wait).
- **GUIDE**: the backwards route (`CornerNavigation._guide`, `core/manoeuvre.py`) is still the base. Only if
  there are ≥ 2 STATIC cells in the corridor towards the route point being chased (or towards the route
  point ≥ 1 m ahead, the histogram goal) does it use the histogram at ≤ 0.15 m/s in `PASS` mode; the detour
  lets go of the chased point once it passes it sideways. The route command comes back after 0.5 s without
  static cells in both corridors. No histogram while `fine_tuning` (arrival tag) or with an arrival event:
  only dynamic blocking. Blocking returns to GUIDE without repeating "Sígueme" or restarting the manoeuvre.
  `PERSON_NOT_BEHIND` is ignored in DYNAMIC_BLOCKED (the laptop re-sends it 2 s after returning to GUIDE).
  The route is only recorded in FOLLOW/LOST/APPROACH with a person: the histogram detour stays in it, and
  the way back repeats it instead of hitting the obstacle again.
- A new cell next to a STATIC one is classified STATIC: without this, the edge of a pillar, discovered while
  moving, triggered false `DYNAMIC_OBSTACLE` ("Permiso") in front of any static object.

Later additions (2026-12-01): the way back uses an A-star planner on a map of the whole diagonal
(`core/planner.py`), with an escape zone and the outbound route as fallback when there is no path.

Pending: a virtual scan from the D415 depth (the LiDAR does not see 10 cm boards).

## 10. Calibration (after step 1)

Done from scratch and **on the transmitted image** (grey + JPEG), because compression changes the
detection margin and range. Script `software/pc/calibrate.py` on the laptop, which writes
`calibration/calibration.yaml`:

1. C270 intrinsics with a chessboard. The D415 ones come from the SDK (in `HELLO`).
2. Pose of each camera relative to the robot (`software/src/bringup/config/social_nav.yaml`).
3. For each dictionary ID, at 0.5, 1.0, 1.5 and 2.0 m: distance error, `decision_margin` and detection
   rate. The margin threshold and the maximum reliable distance per tag come from these.
4. `corner_tag_inset` of each corner.

## 11. Work order

1. `cam_streamer` in C++, receiver on the laptop and recording (`--record`). New launch without ROS camera drivers.
2. Camera and tag calibration (§10).
3. `robot_core`: global state, FSM and arbiter.
4. Tracking on the laptop (FOLLOW, LOST, corners, watching in phase 2).
5. Navigation module integration (§9).
6. Scenario matrix (§12), offline and on the robot.

### Work status (2026-11-30)

| Step | Status |
|---|---|
| 1. `cam_streamer`, receiver, `--record` | Done. |
| 2. Calibration | Tags measured (±3 cm on the person tag). **The D415 pose** (`pc/tracking.yaml`) and the C270 pose still had to be measured. |
| 3. `robot_core` | Done: state, FSM (FOLLOW, LOST, corner manoeuvre, dynamic blocking, GUIDE, DONE and freezing; only APPROACH_BLOCKED is a stub), arbiter, TCP control, voice, ROS, `CAM_SELECT`. |
| 4. Tracking on the laptop | FOLLOW, LOST, corners, person behind and `PERSON_NOT_BEHIND` in GUIDE, with `--show`, `--record` and `--replay`. |
| 5. Navigation | Corner manoeuvre, return along the route (GUIDE), grid and dynamic blocking (FOLLOW, APPROACH, GUIDE) and histogram avoidance (FOLLOW, APPROACH and, with new static cells, GUIDE) (§9), tested in kinematic simulation (`tests/test_core_integration.py`; tick of ~0.5-1.6 ms on the laptop with 450 rays). **Missing: the D415 virtual scan.** |
| 6. Scenario matrix | 1 to 6 with synthetic data. |

Verified without the robot (`cd software && pc/.venv/bin/python -m pytest`): FSM, arbiter, link,
tracking with synthetic data and the full loop over TCP with a drawn camera.

Verified on the Pi with `--dry-run`, robot on the floor and no person: STATE at 20 Hz, 25 fps,
capture→`CMD` median 29 ms (p95 40 ms), cmd `(0, 0)`, `cmd_vel` without publishers,
`robot_core` ~22 % of one core.

Open warnings at that point:

1. **Speaker: the robot no longer plays audio.** Each phrase on the Pi could cause a USB over-current
   and bring down the cameras, LiDAR and base (18:54 and 20:02 on 2026-11-30; the second during a trial,
   with the wheels still). Phrases travel in the STATE and play on the laptop (`pc/pc_voice.py`).
2. After that USB drop, `cam_streamer` reopened the C270 within a minute but there was no sign it
   recovered the D415. Restart with `v2.sh start`.
3. The driver installed on the Pi has `max_linear: 0.21`, not 0.19 (§2). `robot_core` and the laptop saturate at 0.19.
4. The person tag (7.55 cm) is detected up to ~2.2 m.

First test on the robot (recording `e1_1130_190609`): it followed well; when it lost the person it
searched on the wrong side because the estimate jumped between the tags on the two legs (73 switches in
37 s). Fixed with leg fusion and directed search (§8): replaying the recording it now picks the right
side and the position noise drops from 8.7 to 2.2 cm (p95). Then tested on the robot
(`e4_1130_191911`): tracking validated.

## 12. Validation matrix

Each scenario is tested offline (replayed recording on the laptop) and on the robot.

1. Person walking straight at 0.5 m/s.
2. Person turning 90°.
3. Short occlusion (under 1.5 s) by another person.
4. Long occlusion (over 1.5 s): search and voice.
5. Person too fast (over 1.2 m): "Más despacio" voice.
6. Wi-Fi cut of 1 s and of 5 s.
7. Far corner tag visible far away and closer than 1.8 m.
8. Another person without a tag crossing.

## 13. Out of scope

- Neural networks on the real robot: the neural architecture is validated in simulation
  (`docs/neural_architecture.md`); running it on the robot is future work.
- Raising the driver's 0.19 m/s limit.
- Visual signal with hardware: the corner signal is by voice.

## 14. Services on the Pi

| Service | Decision |
|---|---|
| `wallens.service` (driver, IMU, battery, LiDAR, extended Kalman filter, `freno_lidar`, fixed TFs) | Always used. Pinned to cores 0 and 1. |
| `social-nav.service` (v1 launch with ROS camera drivers) | Replaced by `social-nav-v2` (`cam_streamer` + `robot_core`). Kept as a fallback. |
| `social-nav-v2.target` (`cam-streamer`, `robot-core`) | **User** services (`software/systemd/user`, no root), cores 2 and 3. They never start on their own: `software/scripts/v2.sh start\|stop`. |
| `wallens-mision.service` (fruit mission) | Not used. |
| `cam_streamer` | Cores 2 and 3 (`taskset -c 2,3`). |

Ubuntu services switched off with `software/scripts/pi-services.sh`
(and restored with `pi-services.sh revert`):
- Automatic updates (`unattended-upgrades`, `apt-daily*`, `fwupd-refresh`, `update-notifier*`, `motd-news`, `man-db`).
- Unused services: snapd, open-vm-tools, multipath, iSCSI, LVM, udisks2, apport, pollinate,
  ubuntu-advantage and lttng.
- ModemManager is masked because it probes the robot's USB serial ports.

`cloud-init` was already disabled. `ufw` is installed with the firewall off.

### `cam_streamer` measurement on the Pi (2026-11-30)

- D415 at 25 fps: **~24.5 fps** received on the laptop, mean JPEG of **~23.5 KB**, ~18 % of one core and 30 MB of RAM.
- C270: **~24.8 fps** with JPEGs of ~12 KB.
- `CAM_SELECT` works. The mask sets which cameras are sent: GUIDE needs `mask=3` (D415 at 3 fps, C270 at 25 fps).

## 15. 3D cloud recording (2026-12-01)

`robot_core --record-cloud DIR` stores the D415 depth on the Pi (`robot_core/cloud_recorder.py`) in a
separate thread that drops frames instead of slowing the control loop. `software/scripts/v2.sh fetch-cloud`
copies it to the laptop and `software/pc/cloud_video.py` builds the point-cloud video (see the root README).
