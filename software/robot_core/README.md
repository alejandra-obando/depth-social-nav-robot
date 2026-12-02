# robot_core

The robot process (Python, [`docs/architecture_v2.md`](../../docs/architecture_v2.md) §3 to §7): global state,
FSM, arbiter, voice and the control channel with the PC. `core/` is pure Python, without ROS.

| File | What it does |
|---|---|
| `core/state.py`, `core/events.py` | `GlobalState`, states, authority, events |
| `core/fsm.py` | rule table and timers; camera selection per state |
| `core/arbiter.py` | two layers, 300 ms timeouts, limits 0.19 m/s and 1 rad/s |
| `core/navigation.py` | **interface that navigation implements** (today `SocialNavigation`) |
| `core/manoeuvre.py` | reach the corner, turn around, wait for the person and drive the same route back |
| `core/social_navigation.py` | local LiDAR grid, dynamic blocking ("excuse me"), VFH avoidance, map of the diagonal |
| `core/planner.py` | global map and A* path back to the start corner |
| `core/vfh.py` | VFH+ polar histogram, pure Python |
| `core/engine.py` | one tick: link, navigation, FSM, arbiter |
| `server.py`, `protocol.py` | TCP 5601 (twin of `pc/protocol.py`) |
| `voice.py`, `cameras.py` | phrase names (played on the PC, never on the robot); `CAM_SELECT` and depth over the `cam_streamer` socket |
| `cloud_recorder.py` | records depth + pose + LiDAR on the Pi for the point-cloud video (`pc/cloud_video.py`) |
| `ros_adapter.py`, `sim_adapter.py` | ROS (`odometry/filtered`, `scan`, `cmd_vel`) or a simulated robot |

```bash
cd software && pc/.venv/bin/python -m pytest                      # tests (no robot needed)
cd software && pc/.venv/bin/python -m robot_core --no-ros         # simulated robot on the PC
```

On the Pi it is started by the user service `robot-core` (`software/scripts/v2.sh start`).

## Plugging in another navigation

Change what `make_navigation()` returns in `core/navigation.py`. Transitions of the states that are
still stubs are added to the `RULES` and `TIMERS` tables in `core/fsm.py`.
