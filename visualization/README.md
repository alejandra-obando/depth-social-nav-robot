# Visualization

3-D map of a run, built and drawn **on the laptop** with [Rerun](https://rerun.io): the D415 cloud, the LD19
LiDAR in orange, the robot's trajectory and the accumulated map. This folder only imports the geometry of
`software/` and reads its camera poses; it changes nothing there.

It works on **recordings** (ROS 2 bags) and on the simulation. **It is not a live view yet.** Recording is the
only part that runs on the Pi, and it costs CPU there (see [Cost of recording](#cost-of-recording-on-the-pi)).

## Install

From the repository root (ROS is not needed on the laptop):

```bash
python -m venv .venv
.venv/bin/pip install -r simulation/requirements.txt -r visualization/requirements.txt
```

## Files

| File | Contents |
|------|----------|
| `bag.py` | Reads a recording without ROS and matches depth, image, LiDAR and odometry by the time in their header |
| `cloud.py` | Geometry: depth image and LiDAR scan -> 3-D points, colour from the colour camera, accumulated map, floor fit and alignment checks |
| `rerun_view.py` | What Rerun draws, and its panels |
| `replay.py` | Builds the map of a recording and prints a report |
| `sim_frame.py` | One simulated frame (no robot needed) |
| `test_cloud.py`, `test_replay.py` | `.venv/bin/python -m pytest visualization` |

All points are in the **floor frame** of the robot: x forward, y left, z up from the floor, origin below the
middle of the wheel axle. It is the convention of the camera poses in
`software/src/bringup/config/social_nav.yaml`, and not that of `base_link`, which is above the floor.

## Map of a recording

`../my_recording` is the folder of the recording (the one with `metadata.yaml`). Keep recordings outside the
repository: they are big.

```bash
.venv/bin/python -m visualization.replay ../my_recording                    # opens the Rerun viewer
.venv/bin/python -m visualization.replay ../my_recording --save --png       # files in visualization/results/
.venv/bin/rerun visualization/results/my_recording.rrd                      # open a saved map
```

In the viewer, drag the time line `tiempo` to the start and press play.

| Option | Effect |
|--------|--------|
| `--save` | Writes a `.rrd` file instead of opening the viewer |
| `--png` | Also writes a top and side view of the final map |
| `--no-view` | No Rerun: only the report (and the PNG) |
| `--fitted-camera` | Uses the height and tilt of the depth camera fitted to the floor instead of the YAML ones. Adds `_fitted` to the file names. The YAML is not changed. **Say so when showing such a map** |
| `--detail` | Every depth pixel, 1 cm cells seen in 2 images or more, smaller dots. Adds `_detail`. Looks more continuous, but bigger and not more accurate |
| `--voxel` | Cell of the accumulated map [m] (default 0.025). `--detail` sets its own |

By default the accumulated map has 2.5 cm cells seen in 3 images or more, from 1 of every 4 depth pixels. A cell
keeps its colour when it is later seen outside the colour image. Points never seen by the colour camera are
grey: its view is narrower than that of the depth camera. People and things that move leave trails.

### What to record

Needed: `d415/depth/image_rect_raw`, `d415/depth/camera_info` and, for the LiDAR and the trajectory, `scan` and
`odometry/filtered`. The prefix does not matter: the launch file of the robot publishes `/d415/...`, and the
camera node started by hand with `ros2 run` publishes `/camera/d415/...`.

For colour, add `d415/color/image_raw/compressed` (package `compressed_image_transport` on the Pi),
`d415/color/camera_info` and `d415/extrinsics/depth_to_color`. On the Pi:

```bash
source ~/wallens/scripts/ros-env.sh
D=$(ros2 topic list | grep 'd415/depth/image_rect_raw$' | head -1); P=${D%/depth/image_rect_raw}
echo "$P"        # /d415 or /camera/d415; if empty, the camera is not running: stop here
ros2 bag record -o my_recording \
  $P/depth/image_rect_raw $P/depth/camera_info \
  $P/color/image_raw/compressed $P/color/camera_info $P/extrinsics/depth_to_color \
  /scan /odometry/filtered
# Ctrl+C to stop, then: ros2 bag info my_recording
```

**Black and white:** a recording with `d415/infra1/image_rect_raw` and `d415/infra1/camera_info` instead of
colour gives a grey map (start the camera with `-p enable_color:=false -p enable_infra1:=true`). The infrared
image is the viewpoint of the depth, is brightened for display and shows the dots of the D415 projector. **Not
for use with the controller**, which needs the colour image to detect the tags.

The C270 can be recorded, but the viewer does not show it yet.

## One simulated frame

```bash
.venv/bin/python -m visualization.sim_frame                   # opens the Rerun viewer
.venv/bin/python -m visualization.sim_frame --save            # results/sim_frame.rrd
.venv/bin/python -m visualization.sim_frame --png --no-view   # top and side view as an image
```

A corner of the simulated room with walls, a briefcase, the person's legs and a 10 cm stack, which only the
depth camera sees. The cloud is coloured by height. In this scene the LiDAR points inside the depth image are
all within 5 cm of the cloud (median 0.3 cm).

## The two checks

- **LiDAR to cloud:** horizontal distance from the LiDAR points that fall inside the depth image to the slice of
  the cloud at the LiDAR height (0.163 m, from the TF of the base robot). Being horizontal, it barely sees an
  error of camera height or tilt. It needs large fixed surfaces in front, within 3 m.
- **Floor:** the floor must come out at z = 0. On a recording, a plane is fitted to the floor points, which
  gives the height and tilt of the depth camera. It assumes the floor is flat and the robot level.

## Results with the real robot (2026-11-28 and 29)

### Camera pose: to be checked on the robot

| Depth camera | Height | Tilt up |
|--------------|--------|---------|
| `social_nav.yaml` | 7.2 cm | 4.8 deg |
| Fitted to the floor, several recordings in the same lab | 9.4 to 9.6 cm | 0.3 to 0.6 deg |

With the YAML pose, the robot's own `DepthObstacles` took floor points of the first recording as obstacles:
69 % of those at 0.9-1.2 m and 100 % at 1.2-2.0 m. With the fitted pose, 0 % (on the recording it was fitted
on). **Measure the height with a tape and check the depth camera with a clear floor** (step 7 of
`docs/robot_test_plan.md`) before relying on the controller. The same values are the defaults of
`social_nav_node.py`. The colour camera is in the same D415, so its pose should be checked too.

In the simulation there is a related difference: `depth_camera.z` is 0.072 and the camera of the MuJoCo model is
at 0.098. With the YAML value the 10 cm stack reaches 7.5 cm. `simulation/run_conventional.py` takes the pose
from the model, so it does not test the YAML value.

### LiDAR and cloud: still open

| Recording | Median LiDAR to cloud |
|-----------|-----------------------|
| Robot standing still, first recording | 3.9 cm (YAML pose), 4.7 cm (fitted) |
| Turn in place | 6.1 cm (YAML), 5.6 cm (fitted) |
| Drive and turn | 5.7 cm (fitted) |
| Open part of the lab, mostly thin chair legs within 3 m | 12 to 25 cm: not conclusive |

Much worse than in the simulation, and the cause is not known. Next: record in front of a wall or a big box,
1 to 2 m away.

### Motion

- **Turn in place** (about 193 deg by odometry): the LiDAR scans before and after, placed with the odometry, were
  1.7 cm apart (median; a one-off analysis, not part of `replay.py`).
- **Drive and turn:** 150.4 cm and 91.2 deg by odometry, then part of a last 20 cm leg. The trajectory and the
  accumulated map show it. Distances were not checked with a tape.

## Cost of recording on the Pi

Robot standing still, controller in `dry_run`, no tags in view, 60 s of CPU measurement per case:

| Case | Total CPU | Controller (`cmd_vel_dry`, target about 20 Hz) |
|------|-----------|------------------------------------------------|
| No recording (first and last) | 72.8 % and 68.4 % | 19.5 and 19.9 Hz |
| Recording D415 depth and colour, C270, LiDAR, odometry | 85.2 % | 15.6 Hz |
| Same without D415 colour | 80.6 % | 18.3 Hz |
| Same without the C270 | 74.4 % | not valid |

**Provisional.** Ubuntu's automatic updates installed packages during the test and restarted the `wallens`
service during the case without the C270; a calibration program was also open. Temperature stayed at or below
55.5 C with `throttled=0x0`. To be repeated with automatic updates off.

**Before the exam:** those automatic updates can restart the base service in the middle of a run (the likely
cause of the restart seen here: it came just after a library update). The odometry then starts again from zero.

## Not done yet

- Detecting the tags: a green box on the person, and the start and far corners (IDs 2 and 3).
- Boxes on other people (how to recognise them is not decided).
- The C270 panel.
- A full round trip, the video for the presentation and the slides.
- Live view.
