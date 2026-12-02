# Test: AprilTag 3 vs. centroid

Compares the two detection methods **on the same images** and saves everything automatically.

| Method | How it works | What it gives |
|---|---|---|
| **AprilTag 3** (the one the robot uses) | Looks for quadrilaterals, reads the inner code and computes the pose from the 4 corners and the size | Tag ID, distance and angle |
| **Centroid** (`centroid_detector.py`) | Otsu threshold → dark blobs → keeps the largest square blob → centroid and apparent size | Distance and angle, **no ID** |

The code: `software/src/perception/perception/centroid_detector.py`,
`software/src/bringup/bringup/detector_compare.py` (computations) and
`software/src/bringup/bringup/compare_detectors.py` (the program).

## How to run it

**On the Pi** (with the cameras on, as in the camera test):

```bash
source ~/wallens/scripts/ros-env.sh
ros2 run bringup compare_detectors --source front     # D415;  --source rear for the C270
```

**On the laptop without ROS**, with a camera plugged in over USB (0 = first camera):

```bash
cd ~/depth-social-nav-robot/software
PYTHONPATH=src/perception:src/bringup ../.venv/bin/python -m bringup.compare_detectors --camera 0 --fovy 42 --show
```

`--show` opens a window with what each method detects (green = AprilTag, red = centroid).
`--frames 60` changes how many images are taken per station.

## Stations (≈ 10 min)

Stick the tag on a box or chair, at camera height, facing it. Measure with the tape
**from the lens**: distance forward and, if you shift it, how far to the side (+ left, − right).
Type each line at `station>` and do not move anything until it finishes (a few seconds).

| # | Type | What it tests |
|---|---|---|
| 1-6 | `0.5`, `1`, `1.5`, `2`, `3`, `4` | Range and distance error |
| 7-8 | `2 0.5 left side`, `2 -0.5 right side` | Angle |
| 9 | `1.5 0 rotated 45` | Tag rotated 45° relative to the camera |
| 10 | `1.5 0 covered` | A hand covering one corner of the tag |
| 11 | `2 0 low light` | Lights off or blinds closed |
| 12 | `none` | No tag, empty scene |
| 13 | `none black backpack` | No tag, with a dark object (backpack, screen) |
| 14 | `none person dark clothes` | No tag, a person in dark clothes |
| 15 | `2 0 with dark object` | The tag **and** a larger dark object next to it |

`r` shows the table so far; `q` quits. If you get a station wrong, type a note saying so
(for example repeat it with `1.5 0 repeated`) and discard it when analysing.

## What is saved

In `~/detection/compare_<date>/`:

- `frames.csv`: one row per image and method (detected, ID, distance, angle, centroid in pixels, time in ms).
- `summary.csv` and `summary.txt`: one row per station and method, and the final table.
- `stNN.jpg`: one image per station with both detections drawn (useful for the report).

To bring it from the Pi to the laptop: `scp -r wallens@<ip>:~/detection ~/`

## How to decide

| Column | Meaning | Better |
|---|---|---|
| `detected (tag)` | % of images with the tag in view where it found it | high |
| `false det. (no tag)` | % of images **without** a tag where it said there was one | 0 % |
| `dist err` | mean distance error against the tape | low |
| `jitter` | how much the distance jumps between images with everything still | low |
| `angle err` | mean angle error | low |
| `time` | ms per image on the machine where it ran (run it on the Pi and on the laptop) | low |
| `ambig %` | (centroid) images with more than one dark square candidate | 0 % |

The centroid is much faster, but it **has no ID**: it cannot tell the back tag from the chest tag
or the corners, and any dark square can be taken for the tag. Stations 13-15 show how much that
matters in the real room. Both methods found the tag 4 of 4 times in simulation; the robot kept
AprilTag 3 because the roles (back, chest, corners) need the ID.
