# cam_streamer

Owner of the robot's cameras (C++17, no ROS, no OpenCV). Protocol in `protocol.h`
(mirrored in `software/pc/protocol.py`); contract in `docs/architecture_v2.md` §4.

- D415 (librealsense2): colour 640x480 YUYV 30 fps (Y plane) + depth 424x240 Z16 6 fps.
- C270 (V4L2 mmap, `/dev/cam_rear`): 640x480 YUYV 30 fps (Y plane). Only opened while `CAM_SELECT` asks for it
  (bit 1 of the mask); in phase 1 it stays off and, when requested, takes a moment to deliver the first frame.
- Grey JPEG with libjpeg-turbo (classic libjpeg API), quality 50 by default.
- Video: TCP 5600, one client (a new connection replaces the previous one); HELLO + FRAME, only the latest frame.
- Local: Unix socket `/tmp/cam_streamer.sock`; sends DEPTH, receives CAM_SELECT. Without CAM_SELECT: D415 at 25 fps.

## Dependencies (apt)

    sudo apt install g++ cmake libjpeg-turbo8-dev   # (libjpeg-dev also works)
    # librealsense2 on the Pi comes from ROS Jazzy (/opt/ros/jazzy); otherwise librealsense2-dev

## Build

    source /opt/ros/jazzy/setup.bash          # or -DCMAKE_PREFIX_PATH=/opt/ros/jazzy
    cmake -S software/cam_streamer -B build/cam_streamer -DCMAKE_BUILD_TYPE=Release
    cmake --build build/cam_streamer -j4

PC-only tests without librealsense2: `-DCAM_STREAMER_NO_REALSENSE=ON`.

## Run

    source /opt/ros/jazzy/setup.bash          # puts librealsense2 in LD_LIBRARY_PATH
    build/cam_streamer/cam_streamer [--port 5600] [--socket /tmp/cam_streamer.sock]
        [--quality 50] [--half] [--c270-dev /dev/cam_rear] [--c270-intrinsics c270.yaml]
        [--synthetic]

- `--half`: decimates the Y plane 2x2 to 320x240 (the HELLO already reports the scaled size and intrinsics).
- `--c270-intrinsics`: YAML or JSON with `fx`, `fy`, `cx`, `cy` (and optionally `width`, `height`); if missing, the HELLO carries nulls.
- `--synthetic`: fake cameras (gradient) to test without hardware.
- Every 5 s it prints to stderr the fps sent and the mean JPEG size per camera. Ctrl+C / SIGTERM close cleanly.
- `t_capture_ns` is CLOCK_MONOTONIC; D415: instant the frame arrives in the process; C270: driver stamp.
- `frame_id` counts captured frames, so the jumps reflect the decimation.

Receiver on the PC: `python3 software/pc/video_receiver.py <ip> [--show] [--record dir]`.
