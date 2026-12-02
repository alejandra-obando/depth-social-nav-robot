# Tracking diagnosis before trial B on the real robot

Run `20261130T152800897177597Z_B_real`, revision `4bfcd81`.
Measured over SSH on the Pi for about 15 useful seconds, with a team member standing still, AprilTag ID 0
visible at a measured 1 m and the robot waiting for the enabling Enter. The first 2 s (discovery) were
discarded. All 300 decisions recorded `intent_timeout` and command [0, 0].

| Signal | Result |
|---|---|
| D415, `color/camera_info` stamps | 223 samples. Median interval 67.2 ms, maximum 67.2 ms. |
| D415, `depth/camera_info` stamps | 90 samples. Median interval 166.7 ms, maximum 166.7 ms. |
| Front tracker | 108 messages, 103 valid, 5 expired and zero `lost`. |
| Valid detections | Median interval between stamps 134.4 ms, maximum 201.6 ms. Maximum interval between receptions 245.5 ms. |
| Age of valid detections on arrival | Median 110.1 ms, maximum 156.1 ms, from the frame stamp to the diagnostic subscriber on the Pi. |
| Age of the last person stamp at decision time | Median 184.0 ms and maximum 334.6 ms. 24 of 300 decisions exceeded 250 ms and were marked `stale`. |

During this window the metadata stamps of both cameras arrived at a regular rate. Metadata is a reference for
the rate; it does not directly measure the delivery of every image to the tracker. The evidence points to the
interval and latency of the tracking stream, with valid detections ageing between updates. This capture cannot
split the delay between image delivery, frame selection and AprilTag processing.

B with motion stays pending. Next check with the robot immobilised: measure image reception, detector start
and end, and tracker publication times on the same clock. Keep the 250 ms expiry while finding where the delay
builds up.

The v2 architecture agreed the same day (`docs/architecture_v2.md`) moves tag detection to the laptop,
with the cameras streamed by `cam_streamer` (C++) outside ROS.

Raw local samples:
`robot_tests/runs/20261130T152800897177597Z_B_real/diagnostico_previo.json`.
