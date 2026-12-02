# Integration and evidence as of 30 November 2026

The exam repository is `CORTE3_EXAMEN_FINAL/depth-social-nav-robot`. Mar's working copy was still at
`mar@e31ce7e` with local changes. The sibling worktree `main-robot` held the integrated main.

| Source | What was integrated and scope |
|---|---|
| `origin/mar@b4cbc61` on top of `origin/main@e36065c` | Fast-forward history, with AprilTag cameras, Kalman filter, vector field histogram, phases and corners, simulation, calibration and utilities. The detector comparison is a diagnostic. The centroid has no identity; the running detector is still AprilTag. |
| `origin/feat/map@9c58efb`, Andrés Felipe Medina Díaz | Merge `d85b4cf`. His own commit adds bag reading, point cloud, trajectory and replay on the laptop. Conventional navigation is in the shared history. The visualisation has no velocity publishers. `EDISCOORP@1a79473` adds a model variant, already represented in Mar's history. |
| Mar's local tree | `0f4d934` brings back APPROACH_BLOCKED and its regression test, camera poses, instructions and the Pi locator. The operator's note on step 11 is also recovered. The hotspot, the second experimental centroid implementation and the simulation/network tweaks stayed available in the original checkout. They are not credited as components tested on the robot. |
| Integrated deployment | `73a78b5` splits tracking and navigation. Tracking emits per image the ID/camera, acquisition stamp, validity, distance and intention. Navigation checks expiry, corridor and stop, and publishes the only Twist towards the brake. A tracking failure stops authorising motion in person-dependent modes. In A that node is not needed. |

## Physical originals and review copies

The two workspace repositories, the base repo `PARCIAL2/Wallens_neuro`, the laptop home (including Downloads,
Documents and Videos) and the project scratchpads in /tmp were searched. The source of the bags was the home of
the authenticated Pi `wallens`. On 30/11 files, parameters and graph were read over SSH. The base service was
active and the social controller inactive. The local folder `robot_tests/runs/historico/` keeps the relative
names of the copies. Locations starting with ~ in the table are on the Pi. The software commit, exact venue,
set-up dimensions and video of those takes are unknown unless stated.

| Source | Recovered evidence | Limit |
|---|---|---|
| `~/calib/calib_20261129_1007.csv` | Original copied. SHA-256 `28348fb6a4606ac85eac84828c20dbe6f1ca7212381cd1dfa2e3638f6a2b1eff`. 18 straight runs with tape. `docs/calibration/` has the cleaned version with one sign fixed and two LiDAR readings discarded. | Real/odom ≈ 1.034. Radius 0.0372 m proposed and pending. The driver was not changed. Turns not calibrated with tape. |
| `~/muestra_mapa_01` | Bag copied and opened with `visualization.replay --no-view`: 136 depth images, 120 paired with LiDAR. Floor fitted at 9.4 cm and +0.6°; median LiDAR–cloud 4.6 cm. | Robot still. The integrated YAML uses 9.5 cm and +0.4°. Confirm the current mount. |
| `~/recorrido_121158` | MCAP copied. On the bag clock, command 0.10 m/s at 1795972347082349954 ns, same safe value 27.45 ms later, odometry 0.0182 m/s at +246.29 ms. 422 commands, 709 safe outputs, 912 odometry messages. | Shows motion traceability. Does not measure maximum delay, physical braking or avoidance. |
| `~/pruebas_social_nav/vuelta_id0_20261129_{155027,160313}` | First take copied (0 commands recorded). In the second, 3514 commands, 6124 safe outputs and 4688 odometry messages; 3.20 m excursion from the start. FOLLOW/LOST alternations. | Step 11 passed by operator observation on 29/11: five recoveries, at most 2.49 s between them, last loss 11.9 s until stopped, no separation measurement during the occlusion. That step 11 segment has not been unambiguously identified within the bags. |
| `~/pruebas_social_nav/curva_anticipada_20261129_161610`, `curva_v2_20261129_164651`, `curva_v2_filtrada_20261129_165052` | Metadata copied. 565, 8 and 2325 commands respectively. The last one reaches 3.16 m by odometry and ends in LOST. For these three, the two ID0 runs and `recorrido`, a chronological extract was kept in `historico/extracto.jsonl.gz` (take name, bag ns, topic, value). | Experimental configurations with unknown commit. They do not certify avoidance or guiding. The large full MCAPs stay on the Pi. |
| Other takes | Metadata of `~/muestra_mov_165334`, `~/muestra_bn_111200`, `~/recursos_B_102733`, `~/pruebas_claude_105047/bag_{B,C_sin_color,D_sin_c270}` and A/B load measurements. | Attribution and CPU limits in `visualization/README.md`. The Pi also has MCAPs without metadata next to `~/bags/p2_c1` and in `curva_anticipada_20261129_{161754,161921}`, `curva_v2_filtrada_20261129_165047`. Kept at the source, not reindexed. |

(The Pi folder and take names above are the original, Spanish ones.)

No traces were found with a verifiable set-up and result for autonomous navigation in front of a box, tracking
with a blocked path, straight guiding with the person behind or a controlled crossing. A–D were still pending.
The extended rubric measures 1.50 m from the outer edge and asks for a visual signal at the end of the first
phase. A voice alert alone leaves that requirement pending.

## Checked configuration

The installed copy at `~/ros_ws/install/bringup/share/bringup/config/social_nav.yaml` matches by SHA the source
in `~/social_nav` (a50e6aed0657b8e3a34d6d3f543abd949fde0e4186a8c84eeaef6ea7af1df0b6). Its parameters, compared
key by key, match the integrated YAML; only comments differ. There was no proof of which Git SHA produced that
executable. The previous copy is in `historico/instalado_antes.yaml`. The active base confirmed a 10-vertex
footprint without the gripper, `stop_distance=0.15`, `require_scan=true`, a 0.25 s command watchdog in brake and
driver and a 200 ms bus watchdog. The graph showed zero publishers on /cmd_vel before the launch, a single brake
on /cmd_vel_safe and the driver subscribed to that topic.

## Local verification

- `(cd software/src && ../../.venv/bin/python -m pytest -q)`: 53 passed. Includes both components at zero despite a
  positive intention, input loss, limits and blocked corner. The native shutdown of pupil-apriltags was fixed after
  a SIGSEGV on pytest exit.
- `.venv/bin/python -m pytest -q visualization`: 16 passed. Reproducible real replay with
  `.venv/bin/python -m visualization.replay robot_tests/runs/historico/muestra_mapa_01 --no-view`.
- `MUJOCO_GL=egl .venv/bin/python -m simulation.run_conventional --scenario full --seed 0`: both phases complete in
  112.3 simulated seconds, maximum separation 1.40 m, six losses in phase 1, zero contacts. Validates Mar's
  Navigator; communication, freshness control and the trial profile were checked separately in Jazzy.
- Isolated Jazzy container without devices: colcon built the four packages; normal launch with
  `cameras:=false dry_run:=true mode:=follow`. Synthetic inputs gave capped forward motion and zero on both axes
  for obstacle, stop, command expiry, scan, depth, odometry and lost/expired person. The robot graph was checked
  separately by reading it.
- Capture rehearsal with a synthetic base: bounded 20 s command, expiry, MCAP closing and offline reading. 3531
  messages, 515 decisions, 516 commands and 516 safe outputs; synthetic odometry still. Physical times were to be
  measured on the floor.
- In the same launch with monochrome images of synthetic tags and the real AprilTag detector, visible ID 0 gave
  capped forward motion. Hiding it or cutting the images brought both components to zero and showing it again
  allowed motion. For the rear ID 1 the guide moved forward at 0.798 m from the centre, waited at 1.523 and
  1.089 m and resumed at 0.798 m. It also waited when it lost it. These distances are estimates from the test
  images.
- The SIGHUP abort MCAP with `dry_run:=true` was also opened. The manifest was marked aborted, with the dry command
  at zero 44.8 ms after the event and zero for the rest of the recording. In the normal-end rehearsal a safe zero
  was seen at +8.8 ms. Both synthetic bags and the derived CSVs are in `robot_tests/runs/verificacion_local/`.
