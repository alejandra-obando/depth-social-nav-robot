# Field trials with Wallens (A–D protocol)

Protocol used on 2026-11-30 for the first physical trials of the integrated software (ROS layer in
`software/src`). The final v2 system was then tested with `software/scripts/run_test.sh`; this folder keeps
the protocol, the scripts and the written evidence of those first trials.

| File | Content |
|---|---|
| [`plan.md`](plan.md) | Order of the physical trials, set-up, pass criteria, limits and when to abort |
| [`evidence.md`](evidence.md) | What was integrated and what evidence existed on 2026-11-30 |
| [`diagnosis_B_2026-11-30.md`](diagnosis_B_2026-11-30.md) | Tracking latency diagnosis before trial B on the real robot |
| `trial.sh` | Builds the current commit on the Pi and runs one trial, copying its data back |
| `review.py` | Exports a bag's timeline to CSV, leaving the MCAP untouched |
| `runs/` | Raw data of each trial (local only, excluded from Git) |

The laptop copies and reviews. The Pi runs both tasks, the base brake and rosbag2. The depth camera is
mandatory in these runs. Use the network allowed at the venue and this laptop's SSH alias for the robot.

## Prepare an identifiable version

Robot immobilised, operator next to the battery switch. Check that the sensor is firmly mounted, that the
wheels and footprint match the set-up without the gripper, and that power can be cut. Clear the path. From
the laptop:

```bash
git status -sb
ssh wallens 'hostname; systemctl is-active wallens social-nav; df -h ~'
robot_tests/trial.sh prepare
```

Expected: hostname `wallens`, base active, social mission inactive and free space for the bag. Stop any
mission, Nav2 or teleoperator sending velocities beforehand. The preparer tests the code, sends the Git tree
of the commit and builds the four packages in `~/parcial_releases/<SHA>/`. Every run loads that overlay on
top of Wallens. The installation and previous recordings stay where they were. On another laptop, set up
Python with `uv venv .venv && uv pip install -r simulation/requirements.txt rosbags pyyaml`.

## Run A

1. Mark the start and a line 15 cm from the face of a wide, tall box that crosses the LD19 plane. Put the
   face 0.70 m from the initial front edge, centred. The maximum requested advance is 1 m. Measure and write
   down the side clearance and the real distance. Keep the switch reachable from one side.
2. Open a second terminal for stopping, connect and leave the last command ready to run on any anomaly.

```bash
ssh wallens
source ~/wallens/scripts/ros-env.sh
ros2 topic pub --once --qos-durability transient_local /parada std_msgs/msg/Bool '{data: true}'
```

(`/parada` is the stop topic of the base robot, which lives in another repository.)

3. First run it dry from the laptop. Enter the venue and set-up. After pressing Enter, show the free floor
   and then the box ahead at 0.20 m or less from the edge. The script prints intention, decision and
   distances. Dry, the controller's only output is `/cmd_vel_dry`. Check: wheels still, free stretch with a
   positive intention and the command capped at 0.05, and `obstacle` with both components at zero when the
   box comes close. If the stop was tested, keep it on until the track is clear and the command ends. With
   the operator's permission, publish `false` with the same command on the Pi before the next run.

```bash
robot_tests/trial.sh A dry
```

4. Confirm the mounting points and the plan's criteria. Put the box back on its original mark. Start the
   capture and the real launch with the next command. Motion needs confirmation with Enter after recording
   venue and set-up. Ctrl+C aborts; the command also expires if it is not renewed for 0.25 s. On unexpected
   motion, use the prepared stop or the switch immediately. Keep the box fixed for the rest of the command.

```bash
robot_tests/trial.sh A real
```

5. The run ends after at most 20 s of command. It stops renewing the permission, records one more second,
   closes the launch and the bag, and copies the folder to the laptop. To mark an observation as it happens
   (auxiliary terminal on the Pi with the ROS environment loaded):

```bash
ros2 topic pub --once /social_nav/event std_msgs/msg/String "{data: 'box on the mark'}"
```

## Open and decide

The command prints the exact path at the start. On the laptop it is
`robot_tests/runs/<UTC_with_nanoseconds>_<case>_<dry_or_real>/` and on the Pi `~/social_nav_trials/<same_id>/`.
If SSH drops, stop physically as needed, keep the partial folder and recover it with
`scp -r wallens:social_nav_trials/ID/. robot_tests/runs/ID/`, replacing ID with the printed one. From the
worktree root:

```bash
RUN=$(ls -dt robot_tests/runs/*_A_real | head -1)
.venv/bin/python robot_tests/review.py "$RUN/bag"
less -S "$RUN/bag_timeline.csv"
nano "$RUN/trial.json"
```

Runs recorded on 2026-11-30 used Spanish names (`*_seco`, `corrida.json`, `bag_cronologia.csv`,
`eventos.jsonl`, `captura.log`); they are kept as they were recorded.

Check that RUN matches the printed ID. `bag/` holds the original MCAP and its index. The YAML files are the
effective parameter dumps per node. The launch/capture logs and the events stay next to the manifest. Use
`bag_ns` as the common axis: find the event, the decision (acquisition stamps, camera, person, intention,
minimum distances to the edge, reason and command), the brake output and the speed change in odometry. A
minimum close to 100 m means there were no points in the corridor. The bag keeps the full scan. To limit the
load on the Pi, depth is recorded as a processed reading inside the decision. In B–D also check every
tracking message. In A the person topic is empty by design. Optional video helps to check marks and wheel
slip. Without an external measurement, odometry does not certify the distance to the obstacle or the
separation during an occlusion.

Write down in `trial.json` the event times, minimum measured distance, maxima, result (passed / failed /
aborted), reason, fix and next case. In `video`, write the path or link if it was recorded. If the data is
incomplete, leave it pending. Raw data stays local and out of Git.
