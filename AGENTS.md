# Working on the exam robot

- Read `docs/exam_rules.md` and compare the grading criteria with the professor's clarification. For physical trials use `software/scripts/run_test.sh` and `robot_tests/README.md`.
- Run `cd software && pc/.venv/bin/python -m pytest` to check the v2 logic (laptop tracking and `robot_core`). The v1 ROS packages are tested with `cd software/src && python -m pytest`; perception, corners and navigation are tested without ROS and shared with `simulation/`.
- Keep the command chain `cmd_vel → freno_lidar → cmd_vel_safe → driver`. Use `run_test.sh dry` (v2) or `dry_run:=true` (v1) to check the software with the wheels still. The robot team runs the trials with motion.
- Calibration changes go in the YAML and are backed by the trial measurement. Before deploying, review the calibration diff and which version runs on the Pi.
- The visualisation consumes robot data. Driving, stopping and phase transitions must be testable with the visualisation off.
- Everything in the repo is in English (code, names, docs). Spoken robot phrases stay in Spanish, with the English meaning next to them.
