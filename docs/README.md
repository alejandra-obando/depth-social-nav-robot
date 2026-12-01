# Docs

- [`exam_rules.md`](exam_rules.md) – phases, rules, faults and grading of the exam.
- [`work_plan.md`](work_plan.md) – work stages, who does what and deadlines.
- [`conventional_control.md`](conventional_control.md) – the conventional controller that runs on the robot: diagram, states, each block and its paper.
- [`robot_test_plan.md`](robot_test_plan.md) – step-by-step tests on the real robot (in Spanish): each camera alone, then everything together, up to the full rehearsal.
- [`neural_architecture.md`](neural_architecture.md) – diagram of the neural architecture and why each block.
- [`arquitectura-v2.html`](arquitectura-v2.html) – interactive diagram (archify) of architecture v2 (`arquitectura_v2.md`): cameras and `cam_streamer`, tracking on the PC, `robot_core` on the Pi (navigation, state machine, arbiter), the TCP channels and the wallens base. Open it in a browser; source in `diagrams/arquitectura-v2.architecture.json`.
- [`maquina-estados-v2.html`](maquina-estados-v2.html) – interactive diagram (archify) of the v2 state machine (`software/robot_core/core/fsm.py`): states, the event or timer behind each transition, who commands (vx, w) in each state, the phrases, the dynamic-obstacle block and the frozen state when the link drops. Source in `diagrams/maquina-estados-v2.lifecycle.json`.
- [`arquitectura-robot.html`](arquitectura-robot.html) – previous (v1, ROS) architecture diagram: the nodes and topics on the robot before v2: tracking, Navigator with the state machine, interlock, wallens base. Open it in a browser; source in `diagrams/arquitectura-robot.architecture.json`.
- [`references.md`](references.md) – papers the neural architecture and the conventional control are based on, with links.

Architecture diagrams and the presentation will also go here.
