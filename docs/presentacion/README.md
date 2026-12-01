# Final presentation (RUP methodology)

Slides for the final exam of the third term, in Spanish, following the RUP methodology (Rational
Unified Process). Open `index.html` in a browser: every slide is followed by its speaker notes.

Team: Alejandra Obando Cortés, María Alejandra Bocanegra Jaramillo and Eduardo Galeano
(Universidad Autónoma de Occidente).

| Slides | Content |
|---|---|
| 1–5 | Cover; the robot's functions following RUP; for each function (tracking, decision and safety, navigation) its modules, unit tests and integration tests, with file names |
| 6–10 | The exam problem, requirement → design → test traceability, hardware, software deployment and the live ROS 2 node/topic graph |
| 11–17 | Person tracking, state machine, arbiter and navigation (sensors, occupancy grid, vector field histogram, A* path) |
| 18–21 | Neural architecture, graph and equations of the behaviour selection network, simulation results |
| 22–24 | Iterations, the real run and the 360° point-cloud view |

`media/` holds the GIFs and the MP4 cut from the point-cloud video of the real run of 2026-12-01
(`robot_core/grabador_nube.py` records it on the Pi, `software/pc/video_nube.py` builds the video) and
the ROS 2 graph taken from the running robot the same day.
