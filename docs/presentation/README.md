# Final presentation (Rational Unified Process)

Slides for the final exam of the third term, following the Rational Unified Process methodology. Open
`index.html` in a browser: every slide is followed by its speaker notes. The exam was presented in Spanish;
this copy is translated into English (spoken robot phrases stay in Spanish, with their meaning).

Team: Alejandra Obando Cortés, María Alejandra Bocanegra Jaramillo and Eduardo Galeano
(Universidad Autónoma de Occidente).

| Slides | Content |
|---|---|
| 1–5 | Cover; the robot's functions following the Rational Unified Process; for each function (tracking, decision and safety, navigation) its modules, unit tests and integration tests, with file names |
| 6–10 | The exam problem, requirement → design → test traceability, hardware, software deployment and the live ROS 2 node/topic graph |
| 11–17 | Person tracking, state machine, arbiter and navigation (sensors, occupancy grid, vector field histogram, A-star path) |
| 18–21 | Neural architecture, graph and equations of the behaviour selection network, simulation results |
| 22–24 | Iterations, the real run and the 360° point-cloud view |

`media/` holds the GIFs and the MP4 cut from the point-cloud video of the real run of 2026-12-01
(`software/robot_core/cloud_recorder.py` records it on the Pi, `software/pc/cloud_video.py` builds the video),
the ROS 2 graph taken from the running robot the same day, the selection network graph and the polar histogram.
