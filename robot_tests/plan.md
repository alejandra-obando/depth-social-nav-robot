# Order of the physical trials

On 2026-11-30 the four trials were pending on the integrated commit. Dry trials check the logical wiring on
the Pi. Each motion authorisation lasts up to 20 s. The end of the manoeuvre can be marked with the ROS event
and the obstacle kept in place until the command expires. The operator can abort at any time.

| Order and command on the laptop | Set-up and minimum manoeuvre | Data and pass criterion |
|---|---|---|
| A · `robot_tests/trial.sh A real` after `A dry` | Straight track, fixed box 0.70 m from the edge, abort mark at 0.15 m. No target person. | Check forward motion on the free stretch, a 0.05 m/s intention and braking before crossing the mark. Measure the final clearance with the tape. During sustained blocking, command and safe command at zero. The trial profile keeps straight and waits. The exam's vector field histogram detour stays pending until side clearance and turning in place are measured. |
| B · `robot_tests/trial.sh B real` | Person in front, tag ID 0 on the back. Before bringing in the box, between 0.9 and 1.3 m from the centre, take a short step, cover and uncover the tag. Put the wide box on a mark inside the corridor when there is braking margin. Keep the tag above the box and take another short step. | When the tag is lost, both axes stop. When it is recovered there must be a positive command. During blocking, require in the same interval a valid tag, positive intention, an obstacle reading and zero on both outputs. If the tag was also covered, the result is inconclusive. Compare odometry and marks before/after. |
| C · `robot_tests/trial.sh C real` | Clear straight track, C270 looking back, tag ID 1 on the chest, start ≤ 1.0 m from the centre. Walk, fall up to 1.2 m behind or cover the tag, then come closer. | See forward motion, a full wait from 1.2 m or a loss, and resumption only with a current tag ≤ 1.0 m from the centre, a current command and a clear corridor. Measure with the tape from the edge the maximum distance of 1.50 m throughout the manoeuvre. |
| D · `robot_tests/trial.sh D-inert real` | Same set-up as C. Push a tall box on a cart across from one side, with a handle or rope from outside the corridor. Mark entry, blocking and exit. | Valid rear tag and positive intention during the crossing. See braking when the object enters and a sustained stop if it stays in front, with measured clearance ≥ 0.15 m. Remove the object to check resumption with a valid person and command. |
| D extension · `robot_tests/trial.sh D-person real` | Only after reviewing and approving the bag and distances of D-inert. Same set-up, low speed, a clear route to step out and an operator dedicated to the switch. | Apply the D criteria. Abort if the person would have to rely on the robot braking to avoid contact. If the measured space or margin is not enough, keep it pending. |

B adds the short check of the basic behaviour because of the interface change, the expiring permission and
the angular stop when the detection is lost. The historical step 11 gives enough evidence to avoid another
session dedicated to tracking. In the navigation and guide trial modes the intention is straight. In B the
intention comes from the detector and the distance control from the `mar` branch. The launch `exam` mode keeps
the phase machine, Kalman filter, vector field histogram and corners. The full exam sequence, the visual signal
required by the professor's clarification and the turning manoeuvre were still pending physical validation.

## Limits and abort

- Base configuration checked on 30/11: brake 0.15 m from the footprint, hysteresis 0.05 m, LD19 shifted
  +0.089 m and rotated −90°, at least 10 readings within ±40°, `require_scan=true`. Navigation stops both
  components with a corridor reading ≤ 0.20 m. Half-width 0.183 m (0.153 footprint + 0.03 margin). The base
  brake stays downstream. The physical criterion is the measured 0.15 m mark. Abort when it is reached with
  the wheels still turning, on contact, unexpected acceleration, sideways drift or loss of the stop command.
- Trial profile 0.05 m/s (box trial of the original plan), maximum turn 0.35 rad/s (search in the YAML). Driver
  set up to 0.19 m/s and 1.0 rad/s. Confirm in A with marks which distance and speed really apply, and how long
  it takes to stop on that floor and with that load. Dry, move the box by hand; before B check turning with the
  wheels lifted.
- Nominal control at 20 Hz. Missing command, track or pose for 0.25 s, scan/depth for 0.30 s, a future stamp, an
  insufficient front sector or an invalid depth region of interest must produce zero. A lost state in a processed
  image takes effect in the next cycle. As a trial criterion, allow up to two nominal periods (0.10 s) from the
  first blocking decision to a safe zero; check it in the bag and abort if it keeps moving. If the node disappears
  completely, the topic may go silent. The brake expires the command after 0.25 s and the driver 0.25 s after the
  last safe command (up to about 0.50 s plus sampling periods). Check the stop physically with the wheels lifted
  before relying on those times.
- Measure dry scan ≥ 5 Hz and odometry ≥ 20 Hz as in the original plan. Validate depth at 6 Hz, free floor and
  the box on both sensors. The added requirements of coverage in four LiDAR sub-sectors and ≥ 50 % valid pixels
  in each third of the lower central region are conservative and provisional. Confirm them with the real floor,
  lighting, reflectivity, time stamp and height. Do not lower thresholds to make a run pass.
- Confirm the D415, height and tilt, side sign and distance of the C270, printed tag size, path clearance and
  access to the switch. Confirm the stopping margin with an inert object before using people. If there is not
  enough reading or the operator loses sight, abort.
- If A fails, separate intention, freshness/coverage, safe command and wheel response. If B/C fail, separate
  ID/camera/distance, image age, hysteresis and navigation decision. In D check the scan and the minimum depth
  when the object entered the corridor. Fix using the bag, save the new commit and repeat only what was
  affected. A brake or geometry change requires repeating A and the passed cases that used that brake; a change
  that only touches the rear camera requires C and any crossings already passed. Open and approve the new
  evidence before moving on.
