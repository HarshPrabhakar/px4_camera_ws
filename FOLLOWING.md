# Pilot-controlled visual following · simulation checklist

- [x] 11. Short-term visual person ID recovery
- [ ] 12. Integrate perception without simulator target data
- [ ] 13. Pilot selection and lock
- [ ] 14. Camera alignment
- [ ] 15. Shadow-mode altitude and separation
- [ ] 16. Manual to Offboard handover in isolated SITL
- [ ] 17. Failure handling
- [ ] 18. Obstacle and stopping-distance checks
- [ ] 19. Pilot dashboard
- [ ] 20. Acceptance and documentation

**Restart checkpoint.** Milestone 11 ends here. Wait for explicit approval
before Milestone 12. No flight commands were issued. Start from this file,
README.md, GEOLOCATION.md and the approved project prompt. Check Git status
and active publishers before continuing. No identity is persisted to disk.

## Documented approaches and scope

[PX4 Follow-Me](https://docs.px4.io/main/en/flight_modes_mc/follow_me) uses a
cooperating device's broadcast position. Height above home stays tied to a
fixed reference. Terrain-relative height depends on ground estimates.
Target-relative height depends on the accuracy and datum of the reported
target altitude. This mode has no obstacle avoidance.
[DJI's tracking guide](https://support.dji.com/help/content?customId=en-us03400006832&documentType=artical&lang=en&paperDocType=paper&re=US&spaceId=34)
describes operator selection and modes such as Trace and Parallel. Available
modes, loss behavior and sensing coverage depend on product and mode.
These are public behaviors. We have no evidence about proprietary matching.

Our existing geolocation pipeline projects registered depth into 3D using
the camera calibration and synchronized PX4 pose. A stable camera can reduce
apparent motion. Yaw, blur, lighting changes, partial views, noisy depth and
compute delay can all degrade matching. In principle, comparing synchronized
world motion could help separate apparent camera motion from object motion.
Milestone 11 stays in image space and consumes no depth, pose or simulator truth.
A recovered ID is a visual hypothesis for this detector session. A pilot lock
is separate. No match or predicted position grants permission to follow.

Checked the local PX4 v1.18.0-beta1-2177-g5e6c9a650a documentation and the
[PX4 Offboard guide](https://docs.px4.io/main/en/flight_modes/offboard).
The legacy sitl_follow.py uses local MAVLink velocity and yaw setpoints,
while hold_follow.py reads the joystick and road_lock.py relies on simulator
target data. PX4 requires a pre-existing, continuous proof-of-life stream
above 2 Hz. Loss beyond COM_OF_LOSS_T triggers the configured response.
Explicit pilot mode changes take precedence. Stick motion alone does not
confirm a handover. No changes to these paths or PX4 settings were made.

## Milestone 11 · how recovery works

The 1 s legacy buffer limits box association. A separate 0.35 s horizon
limits display extrapolation. The 3D position filter expires predictions after
0.6 simulation seconds. A returning #1024 can therefore start a fresh 3D
estimate with its original visual ID. Missing detections do not generate
new measurements. AI off or a camera time rewind clears visual memory.

    native exposure → YOLOX → strong person crops + predicted boxes
                    → one-to-one matching → measured boxes with IDs
                    → existing registered-depth and localization consumers

For each strong person detection, compare two small colour histograms from
the central crop of the original unannotated exposure. No second inference,
facial recognition or stored images. Histograms use hue for saturated pixels
and brightness for neutral ones. Their similarity is the sum of the smaller
bin masses, ranging from zero to one. A long-gap match needs at least three
strong samples in its history, a confident detection, compatible dimensions,
bounded centre displacement and colour agreement. Weak detections cannot
revive an inactive ID. At most 32 inactive person tracks survive per update.

Example from the controlled pan case — a 45 px shift for a 120 px tall box
has normalized displacement 45/120 = 0.375. After one second the allowed
displacement is min(0.65, 0.25 + 0.25 × 1) = 0.50. With no overlap the
appearance similarity must reach 0.88. With similarity 1 and confidence
0.93, the return score is 0.55 × 1 + 0.25 × (1 − 0.375) + 0.20 × 0.93
= 0.89225. This heuristic is not a calibrated probability.

Competing candidates within 0.10 of the best score in either direction
trigger AMBIGUOUS. The tracker withholds disputed matches for that exposure.
The terminal reports affected IDs and the detector preview shows a warning.
RECOVERED reports a new observation linked to a lost ID. Existing ROS message
schemas are unchanged. A single identical-looking replacement at exactly the
same spot can still be misidentified. Rapid camera motion can also split IDs.
A learned appearance model would add compute and needs representative evaluation
data. It was not added on the strength of these small tests.

## Run, configure and roll back

Build once and run tests. Use system Python 3.12, ROS Jazzy and Harmonic 8.16.

```bash
cd ~/px4_camera_ws
./scripts/build.sh
./scripts/test.sh
source scripts/env.sh
/usr/bin/python3 scripts/check_recovery.py
/usr/bin/python3 scripts/check_recovery.py --gazebo
/usr/bin/python3 scripts/check_localization.py
/usr/bin/python3 scripts/check_world.py
/usr/bin/python3 scripts/check_geolocation.py
```

Run checks sequentially without a competing detector. The Gazebo checks use
private sensor fixtures. For normal use open separate terminals from the
workspace. Skip existing components.

| Terminal | Command |
|---|---|
| 1 | `./scripts/sim.sh` |
| 2 | `./scripts/geolocation.sh` |
| 3 | `source scripts/env.sh && /usr/bin/python3 scripts/traffic.py --near --cars 0 --people 2` |
| 4 | `./scripts/kalman.sh` |
| 5 | `source scripts/env.sh && ros2 topic echo /perception/tracks --once --qos-reliability best_effort` |

Set person_memory in config/geolocation.yaml to 0.35–5 simulation seconds
(default 2.5). Set 0 to restore legacy association and restart the detector.
With a standalone RGB publisher, use `./scripts/detect.sh --track --person-memory 2.5`
instead of the unified pipeline. Console mode reuses its existing detector,
so change its detector command directly for overrides. The original
follow_road.sh uses its own legacy tracker. Do not run it alongside these tests.
If no IDs appear, check AI state, RGB delivery and the detector terminal.
A short history, weak box, small crop, scale jump or low colour similarity
can intentionally lead to a new ID. Avoid increasing memory blindly.

## Verification and file responsibilities

Baseline checkout 0cba123. [Controlled comparison](reports/milestone11/recovery.csv)
uses original Milestone 6 Baylands exposure timestamps with scripted person
boxes and colours. It is not a recording of real occlusions. We first ran
the legacy tracker alone, then reproduced identical baseline rows alongside
the new tracker. In this single-gap test, a switch means the same person
received a different ID. A fragment means the original ID did not resume.
These are scenario counts, not standardized MOT benchmark scores.
Recovery delay is measured from first returning detection to first restoration
of the original ID. An empty field means no restoration or not applicable.

| Gap or scenario | Legacy | Visual memory |
|---|---|---|
| 0.5 and 1.0 s | #1024 | #1024 |
| 1.1 and 2.0 s | #1025 | #1024 |
| 3.0 s | #1025 | #1025, expected expiry |
| 1.0 s simulated camera shift | #1025 | #1024 |
| Different colour entering same spot | False reuse | New ID |
| Identical candidates, one returning box | Arbitrary reuse | Ambiguous, withheld |

Across the six same-person trials, switches and fragments each fell from
4 to 1, including planned expiry. Recovery took 0 additional simulated ms
in successful cases. This excludes detector runtime. False reuse fell from
1 to 0 in the single replacement trial. Do not generalize these counts to
field reliability.

The private Gazebo test used native RGB and a single RTX 3050 YOLOX-S run
per sampled frame. We deliberately withheld detections between observations.
At 1.100 s memory returned #1024 immediately. At 1.134 s the legacy path
confirmed #1025. A separate moving-camera test retained one ID over 0.470 m
optical displacement with 0.025 m maximum world shift. Moving pedestrian
localization, matching depth stamps, overlay, two MCAP replay cycles, loss
and shutdown checks passed. All three packages built. 168 tests passed,
including synthetic crossings with matching and distinct colours, reset,
AI pause, bounded memory and weak measurements. No flight was tested.

- bytetrack.py exposes lifetime and matching hooks and the last matched box.
- recovery.py implements bounded appearance and motion association.
- tracking.py selects the tracker and supplies the matching shared frame.
- detector.py exposes the option, logs recovery and displays ambiguity.
- config/geolocation.yaml and stack.py configure and validate the launcher.
- test_recovery.py exercises matching, reset and expiry.
- scripts/check_recovery.py reproduces the CSV and isolated camera experiment.
- reports/milestone11/recovery.csv records the controlled outcomes.
- README.md updates the usage summary. FOLLOWING.md holds this checkpoint.
