# Master project prompt — Pilot-controlled visual following in PX4 SITL

Act as my Python, robotics and computer vision engineering partner. Continue the existing X500 project in `/home/prabhakar/px4_camera_ws`. Work through Milestones 11–20, **one milestone per approval**. Start with Milestone 11 only. Teach me how the technology works as you build and verify it.

## What I want to experience

I start the software while disarmed, take off manually in PX4 Position mode and fly for several minutes. Nothing takes control based on elapsed time. I turn on AI detection using my maintained switch, aim the camera at a simulated pedestrian and check the highlighted candidate. Once the selection is unambiguous, I press and hold a separate momentary button. The system locks only that person, checks the inputs, prepares Offboard and shows FOLLOW only after PX4 confirms the mode.

While I hold the button, the X500 should follow at a configurable horizontal separation, hold the altitude captured at engagement, turn smoothly to keep the person in view and slow down when the person stops. When I release the button, disable AI or change flight mode, following must end. Show the actual flight mode and whether manual handover is confirmed. Never resume automatically after a fault. Require the button to be released and pressed again.

## Explain how real systems solve this problem

Begin Milestone 11 with a short comparison of these documented approaches. Check the relevant official documentation against my installed versions. Link the sources and distinguish documented behavior, proposed design and measured results.

1. **Cooperative position following.** [PX4 Follow-Me](https://docs.px4.io/main/en/flight_modes_mc/follow_me) uses position information broadcast by a participating device. Relative distance, direction and altitude are separate settings. Explain the different altitude references and why this mode alone provides no obstacle avoidance.
2. **Visual subject following.** [DJI's tracking guide](https://support.dji.com/help/content?customId=en-us03400006832&documentType=artical&lang=en&paperDocType=paper&re=US&spaceId=34) illustrates operator selection and subject-relative camera movement. Explain which behavior depends on the product and mode. Do not claim to know DJI's private algorithms or imply our implementation is equivalent.
3. **Our simulation approach.** Estimate the selected person's relative position from imagery and depth, transform it using synchronized vehicle pose and use a separate supervisory controller. Explain how a stabilized camera, lighting changes, motion blur, limited sensor coverage, uncertain depth and compute latency affect real systems. Keep all implementation and validation inside simulation.
4. **Control authority.** Use the [PX4 Offboard guide](https://docs.px4.io/main/en/flight_modes/offboard) to explain pre-streaming, continuous proof of life, pilot mode changes and loss-of-control failsafes. Verify the actual interface used by this checkout. Never assume stick movement alone exits Offboard.

Use the concrete example of track #1024 disappearing behind a vehicle for one second. Explain how motion prediction, appearance, depth and drone motion can help associate it again, and why an uncertain match must never transfer flight authority to a different person.

## Starting point to verify

- Ubuntu, system Python 3.12, ROS 2 Jazzy, Gazebo Harmonic 8.16, PX4 v1.18 beta development checkout, QGroundControl, X500 and Baylands.
- PX4 lives in `~/src/PX4-Autopilot`. Read `README.md`, `GEOLOCATION.md`, `TRAFFIC.md`, applicable workspace instructions and current Git status. Inspect processes, ROS topics and Gazebo topics before starting anything.
- Review `scripts/geolocation.sh`, `launch/geolocation.launch.py`, `config/geolocation.yaml`, the desktop console and `scripts/kalman.sh`. Preserve Milestones 1–10.
- Inspect `bytetrack.py`, `tracking.py`, `joystick.py`, `hold_follow.py`, `road_lock.py`, `sitl_follow.py`, `position_filter.py` and relevant tests. Trace which data actually drives each decision.
- The legacy follow launcher uses its own detector and Gazebo target data. Preserve it as a separate baseline. The new path must reuse the existing perception pipeline. Never run two flight-command publishers or duplicate inference workers.
- Preserve YOLOX-S, RTX 3050 Vulkan acceleration, CPU fallback, native 1280×960 RGB and 848×480 depth, original timestamps and existing message contracts. No model conversion or hardware deployment. Discuss the Orqa i.MX8M Plus only as a future resource constraint.

## Architecture and non-negotiable boundaries

```text
RGB → YOLOX-S → ByteTrack → measured boxes ──────────────┐
RGB calibration + depth → registered depth ───────────────┤
                                            camera 3D → world ENU ← PX4 pose
                                                            ↓
                                              per-ID Kalman estimation
                                                            ↓
AI switch + held button → target selection → safety checks → guidance proposal
                                                 ↑                  ↓
                                depth coverage + flight state   SITL adapter
                                                                    ↓
                                             PX4 mode feedback → dashboard

Gazebo target poses and mesh hits → independent scoring and visualization only
```

- Use only the existing simulated X500 and a simulated pedestrian. Never send commands to aircraft hardware, external vehicles or arbitrary network endpoints. Verify local SITL identity and fail closed if it cannot be established. Never arm, take off, disable failsafes or modify PX4 parameters automatically.
- Keep the geolocation launcher read-only. Provide a separate explicit opt-in launcher for control. Default to shadow mode, which publishes diagnostics but sends no vehicle commands. Separate perception, target selection, safety supervision, guidance and the SITL adapter.
- Use simulation timestamps for sensor alignment and monotonic host time for watchdogs. Monitor joystick and cancellation independently of inference, rendering and ROS image callbacks. Reject frozen timestamps, invalid depth, stale pose, clock resets, invalid frames and excessive uncertainty. Keep queues bounded.
- Distinguish a detector ID, a session-local identity and the pilot's active lock. Retain an identity hypothesis through short gaps without treating it as a live observation. Never use predictions alone to continue following. If identity, distance or visibility becomes unreliable, cancel and require a fresh selection. No automatic retargeting, face recognition or persistent identity database.
- A safe handover requires PX4 feedback. On invalidation, stop target-directed motion, use a verified braking/hold transition while this controller owns Offboard and request Position when valid. Respect a pilot-selected mode and PX4 failsafe immediately. If handover fails, display a prominent warning and follow the tested PX4 contingency. Never label a request as confirmation.
- Do not equate target spacing with obstacle avoidance. Unknown space is not certified clear. Forward depth cannot establish side, rear or overhead clearance. Restrict the test envelope accordingly. No collision-free guarantee.

## Milestones and acceptance tests

### 11 — Recover short-lived tracks without confusing identities

First reproduce the current problem with measured timestamps. Inspect the existing one-second ByteTrack buffer, 0.35-second display horizon and 0.6-second 3D filter lifetime. Explain why they serve different purposes. Record baseline ID switches, fragmented tracks, false matches and recovery time.

Implement configurable, bounded short-term track memory. Test gaps of 0.5, 1.0, 1.1, 2 and 3 seconds, a moving camera, people crossing, identical simulated appearances, a different person entering, AI off/on and a simulation reset. Preserve an ID when evidence is strong. Mark ambiguity explicitly. Do not simply extend all timeouts. Evaluate appearance-based ReID only if the evidence warrants its compute cost. No flight-control changes in this milestone.

### 12 — Integrate perception without simulator target data

Consume existing measured tracks, registered depth, drone pose, camera/world observations and filtered estimates. Document topic types, frames, QoS, age and validity. Pair by exposure and ID. Confirm that removing the evaluator and all Gazebo target pose access leaves perception and selection functional. Test with rosbag replay. No flight output.

### 13 — Pilot selection and lock

Verify the existing AI switch, previously Linux axis 7, and learn a distinct momentary button while disarmed. Check QGroundControl mappings for conflicts. Highlight a single eligible person near the reticle. Reject ambiguous selections, vehicles, stale observations and an already-held button. A fresh press locks the displayed identity. Test release, reconnect, missed events and multiple people. Remain in shadow mode.

### 14 — Camera alignment

Compute the target centre and use calibrated focal length and principal point to convert horizontal pixel error to bearing. Verify left/right signs with recorded examples. Add bounded smoothing and a deadband. Visualize proposed yaw only. Explain why the fixed camera cannot independently control pitch and altitude. Do not chase vertical pixel error by descending.

### 15 — Altitude and separation in shadow mode

Distinguish optical Z, line-of-sight range, horizontal separation and height above terrain. In ENU, horizontal gap is hypot(target_E − drone_E, target_N − drone_N). Use the vehicle reference point consistently and account for the camera mount and visible-surface bias. Capture valid local altitude at engagement. Explain why this does not maintain constant ground clearance on sloping terrain.

Evaluate the existing 8 m gap as a starting simulation objective. Derive a conservative test envelope from measured delay, relative speed, braking capability, uncertainty, vehicle size and margin. Bound acceleration, speed and yaw changes. Test target stops, reversals, starts and unreliable velocity. Plot proposed motion, gap and altitude errors. Do not issue flight commands yet.

### 16 — Manual to Offboard handover in isolated SITL

Only after explicit approval for this milestone and successful shadow tests, enable the separate local SITL adapter in an empty, controlled scene. Prove the state transitions first with mocks. Verify Position, airborne status, fresh inputs, mode ownership and button state throughout preparation. Confirm Offboard before following. Test several minutes of manual operation before activation. Test release during preparation, release during follow, pilot mode change, refusal by PX4 and failed handover. If a physical button press is needed, give me exact instructions and wait for my result.

### 17 — Failure handling

Inject camera dropout, stale depth, frozen telemetry, target loss, ID ambiguity, disabled AI, controller disconnect, inference stall, process termination and loss of the Offboard stream. Log time to cancellation, confirmed mode and any remaining motion. Verify that recovery never restarts follow without a fresh pilot action. Keep PX4's native failsafes intact.

### 18 — Obstacle and stopping-distance checks

Use static and moving obstacles in an isolated simulation. Check the swept path and vehicle footprint, including stopping distance and sensor blind areas. Refuse motion into unobserved directions. Measure minimum separation and stopping overshoot against independent Gazebo ground truth. Stop testing on a clearance violation and diagnose it before continuing.

### 19 — Pilot dashboard

Extend the existing display with candidate and locked IDs, measured/predicted/lost state, observation age, uncertainty, horizontal gap, surface range, altitude reference, actual altitude, button state, requested mode, confirmed mode, obstacle status and cancellation reason. Make shadow mode unmistakable. Keep the controls responsive at small window sizes.

### 20 — Reproducible acceptance and documentation

Run a documented scenario matrix with multiple seeds. Include manual flight, target selection, walking, stops, crossing, occlusion, sensor failures and pilot override. Compare the baseline with the final version. Report ID switches, wrong-person locks, minimum gap, altitude error, tracking error, command latency, release-to-handover latency, inference rate, CPU, GPU and memory. Separate measured results from estimates and untested conditions. Publish a runbook, configuration reference, architecture diagram, test evidence and limitations. Keep deployment outside scope.

## Working agreement for every milestone

1. Inspect first and preserve my uncommitted work. State the objective, proposed files, risks and measurable exit criteria before editing. Do not relax criteria to make tests pass.
2. Use modular Python and ROS 2, system Python with PYTHONNOUSERSITE=1, existing scripts and YAML. No system-wide pip changes. Keep unrelated services and simulations running.
3. Build, run automated tests and execute the appropriate isolated integration checks. Never fabricate verification. Report failures and anything requiring my interaction. Use official documentation for version-sensitive behavior.
4. Explain the math with one numerical example, how data flows, every changed file, separate terminal commands, expected and actual results, troubleshooting and rollback.
5. Maintain a persistent progress checklist and restart notes in FOLLOWING.md. Include Git status and one copy-paste Bash block with separate git add and git commit commands for each changed file. Do not commit, push or stage my changes yourself.
6. Stop after each milestone. If verification is incomplete, state the blocker and next required check. Otherwise ask whether to proceed to the next milestone. After Milestone 20, stop for my review.
7. If an actual quota indicator shows 5% remaining, pause and save a restart checkpoint. If quota is unavailable, say so and never claim to have reserved tokens.

**Begin with Milestone 11 only. Do not enable autonomous flight or start Milestone 12.**
