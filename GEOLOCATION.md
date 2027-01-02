# X500 simulation geolocation

## Milestones

- [x] 0. Audit and baseline
- [x] 1. Camera calibration and RGB-depth registration
- [x] 2. Camera-relative 3D measurements from tracked detections
- [x] 3. Time-aligned drone pose
- [x] 4. World coordinates
- [x] 5. WGS84 coordinates
- [x] 6. Independent ground-truth evaluation
- [x] 7. Filtering and velocity
- [x] 8. [RViz2 and visualization](#milestone-8--rviz2-and-visualization)
- [x] 9. Performance profiling and optimization
- [x] 10. Final integration

## Milestone 1 — run on the existing X500

Start in `~/px4_camera_ws` in Bash. The registration node reads ROS images only.
It sends no flight commands, reads no target poses, and loads no detection model.
The D435 data comes from Gazebo's simulated depth renderer. The two stereo images
are available separately. No stereo disparity computation is performed.

Build and run the tests once.

```bash
cd ~/px4_camera_ws
./scripts/build.sh
./scripts/test.sh
```

Use separate terminals in this directory. Skip any component that is already
running. Use one publisher per input. No arming, QGroundControl or YOLO required.

| Terminal | Command | What to expect |
|---|---|---|
| 1 | `./scripts/sim.sh` | Baylands with the original monocular X500 |
| 2 | `./scripts/view.sh --headless` | Native RGB on /camera/image_raw |
| 3 | `./scripts/depth.sh` | Existing mount checks all four streams and starts depth publishing |
| 4 | `./scripts/register_depth.sh` | Four calibrations, pair count, timestamp skew and resizable view |
| 5 | `source scripts/env.sh && ros2 topic hz /camera/depth_registered/image_raw` | Delivery rate |

The left panel shows RGB with depth boundaries marked in yellow. The right
panel shows depth along the RGB camera's forward axis in metres. Near surfaces
are warm colours. Distant ones are cool. Black marks missing coverage. Small
gaps are filled **only for display**. Press Q or Escape to close registration.
Use `./scripts/register_depth.sh --headless` to publish without OpenCV windows.
The installed ROS command is `ros2 run px4_geolocation register_depth` after
sourcing the workspace. The launcher resolves the rig path and reuses Fast DDS
settings. Override the PX4 checkout with `PX4_DIR` or `--px4`, and the stereo
SDF with `--rig`.

## Data flow and timestamp contract

```text
Gazebo RGB   -> existing viewer -> RGB Image   -> RGB CameraInfo
                                           \
                                            time pairing -> registered depth
                                           /
Gazebo depth -> existing bridge -> depth Image -> depth CameraInfo
```

| ROS topic | Type | Native or registered data |
|---|---|---|
| /camera/image_raw | sensor_msgs/msg/Image | 1280×960 rgb8 or bgr8 |
| /camera/depth/image_raw | sensor_msgs/msg/Image | 848×480 32FC1 metres |
| /camera/rgb/camera_info | sensor_msgs/msg/CameraInfo | RGB calibration and original RGB header |
| /camera/depth/camera_info | sensor_msgs/msg/CameraInfo | Depth calibration and original depth header |
| /camera/depth_registered/image_raw | sensor_msgs/msg/Image | 1280×960 32FC1 metres, paired RGB header |

Subscriptions and publishers use best-effort QoS with depth two. A bounded
four-frame queue per stream pairs each message once using Gazebo capture time.
The default 17 ms allowance accommodates a half-period offset at 30 Hz.
Use `--sync-ms 0` for exact pairs or choose up to 20 ms. Unmatched old frames
are dropped. A backwards stamp clears pending pairs. Motion between paired
exposures can cause edge offsets. The native headers preserve both input times.
The registered sample uses the RGB time for pixel alignment and the RGB
CameraInfo. The node does not compensate for drone or object motion.

## Calibration source and mathematics

The existing files are the calibration configuration. There is no second set of
editable camera constants. The package reads the PX4 checkout's
`Tools/simulation/gz/models/{x500_mono_cam,mono_cam}/model.sdf` and the workspace's
`models/x500_mono_cam_d435/model.sdf`. It supports the current parallel,
undistorted pinhole cameras and rejects rotated mounts or custom lenses.

| Camera | Size | HFOV × VFOV (degrees) | fx = fy (px) | cx, cy (px) | Model-frame position in metres (forward, left, up) |
|---|---|---|---:|---|---|
| RGB | 1280×960 | 99.695 × 83.274 | 539.936 | 640, 480 | 0.120, 0.030, 0.242 |
| Depth and left | 848×480 | 87.000 × 56.485 | 446.803 | 424, 240 | 0.136, 0.055, 0.207 |
| Right | 848×480 | 87.000 × 56.485 | 446.803 | 424, 240 | 0.136, 0.005, 0.207 |

The stereo baseline is 50 mm. The focal length is width / (2 tan(HFOV / 2)).
Square pixels give VFOV = 2 atan(height / (2 fy)). Gazebo camera_info confirms
the centred principal points and focal lengths. Both native ROS CameraInfo
messages describe a single optical origin with P = [K | 0], identity
rectification R and zero distortion. The translation is applied separately.

```text
K_rgb = [[539.936, 0, 640], [0, 539.936, 480], [0, 0, 1]]
K_depth = K_left = K_right = [[446.803, 0, 424], [0, 446.803, 240], [0, 0, 1]]
```

An optical vector uses right, down, forward axes. For each valid depth pixel
(u, v), turn the pixel into a ray and scale by the measured forward depth Z.
Translate the point to the RGB optical origin and project with the RGB matrix.

```text
p_depth = Z * inverse(K_depth) * [u, v, 1]
p_rgb   = I * p_depth + [-0.025, +0.035, +0.016] metres
pixel   = K_rgb * p_rgb / p_rgb.z
```

RGB to depth uses the opposite translation. Pixels are rounded to the nearest
RGB centre. A z-buffer keeps the smallest RGB Z for overlapping samples.
Missing coverage, projection holes and invalid depth are NaN. The open interval
0.3 < Z < 20 m excludes clipping limits. A camera cannot reconstruct a surface
hidden from the depth sensor. Never interpret a blank pixel as zero distance.

`sample_box` takes RGB box edges (left, top, right, bottom), excluding the right
and bottom edges. It uses finite positive samples from the central third,
rejects outliers using median absolute deviation, and returns median RGB-axis
depth and support count or None. At least five inliers are required. A majority
background patch can still give a background depth. No object centre, Euclidean
range or geographic location is inferred in this milestone.

## Reproduce the alignment check

```bash
cd ~/px4_camera_ws
source scripts/env.sh
/usr/bin/python3 scripts/check_registration.py
```

This starts a private headless sensor-only fixture in a temporary Gazebo
partition and separate localhost ROS domain. It reuses the native mono camera
and the existing stereo mounting helper. The static fixture uses the same topic
and frame names for bridge compatibility and has no drone or PX4. Three planar
targets face the cameras at known depths. Test-only distances are used for
evaluation, never by the registration node. The check runs the existing RGB
and depth bridges and the registration launcher. It validates Gazebo K to
0.001 px, timestamps, ROS CameraInfo, target depths within 4 cm, RGB/depth
bounds within 3 px and clean registration shutdown. The raw image measurements
are made before the preview is resized. Output is `build/registration_check/alignment.png`.

Measured fixture medians were 1.5000, 4.0000 and 9.0000 m. Maximum boundary
difference was 1 px. These measurements apply to the static fixture only.
The flying X500, live stream rates, moving targets and mounting vibration
have not been verified in this check.

## Troubleshooting

- Missing package — run `./scripts/build.sh` and `source scripts/env.sh`.
- Waiting for pairs — check `gz topic -l`, `ros2 topic list -t` and
  `ros2 topic info -v /camera/image_raw`. Use matching ROS_DOMAIN_ID and
  GZ_PARTITION in the live terminals. Ensure Gazebo is playing.
- Empty depth — aim at a surface in range and within the narrower depth FOV.
  Use `ros2 topic echo /camera/depth/camera_info --once --qos-reliability best_effort`.
- Frame or dimension mismatch — confirm the original X500 front camera and
  matching SDF paths. Restart registration after changing the sensor setup.
- No desktop display — use `--headless` and the independent fixture check.

References include [Gazebo CameraSensor](https://gazebosim.org/api/sensors/8/classgz_1_1sensors_1_1CameraSensor.html)
and the [ROS CameraInfo message](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/CameraInfo.msg).

## Milestone 2 — measure tracked objects in camera coordinates

Use the existing X500 in Baylands. This pipeline observes the simulation.
It sends no flight commands and needs neither arming nor a follow controller.
Run each row in a separate Bash terminal from `~/px4_camera_ws`. Skip services
already running and restart any pre-upgrade detector after the build.

| Terminal | Command | Purpose |
|---|---|---|
| 1 | `./scripts/sim.sh` | Start PX4 and Baylands |
| 2 | `./scripts/view.sh --headless` | Publish full-resolution RGB |
| 3 | `./scripts/depth.sh` | Mount or verify the depth rig and publish depth |
| 4 | `./scripts/register_depth.sh --headless` | Align depth with RGB |
| 5 | `./scripts/detect.sh --track --headless` | Run one YOLOX-S worker and ByteTrack |
| 6 | `./scripts/localization.sh` | Show measurements. Q or Escape closes this node |
| 7 | `source scripts/env.sh && /usr/bin/python3 scripts/field.py spawn` | Optional stationary targets in an empty field |
| 8 | `source scripts/env.sh && ros2 topic echo /localization/objects/camera --once --qos-reliability best_effort` | Inspect one result |

For the existing controller mapping, append `--switch-axis 7` to terminal 5
and enable AI with the switch. Use only one detector. QGroundControl is optional.
Use `./scripts/localization.sh --headless` for ROS output without a window.

### How a pixel becomes a measurement

The detector publishes full-size boxes on `/perception/detections` and confirmed
IDs on `/perception/tracks` using CameraBoxArray. Zero means untracked. IDs are
local to the tracking session. The timestamp belongs to the actual inference
input. Predicted display frames do not create new depth measurements.

The localizer joins tracks, `/camera/rgb/camera_info` and
`/camera/depth_registered/image_raw` by exact RGB timestamp. Registration
already allows up to 17 ms between original sensor exposures. Bounded buffers
drop unmatched frames. The optional overlay uses the corresponding
`/camera/image_raw` and publishes `/localization/image` in BGR8.

For each box, use the central third to sample registered depth. Reject missing
and out-of-range values and use median absolute deviation to reject outliers.
Require at least five inliers. With focal lengths fx, fy and principal point
cx, cy from CameraInfo, use the following equations.

```text
u = (left + right) / 2              v = (top + bottom) / 2
Z = robust forward depth in metres
X = (u - cx) * Z / fx               Y = (v - cy) * Z / fy
range = sqrt(X² + Y² + Z²)          horizontal_m = sqrt(X² + Z²)
horizontal_rad = atan2(X, Z)        vertical_rad = atan2(Y, Z)
```

Positive X points right, Y down and Z forward. The horizontal plane here
tilts with the camera. The range estimates a visible surface along the box
centre ray. Occlusions or a box containing mostly background can bias it.
CameraObjectArray keeps the box, ID, confidence, angles and support count.
Check `valid` before consuming XYZ or distances. Invalid values are NaN.
AI off produces disabled output. No world pose or GPS data is used.

### File guide

- `src/px4_camera_interfaces` defines individual boxes and measurements in
  CameraBox.msg and CameraObject.msg. CameraBoxArray.msg and CameraObjectArray.msg
  group them by exposure. CMakeLists.txt generates bindings and package.xml
  declares dependencies. scripts/build.sh builds dependencies first.
- In px4_camera, package.xml adds the interface dependency, tracking.py keeps
  the inference timestamp and IDs, detector.py publishes both box streams and
  test_perception.py checks their association.
- In px4_geolocation, package.xml declares ROS dependencies and setup.py registers
  localize_objects. depth_registration.py filters depth, object_localization.py
  computes measurements, localization_node.py synchronizes and renders results,
  and test_localization.py exercises geometry, pairing and invalid input.
- scripts/localization.sh launches the node. scripts/check_registration.py
  provides the isolated camera scene. scripts/check_localization.py exercises
  the complete vision pipeline with a moving pedestrian and a stationary SUV.

### Verification and troubleshooting

```bash
cd ~/px4_camera_ws
./scripts/build.sh
./scripts/test.sh
source scripts/env.sh
/usr/bin/python3 scripts/check_registration.py
/usr/bin/python3 scripts/check_localization.py
```

The isolated check requires the cached meshes and detection model. Only the
test scene moves a model to exercise the tracker. Compare
`build/localization_check/camera.png` and `build/localization_check/moved.png`.
The observed run passed 78 tests. Moving the person 0.60 m right changed X
by 0.588 m with both IDs retained. Registration still measured 1.5, 4 and 9 m
with at most one pixel of edge error. This fixed camera test does not establish
flight accuracy or sustained frame rate.

If the overlay is blank, verify Gazebo is playing and inspect
`ros2 topic info -v /perception/tracks` and
`ros2 topic hz /camera/depth_registered/image_raw` after sourcing scripts/env.sh.
Confirm tracking and AI are enabled. Check that all nodes share the same RGB
source and ROS domain. A visible box without valid range can be outside the
depth field of view or contain too few consistent returns.

## Milestone 3 — drone pose at RGB exposure time

Keep the original X500 and the Milestone 2 simulation, RGB, depth and registration
terminals. The pose node needs RGB CameraInfo from registration. YOLO, flight
control and arming are optional. The node never publishes to PX4.

Run each command in a separate terminal from `~/px4_camera_ws`.

| Command | Purpose |
|---|---|
| `./scripts/pose.sh agent` | Start one Micro XRCE-DDS Agent on UDP 8888. Skip if active |
| `./scripts/pose.sh` | Publish PX4 estimates on /localization/drone_pose |
| `./scripts/pose.sh --truth` | Optional Gazebo reference on /localization/drone_pose/truth |
| `source scripts/env.sh && ros2 topic echo /localization/drone_pose --once --qos-reliability best_effort` | Inspect one DronePose |
| `source scripts/env.sh && /usr/bin/python3 scripts/check_pose.py` | Compare both live streams over 15 seconds |

Use Ctrl+C to stop individual components. The installed agent and px4_msgs are
in `~/ros2_px4_ws`. Set PX4_ROS_WS if moved. Only the pose launcher sources
this extra overlay. PX4_UXRCE_DDS_PORT overrides the agent port. Keep the
same domain ID as SITL. The default single-vehicle /fmu namespace is required.

### Data flow and frames

PX4 v1.18.0-beta1-2177-g5e6c9a650a and the local px4_msgs checkout had
identical message definitions for the following six live DDS outputs.

| Topic under /fmu/out | Type under px4_msgs/msg | Use |
|---|---|---|
| vehicle_local_position_v1 | VehicleLocalPosition | NED position, velocity, validity and reset counters |
| vehicle_attitude | VehicleAttitude | Body FRD to NED quaternion and reset counter |
| vehicle_global_position | VehicleGlobalPosition | Preceding drone fix and altitude above mean sea level |
| estimator_status_flags | EstimatorStatusFlags | Tilt and yaw alignment and filter fault flags |
| timesync_status | TimesyncStatus | DDS clock offset |
| vehicle_odometry | VehicleOdometry | Verified during inspection, redundant for this node |

The PX4 serializer adjusts timestamp and timestamp_sample to the agent clock.
For this synchronized SITL setup, simulation ns = (sample us + DDS estimated
offset us) × 1000. Only DDS time reports are accepted. Keep PX4 time sync
enabled. Other time domains require revalidation. The node looks up the
exposure from /camera/rgb/camera_info (sensor_msgs/msg/CameraInfo), also
used by Milestone 2. Match object and drone messages by exact stamp, never
by arrival order. The frame IDs deliberately differ.

For position and velocity, (east, north, up) = (east, north, -down) after
swapping the first two NED components. Body axes change from forward/right/down
to forward/left/up. The orientation is R(ENU from NED) × R(NED from FRD)
× R(FRD from FLU). PX4 uses wxyz and ROS uses xyzw. For a fractional time
f between two samples, position = p0 + f × (p1 - p0). Quaternion SLERP follows
the shortest rotation between orientations at the same fraction.

Both outputs use px4_camera_interfaces/msg/DronePose. PX4 uses px4_local_enu
and Gazebo uses baylands_enu. Their origins may differ. The separate truth
process reads only x500_mono_cam_0 from /world/baylands/dynamic_pose/info
(gz.msgs.Pose_V). It never supplies fallback data to the estimator. Velocity
and geographic fixes are unavailable in truth mode. Check the validity flags.
The drone fix is independent of object coordinates.

Histories retain 256 samples per stream. At most 16 camera requests wait up
to 350 ms wall time or one third of a second of newer RGB data. Interpolation
requires bracketing samples within 100 ms and matching reset counters.
Stale or invalid motion, unaligned or faulty filter status, missing sync and
missing brackets suppress output. Health status expires after 2 simulation
seconds. A global fix older than 500 ms becomes invalid without blocking local
pose. The health flag reports these checks only and is no flight readiness test.

### Verification and troubleshooting

The live moving Baylands test saw 263 RGB messages, 217 PX4 poses and 219
Gazebo poses including startup. All 217 PX4 stamps matched RGB and Gazebo.
210 matched localization messages as well. Sampled logs showed no tracks.
Maximum interpolation interval was 24 ms and median attitude disagreement
was 0.449 degrees. This verifies timing and attitude agreement in one run.
No object world transformation or absolute position accuracy is claimed.

If the node waits, source scripts/env.sh and inspect
`ros2 topic list -t | grep /fmu/out` and `ros2 topic hz /camera/rgb/camera_info`.
Check the agent, estimator alignment, active simulation clock and topic version
before restarting. No output while Gazebo is paused is expected. Rebuild after
interface changes. Run `./scripts/test.sh` for regression checks.

The message and CMakeLists.txt define and generate DronePose. The geolocation
package.xml declares SciPy and setup.py registers drone_pose. drone_pose.py
handles timestamps, conversions and histories. pose_node.py handles transport
and publication. scripts/pose.sh selects the agent or pose mode. test_drone_pose.py
covers math and rejection rules. scripts/check_pose.py validates live streams.

References include the [PX4 ROS 2 guide](https://docs.px4.io/main/en/ros2/user_guide)
and [uXRCE-DDS guide](https://docs.px4.io/main/en/middleware/uxrce_dds).

## Milestone 4 — world coordinates of observed surfaces

Use the normal Baylands SDF and original X500. Build once with
`./scripts/build.sh` and restart any older pose consumers because DronePose
has new fields. From `~/px4_camera_ws` run each row in its own terminal,
skipping running services. No arming, joystick or flight controller is required
for a stationary test.

| Terminal | Command |
|---|---|
| 1 | `./scripts/sim.sh` |
| 2 | `./scripts/pose.sh agent` |
| 3 | `./scripts/view.sh --headless` |
| 4 | `./scripts/depth.sh` |
| 5 | `./scripts/register_depth.sh --headless` |
| 6 | `source scripts/env.sh && /usr/bin/python3 scripts/field.py spawn` |
| 7 | `./scripts/detect.sh --track --headless` |
| 8 | `./scripts/localization.sh` |
| 9 | `./scripts/pose.sh` |
| 10 | `./scripts/world.sh` |
| 11 | `source scripts/env.sh && ros2 topic echo /localization/objects/world --once --qos-reliability best_effort` |

Append `--switch-axis 7` to terminal 7 to retain manual AI activation. Start
with the switch off, then enable detection. Use only one detector. The existing
window shows optical measurements. Terminal 10 periodically prints world ENU
metres per ID. The ROS topic carries each exact match.

### Frames and timestamps

```text
baylands_enu
  └─ px4_local_enu         /tf        local reference minus world origin
      └─ x500_base_link    /tf        PX4 body position and orientation
          └─ x500_front_optical  /tf_static    fixed camera extrinsics

/localization/drone_pose       DronePose          ─┐
                                                  ├─ exact RGB stamp → TF2 → /localization/objects/world
/localization/objects/camera   CameraObjectArray  ─┘                          WorldObjectArray
```

All three custom types are in px4_camera_interfaces/msg. The output frame
is baylands_enu. Each WorldObject contains the original camera measurement
(including box.track_id, class, confidence and optical point), valid flag and
world position in metres. Use only valid points. Missing depth preserves the
ID with NaN world coordinates. Disabled detection produces an empty disabled
array when matched. The estimate refers to a visible surface. Its location can
change with viewpoint even on a stationary vehicle.

The pose node retains the time-matched VehicleLocalPosition reference
(ref_lat, ref_lon, ref_alt) separately from the moving GPS fix. Interpolation
across a changed reference is forbidden. The world node reads the Baylands
spherical origin from the PX4 SDF. It converts the difference between origins
to metres using WGS84 local east and north curvature radii and a common
simulated altitude datum. It assumes parallel ENU axes and limits reference
separation to 1 km. Do not override the world origin at runtime. The default
SDF has zero heading. Missing reference, unhealthy pose or invalid rotation
suppresses publication. This step does not calculate object GPS coordinates.

Milestone 3 converts NED to ENU and FRD to FLU. Apply these conversions once.
The merged model puts base_link at (0, 0, 0.240) and the RGB optical centre at
(0.120, 0.030, 0.242) in model coordinates. Subtraction gives the fixed mount
(0.120, 0.030, 0.002) relative to base_link. A point (right, down, forward)
becomes (forward, -right, -down) in the parallel body axes. Add the mount,
rotate by the measured body quaternion, add the local drone position and
finally the local origin offset. Depth is already registered to RGB.

The estimator uses its own TF2 buffer populated solely from calibration and
the PX4 pose. It broadcasts the same transforms for observers. The two input
queues retain at most 32 messages each. TF2 keeps two seconds of transforms.
Missing exact pairs are dropped. Gazebo truth and target poses are excluded.
The optional Milestone 3 truth topic describes the Gazebo model origin,
which is offset from base_link. Account for that distinction when comparing.

### Verification

```bash
cd ~/px4_camera_ws
./scripts/test.sh
source scripts/env.sh
/usr/bin/python3 scripts/check_world.py
```

The independent sensor-only check uses a private Gazebo partition and ROS
domain, real RGB and depth rendering, YOLOX-S and ByteTrack. It drives a
camera fixture through seven known poses. Only the prescribed observer pose
is provided in place of telemetry. No target poses are read. Four measurements
per step give median positions. The recorded camera-coordinate change was
0.470 m and maximum world displacement from the first measurement was 0.025 m
for the same person ID. This measures repeatability with known camera poses.

Separately, a disarmed PX4 Baylands test matched 146 sets of camera objects,
PX4 pose and world objects. All seven tracks were present. A separate listener
resolved the broadcast transform. These checks do not establish in-flight
absolute accuracy. The PX4 launch warned about the optional GStreamer camera
plugin and hatchback textures. Gazebo Transport delivered RGB and depth.

For missing output check both inputs with `ros2 topic hz` and inspect
`reference_valid`, `estimator_healthy` and simulation stamps. Inspect TF with
`ros2 run tf2_ros tf2_echo baylands_enu x500_front_optical`. If the node reports
a distant reference, confirm the default Baylands world, PX4_DIR and simulator
origin. If the array is empty, check the AI switch and visible targets.

See [PX4 VehicleLocalPosition](https://docs.px4.io/main/en/msg_docs/VehicleLocalPosition)
and [ROS 2 TF2 Python](https://github.com/ros2/geometry2/tree/jazzy/tf2_ros_py).

## Milestone 5 — simulated WGS84 object coordinates

Prepare the workspace from Ubuntu Bash. The setup script uses an installed
PyProj when available. Otherwise it downloads Ubuntu's python3-pyproj package
using apt and extracts it under build/geographic_deps. It requires system
PROJ libraries and data, already present on the tested Ubuntu machine.
No sudo or system pip installation is used. Repeat setup after cleaning build/.

```bash
cd ~/px4_camera_ws
./scripts/setup_geographic.sh
./scripts/build.sh
./scripts/test.sh
```

Run terminals 1–10 from Milestone 4. Keep the same world, X500 and detector.
Use the following additional terminals in the workspace.

| Terminal | Command |
|---|---|
| 11 | `./scripts/geographic.sh --precision 8` |
| 12 | `source scripts/env.sh && ros2 topic echo /localization/objects/geographic --once --qos-reliability best_effort` |
| 13 | `source scripts/env.sh && /usr/bin/python3 scripts/check_geographic.py` |

The node publishes each received frame and prints at most once per second.
The precision flag accepts 0–10 decimal places for displayed degrees and
defaults to 7. All published coordinates retain float64 precision. A sample
from the disarmed simulation was `#6 car lat=37.41221449 lon=-121.99875180 h=38.536 m`.

### Coordinate conventions

```text
/localization/objects/world       px4_camera_interfaces/msg/WorldObjectArray
  → Baylands local ENU metres
  → inverse topocentric conversion to Earth-centred Earth-fixed XYZ (EPSG:4978)
  → WGS84 latitude, longitude and ellipsoidal height (EPSG:4979)
/localization/objects/geographic  px4_camera_interfaces/msg/GeographicObjectArray
```

The shared SDF reader found latitude 37.412173071650805°, longitude
−121.998878727967° and elevation 38 m in the PX4 Baylands world. The surface
is EARTH_WGS84, axes ENU and omitted heading defaults to zero. Rotated worlds
are rejected. Keep the running simulator and PX4_DIR on the same standard
world definition. Runtime changes to the origin are not detected.

Milestone 4 has already applied the PX4 local reference offset. Use only its
baylands_enu positions here. Adding the drone position or GPS fix again would
shift all observations. Inverse topocentric conversion rotates each ENU
displacement into Earth-fixed axes and adds the origin's Earth-fixed position.
PyProj uses always_xy for the geographic conversion, so longitude comes first
internally. The ROS message names each axis explicitly.

The SDF gives a simulated elevation without a geoid model. We use 38 m as
the WGS84 ellipsoidal origin height, consistent with Gazebo Math LOCAL2.
Altitude is simulated ellipsoidal height. It does not measure height above
terrain or surveyed mean sea level. PX4's AMSL reference uses the common
simulated elevation assumption from Milestone 4. No geoid correction is applied.

The header retains the source ENU frame ID and exposure stamp for matching.
The simulated flag and coordinate_reference identify the output coordinates.
Each object retains its tracking ID, label, confidence and valid flag. Invalid
points and untracked IDs carry NaN coordinates. A disabled detector produces
an empty disabled array. Coordinates estimate visible surfaces. No target
poses, duplicate inference or PX4 control messages enter this node.

### Verification and troubleshooting

The live checker compares exact timestamp pairs against Gazebo Math 7
LOCAL2 using the identical ENU inputs. Its legacy LOCAL helper reverses
horizontal signs. The 15-second test matched 156 frames and 1,092 valid
samples across seven IDs. The largest numerical round-trip residual was
3.16e-9 m. This quantifies numerical consistency only. Independent target
accuracy evaluation belongs to Milestone 6. Median conversion and message
construction time for seven synthetic points was 0.020 ms per array, excluding
DDS transport, logging, inference and camera processing.

If output is missing, check `ros2 topic hz /localization/objects/world` after
sourcing scripts/env.sh. Enable tracking and keep targets within depth range.
For missing PyProj rerun setup and source scripts/env.sh in existing terminals.
For unknown message types rebuild and source the workspace. The test requires
at least ten paired frames and a valid target. Use Ctrl+C to stop the node.

### Files

- scripts/setup_geographic.sh provides the local dependency, scripts/env.sh
  exposes it and scripts/geographic.sh launches the new node.
- GeographicObject.msg describes one tracked point. GeographicObjectArray.msg
  groups the points by exposure and declares the simulated CRS. CMakeLists.txt
  generates both ROS types.
- world_geometry.py shares the validated SDF origin. geographic.py converts
  coordinates and preserves metadata. geographic_node.py handles the ROS
  subscription, publication and terminal precision.
- package.xml declares PyProj and setup.py registers geographic_objects.
- test_geographic.py covers geometry and message validation. scripts/check_geographic.py
  checks the running pipeline against Gazebo Math. This guide records the results.

See [PROJ topocentric conversion](https://proj.org/en/stable/operations/conversions/topocentric.html)
and [PyProj Transformer](https://pyproj4.github.io/pyproj/stable/api/transformer.html).

## Milestone 6 — independent accuracy validation

See the [accuracy report and exported runs](reports/milestone6/README.md).
The default CSV validator has no application publishers. Perception, tracking, pose and
geolocation do not subscribe to the validation output or Gazebo target poses.

Run the Milestone 4 terminals 1–10 with scripts/field.py targets. Start
`./scripts/geographic.sh` in another terminal. Run the following in a new one.

```bash
cd ~/px4_camera_ws
./scripts/validate.sh --seconds 30
```

The launcher builds the evaluation-only C++ mesh reader under build/accuracy_check
using g++, pkg-config and gz-common5-graphics. It runs the Python node with
system Python and the workspace environment. Use the existing ROS domain
and Gazebo partition. Output defaults to a unique directory in build/validation.
Use `--output build/validation/trial1` to choose a fresh directory. The
measurement CSV uses exclusive creation to protect earlier runs. Allow the
timer to finish or press Ctrl+C once. The output path and counts are printed.
Missing signals leave blank cells. Zero valid matches cannot give accuracy.

For a new checkout, initialize the workspace once before starting services.

```bash
cd ~/px4_camera_ws
./scripts/setup_geographic.sh
./scripts/build.sh
./scripts/test.sh
```

The standalone controlled test uses cached Fuel meshes and the existing detector
on a private Gazebo partition and local ROS domain. It launches all its own
components, with no active PX4 required.

```bash
cd ~/px4_camera_ws
source scripts/env.sh
/usr/bin/python3 scripts/check_accuracy.py
```

This scene moves a sensor-only rig and two visual models, adds a screen,
injects NaN depth on a remapped private topic and tests objects past 20 m.
The rig has known poses. It does not quantify airborne PX4 estimator accuracy.
During live manual simulation flight the normal validator can measure the
moving X500 using the same field targets. It never commands a vehicle.

If no rows appear, check `gz topic -l` for /world/baylands/pose/info, enable AI,
confirm `ros2 topic hz /localization/objects/world` and verify
`/usr/bin/python3 scripts/field.py status` after sourcing scripts/env.sh.
A missing raw depth or geographic sample does not remove valid XYZ rows.
Use the matching X500 and field assets. Arbitrary scene objects and the
articulated road demo are outside the supported association set.
Check `pkg-config --modversion gz-common5-graphics` for build failures.

The plugin source loads Gazebo visual triangles and performs ray intersection.
scripts/validate.sh builds it and launches validation_node.py, which owns
subscriptions, bounded queues and CSV capture. validation.py implements
association and reference errors. accuracy_report.py writes grouped statistics,
coverage and plots. scripts/check_accuracy.py controls the isolated test.
test_validation.py covers known geometry, statistics and rejection cases.
The package manifest declares Matplotlib and std_msgs. setup.py registers
validate_objects. The report explains each archived output.

References include [Gazebo Transport Python](https://gazebosim.org/api/transport/13/python.html)
and [Gazebo spherical coordinates](https://gazebosim.org/api/sim/8/spherical_coordinates.html).

## Milestone 7 — per-object position, velocity and heading

The new filter consumes only `/localization/objects/world`
(px4_camera_interfaces/msg/WorldObjectArray). It publishes
`/localization/objects/filtered` (px4_camera_interfaces/msg/FilteredObjectArray)
with the same RGB exposure stamp and baylands_enu frame. The raw topic,
geographic conversion, evaluation and control paths are unchanged. No Gazebo
entity poses, additional inference, camera images or flight commands are used.

Run from ~/px4_camera_ws. Run scripts/build.sh once after adding the two ROS
message definitions. Start each row in a separate terminal, skipping any
components already active.

| Terminal | Command |
|---|---|
| 1 | `./scripts/sim.sh` |
| 2 | `./scripts/pose.sh agent` |
| 3 | `./scripts/view.sh --headless` |
| 4 | `./scripts/depth.sh` |
| 5 | `./scripts/register_depth.sh --headless` |
| 6 | `source scripts/env.sh && /usr/bin/python3 scripts/field.py spawn` |
| 7 | `./scripts/detect.sh --track --headless` |
| 8 | `./scripts/localization.sh --headless` |
| 9 | `./scripts/pose.sh` |
| 10 | `./scripts/world.sh` |
| 11 | `./scripts/filter.sh` |
| 12 | `source scripts/env.sh && ros2 topic echo /localization/objects/filtered --once --qos-reliability best_effort` |
| 13 | `source scripts/env.sh && /usr/bin/python3 scripts/check_filter.py` |

For joystick control append `--switch-axis 7` to terminal 7 and enable AI
after startup. For the existing camera window omit --headless in terminal 8.
Geographic output may run independently. The live check expects a stationary
scene and collects 15 seconds. The filter logs a sample once a second and
publishes on every fresh input. No RViz configuration is required.

### State and configuration

Each positive ByteTrack ID gets a six-state constant-velocity Kalman filter.
The implementation factors it into independent east, north and up axes.
For each axis the transition and continuous white acceleration covariance are

```text
F = [[1, dt], [0, 1]]
Q = process_noise * [[dt³/3, dt²/2], [dt²/2, dt]]
H = [1, 0]        R = measurement_std²
```

dt comes from consecutive exposure timestamps. The filter predicts the next
position using velocity, then weights each new measurement by its uncertainty.
Covariance uses the Joseph update. The three axes share the same noise model.
A row-major 3 by 3 position covariance in square metres is published. It is
conditional on this model and excludes common errors such as biased yaw.
The printed sigma is the modelled position standard deviation per axis.

| Option | Default | Meaning |
|---|---:|---|
| --measurement-std | 0.045 | Short-term position noise in metres |
| --process-noise | 1.0 | White acceleration spectral density in m²/s³ |
| --gate | 16.27 | Maximum squared Mahalanobis distance in three dimensions |
| --max-age | 0.6 | Prediction horizon in simulation seconds |

These are tuning choices for simulation. Higher process noise follows changes
more quickly. A second startup check rejects jumps beyond 30 m/s times elapsed
time plus six measurement standard deviations. Sudden real accelerations can
also trigger rejection. Change one setting at a time and repeat the checks.

- MEASURED (1) means a fresh accepted sample updated the estimate.
- PREDICTED (2) means missing, invalid or rejected data. Check outlier_rejected
  and measurement_age_ms. Predictions do not count as new measurements.
- LOST (3) invalidates the position, covariance, speed and heading with NaN.
  Expiration emits one lost event when the ID is absent. A fresh observation
  after expiry starts a new filter. Duplicate IDs retire the ambiguous state.
- ID zero is ignored. Changed labels restart the track. AI off emits an empty
  disabled array and clears all histories. A clock rewind resets the bank.
- If all world frames stop for two wall seconds, the watchdog emits one lost
  array with stream_stale set and the last input timestamp. It does not
  advance simulation time. Pausing Gazebo can trigger this guard.

Velocity in m/s becomes available after at least four accepted samples spanning
at least 250 ms. Check velocity_valid. Speed is the length of the 3D velocity.
Horizontal course is atan2(east velocity, north velocity), clockwise from north
in degrees. It is valid only when horizontal speed exceeds both 0.15 m/s and
two modelled velocity standard deviations. Check heading_valid. Direction of
travel is distinct from vehicle body orientation. A visible point can change
as a target turns or becomes occluded.

### Verification and results

```bash
cd ~/px4_camera_ws
./scripts/build.sh
./scripts/test.sh
source scripts/env.sh
/usr/bin/python3 scripts/compare_filter.py
```

The offline check writes build/filter_check/comparison.csv. The archived
[comparison](reports/milestone7/comparison.csv) was generated with defaults.
Milestone 6 stores truth and signed residuals, so the replay reconstructs the
original measured point as their sum. Only that point, the ID, label, validity
and timestamp enter the filter. The scorer compares positions with the same
visible surface reference at the same instant. Invalid-only scenarios have
no paired coordinates to score. No valid points were gated out in this replay.

| Trial | Observations | Raw 3D RMSE | Filtered 3D RMSE |
|---|---:|---:|---:|
| Stationary PX4 Baylands replay | 854 | 19.29 cm | 19.30 cm |
| Moving targets replay | 54 | 3.51 cm | 3.95 cm |
| Moving camera replay | 26 | 2.63 cm | 2.63 cm |

The RMS length of consecutive position changes for the same stationary ID
fell from 8.20 to 6.49 mm on replay. In a separate disarmed PX4 Baylands run
the corresponding figure fell from 7.63 to 5.91 mm (22.6%) over 135 matched
frames with seven IDs. Median apparent speed was 0.027 m/s at rest. Step size
is a jitter measure only for stationary objects. It includes real movement in
other scenarios. Filtering does not remove the directional bias from Milestone 6.

For the moving-target replay, each ID's reference trajectory was fitted with
a straight line against time. Projecting raw minus filtered position along
this velocity and dividing by speed gives a time-equivalent shift. Median
signed shift was 0 ms and the 95th percentile absolute shift was 76 ms.
This is a proxy, not pipeline latency. Gaps up to 2.034 seconds cause restarts.
Only 24 of 54 moving samples passed velocity warmup. Speed MAE against fitted
speed was 0.071 m/s. The same recordings informed tuning and scoring.

A controlled 20 Hz step from rest to 1 m/s reached 90% speed after 250 ms
with 3.26 cm peak trailing distance. The regression test allows 10 cm peak
lag and 15% speed error after 300 ms for this example. These are engineering
checks, not flight constraints. The seven-object Python update took a median
0.246 ms in one replay, excluding transport and perception.

A second live simulation moved field_car_2 west in small increments at a
commanded 1.30 m/s for six simulation seconds while the drone stayed disarmed.
Track 5 retained its ID. Between 1.0 and 5.9 seconds, 40 of 41 outputs had
valid measured velocity. Median speed was 1.319 m/s, speed MAE against the
command was 0.076 m/s and median course was 270.32°. Individual courses
varied as the visible surface moved. A separate private ROS test verified
outlier rejection, missing frames, loss, reacquisition and the stream timeout.

### Files and troubleshooting

FilteredObject.msg defines one estimate. FilteredObjectArray.msg groups estimates
by exposure. CMakeLists.txt generates their ROS bindings. position_filter.py
owns the Kalman state and life cycle. filter_node.py handles ROS messages,
settings, logging and timeout. scripts/filter.sh launches that node.
scripts/check_filter.py checks live stamps, IDs, speed and covariance.
scripts/compare_filter.py replays recorded observations. test_position_filter.py
tests the mathematics and failure cases. The comparison CSV records replay
statistics. No additional dependencies were installed.

For unknown types rebuild and source scripts/env.sh. For no output check
`ros2 topic hz /localization/objects/world`. Confirm AI is enabled, world
timestamps advance and local position is valid. Missing heading at rest and
missing speed during warmup are expected. Frequent losses require checking
upstream gaps before extending prediction time. Stop the node with Ctrl+C.

## Milestone 8 — RViz2 and visualization

Milestone 7 supplied filtered coordinates and velocities. The new read-only
display puts them on a one-metre grid so you can check direction, scale,
motion and disagreement with Gazebo while the OpenCV windows stay available.
It never arms, commands or spawns a drone.

![Baylands with RViz, geographic panel, YOLOX and RGB](reports/milestone8/visualization.png)

### Start from a fresh workspace session

Run the build and tests once. The existing environment already provided RViz2,
visualization_msgs, diagnostic_msgs and PyQt5. The optional reference layer
uses the Milestone 6 Gazebo mesh helper, compiler and cached field assets.

```bash
cd ~/px4_camera_ws
./scripts/build.sh
./scripts/test.sh
```

Open **separate terminals** in ~/px4_camera_ws, one per numbered line.
Skip components already running. Wait for the X500 to appear before running
the camera and field commands. QGroundControl is optional for this check.

| Terminal | Command | Purpose |
|---|---|---|
| 1 | `./scripts/sim.sh` | Baylands and the original X500 |
| 2 | `~/Downloads/QGroundControl-x86_64.AppImage` | Optional ground station |
| 3 | `./scripts/pose.sh agent` | PX4 DDS agent |
| 4 | `source scripts/env.sh && /usr/bin/python3 scripts/field.py spawn` | Seven reference objects, exits after verification |
| 5 | `./scripts/view.sh` | Native RGB preview and ROS bridge |
| 6 | `./scripts/depth.sh` | Attach or check the depth sensors and bridge depth |
| 7 | `./scripts/register_depth.sh --headless` | Align depth to RGB |
| 8 | `./scripts/detect.sh --track` | YOLOX and ByteTrack preview |
| 9 | `./scripts/localization.sh --headless` | Camera-relative measurements |
| 10 | `./scripts/pose.sh` | Synchronized PX4 pose |
| 11 | `./scripts/world.sh` | Transform measurements to Baylands |
| 12 | `./scripts/filter.sh` | Filtered points, uncertainty and velocity |
| 13 | `./scripts/geographic.sh` | Simulated geographic fixes for the optional panel |
| 14 | `./scripts/rviz.sh --panel --truth` | RViz, geographic table and field reference |
| 15 | `source scripts/env.sh && ros2 topic echo /localization/diagnostics --once` | Check data arrival |

Use `./scripts/rviz.sh` alone for estimates. Use `--markers-only` without
`--panel` when running without a display. On a desktop, use the mouse wheel
to zoom, left drag to orbit and middle drag to pan. Hide Displays to reclaim
space. Scroll the table on smaller windows. Close RViz or use Ctrl+C in its
terminal to stop the display group. Leave the other components running.

### Data flow and interpretation

```text
RGB + registered depth + tracked pixels -> camera points
camera points + PX4 pose -> world points -> Kalman filter -> RViz and panel
                               |-> simulated WGS84 -> panel
                               |-> validator <- Gazebo field meshes and poses
PX4 pose + camera calibration -> RViz       |-> RViz reference layer only
```

All topic names below start with /localization/. The inputs use
px4_camera_interfaces/msg types with sensor-data QoS. The four marker outputs
use reliable, volatile visualization_msgs/msg/MarkerArray.

| Topic | Type | Role |
|---|---|---|
| drone_pose | DronePose | Body pose at RGB exposure |
| objects/filtered | FilteredObjectArray | Tracked points and covariance |
| objects/geographic | GeographicObjectArray | Raw simulated coordinates matched by header and ID |
| objects/world | WorldObjectArray | Raw measurements for comparison |
| airframe | MarkerArray | X500 body, rotors, body and optical axes, RGB field of view |
| markers | MarkerArray | Position, class, ID, uncertainty and velocity |
| trajectories | MarkerArray | Recent accepted filtered positions |
| ground_truth | MarkerArray | Optional independent surface hits and raw errors |
| diagnostics | diagnostic_msgs/msg/DiagnosticArray | Pose and filter availability at 1 Hz |

The fixed frame is baylands_enu (east, north, up). The X500 body axes point
forward, left and up. Optical axes point right, down and forward. Red, green
and blue arrows indicate X, Y and Z. The cyan camera outline starts at the
calibrated lens offset rotated with the drone. Its width at 3 m is
3 × image width / focal length in pixels. Height follows the same rule.
The 3 m length is a drawing choice, independent of sensing range.

The small green point is a filtered visible-surface estimate. The raised
sphere (person) or cube (vehicle) and ID are labels, not measured dimensions.
Yellow ~ indicates prediction. Red ! indicates a rejected observation.
A velocity arrow extends from p to p + v × 1 second for valid speeds of at
least 0.15 m/s. Paths retain up to 120 accepted samples or six seconds,
breaking after gaps over 0.6 s. The transparent ellipsoid extends two standard
deviations along each principal covariance axis. The table shows east-axis
standard deviation, course clockwise from north and raw simulated WGS84
ellipsoidal height. A dash means unavailable or unmatched.

Blue marks the independent mesh hit from the validator. Orange connects it
to the **raw** measurement from that exposure. The label gives the straight-line
distance in centimetres. It is not the error of the green filtered point.
The validator waits for matching poses, so its layer can lag live estimates.
Only the seven named field models are supported for reference. Other tracked
objects can still appear as estimates. Unmatched objects get no invented truth.

### Implementation and checks

- config/localization.rviz stores the grid, axes, layers and starting view.
- scripts/rviz.sh manages the display processes and options.
- src/px4_geolocation/package.xml declares the runtime dependencies.
- In src/px4_geolocation/px4_geolocation, markers.py builds geometry,
  tracks history and deletes expired IDs. visualization_node.py handles ROS
  and diagnostics. geo_panel.py renders the scrollable PyQt5 table.
  validation_node.py adds a separate display-only mode to the CSV evaluator.
- src/px4_geolocation/test/test_markers.py tests camera rotation, uncertainty,
  ID handling, trails, deletion, reference errors and geographic matching.
- reports/milestone8/visualization.png records the resized windows together.
  GEOLOCATION.md maintains this guide and checklist.

All three packages built. 136 tests passed with three protobuf deprecation
warnings. A private disarmed Baylands SITL run showed "Pose live / Tracks 7 active"
with four people and three vehicles. Moving the field pickup produced a trail
over one metre and velocity markers. Stopping inputs cleared the scene and
table. Explicit deletes handle missing IDs and a two-second marker lifetime
covers publisher loss. A resized preview showed 30.1 display FPS and 15.0 Hz
YOLO inference at 1280×960 in one sample. This is not a throughput benchmark.
A separate four-second static CSV check scored 147/147 detections with
18.9 cm mean raw 3D surface error and 28.0 cm at the 95th percentile.
This short check does not characterize moving-target accuracy.

If the grid is empty, check diagnostics, the agent, pose health, tracking and
the filter. Check that all terminals share ROS_DOMAIN_ID. For missing geographic
values check geographic.sh and matching timestamps. For missing blue points
check --truth, field names, Gazebo partition and cached meshes. The existing
hatchback texture warnings did not prevent mesh scoring. In a small window
labels can overlap, so zoom or use the table. If headless, omit the panel.

See the [ROS 2 Jazzy Marker definition](https://github.com/ros2/common_interfaces/blob/jazzy/visualization_msgs/msg/Marker.msg)
for namespaces, IDs, deletion and lifetime.

## Milestone 9 — performance profiling and optimization

**Checkpoint** — Implemented and tested. Milestone 10 is pending. No changes
to PX4, flight control, model weights, camera resolution, ROS messages or topic names.
The running desktop pipeline was left alone. Already running Python processes
keep the old code until restarted.

### What changed

The existing detector shared one frame with a separate YOLOX worker. It waited
for another camera callback to collect a completed result. The unswitched
ROS detector now checks every 4 ms, with the single-threaded ROS executor
serializing delivery. It still submits only fresh frames with at most one
inference in flight. The switch-controlled path continues checking the
controller on camera frames. Detections keep the original header. Stamped
results older than 350 ms by simulation age or worker wall time are dropped.
No predicted preview frames are published as new observations.

Registration caches constant CameraInfo content, ray offsets and NumPy
scratch arrays. Its single callback writes into a fresh ROS depth message
through a float32 view, avoiding a 4,915,200-byte copy per registered image.
Nearest-surface handling and NaN holes are preserved. Registration instances
own mutable scratch space and should not be shared by concurrent callbacks.
Headless localization subscribes to full RGB only when an overlay is requested.
It checks subscriber demand every 250 ms. Allow a few frames for discovery.

```text
Gazebo RGB -> ROS RGB -> YOLOX worker -> ByteTrack -> stamped boxes
RGB + depth -> registration -> exact stamp join with boxes -> camera XYZ
camera XYZ + existing PX4 pose -> TF lookup -> world -> geographic / filter
```

The [Milestone 8 terminal table](#milestone-8--rviz2-and-visualization)
remains the launch guide, including topic types and separate commands.
For the normal desktop pipeline, restart only terminals 7, 8 and 9 when
convenient. Use the same detector switch options you normally use. There is
no need to restart PX4. The optional profiler requires system Python 3.12,
psutil, NumPy, the existing ROS/Gazebo packages and nvidia-smi for GPU samples.
No new packages were installed.

### Reproduce

Build and run tests from the workspace. The last command uses a private
sensor-only scene with a moving pedestrian and stationary SUV.

```bash
cd ~/px4_camera_ws
./scripts/build.sh
./scripts/test.sh
source scripts/env.sh
/usr/bin/python3 scripts/check_localization.py
```

To profile, keep the Baylands sensors and /localization/drone_pose active.
Use a separate terminal and an unused domain. The command launches a temporary
copy of the perception pipeline including a GPU worker on that domain. It
subscribes to existing Gazebo sensors and relays only DronePose into the
private domain. It adds compute load. For less GPU competition, close the
ordinary detector during a dedicated test. Keep it running to reproduce the
shared-load comparison here. Avoid other workload changes during a trial.

```bash
cd ~/px4_camera_ws
source scripts/camera_env.sh
/usr/bin/python3 scripts/profile_pipeline.py --domain 78 --seconds 20
```

Expect a profile directory, then rates and latency statistics after 10 s
warm-up and the sample window. Use --headless on a machine without a display.
This omits the display measurement. Check build/profiles/<run>/*.log for
missing stages. Empty geographic arrays still count as pipeline updates.
If no valid fixes are reported, check camera visibility, tracking and exact
timestamps. Use this separate offline check for nonempty coordinate arrays.

```bash
cd ~/px4_camera_ws
source scripts/env.sh
/usr/bin/python3 scripts/profile_pipeline.py --replay
```

### Results and limits

[Before CSV](reports/milestone9/before.csv) and [after CSV](reports/milestone9/after.csv)
record one 20-second window each, with the user's original pipeline and RViz
active. Private OpenCV windows used Xvfb. The X500 faced away from the seven
objects. Live measurements are for empty detection arrays and include contention
from the other detector. They do not establish sustained single-worker throughput,
moving-object accuracy or live per-object latency.

| Stage or system metric | Before | After |
|---|---:|---:|
| Gazebo RGB stamp cadence, simulated Hz | 30.00 | 30.00 |
| Gazebo RGB callback Hz | 27.30 | 27.85 |
| ROS RGB detector delivery Hz | 27.20 | 27.90 |
| Detector imshow calls/s | 27.20 | 27.90 |
| Actual YOLOX calls/s | 8.00 | 8.10 |
| ByteTrack updates/s | 8.00 | 8.10 |
| Gazebo and ROS depth Hz | 27.25 | 27.90 |
| Registered depth Hz | 24.15 | 24.05 |
| Camera localization Hz | 7.30 | 7.15 |
| World, geographic and filtered Hz | 6.35 | 6.10 |
| Mean inference ms | 104.74 | 103.03 |
| Mean projection ms | 16.82 | 16.25 |
| Mean TF lookup / world projection ms | 0.266 / 0.145 | 0.243 / 0.131 |
| Mean geographic conversion ms | 0.046 | 0.039 |
| Mean RGB to geographic ms | 160.22 | 135.09 |
| 95th percentile RGB to geographic ms | 215.87 | 185.28 |
| Mean RGB to filtered ms | 160.22 | 135.05 |
| Host CPU / GPU utilization % | 63.4 / 69.3 | 61.8 / 69.6 |
| Host used RAM GiB / GPU memory MiB | 11.80 / 2967 | 11.89 / 2936 |

Rate = completed events divided by wall seconds. Source cadence uses the
first and last Gazebo RGB simulation stamps over the entire trace. Callback
rates reflect observed delivery. Display counts calls to imshow, not monitor
refresh. Latency subtracts monotonic host timestamps at the Gazebo RGB
callback and ROS publication for exactly matching simulation stamps (127
before and 122 after). It excludes rendering before receipt and downstream
display. Independent window boundaries can differ by one frame. P95 means
95 percent of observed durations were at or below this value.

Mean latency fell about 15.7% in these samples. Geographic throughput fell
slightly. A 30 Hz budget is 33.3 ms per result. Inference alone averaged
103 ms under this load. This milestone did not achieve 30 Hz inference.
The profiler samples whole-host CPU, RAM and GPU 0 approximately once a
second. Unavailable GPU telemetry is omitted.

Three packages built and 139 automated tests passed with three deprecation
warnings. The isolated Gazebo check verified exact headers, stable IDs 1 and 2,
motion, depth, the 1280×960 overlay and clean shutdown. Offline replay
reconstructed recorded world measurements from the Milestone 6 CSV and
converted 854 valid fixes in 122 frames. Mean conversion was 0.090 ms per
seven-object frame and mean filtering was 0.529 ms. This replay is separate
from live perception. No new accuracy claim is made.

### File responsibilities

- scripts/profile_pipeline.py launches isolated probes, records events, summarizes
  rates and resource use, and runs the offline coordinate replay.
- src/px4_camera/px4_camera/detector.py handles early result publication and
  OpenCV event polling. tracking.py manages the worker, duplicate stamps and age.
- src/px4_camera/test/test_perception.py checks early collection, duplicate
  prevention and stale results.
- src/px4_geolocation/px4_geolocation/depth_registration.py performs vectorized
  projection and robust depth sampling. registration_node.py owns calibration
  messages and output storage. localization_node.py manages RGB preview demand.
- src/px4_geolocation/test/test_registration.py checks output buffer reuse,
  holes and invalid layouts.
- reports/milestone9/before.csv and after.csv hold the measured summaries.
  GEOLOCATION.md stores the checklist, results and restart procedure.

## Milestone 10 — unified geolocation

The earlier workflow used separate terminals for each stage. ROS 2 launch
now supervises the geolocation processes together. The existing simulator,
manual controls and desktop console remain independent. No flight command
publisher, arming action or replacement vehicle is included.

### Start and stop

Use separate terminals in ~/px4_camera_ws. On a fresh checkout run
`./scripts/build.sh` first. Keep the existing PX4 checkout, ROS overlay,
model assets and simulation calibration described above.

| Terminal | Command |
|---|---|
| 1 | `./scripts/sim.sh` and wait for the X500 camera |
| 2 | `~/Downloads/QGroundControl-x86_64.AppImage` if desired |
| 3 | `./scripts/geolocation.sh` |
| 4 | `source scripts/env.sh && /usr/bin/python3 scripts/traffic.py --near` |
| 5 | `source scripts/env.sh && ros2 topic echo /localization/health --once` |

For the seven stationary reference targets, replace terminal 4 with
`source scripts/env.sh && /usr/bin/python3 scripts/field.py spawn`.
Only those named models support the optional truth layer. Detection starts
enabled by default. To control it by a previously configured switch, set
switch_axis to the matching auxiliary axis in config/geolocation.yaml,
start with the switch off and use live mode. A switch enables visual
detection only. Fly manually in simulation as before.

- Existing console RGB and tracking publishers → run
  `./scripts/geolocation.sh mode:=console`. Leave the console running.
- Existing Micro XRCE-DDS Agent → append `agent:=false`. The default agent
  uses UDP 8888. The pose launcher uses the matching px4_msgs overlay.
- No windows → append `headless:=true`. Marker topics remain available.
- Custom settings → `./scripts/geolocation.sh config:="$PWD/config/geolocation.yaml"`.
  Copy the file and change the path for a personal profile. YAML sets the
  mode, agent, display, device, confidence, switch, registration tolerance,
  filter measurement standard deviation and wall-time warning threshold.
  CLI mode, agent and headless values override the file. Use
  `./scripts/geolocation.sh --show-args` to inspect options.
- Stop with Ctrl+C. A required process exiting also closes the launch group.
  The launcher never stops external processes. A managed DDS agent can show
  exit code -2 after an intentional SIGINT. Investigate any earlier exit.
  Closing a required viewer can stop the group. The independent terminals
  in Milestone 8 remain available for per-node debugging.

### Final architecture and contracts

```text
Baylands X500 RGB ── viewer ─┬─ YOLOX-S → ByteTrack ── stamped boxes ─┐
                             └─ RGB calibration ──────────────────────┤
X500 D435 depth ── depth bridge → RGB registration ───────────────────┤
                                                 exact stamp join → camera XYZ
PX4 SITL → DDS agent → synchronized vehicle pose ─────────────────────┤
                                                        TF2 → world ENU
                                                           ├─ simulated WGS84
                                                           └─ filter → velocity
pose + filtered objects → RViz markers       filtered + WGS84 → optional panel
Gazebo mesh hits → optional validation display only
CameraInfo + tracks + pose + results → /localization/health
```

| Contract | Where to find the complete definition |
|---|---|
| RGB, depth images, both CameraInfo streams and registered depth | Milestone 1, Data flow and timestamp contract |
| /perception/detections and /perception/tracks (CameraBoxArray), /localization/objects/camera (CameraObjectArray), /localization/image (Image) | Milestone 2 |
| /camera/yolo/image (sensor_msgs/msg/Image) | Native annotated BGR8, sent on demand |
| /fmu/out inputs, /localization/drone_pose (DronePose), optional /localization/drone_pose/truth | Milestone 3 |
| /tf and /tf_static (tf2_msgs/msg/TFMessage), /localization/objects/world (WorldObjectArray) | Milestone 4 |
| /localization/objects/geographic (GeographicObjectArray) | Milestone 5 |
| /localization/objects/filtered (FilteredObjectArray) | Milestone 7 |
| /localization/airframe, markers, trajectories, ground_truth and diagnostics | Milestone 8, Data flow and interpretation |
| /localization/health (diagnostic_msgs/msg/DiagnosticArray) | 2 Hz wall-time freshness of seven streams |

Custom messages use px4_camera_interfaces/msg. The calibrated parallel pinhole
cameras use x500_d435_depth_optical and x500_front_optical (right, down,
forward). For each pixel, X=(u−cx)Z/fx and Y=(v−cy)Z/fy. Translate the depth
point into RGB optics, project it, and retain the nearest valid Z. Take the
robust central depth and back-project the box centre. Range is the Euclidean
length of that point. It describes a visible surface. The object centre can
lie behind it.

PX4 NED becomes ENU by swapping north/east and negating down. Body FRD
becomes FLU by negating right/down. The fixed optical transform, synchronized
body rotation and translation, and local origin offset give the chain
baylands_enu ← px4_local_enu ← x500_base_link ← x500_front_optical.
Geographic conversion uses inverse topocentric ENU → ECEF → WGS84 with
ellipsoidal height. See Milestones 1–5 for intrinsics, mount offsets, timing,
datum assumptions and exact equations. Milestone 7 describes filtering,
velocity, covariance and prediction limits. Replay supplies the same stamped
pose contract without PX4 or external truth.

### Record and replay

With the live pipeline running, record only the three inputs needed for
reprocessing. Raw images alone can reach about 159 MB/s at 30 Hz. Check
free disk space and keep captures short. Stop recording with Ctrl+C.

```bash
cd ~/px4_camera_ws
source scripts/camera_env.sh
mkdir -p build/bags
ros2 bag record -s mcap -o build/bags/run01 --topics \
  /camera/image_raw /camera/depth/image_raw /localization/drone_pose
```

Pick a new output directory each time. Check message counts with
`ros2 bag info build/bags/run01`. Use an unused ROS domain for both playback
terminals. Wait for the launcher's waiting message before starting playback.

**Replay terminal 1**

```bash
cd ~/px4_camera_ws
export ROS_DOMAIN_ID=79
./scripts/geolocation.sh mode:=replay
```

**Replay terminal 2**

```bash
cd ~/px4_camera_ws
source scripts/camera_env.sh
export ROS_DOMAIN_ID=79
ros2 bag play build/bags/run01 --read-ahead-queue-size 6 \
  --qos-profile-overrides-path config/geolocation_playback.yaml
```

Replay skips the simulator bridges, live pose, DDS agent, physical switch and
Gazebo truth. Original sensor timestamps are preserved. The health timer uses
wall time, so paused replay intentionally reports stale streams. Reduce the
playback rate with `--rate 0.5` if the workstation drops messages.

### Diagnostics and recovery

```bash
cd ~/px4_camera_ws
source scripts/env.sh
gz topic -l | grep '/image$'
/usr/bin/python3 scripts/stereo.py status
ros2 topic list -t
ros2 topic info -v /camera/image_raw
ros2 topic echo /localization/health --once
ros2 topic hz /localization/objects/geographic
```

The health topic reports Streaming, AI off, or Waiting for the missing
streams. Streaming means fresh messages, including empty object arrays.
Inspect each object's valid flag before using coordinates. CameraInfo
timestamps monitor RGB and depth without another full-image subscription.
Frozen timestamps time out. Missing depth prevents new 3D joins. Missing
healthy PX4 pose prevents new world transforms. The filter expires stale
tracks and RViz removes old markers. Restoring fresh inputs permits new
measurements. Restart the group after a bridge exits or a camera topic changes.
For duplicate publishers use the matching mode or stop the redundant node.
For pose warnings check the estimator, overlay, agent port and domain.
For replay stalls source camera_env.sh and use the playback QoS file.

### Verification and file guide

```bash
cd ~/px4_camera_ws
./scripts/build.sh
./scripts/test.sh
source scripts/env.sh
/usr/bin/python3 scripts/check_geolocation.py
```

The integration check uses an isolated Gazebo sensor fixture, a known static
pose, temporary MCAP and a separate ROS domain. It replays twice at 5 Hz,
requires a valid geographic fix and position marker, stops playback to
check stale input warnings and verifies shutdown. It needs Gazebo rendering,
cached SUV and standing-person assets, rosbag2 with MCAP and temporary storage.
The 5 Hz pace is a test setting. It is not a throughput result.

- scripts/geolocation.sh loads the workspace. launch/geolocation.launch.py
  checks prerequisites and duplicate publishers, starts the selected jobs
  and supervises shutdown. The launch file is workspace-relative.
- config/geolocation.yaml sets the stack defaults. config/geolocation_playback.yaml
  bounds playback queues and specifies best-effort sensor delivery.
- src/px4_geolocation/px4_geolocation/stack.py validates settings, selects
  processes and publishes diagnostics. package.xml declares dependencies.
- src/px4_geolocation/test/test_stack.py checks plans, invalid configuration
  and stream freshness. scripts/check_geolocation.py implements the MCAP test.
- .vscode/tasks.json adds live, console, headless replay and integration tasks.
  README.md gives the short startup sequence. GEOLOCATION.md is this runbook.

The existing [accuracy report](reports/milestone6/README.md) measured
18.6 cm mean 3D surface error over 854 static Baylands samples. See
Milestone 9 for separate throughput numbers and the shared-GPU caveat.
This integration adds no new accuracy or 30 Hz inference claim.

References include the [PX4 ROS 2 guide](https://docs.px4.io/main/en/ros2/user_guide),
[Gazebo Harmonic documentation](https://gazebosim.org/docs/harmonic/),
[ROS 2 Jazzy launch event handlers](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Intermediate/Launch/Using-Event-Handlers.rst)
and [rosbag2 Jazzy instructions](https://github.com/ros2/rosbag2/blob/jazzy/README.md).

**Milestone 10 checkpoint.** All three packages built. 154 tests passed with
three protobuf deprecation warnings. Both MCAP passes produced geographic
fixes and 3D markers, reported input loss and shut down cleanly. A separate
headless live-mode sensor fixture produced tracked objects, detected missing
PX4 pose and withheld world results. The agent was exercised on an isolated
port. A full manual flight and desktop console session with this launcher
were not performed. The existing Gazebo server was left untouched.
