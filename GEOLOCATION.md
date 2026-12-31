# X500 simulation geolocation

## Milestones

- [x] 0. Audit and baseline
- [x] 1. Camera calibration and RGB-depth registration
- [ ] 2. Camera-relative 3D measurements from tracked detections
- [ ] 3. Time-aligned drone pose
- [ ] 4. World coordinates
- [ ] 5. WGS84 coordinates
- [ ] 6. Independent ground-truth evaluation
- [ ] 7. Filtering and velocity
- [ ] 8. RViz2 and visualization
- [ ] 9. Performance profiling
- [ ] 10. Final integration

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

| Camera | Size | HFOV × VFOV (degrees) | fx = fy (px) | cx, cy (px) | Body origin in metres (forward, left, up) |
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
