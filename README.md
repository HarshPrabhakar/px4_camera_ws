# X500 camera • ROS 2 Jazzy and Gazebo Harmonic

This workspace uses the installed PX4 checkout at ~/src/PX4-Autopilot.
Keep that repository and its Gazebo models in place. Python dependencies
are provided by system Python 3.12, ROS Jazzy, gz.transport13, gz.msgs10,
OpenCV and NumPy. Scripts disable user Python packages locally to avoid
the installed NumPy mismatch. Run scripts from ~/px4_camera_ws in Bash.

## Unified geolocation

From this workspace, build once with `./scripts/build.sh`. Start
`./scripts/sim.sh` in one terminal and wait for the Baylands X500. In a
second terminal run `./scripts/geolocation.sh`. In a third terminal run
`source scripts/env.sh && /usr/bin/python3 scripts/traffic.py --near`
for moving targets. Start QGroundControl separately if desired.

If the desktop console already runs **Start vision stack**, use
`./scripts/geolocation.sh mode:=console` instead. Append `agent:=false`
when you already have the DDS agent. Avoid starting duplicate components.
Ctrl+C in the geolocation terminal closes its processes and leaves the
external simulator, console and QGroundControl alone.

See the [integration guide](GEOLOCATION.md#milestone-10--unified-geolocation)
for settings, diagnostics, recording, replay and tests.

## Desktop console

Run `./scripts/console.sh` or choose **Open PX4 Camera Console** in VS Code
under **Terminal → Run Task**. Build once with `./scripts/build.sh` on a fresh
checkout. The console uses system Python, GTK 3, VTE, Wnck and Gazebo Harmonic.
The Ubuntu desktop packages are `python3-gi gir1.2-gtk-3.0 gir1.2-vte-2.91
gir1.2-wnck-3.0`. Use an X11 desktop for window embedding.

- **Flight deck** opens `~/Downloads/QGroundControl-x86_64.AppImage`. Set
  `QGC_APPIMAGE` for a different executable or pass `--no-qgc` to skip startup.
  Choose **Attach QGC** for an existing window. **Detach** restores an external
  window. QGC runs independently and can stay open when the console closes.
- **Start vision stack** starts Baylands, the RGB viewer and YOLOX + ByteTrack
  in separate panes. The viewer waits up to three minutes for its camera.
  The detector subscribes to ROS and waits for frames. If simulation or the
  viewer is already running elsewhere, start only the missing tasks individually.
  **Stop** sends Ctrl+C to that managed terminal. Tasks started manually are
  independent of these buttons. The side panel runs local simulation and vision
  processes. It does not arm a vehicle or send commands to an onboard computer.
- **Live telemetry** reads Gazebo NavSat and motor velocity commands for
  `x500_mono_cam_0`. Override the model with `X500_MODEL`. Altitude is GPS
  altitude, speed is horizontal, and motor values are requested rad/s, not
  measured RPM. A dash means no fresh sample within three seconds.
- **Apply via terminal** opens the terminal workspace. **Open 2 × 2 terminals**
  fills an empty workspace with four shells or adds panes up to four. Split a
  pane left/right or top/bottom using its title bar and drag dividers to resize.
  Shells inherit `scripts/env.sh` and start at the repo root. Use **Files to run**
  in a free shell, edit the command and press **Run** or Enter to run from
  the root. You can also type directly into the shell and use Ctrl+Shift+C/V
  to copy and paste. Exited tasks leave their output and a shell in the pane.

## Start

1. In terminal 1 run ./scripts/sim.sh for Baylands or ./scripts/sim.sh default.
   This invokes PX4_GZ_WORLD=baylands make px4_sitl gz_x500_mono_cam
   for Baylands. Skip if a supported simulation is already playing.
   A plain gz_x500 needs the previous runtime camera or a restart with this script.
2. In terminal 2 run ./scripts/view.sh once the model appears. Q closes
   the viewer and stops ROS publishing. Keep it running for other subscribers.
3. In terminal 3 run source scripts/env.sh then ros2 topic hz /camera/image_raw.
   Optional QGroundControl launch in another terminal is ~/Downloads/QGroundControl-x86_64.AppImage.
   The image is displayed in OpenCV. No MAVLink video or flight commands are sent.

## Development

Open code . and use Ctrl+Shift+B for the viewer. Edit
src/px4_camera/px4_camera/viewer.py for image processing. The original ROS
image is published before local display. Use sensor data QoS and simulation
timestamps. No optical TF or camera calibration is published.
Use ./scripts/build.sh after package metadata changes or on a clean checkout.
Run `./scripts/test.sh` for the full camera test suite or
`./scripts/test.sh -k yolo` for YOLO tests. The script uses system Python
and the workspace source without starting Gazebo or converting models.
Generated build, install and log directories are managed by colcon.

In VS Code, use **Terminal → Run Task** to build, test, or launch components.
For tracking, start Baylands, run **View X500 camera**, then run
**Run YOLOX + ByteTrack from ROS** in another terminal. The viewer publishes
`/camera/image_raw` for the detector. The stereo tasks require the setup
described below. Each task starts only its selected component.

VS Code limits Python analysis to `src/` and `scripts/`. Search and file
watching skip `build/`, `install/`, `log/` and `.models/`. You can still
open those folders in Explorer and use the terminal to inspect logs.

If detection fails, check gz topic -l | grep /image and set
GZ_CAMERA_TOPIC=/exact/topic ./scripts/view.sh using the actual RGB image topic.
Keep the same GZ_PARTITION and ROS_DOMAIN_ID across terminals. Restart the viewer
after switching worlds. The legacy /x500/front/image is supported when present.

## References

- https://docs.px4.io/main/en/sim_gazebo_gz/vehicles
- https://docs.px4.io/main/en/sim_gazebo_gz/worlds
- https://gazebosim.org/api/transport/13/python.html

## Baylands field

In a separate terminal after Baylands starts, run the following from this workspace.

```bash
source scripts/env.sh
/usr/bin/python3 scripts/field.py spawn
/usr/bin/python3 scripts/field.py status
```

The script asks Gazebo to load three parked vehicles and four standing people.
They stay 7–17 metres along +X from the original launch point, within 5.2 metres
of the centre line. They do not follow the drone. Edit FIELD in scripts/field.py
to change positions and headings. GROUND is tuned for the local launch area.
The script sends no flight commands. The camera sees these models like any
other scenery and the existing viewer publishes the resulting frames.

Run `/usr/bin/python3 scripts/field.py clear` to remove the seven reserved
field names. Spawn again after clearing, editing positions or restarting
Gazebo. Repeating spawn keeps existing models and fills missing positions.
No rebuild is needed.

First use requires internet access to OpenRobotics models on Gazebo Fuel.
To warm the cache before starting Gazebo or retry a slow download, run

```bash
for model in hatchback pickup suv standing%20person; do
  gz fuel download -u "https://fuel.gazebosim.org/1.0/openrobotics/models/$model"
done
```

If a request times out, check Gazebo is playing and run
`gz service -l | grep /world/baylands`. Check status before retrying.
Status verifies Gazebo model names, not camera visibility or mesh rendering.

## Live YOLOX detection

Keep the simulation and ./scripts/view.sh running. The viewer is also the
ROS publisher. In another terminal, from ~/px4_camera_ws, run

```bash
./scripts/detect.sh
```

On a fresh checkout run ./scripts/build.sh first. The launcher uses system
Python, curl and sha256sum. It downloads the official YOLOX-S ONNX model
once into .models/ and validates the cached file on every launch.
CPU mode needs no PyTorch or pip installation. Source and model information
are at https://github.com/Megvii-BaseDetection/YOLOX/tree/main/demo/ONNXRuntime.

1. scripts/field.py creates the scenery. The detector never reads model poses.
2. topics.py finds the Gazebo image stream. viewer.py publishes /camera/image_raw.
3. detector.py subscribes with a best-effort queue of one image, converts RGB
   to BGR, and passes pixels to yolo.py. Older frames can drop during inference.
4. yolo.py selects GPU or CPU inference as described below, multiplies
   objectness by class confidence, maps boxes back to source pixels and
   removes duplicate boxes. COCO person is green. Car and truck are amber.
5. detector.py publishes /camera/yolo/image as sensor_msgs/Image (bgr8)
   at source resolution with the original timestamp and frame ID. Counts
   refer to one frame. They are not tracked identities or a scene inventory.

Q or Escape closes detection. Use ./scripts/detect.sh --headless to publish
without the preview. Stop it with Ctrl+C. Use --confidence 0.35 for more
sensitivity or --confidence 0.65 for fewer false positives (default 0.50).
Small or overlapping people can be missed. The SUV may be classified as truck.
Check the two streams from a sourced terminal with ros2 topic hz /camera/image_raw
and ros2 topic hz /camera/yolo/image. If no detections appear, check that the
camera faces the field and the raw viewer is still running. If the download
fails, check GitHub connectivity and retry. Tests in test/test_yolo.py cover
pixel conversion, box scaling, filtering and duplicate suppression.

## Native-resolution NVIDIA acceleration

On a new checkout build the workspace, then run these commands from its root.

```bash
./scripts/setup_gpu.sh
./scripts/detect.sh
```

Run setup once per machine. It requires pip, internet and a working NVIDIA
Vulkan driver. It installs pinned ncnn and pnnx wheels under .models/gpu/
without installing dependencies into ROS or the active virtual environment.
It converts the verified ONNX weights to FP16 and checks a 1280x960 frame.
The original ONNX file stays available for OpenCV. The conversion is specific
to the current YOLOX-S graph and pinned converter.

- Default auto mode tries NVIDIA, then falls back to OpenCV on initialization
  or reported inference errors. Check the top strip for GPU or CPU.
- ./scripts/detect.sh --device gpu requires NVIDIA and reports failures.
- ./scripts/detect.sh --device cpu skips Vulkan and retains 512x384 inference.
- Stop the previous detector with Q before switching. Keep view.sh running.
- If setup fails, check nvidia-smi, .models/gpu/convert.log and the NVIDIA
  Vulkan driver. CPU mode remains available without running setup.

gpu.py packs the four interleaved pixel groups used by the first YOLOX layer
without dropping pixels. ncnn runs the remaining network on Vulkan. Prediction
grids adapt to the camera size. Only dimensions that are not multiples of 32
need edge padding. Native 1280x960 needs none. Both modes publish the source
dimensions. The resizable 800x600 window only scales the preview.

The overlay shows processed frames per wall-clock second over roughly one
second, source width and height, backend and counts. It starts at zero and
resets after a gap over two seconds. The display rate depends on Gazebo,
camera delivery and inference. A separate best-effort ROS subscriber may
receive fewer frames. Use ros2 topic hz on the raw and annotated topics to
check delivery. The overlay is independent of Gazebo's simulation clock.

Backend references
- https://github.com/Tencent/ncnn/wiki/FAQ-ncnn-vulkan
- https://github.com/pnnx/pnnx

## Camera throughput and preview

For separate raw and annotated streams, keep the two original commands in
different terminals. Restart both processes after updates.

- ./scripts/view.sh runs the full-rate Gazebo bridge with a raw preview.
  Add --headless to skip that preview. Ctrl+C stops the bridge.
- ./scripts/detect.sh --device gpu reads /camera/image_raw and publishes
  /camera/yolo/image. The status strip reports processed FPS, native size,
  backend, people and vehicles detected in that frame. Counts vary with view.

camera.py wakes the reader on arrival and keeps only the newest Gazebo frame.
Both publishers skip copying image data for topics without subscribers.
The launchers source scripts/camera_env.sh to apply config/camera_fastdds.xml
only to these ROS processes. Fast DDS uses 64 MiB of shared memory per
participant plus UDPv4. Existing custom DDS profiles take precedence.
Set PX4_CAMERA_SHM=0 before each launch to use the previous DDS defaults.
Check available space with df -h /dev/shm if the profile fails.

For a single window without a separate bridge, stop both programs and run
`./scripts/detect.sh --source gazebo --publish-raw --device gpu`. This reads
Gazebo directly and publishes both ROS images for each processed frame.
Raw delivery in this mode is limited by detector speed. Do not run view.sh
at the same time as --publish-raw. Omit --publish-raw for YOLO output only.

After sourcing scripts/env.sh, measure the two topics in separate terminals
with ros2 topic hz /camera/image_raw and ros2 topic hz /camera/yolo/image.
Use ros2 topic info to check that each has one publisher. The preview rate
measures processing, while topic hz measures received frames. A subscriber
may miss frames with best-effort delivery.

## ByteTrack IDs and camera-rate video

Run one detector at a time. For a single window, quit both old camera
windows with Q, leave Gazebo running and launch from the workspace root.

```bash
./scripts/detect.sh --track --source gazebo --publish-raw --device gpu
```

This command owns both /camera/image_raw and /camera/yolo/image.
If view.sh is already publishing raw frames, omit --publish-raw or use
`./scripts/detect.sh --track --device gpu` to read that ROS topic.
Without --track the original synchronous detector still runs. Use
--headless to publish without a preview. Q or Ctrl+C stops tracking.

The tracker uses the existing system Python, OpenCV and python3-scipy.
On a new machine, use the GPU setup section first. A CPU fallback is
available with --device auto. For ROS input use timestamped camera images.

- tracking.py copies the newest unannotated frame to one shared buffer
  when the YOLO worker is free. It sends only timing and boxes over a pipe.
  The preview may briefly say Start while the model loads.
- bytetrack.py implements a class-aware adaptation of the
  [ByteTrack paper](https://arxiv.org/abs/2110.06864). A Kalman filter
  predicts motion. Global assignment pairs tracks with strong boxes using
  overlap and score. A second pass matches remaining active tracks to weaker
  boxes down to 0.10. Only strong detections can create IDs. After the first detection pass, new tracks need two strong observations before display. The default
  strong threshold is 0.50. Cars and trucks share a vehicle category.
- detector.py draws session IDs and per-frame counts. FPS counts camera
  frames processed per wall second. YOLO Hz counts completed detector updates.
  Each intervening camera frame uses predicted box positions. No duplicate
  frames are generated. Published images retain source dimensions and stamps.

Predictions stop after 0.35 simulation seconds without a measurement.
An unmatched track disappears from view. The detector now keeps up to 32
lost person tracks for 2.5 simulation seconds by default. A return needs
consistent appearance and motion. Similar candidates can produce AMBIGUOUS
instead of an ID. Use `--person-memory 0` with detect.sh for legacy matching.
Vehicles and the standalone flight demo keep the original one-second buffer.
See [Milestone 11](FOLLOWING.md) for configuration, tests and limitations.
Fast turns, overlapping targets and long gaps can cause ID changes. Restarting tracking resets numbering. IDs are visual track
labels, independent of Gazebo model names. They are drawn into the image.

For low FPS check the incoming stream and whether another detector is running.
Use `ros2 topic info /camera/image_raw` and `ros2 topic info /camera/yolo/image`
to check for duplicate publishers. With scripts/env.sh sourced, measure
delivery using `ros2 topic hz /camera/yolo/image`. A 30 Hz camera caps the
rate of distinct video frames at about 30 FPS even with a faster tracker.

## Stereo milestone 1 — isolated Gazebo mount check

From the workspace root run the following in one terminal.

```bash
source scripts/env.sh
/usr/bin/python3 scripts/check_stereo.py
```

This starts a temporary headless Baylands server on a unique Gazebo partition.
The test holds the x500_mono_cam_d435 variant stationary at z=2.5 m, checks
its image streams and shuts down the test server. It leaves sim.sh, PX4
and any running viewer unchanged. If the model cannot be found, check
PX4_DIR and the installed Tools/simulation/gz/models directory.

The workspace model adds a fixed, simulated D435-style rig below the original
RGB camera. The 50 mm stereo baseline and nominal 87 degree horizontal
field of view use the D435 as a reference. The mount, clip range and housing
are simulation assumptions. The original RGB remains 1280x960. Left and
right are 848x480 monochrome images, not infrared hardware measurements.
The 848x480 float depth image is rendered by Gazebo at the left optical
centre, independently of the stereo pair. This test does not calibrate the
RGB and depth views, estimate range, or verify flight dynamics.

Reference: [RealSense D400 family datasheet](https://www.realsenseai.com/wp-content/uploads/2025/09/Intel-RealSense-D400-Series-Datasheet-October-2025.pdf#page=67).

## Live Baylands stereo mount on the original vehicle

Use ./scripts/sim.sh as usual. In a new workspace terminal run
`./scripts/depth.sh` to attach the rig and start publishing. For a mount
without ROS, source scripts/env.sh and run
`/usr/bin/python3 scripts/stereo.py start`. Use status instead of start to
check the four Gazebo streams. The old second-vehicle launcher is retired.

scripts/stereo.py extracts sensor and visual definitions from the D435
model and transforms their poses into camera_link coordinates. It builds
plugins/StereoMount.cc under build/stereo_mount using g++, pkg-config,
gz-sim8 and gz-plugin2-register. Gazebo loads it through entity/system/add
only on x500_mono_cam_0. The mount adds no mass, collision, controller or
vehicle. It lasts for this Gazebo session. Restart depth.sh after restarting
Gazebo. Repeated attachment checks skip already present sensors.

## Stereo milestone 3 — four live Gazebo views

With the original X500 rig mounted, open a new terminal in this workspace and run
`./scripts/stereo_view.sh`. The launcher selects system Python and the viewer reads the original X500 topics. The viewer only subscribes
to Gazebo. It sends no commands and does not publish ROS images.

Use 1 for RGB, 2 for depth, 3 for left, 4 for right and 0 for the grid.
Drag an edge to resize. Q or Escape closes only this window. Source images
retain their native resolution. The grid scales them to fit without stretching.

The viewer draws the newest four frames sharing a simulation timestamp.
FPS measures displayed sets per wall-clock second. The fixed logarithmic
depth legend spans 0.3 to 20 m. Red is near, blue is far and black indicates
missing or out-of-range pixels. Gazebo renders this depth at the left sensor.
RGB and depth have different viewpoints and fields of view. Matching times
does not align their pixels or assign distances to objects.

If the display is waiting, check Gazebo is playing and run
`/usr/bin/python3 scripts/stereo.py status` after sourcing scripts/env.sh.
If inactive, run `/usr/bin/python3 scripts/stereo.py start` to attach the sensors. Use the same GZ_PARTITION.

## Milestone 4 — raw ROS 2 depth

Start ./scripts/depth.sh once in its own terminal. Ctrl+C stops only the
bridge. A workspace lock prevents a second copy of the bridge. To monitor
from another terminal run

```bash
source scripts/env.sh
ros2 topic info /camera/depth/image_raw
ros2 topic hz /camera/depth/image_raw
ros2 topic echo /camera/depth/image_raw --once --no-arr
```

The Python bridge reads /x500_mono_cam_0/d435/depth/image and accepts only
x500_mono_cam_0::camera_link::d435_depth. It publishes sensor_msgs/msg/Image
with 848x480 32FC1 pixels in metres, original simulation time, original row
stride and optical frame name x500_d435_depth_optical. QoS is best effort,
depth one. Use sensor-data QoS for subscribers. Non-finite samples are
preserved. The source is simulated depth at the left stereo lens. There is
no RGB registration, CameraInfo, TF publication or object ranging here.
See [ROS REP 118](https://github.com/ros-infrastructure/rep/blob/master/rep-0118.rst).

If no frames arrive, check that Baylands is playing and use stereo.py status.
The original tracker and RGB viewer do not have to run for depth to work.
To avoid duplicate RGB publishers, omit --publish-raw from the direct
Gazebo detector when view.sh already publishes /camera/image_raw.

## WASD target follow in Baylands SITL

Use the existing X500 with PX4 SITL instance 0. Leave Gazebo running.
The two launchers are alternatives. Run one at a time from the workspace root.

```bash
./scripts/follow_person.sh
```

```bash
./scripts/follow_vehicle.sh
```

Both launchers ensure the original X500 has its runtime stereo mount.
They read Gazebo RGB, D435 depth and model pose directly, so the ROS bridge
and ByteTrack can run independently. They need system Python with Tk
(python3-tk), iproute2 and pymavlink (already installed in the user Python
site on this machine). Rebuild with ./scripts/build.sh on a fresh checkout.

The preview starts without changing flight mode. Use QGroundControl to
take off in simulation first. Start from Hold or Orbit near the Baylands
launch point, about 2.5 metres up. Click the preview and press F. The
launcher requests Hold to let the X500 brake, spawns a single wasd_target
in a clear direction, streams zero velocity setpoints, then requests
Offboard. Allow several seconds for transition. Wait for Following.

| Key | Action |
| --- | --- |
| F | Start the follow session |
| W / S | Hold to drive forward / reverse at 1 m/s |
| A / D | Turn left / right, also while driving |
| T | Continue forward without holding W |
| Space | Stop the target and cancel cruise |
| Q / Esc | Exit, request Hold if still in Offboard, remove the session target |

Losing window focus stops target movement. Space lets the aircraft finish
adjusting the gap. Q ends the session and does not resume Orbit or land.
Re-select Orbit in QGroundControl if wanted. No launcher arms or takes off.
Changing the flight mode in QGroundControl takes priority.

### What the camera measures

The crosshair indicates the commanded Gazebo target reference projected into
the native RGB camera. The standing person and hatchback move by pose updates,
without a walking animation or vehicle physics. They have a unique Gazebo
entity ID. This is simulation-assisted following, independent of YOLO IDs.
The controller uses the drone pose and commanded target pose, plus the
D435 offset, to maintain an 8 m horizontal gap to the target centre.
The fixed camera follows by yawing the X500. Height is held near engagement
height. Horizontal commands are limited to 1.65 m/s.

Surface is an approximate optical-centre range in metres. The same target
reference is projected separately into the left depth view. A 7x7 patch is
filtered by expected target depth and its median axial depth is converted
to slant range. A dash indicates insufficient matching returns. The surface
of a car can be substantially closer than its centre. Projection uses the
SDF geometry, not a calibrated RGB-to-depth registration.

### Limits and recovery

The controller blocks approaching motions when depth sees an obstacle in a
3.5 m front corridor. It checks the seven field props at session startup,
limits motion to the launch area and blocks target steps inside 5.5 m
or beyond 12 m. Braking is not a collision guarantee. Side and rear views,
thin objects, missing depth and unmodelled terrain can leave blind spots.
Use clear open ground and stop if the target becomes occluded. Use QGC
Hold for manual override. Abrupt loss of the program leaves the configured
PX4 Offboard-loss response in effect. The program does not change failsafes.

If no preview appears, check the stereo mount with scripts/stereo.py status
using system Python. Only one process may own localhost UDP port 14540.
The link checks the local SITL binary, Gazebo partition and PX4 heartbeat.
If startup fails, check the terminal message and QGC mode before retrying.
The scripts will not replace an existing wasd_target. After an abnormal
exit, inspect the scene before removing a leftover target in Gazebo.

Reference: [PX4 Offboard mode](https://docs.px4.io/main/en/flight_modes/offboard).

## Controller switch for simulated camera detection

With the simulated X500 disarmed, choose a maintained switch with no flight
or QGroundControl action. Leave the sticks still. With the camera viewer
running, start the detector in a separate interactive terminal.

```bash
./scripts/detect.sh --track --switch
```

Press Enter with the switch OFF, then again with it ON. Return it to OFF
for standby. Repeat setup each launch. The default device is /dev/input/js0.
Pass another path after --switch if needed. The first four axes are reserved
for sticks. If setup detects no change, check the auxiliary channel in EdgeTX
and verify that it reaches the joystick monitor in QGroundControl.

ON runs YOLOX and ByteTrack. OFF keeps video live, clears tracks and stops
new inference. The first activation loads the tracking worker. Disconnecting
the controller disables detection on the next frame until detector restart.
This input only controls image processing. It sends no flight commands.

For the tested Pocket USB profile, run `./scripts/detect.sh --track --switch-axis 7`
with the unused switch at an end position. This skips learning. The position
at startup means OFF and the opposite end means ON. The number is a Linux
joystick axis, not a PX4 channel. Recheck after changing EdgeTX profiles.
