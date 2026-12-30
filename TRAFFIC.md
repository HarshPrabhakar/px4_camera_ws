# Moving traffic in Baylands

Start the normal X500 simulation with `./scripts/sim.sh` if needed. From
the workspace root in another terminal, run the following.

```bash
source scripts/env.sh
./scripts/traffic.py --cars 4 --people 5 --seed 1
```

Leave out `--seed` for a fresh arrangement each time. Defaults are three
vehicles and three runners. Each count accepts 0–8. For one vehicle,
use `./scripts/traffic.py --cars 1 --people 0`. Add `--duration 60` to
stop after 60 simulated seconds. No build is needed.

The nearest turn is around world (9, -20) metres. From the default X500
heading, look about 65 degrees right. The road runs southeast toward
(34, -68). Vehicles travel both ways. The runners use a wider loop.
The route assumes the stock PX4 Baylands park placement. These are
scripted visual targets with simplified turns and no collision avoidance.

Run `./scripts/view.sh` and `./scripts/detect.sh --track --switch-axis 7`
in separate terminals. Start with the unused Pocket switch OFF, then flip
it ON. For always-on tracking use `./scripts/detect.sh --track` instead.
YOLOX may label a pickup as either car or truck. ByteTrack IDs are assigned
from the camera images independently of Gazebo entity names.

Ctrl+C in the traffic terminal removes its models. After an interrupted
session use `./scripts/traffic.py status` and `./scripts/traffic.py clear`
with the simulation running. Stop any active traffic script before clearing.
If services time out, check that Baylands is playing in the same GZ_PARTITION.
Vehicle meshes come from the existing OpenRobotics pickup and SUV Fuel
cache used by scripts/field.py. The field spawner is unnecessary if cached.

## Long route and hold-to-follow in Baylands SITL

The road now bends east beyond (34, -68) and continues to (279, -146).
It covers about 359 m each way. Use `--near` to put the first vehicle and
runner at the near end of the road and `--pace 0.4` for 40% speed. Random
starts on the full route are still the default. Stop the old traffic process
before starting the new one.

Use four terminals. Skip the first two if already running.

1. `cd ~/px4_camera_ws && ./scripts/sim.sh`
2. `~/Downloads/QGroundControl-x86_64.AppImage`
3. `cd ~/px4_camera_ws && ./scripts/follow_road.sh`
4. Once hovering near the road, run
   `cd ~/px4_camera_ws && ./scripts/traffic.py --near --pace 0.4 --cars 1 --people 1`.
   Use zero for either count to practise with just one target.

The follow launcher mounts the depth sensors on the same X500 and opens
its own direct Gazebo camera and YOLOX viewer. Stop other detector and
follow processes first. It needs the existing YOLOX weights, local SITL
instance 0 and exclusive use of its UDP 14540 port. It does not require
the ROS viewer or depth publisher. Existing ROS tools remain available.

With the drone disarmed, place Axis 7 in the AI OFF position. Press Enter once
with the follow button released. When prompted, press and release it within
30 seconds without pressing Enter again. Keep all other controls still.
Use `./scripts/follow_road.sh --check-controls` to test without launching
the simulator. After calibration, verify HELD and RELEASED, then exit with
Ctrl+C. Calibrate again when starting the full launcher. Both inputs must
be unused by QGroundControl. If no change registers, check the EdgeTX
channel monitor. In a dedicated simulator model, assign the momentary
switch as the source of a free mix such as CH9 in Classic USB mode. Check
that releasing the switch restores the original channel value. If the
momentary control is Axis 7, use a separate maintained AI switch and pass
its Linux axis index to `--switch-axis`.

Fly manually in Position, hovering around 2.5 m near the road. Center the
sticks, including throttle. Turn on AI and aim until the intended target
has a cyan box. Press and keep holding the second control. Hold still
during the initial Offboard preparation. FOLLOW indicates PX4 confirmation.
Release to request Position. Check the actual flight mode in QGroundControl
before resuming manual manoeuvres. If Position is not confirmed, select
Position manually. The launcher never arms or takes off.

The cross is the RGB centre. The red dot is the selected box centre.
The readout shows the D435 surface range and signed horizontal and vertical
pixel offsets. It differs from the 8 m horizontal spacing to the simulated
target reference. The fixed camera has no pitch gimbal. The controller
steers yaw and maintains the starting altitude, so vertical error can remain.
Gazebo poses supply target identity checks, velocity and spacing. The
target must also have a matching ByteTrack ID and valid depth. Only
traffic.py vehicles and runners are eligible. No automatic target changes.

Release, AI off, a stale stream, depth brake, target loss or controller
loss ends follow and requests Position if this session owns Offboard.
Release and press again after fixing the issue. A controller disconnect
requires restarting the script. The forward depth check cannot see lateral,
rear or overhead obstacles. Keep the route clear. Q exits the viewer.

### Implementation

- `scripts/traffic.py` interpolates road positions from the Baylands mesh.
- `scripts/follow_road.sh` checks the stereo mount and launches the viewer.
- `joystick.py` learns the separate momentary input.
- `hold_follow.py` reads Gazebo streams and supervises the hold button on
  a thread independent of image inference.
- `road_lock.py` matches IDs, samples depth, draws overlays and computes motion.
- `sitl_follow.py` provides local SITL setpoints and Position handoff.
- `test_traffic.py`, `test_joystick.py` and `test_hold_follow.py` cover the
  long path, input transitions, identity, distance and release conditions.

Run `./scripts/test.sh` to check the workspace without launching PX4.
