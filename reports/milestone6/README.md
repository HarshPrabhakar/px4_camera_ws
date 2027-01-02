# X500 localization accuracy in simulation

**Mean 3D surface error was 18.6 cm** across 854 matched measurements from
122 frames in a disarmed Baylands run. The biggest component was northward
bias. This is a short stationary test of seven targets with repeated frames.
It cannot establish absolute accuracy in flight or on physical hardware.

| Run | Measurements | Statistics | Coverage | Plots |
|---|---|---|---|---|
| Baylands with PX4 telemetry | [Rows](baylands/measurements.csv) | [Errors](baylands/summary.csv) | [IDs and validity](baylands/coverage.csv) | [Figure](baylands/accuracy.png) |
| Controlled sensor motion and failure cases | [Rows](motion/measurements.csv) | [Errors](motion/summary.csv) | [IDs and validity](motion/coverage.csv) | [Figure](motion/accuracy.png) |

## Baylands results

The X500 stayed disarmed. All four people and three vehicles matched on
every scored frame. No invalid detections or ID changes occurred in this run.
The native streams were 1280 × 960 RGB and 848 × 480 simulated depth. The
optional GStreamer plugin and hatchback texture warnings persisted. Gazebo
Transport supplied both images.

| Error in metres | Samples | MAE | RMSE | Median absolute | 95th absolute | Max absolute |
|---|---:|---:|---:|---:|---:|---:|
| East | 854 | .0568 | .0739 | .0432 | .1346 | .2261 |
| North | 854 | .1699 | .1774 | .1569 | .2785 | .2998 |
| Up | 854 | .0141 | .0165 | .0128 | .0306 | .0371 |
| Horizontal | 854 | .1851 | .1922 | .1892 | .2800 | .3007 |
| 3D | 854 | .1859 | .1929 | .1908 | .2802 | .3012 |
| Geographic surface distance | 847 | .1851 | .1922 | .1891 | .2800 | .3007 |
| Native depth ray | 469 | .0056 | .0147 | .0016 | .0088 | .0747 |
| Estimated axial depth | 854 | .0178 | .0264 | .0182 | .0410 | .1292 |
| PX4 body position | 121 frames | .0267 | .0279 | .0257 | .0395 | .0486 |

Mean attitude disagreement was 1.028° across 121 frames. Nearest Gazebo pose
time differed from RGB by 4.33 ms on average and at most 8 ms. Of 122 frames,
67 supplied a native depth message within tolerance, all at the RGB stamp.
One frame lacked a paired geographic message and one lacked pose telemetry.
Each metric uses its own available observations. True surface range varied
from 7.01 to 15.89 m. People averaged .151 m 3D error and vehicles .232 m.
Vehicle range and geometry differ from pedestrian range and geometry.

![Baylands range and cumulative error](baylands/accuracy.png)

## Controlled scenarios

The isolated test uses a rendered X500 sensor rig, prescribed body poses,
one person and one SUV. It runs the same detector, tracker, depth registration,
world transformation and geographic conversion. Motion proceeds in steps.
The test uses no PX4 flight commands. It provides a controlled comparison
with the pose known. It is not an airborne estimator benchmark.

| Scenario | Detections | Valid | Mean 3D error | P95 | Maximum |
|---|---:|---:|---:|---:|---:|
| Stationary | 32 | 32 | .0207 m | .0208 m | .0208 m |
| Moving person and SUV | 54 | 54 | .0287 m | .0617 m | .1186 m |
| Camera translation, altitude, roll, pitch and yaw | 26 | 26 | .0226 m | .0483 m | .0620 m |
| Partial pedestrian occlusion, SUV visible | 30 | 30 | .0068 m | .0099 m | .0099 m |
| Injected invalid registered depth | 8 | 0 | — | — | — |
| Both objects beyond depth range | 24 | 0 | — | — | — |

The run retained 87 enabled frames and excluded 16 transition frames.
All 32 failure-case detections were invalid, so 18.39% of this deliberately
mixed sample had no coordinates. No invalid sample was counted as zero error.
The out-of-range surfaces were 24.37–24.88 m away. During camera motion the
scored observer heights spanned .27 m. Exact image matching sometimes stalled,
so the table reports only delivered detections. All 142 valid points scored.
Mean absolute truth timestamp skew was 3.99 ms, maximum 8 ms.

There were three observed ID changes across scenario transitions and zero
changes within one second. The person changed from 1 to 3 on repositioning
with the screen and then to 4 on moving beyond range. The SUV changed from
2 to 5. These transitions involve jumps and observation gaps. They cannot be
attributed solely to occlusion. No within-stage ID change was observed.

![Controlled motion range and cumulative error](motion/accuracy.png)

## What the numbers mean

The validation node uses the full Gazebo pose stream, including static
entities. It casts a ray through the detected RGB box centre using true camera
pose and pinhole geometry, then selects the closest intersection with a known
target's visual mesh. Fuel visual rotation, translation and scale are included.
Only a unique class-compatible hit is scored. Position estimates never select
the reference. The evaluator does not read the detector's estimated depth to
choose a mesh. It scores the surface along the observed ray. Box placement
error relative to an ideal semantic centre, recall, arbitrary scenery occlusion
and transparent material effects are outside this metric. Unknown occluders
can bias the comparison. The test screen covers the lower pedestrian body.

The Gazebo model frame and base link are distinct. The reference uses actual
model and link poses. A second ray through the closest native depth pixel
checks raw depth against the same entity. This residual includes pixel sampling,
timing and rendering effects. Camera axial error also includes registration
and median patch sampling. The two measurements have different coverage.
The pose metric uses the PX4 local reference expressed in Gazebo ENU and
the quaternion angular difference. Geographic error uses the WGS84 geodesic
from the estimated coordinates to Gazebo Math LOCAL2 reference coordinates.

Measurement rows store exposure time in nanoseconds, scenario, ID, identity
change within one second, validity, true surface point, range, observer height
and signed residuals (estimate minus truth). Horizontal error is the length
of the east and north residuals together. 3D error includes up as well.
Truth time uses the nearest pose within 25 ms. Native depth uses the nearest
frame within 17 ms. Geographic and pose messages require an identical stamp.
Skew is sample time minus exposure time. Missing values remain blank.
Statistics give mean absolute error, root mean square error and absolute
percentiles. Pose and timing count once per exposure. Coverage logs all
observed ID changes as well as short-gap switches. Unmatched detections are
excluded from error summaries. These are conditional statistics on received
frames, not an inventory of all objects visible in every rendered frame.

## Next measurements to prioritize

1. Check heading alignment during a slow manual yaw sweep. Every signed north
   residual was positive. A 1° rotation at 10 m can cause about 17 cm of lateral
   error, comparable to the observed 17 cm north bias. This is a hypothesis,
   not a measured yaw correction. Check alignment before adding smoothing.
2. Repeat at equal ranges and multiple headings with the original PX4 drone
   in flight. The current motion test supplies the observer state and cannot
   isolate flight dynamics or EKF drift.
3. Instrument dropped image pairs. Only 67 of 122 stationary exposures had
   a native depth frame at the evaluator. Compare stream delivery with the
   registration publisher before changing filters or timestamps.
4. Keep invalid depth explicit and test continuous occlusions without moving
   targets abruptly between stages before tuning tracker retention.
