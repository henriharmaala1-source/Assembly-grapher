# Your own place, the other VIO systems, and a faster simulator

Three additions to the simulator, and what they measured.

## 1. Fly your own place: `kestrel sitl --place DIR`

The world is built from a map folder (`kestrel gcs --fetch-map DIR`), by
`place_world.cpp` and `sim::genPlace` (navcore/voxel_world_hd.cpp).

| comes from | what |
|---|---|
| `DIR/terrain` (AWS Terrain Tiles) | the ground, read bilinearly every 2 m; flat if the folder has none |
| `DIR/known/known.txt` (OpenStreetMap) | building footprints, with storeys, height and flat roofs where OSM gives them; roads with their width and surface |
| the same file's `area` lines | land use: forest, water, fields, meadows, gardens, bare ground |
| the imagery, where OSM is silent | land cover per 2 m from colour and texture: dark textured green is forest, dark smooth is water, smooth green is meadow, brown is a field |

What is **not** real: every tree (genWoodland's, planted where the land use
says forest), the detail of every house (walls, windows and a roof over the
real footprint), and the ground's shape between the terrain's posts.

- **Water:** each lake's level is set from the low end of the ground round its
  edge, and its bed slopes down from the shore. A road across water becomes a
  bridge deck.
- **Buildings:** each stands on the lowest ground under it, and the ground is
  eased up to it over 3 m.
- **The dock:** on the open, dry, level spot nearest the middle.
- **SITL's home** is set there, at the terrain's real height. A sortie's
  ground station shows the folder's own imagery under the aircraft.

**An older folder has no land use.** `fetch_map.py` fetches it since this was
added: ways, and multipolygons with their member ways stitched into rings.
Add it to an existing folder without fetching the imagery again:

    kestrel gcs --fetch-map DIR --osm-only

**Checked by `place_check` (ctest).** It builds a folder whose answer is known:

- terrain rising 3 m per 100 m;
- imagery with a forest to the west and a dark pond;
- OSM with three buildings (one 2-storey, one flat-roofed 7.5 m), a road, a lake and a field.

It then checks that each thing is where it should be and as tall as it should
be, and that the dock is on open, dry, level ground. All 17 checks pass.

Not tried here: a real folder. Kämmenniemi's is on your machine, and this
container cannot reach Overpass or the terrain tiles to fetch one.

## 2. The other VIO systems: `kestrel vio export` / `eval`

`export` flies the downward camera over a world and writes a **EuRoC MAV**
folder: `mav0/cam0` (and `cam1` with `--stereo`), `imu0`, and
`state_groundtruth_estimate0`. That is the layout OpenVINS, VINS-Mono/Fusion,
ORB-SLAM3, Basalt, OKVIS, Kimera and slam-rs (through its `dataforge-convert
euroc`) read. It also writes:

- `configs/` for ORB-SLAM3, OpenVINS (the Kalibr pair and an estimator config),
  VINS-Fusion and Basalt, all from one calibration;
- `make_rosbag.py`, to make a bag for the ROS-based systems;
- `README.txt`, with each system's command line;
- `est_kestrel_plane.tum` and `est_kestrel_fused.tum`: this tree's own VIO on
  the same frames.

**The flight** is the revisit trip: out and back to the spot, at 40 m and
5 m/s by default. The first 12 s are a slow wiggle (±1.5 m, a little climb
and yaw). A VIO must see acceleration and rotation to find its scale and
gravity, and a hover followed by a straight line is the textbook way to fail
to initialise.

**The IMU** is synthesised from the 1 kHz truth by differentiation: specific
force in the body frame, and body rates from successive attitudes. It then
gets EuRoC's ADIS16448 noise densities and bias walks, so each system's EuRoC
defaults are the right ones here too.

**Checked:** dead-reckoning the exported IMU from the true start stays within
0.1 m and 0.11° of the truth after 5 s, and 3.2 m and 0.26° after 20 s. That
is the drift EuRoC-grade noise should give, so the frames and signs are right.

`eval` reads a trajectory (TUM; EuRoC CSV; or any CSV with named columns, such
as slam-rs's output). It associates it with the truth by timestamp and aligns
the four degrees of freedom a VIO cannot observe (`posyaw`; `sim3` adds
scale). It reports ATE, and the error at the **end** with only the first 10 s
aligned: back at the spot, how far off the system thinks it is.

The `kestrel_vio_export` and `kestrel_vio_eval` ctests run both on the small
town.

### ORB-SLAM3 on the exported flights

ORB-SLAM3 was run on the exported datasets here: the repo's pinned, headless
build (`onboard/orbslam/fetch_orbslam3.sh`), driven by
`kestrel-orbslam-euroc` (`onboard/orbslam/run_euroc.cpp`). That runner feeds
it the folder and writes the pose it reports frame by frame. The flights are
region seed 1, the revisit trip (335 m), at 15 m and at 40 m, ideal camera.

| system | 15 m: tracked, ATE | 40 m: tracked, ATE |
|---|---|---|
| this tree's VIO, plane depth | all, **5.98 m** | all, **3.05 m** |
| this tree's VIO, fused depth | all, **3.34 m** | all, **2.65 m** |
| ORB-SLAM3, monocular, no IMU | 1753 / 2306 frames in 18 maps; 12.8 m after fitting a scale | -- |
| ORB-SLAM3, mono-inertial | 628 / 2306; **never initialises its IMU** | 633 / 2306; never initialises |

(ATE after aligning the 4 DoF a VIO cannot observe; the vision-only row
needs a fitted scale as well.)

- **Vision-only ORB-SLAM3 tracks 76% of the frames,** so the images are
  trackable. It loses tracking often, though, and starts 18 maps.
- **With the IMU, ORB-SLAM3's rule is harsher:** before its IMU is
  initialised, a tracking loss resets the map. Every map lost tracking within
  about 2 s, so the initialisation never ran (287 resets at 15 m).
- **Doubling its ORB features and lowering FAST's thresholds** did not change
  that.
- **The exported IMU itself checks out:** dead reckoning matches the truth,
  above. So this is ORB-SLAM3's monocular front end on a downward camera at
  altitude, not a broken dataset. A convention it reads differently from
  every other system cannot be ruled out without a real EuRoC sequence to
  compare against, which this container cannot download.

This tree's VIO has the downward rangefinder, and the others do not. That
sensor is the reason it holds scale here, and it is the fair caveat on the
comparison.

slam-rs, OpenVINS, VINS-Fusion and Basalt were not run here. Their configs
are written; slam-rs needs pixi and a GPU, and the ROS-based ones need ROS.

## 3. Faster

There is no GPU in this container, so there is no GPU renderer. One that
could not be run here would have been one that was never tested.

| what | before | after |
|---|---|---|
| building the 1 km region (`kestrel vio export`, `sitl`, the bench) | 155 s every run | **1.2 s** from the world cache, after the first |
| ray marching (the downward camera's 480x360 rays and shadow rays, 2.07 M rays from 40 m) | 2374 ns a ray | **1838 ns** (1.29x), bit-identical: same hash over every hit |

- **The world cache** (`VoxelWorld::save`/`load`, `sim::worldCache*`) keeps
  built worlds in `./kestrel_cache` (or `KESTREL_WORLD_CACHE`; `off`
  disables it). A world is keyed by its generator's own build and its
  parameters; a place is also keyed by its folder's map and OSM file
  modification times. Anything stale is rebuilt, never used. A region is
  1.8 GB on disk and the newest four are kept. It is not compressed: navcore
  goes to the Pi and the Windows build, and zlib is not a dependency there.
- **The ray marcher** now walks an all-air brick's cells in a tight loop:
  the same additions in the same order, so the same answer to the bit,
  without the bounds, brick and table checks on each step. A coarser skip
  over whole air bricks would be several times faster again, but no longer
  bit-identical. It would change every number this tree has measured, so it
  needs its own A/B first.

## 4. The downward VIO's depth, again

Two fixes were tried for the realistic bench's loss (docs/sorties.md: with a
cone-shaped rangefinder, fused depth ended 3.9 m worse than the plane):

- **Beam cells by their median or upper quartile** (`FusedParams::beamStat`):
  the canopy seen from above, not the mean of crowns and gaps.
- **Depth from parallax** (`FusedParams::parallax`): each frame's corners are
  tracked back ~2 m of flight and triangulated. The baseline is solved from
  the corners on cells the beam measured, so the rangefinder still sets the
  scale. The resulting elevations form a map with a variance per cell.

The bench now also measures **each arm's depth against the true ray
ranges** (median and 90th-percentile error, and the fraction of rays given a
depth). That measurement changed the design. Parallax depth turned out ~7%
off where the plane's is ~1.5% (its 90th percentile is better: 28% against
34%), so it is now used only as a **verifier**. Where it agrees with the
surface it confirms the plane and anchors the pixel; only where it clearly
disagrees (a crown, a roof) does its own depth replace the plane's.

**The same bench, re-run** (four seeds, the revisit trip at 40 m). The
numbers are error back at the spot and the mean over the trip, paired against
the plane. Raw: `downvio_bench_40m_v2.csv`, `downvio_bench_40m_real_wind5_v2.csv`.

| arm | ideal: end | ideal: mean vs plane | REAL + wind 5: end | REAL: end vs plane | REAL: mean vs plane | depth error, median / p90 (real) |
|---|---|---|---|---|---|---|
| plane | 10.67 m | -- | 10.26 m | -- | -- | 1-3% / 31-36% |
| fused | 6.67 m | **-2.67 +/- 0.53** | 12.80 m | +2.54 +/- 1.50 | **-1.44 +/- 0.77** | 2-6% / 27-30% |
| fused, upper-quartile cells | 6.38 m | -2.68 +/- 0.61 | 13.71 m | +3.45 +/- 0.93 | -0.80 +/- 0.68 | 2-5% / 27-31% |
| fused + parallax | 9.27 m | -1.03 +/- 0.47 | 17.00 m | +6.74 +/- 1.18 | +0.18 +/- 0.59 | 7-11% / 28-30% |
| fused + parallax + quartile | 9.23 m | -0.85 +/- 0.61 | 16.80 m | +6.54 +/- 1.41 | +0.86 +/- 0.89 | 8-12% / 28-30% |

**Neither fix works, measured honestly:**

- **The quartile ties with the mean.** The canopy's scatter is not what costs
  the fused model its end error.
- **Parallax loses, on both benches.** Its depth is too noisy, even as a
  verifier: its confirmations let a 1.5 m-wrong surface through, and its
  structure calls are 6-10% off.
- **What does hold:** fused depth is better over the trip with real sensors
  (mean -1.44 +/- 0.77), and much better with ideal ones. The plane still
  ends closest to the spot with real sensors, so the revisit's default stays
  `plane`.

**A flaw in the bench, found on the way.** Each arm's IMU noise came from one
shared stream in arm order, so the arm list changed every arm's noise. The
same configuration on the same seed ended 0.51 m off in one run and 6.77 m
in another. It is fixed: one IMU stream for every arm. The tables above
predate the fix. Paired against the plane, they are unbiased but noisier
than they had to be. A single-seed VIO number here is a draw from a wide
distribution, which is the case for four seeds per arm made again.

Where next:

- **The end error with real sensors is not depth.** Each arm's median depth
  error is a few percent, and yet the ends differ by metres. It is the
  sensors: the ablation, one seed each, hurt the fused model with either the
  real camera or the real sensors alone.
- **A proper filter** fusing the VIO's velocity with the IMU's propagation,
  not accept-or-refuse (ArduPilot's EKF, fed ODOMETRY, is one), would attack
  that.
- **Loop closure on the place memory during the trip:** what slam-rs and
  ORB-SLAM3 have and this VIO lacks.

## 5. The end error was the heading: tie it to the compass

**First, where the error came from.** The bench now records each leg's
scale (the estimated length over the true one) and its heading error (the
angle between them). With real sensors and wind, all four seeds:

- **Scale is within a few percent** with fused depth (0.92-1.03). The depth
  work was chasing the smaller error.
- **Heading is off by +5 to +10 deg by the last leg,** growing leg by leg and
  positive on every seed. A constant heading error cancels on a closed loop;
  a growing one does not. ~2.5 deg a leg is the whole ~10 m end error.
- **The same flight with ideal sensors** drifts under 2 deg with fused depth.
  So the drift comes from what real sensors add; the trip turns the same way
  at every corner, and the rolling shutter skews the image in a turn.

**The fix** (`DownVio::setCompassHeading`; `kestrel sitl --vio-heading
compass`, now the revisit default):

- The VIO's heading (the camera's nose direction: well defined looking
  straight down, where Euler yaw is not) is compared with the IMU's
  compass-referenced one.
- The difference is low-passed over 10 s, and each frame's motion is turned
  by it.
- The output then carries the compass's heading: biased (1.5 deg here, which
  cancels on a loop) and wandering 0.5 deg/min, but not drifting with the VIO.
- ArduPilot yaw-aligns an ODOMETRY source once; drift after that was going
  straight into its EKF.

Back at the spot, four seeds, paired. Raw: `downvio_bench_40m_real_wind5_heading.csv`,
`downvio_bench_40m_heading.csv`.

| arm | REAL + wind: end | end vs plane | mean vs plane | IDEAL: end | end vs plane | mean vs plane |
|---|---|---|---|---|---|---|
| plane | 11.25 m | -- | -- | 10.73 m | -- | -- |
| **plane + compass** | **4.35 m** | **-6.90 +/- 0.71** | **-4.29 +/- 0.83** | 6.90 m | -3.83 +/- 0.18 | -2.04 +/- 0.23 |
| fused | 13.39 m | +2.14 +/- 2.20 | -1.09 +/- 1.00 | 7.59 m | -3.13 +/- 1.80 | -2.37 +/- 0.51 |
| fused + compass | 7.59 m | -3.67 +/- 2.21 | -3.71 +/- 0.59 | **6.31 m** | -4.41 +/- 0.79 | **-3.25 +/- 0.58** |

- **Plane + compass is better on every seed with real sensors:** the end
  error falls from 11.25 to 4.35 m, and heading stays within +/-2.7 deg on
  every leg.
- **With ideal sensors, fused + compass is best,** but it is not resolved
  against plane + compass (end -0.58 +/- 0.82, mean -1.21 +/- 0.54).
- **With real sensors, plane + compass still ends ahead of fused + compass**
  (+3.23 +/- 1.76). So the revisit's default is **plane depth, compass heading**.

What is left, plane + compass, real sensors:

- the compass's own bias and wander (+/-2 deg a leg);
- plane depth's scale over the canopy on the last leg (x1.07-1.18);
- that canopy scale is what fused depth fixes, and where its own real-sensor
  problems sit.

## 6. A bad frame: hold the last speed, let the IMU change it

**The rule:** when the VIO's frame is bad, the position moves on the last
good velocity plus the accelerometer's change since
(`DownVio::CoastParams`, mode 1). Until now, plane depth coasted a lost
frame on the VIO's own velocity, decaying 15% a frame as if stopping.
Fused depth already coasts the new way.

Three strictnesses of "bad" were tried on plane depth + compass heading.
The figures below are with real sensors and wind, four seeds, paired
against that default. Raw: `downvio_bench_40m_real_wind5_coast.csv`.

| bad = | frames called bad | end | end vs default | mean vs default |
|---|---|---|---|---|
| (default: the VIO's decaying coast) | -- | 4.35 m | -- | -- |
| **a lost frame** | 23-29 (the lost ones) | 4.36 m | +0.01 +/- 0.19 | **-0.21 +/- 0.04** |
| ... or fewer than 40 inliers | the same 23-29 | 4.36 m | identical | identical |
| ... or 2.5 m/s off the last speed + the IMU | 581-612 | 22.25 m | +17.90 +/- 4.49 | +17.03 +/- 2.67 |

- **On lost frames, it is a small, consistent win:** the mean is lower on
  every seed. In summer only ~2.5% of frames are lost, so it has little to
  act on.
- **The inlier threshold never fires.** Every frame the VIO accepts has at
  least 40 inliers.
- **The IMU check fails, as the IMU gate did before.** A frame's own velocity
  from 40 m is noisy by 1-3 m/s, so the check refuses half the good frames,
  and coasting through them stretched every leg by 16-37%. A jump the IMU did
  not feel is mostly camera noise, not a glitch.
- **Where the rule should matter is a field of snow,** where tracking goes for
  seconds at a time. `--snow` buries the open ground (`snow_40m.png`); that
  bench follows.

### The thesis tested directly: blind the camera

`downvio_bench --blackout S` blanks the camera (`DownCam::blind`: mid grey,
the sensor's noise; what fresh snow, open water, fog or a covered lens
gives) for S seconds of every 25, from 20 s on. It measures the error each
version adds between going blind and seeing again. Four seeds, real sensors
and wind, the same frames for every version. Raw:
`downvio_bench_40m_real_wind5_blackout.csv`.

| on a lost frame | added per 8 s blackout | 8 s: mean vs default | added per 3 s blackout | 3 s: mean vs default |
|---|---|---|---|---|
| the VIO's own coast, decaying 15%/frame (was the default) | 19.97 m | -- | 8.05 m | -- |
| the last speed, held | 18.97 m (-0.99 +/- 0.37) | +2.55 +/- 0.54 | 3.89 m (-4.16 +/- 0.09) | -0.64 +/- 0.22 |
| **the last speed + the IMU's change** | **5.29 m (-14.68 +/- 0.22)** | **-11.19 +/- 0.50** | **2.23 m (-5.82 +/- 0.05)** | **-2.40 +/- 0.27** |

**Confirmed, on every seed, at both lengths:**

- **The old default loses ~half of what is flown blind.** Its decaying
  speed has the aircraft stopping.
- **Holding the speed is enough for a short, straight blackout,** but not a
  long one. Over 8 s the aircraft slows, stops and turns at the corners, and
  a held speed overshoots; at the spot it ended worse than the default.
- **The accelerometer sees those changes.** That is what brings an 8 s
  blackout from 20 m down to 5.3 m.

**It is now the revisit's behaviour on a lost frame**
(`DownVio::CoastParams` mode 1, set in `kestrel_sortie.cpp`).

The other "bad frame" rules stay off:

- **Fewer than 40 inliers** never fires.
- **A velocity jump the IMU did not feel** refuses good frames: the frame
  velocity's own noise is 1-3 m/s from 40 m.

### A realistic IMU, turns at speed, and the offset measured in the airframe's frame

The first blackout bench gave the IMU a tiny fixed north/east bias, which
flattered it. `--imu-real` gives the accelerometer an offset FIXED TO THE
AIRFRAME:

- ~0.08 m/s², a bias plus gravity through a 0.3 deg tilt error, in a direction of its own per seed;
- wandering 0.002 m/s²/sqrt(s);
- turning with the heading.

`--fly-through` banks round the corners at 5 m/s instead of stopping in them.

Two refinements (`CoastParams` mode 3):

- **The offset is measured while the camera works.** Over 3 s windows, the
  velocity change the IMU integrated is set against the one the camera saw;
  windows across a turn are skipped.
- **It is kept in the airframe's frame** (forward, right) and turned into
  north/east by the heading at the time. While blind the IMU is used less that
  offset, and below a 0.15 m/s² deadband not at all.
- Mode 4 keeps the same offset in north/east, to show what a turn does to it.

Four seeds, real sensors and wind; the first column is the error added per
blackout. Raw: `downvio_bench_40m_blackout_imureal_flythrough.csv`.

| on a lost frame | 8 s blackouts | 30 s blackouts | 30 s: mean over the trip |
|---|---|---|---|
| decaying coast (the old default) | 22.5 m | 72.5 m | 42.6 m |
| the last speed held | 13.6 m | 208.2 m | 108.6 m |
| last speed + the raw IMU | 6.7 m (4.1-8.9) | 29.3 m (19.8-38.4) | 15.7 m |
| **+ the offset measured, airframe frame, deadband** | **6.1 m (5.9-6.3)** | **19.0 m (16.6-22.8)** | **10.8 m** |
| + the offset measured, north/east frame | 6.6 m | 33.8 m (16.7-48.4) | 17.3 m |

- **Over 8 s the offset hardly matters.** 0.08 m/s² is worth ~2.6 m in that
  time; the airframe-frame version is merely the most consistent.
- **Over 30 s it is worth ~36 m.** Measured and kept in the airframe's frame,
  it is better on every seed (-10.3 +/- 4.5 m against the raw IMU).
- **Kept in north/east it is worse than no correction on three seeds of
  four:** after a turn it points the wrong way.
- **Holding the speed alone is a disaster over a long blackout with turns:**
  the aircraft banks round a corner while the estimate flies straight on.

**It is the revisit's default now** (`kestrel_sortie.cpp`, mode 3).

## 7. Mid-trip place fixes: correct the position when the camera knows where it is

**The idea.** Dead reckoning slows the drift but never removes it. A
position fix removes it: once a second the downward camera is localised
(`geo::localise`) around where the aircraft thinks it is, and an accepted
fix moves the estimate (`geo::GeoFusion`: the VIO's offset from the world,
gated, its uncertainty growing 3% of the distance flown). This is "offset
the point and recalculate when proper data comes back".

**Against a satellite map: almost nothing.** The map here is the world
drawn from straight above (`sim::renderOrtho`: another renderer than the
camera's, as a satellite is another sensor).

- 200 tries over four seeds found **one** fix, and it was wrong.
- The camera and the map look too different. It is the same lesson as the
  geoloc bench, where real satellite imagery matched 4-12 frames in 80.

**Against places THIS flight saw: it works.** The downward camera's
footprint is ~95 m wide at 40 m, so the trip's legs overlap, and the way
back re-sees the way out.

- Views are learned only while the estimate is trusted (GeoFusion sigma
  under 4 m).
- A view joins the memory only once it is 30 s old: matching a view from a
  second ago would only confirm the drift since, and make the filter
  overconfident.

Four seeds, real sensors and wind, the realistic IMU, banked turns, plane
depth + compass heading + the IMU coast (the defaults); paired differences
in brackets. Raw: `downvio_bench_40m_place_fixes.csv`.

| | without fixes | with learned-place fixes | fixes taken (wrong ones accepted) |
|---|---|---|---|
| no blackout: error back at the spot | 6.26 m | **2.03 m** (-4.24 +/- 1.02, every seed) | 26-39 a flight (5 of 128) |
| no blackout: mean over the trip | 5.44 m | **2.58 m** (-2.86 +/- 0.53) | |
| 30 s blackout: error back at the spot | 19.09 m | **1.87 m** (-17.23 +/- 1.81, every seed) | 14-22 a flight (2 of 66) |
| 30 s blackout: mean over the trip | 10.76 m | **6.33 m** (-4.43 +/- 0.38) | |
| 30 s blackout: the worst moment | 19.63 m | 18.34 m (-1.29 +/- 0.72) | |

- **While blind there are no fixes,** so the worst moment (the end of the
  blackout) barely moves. The IMU coast is what bounds that.
- **Within seconds of seeing known ground again the estimate snaps back:**
  19 m off at the spot becomes 2 m.
- **Without any blackout the fixes still halve the error,** by closing the
  loop on the trip's own drift.
- **A few wrong fixes get through** (7 of 194 accepted). The gate keeps them
  small, and no run was spoiled by one. Tightening it is the next refinement.

### In SITL, with ArduPilot flying on it

The revisit sortie now runs the place fixes on the trip and the way back
(`kestrel_sortie.cpp`):

- the correction goes into ODOMETRY slewed at 1 m/s, so the EKF sees a
  drift, not a jump;
- each fix is logged against SITL's truth (`sitl_revisit_place_fixes_log.txt`).

Region seed 1, real sensors, the defaults (plane depth, compass heading, the
IMU coast):

| take | the estimate back at the spot | the aircraft's true distance from the spot |
|---|---|---|
| no place fixes | 10.5 m off | 15.7 m |
| fixes localised at the FC's ATTITUDE telemetry | 15.2 m off (the fixes made it WORSE) | 10.1 m |
| **fixes localised at the companion IMU's attitude** | **0.45 m off** (the VIO alone: 7.9 m) | 5.1 m (the slew was still catching up) |

**The second row was a bug.** The bench localised each frame at the
attitude it was taken at. The sortie used the FC's ATTITUDE, which arrives
late. In a 10 deg lean at 40 m, a degree of stale tilt is 0.7 m on the
ground, biased the same way while the aircraft manoeuvres. With the
frame's own IMU attitude (`DownVio::imuRoll/imuPitch/imuYaw`, the one the
VIO uses):

- 55 fixes were found, 44 accepted, each within 0.3-1.7 m of the truth;
- a run of false matches 30-41 m off later in the trip (repeating texture)
  was refused by the gate, every one.

**What is left is not the fixes.** Settling over the spot for the camera's
final search needs a still hover (0.6 m, under 0.3 m/s for 2 s). With
real sensors the EKF swaps cores and the aircraft never quite settles: one
find, then no more. The same happened without place fixes. That is the
next problem.
**(Solved below, section 8: the cause was the VIO's scale, not the EKF.)**

## 8. The hover over the spot: the VIO's scale, measured against the IMU

### What was wrong

rv7's find stage hovered for two minutes at about 10 deg of tilt. The tilt
was often pinned at ATC_ANGLE_MAX's 15 deg, at 0.6-0.9 m/s of true speed,
and the 2 s settle needed to look never came. ArduPilot's own log
(`SIM2` truth against `VISP` and `XKF*`) said why:

- **The lane swaps did not matter here.** During the find, the two EKF
  cores agreed to within 0.1 m. The swaps came from the trip.
- **Attitude was not leaking into position.** The VIO's error had a
  correlation of 0.03 with the tilt.
- **The VIO read the hover's motion 1.57x too large**, and about 0.3 s early.
  The position loop was being driven at about 1.5 times its gain, and it
  rang.

The 1.57 comes from the dock's clearing:

- the rangefinder sees the clearing's ground, 40 m down;
- most of what the camera tracks is the canopy round it, about 25 m down;
- the plane model scales every pixel by the rangefinder's 40 m.

`downvio_bench` on short legs over four docks at 40 m confirms it. The
plane model's legs read **x1.07 to x1.33, on every leg of every dock**.

### The fix

What a VIO is for: the accelerometer feels the true change of velocity and
the camera sees a scaled one (`DownVio::ScaleParams`).

- **The fit.** Over 1 s windows the camera's velocity change is regressed
  on the IMU's, over both axes. An intercept takes out the IMU's offset.
  The fit is exponentially weighted over 6 s.
- **The correction.** The slope is the camera's scale. Each frame's motion
  is divided by it, slewed over 2 s.
- **When it measures.** Only while the IMU's velocity changes spread at
  least 0.3 m/s. Otherwise the last value is held, which is right in a
  steady cruise over the same ground.

| bench, 4 docks x 6 legs | mean leg scale error |
|---|---|
| plane + compass + IMU coast (the sortie's defaults) | 22% |
| **the same, scale measured against the IMU** (`-sc`) | **6%** (measured x1.21, x1.12, x1.19, x1.03) |
| fused depth | 5.5% (but only 16% of rays anchored, and no better over the whole trip: section 4) |

Raw: [downvio_bench_dock_scale.csv](downvio_bench_dock_scale.csv).

**The sortie never fed the VIO an IMU.** `kestrel_sortie.cpp` never
called `DownVio::imuAccel`. Section 6's "last speed + IMU" coast (mode 3)
had been running in SITL on the last speed alone. The companion's IMU is
now built from SITL's truth: the velocity change between truth frames. With
`--sensors real` it adds the bench's airframe-fixed ~0.08 m/s^2 offset
(wandering) and noise.

### In SITL, 4 docks

The revisit runs with no trip (`--trip 0,0`), so it goes straight to the
find stage. Real sensors, 40 m, `--vio-scale imu` against `off`. The truth
is SITL's own.

| | the 40 m hover at the spot: true speed rms / mean tilt | result |
|---|---|---|
| **scale measured (4 docks)** | **0.12-0.32 m/s / 1.3-2.7 deg** | **FOUND THE SPOT AND DOCKED on all 4**: found from 40 m 4-18 s after arriving, truly 0.12-0.45 m off; over the spot from 15 m, truly 0.15-0.78 m off; touched down 0.01-0.02 m from the pad's centre |
| scale off (4 docks) | 0.83-1.71 m/s / 8.4-9.7 deg | none in 90-100 s of hovering; stopped at 150 s. Seeds 101 and 102 never finished the return stage, which needs the same 2 s of stillness. Seed 103 got one look in, truly 6.9 m off. |

Once the estimate has converged, seed 101's hover was 0.05-0.09 m/s at
0.5 deg. Raw: [sitl_revisit_hover_ab.csv](sitl_revisit_hover_ab.csv); one
whole run: [sitl_revisit_hover_scale_log.txt](sitl_revisit_hover_scale_log.txt).

**Two smaller changes went in with it.**

- **The find's prior uses the frame's own IMU attitude**, as the place fixes
  do, instead of the FC's late ATTITUDE.
- **`LocaliseParams::flatLevelsUp`** (the find uses 2) tries coarser levels
  past one too flat to describe.

On the first take with the scale fix, the look from 15 m was refused as
"too little texture" 271 times in 275. With these two changes it matched
every time, at level 1 with 57-163 inliers. The coarser levels were never
needed, so the attitude is the likelier cause. How a stale attitude reads
as missing texture is **not understood yet**. It may have been that run's
own luck.

### And on a trip, as first built, it did harm

None of the four A/B runs above flew a trip. The first film with one did, and
**the VIO was 9.6 m off after 57 m** where rv7 had been 0.8 m off. The
estimate measured the dock's x1.4 correctly, then held it while cruising,
where there is nothing to measure. Every metre over fields and forest, where
the plane model was right, was shrunk by a quarter.

Fading the correction with the distance flown was not enough either. On the
bench over the whole revisit trip (4 seeds), each leg's start and stop
measured a number that did not describe the ground that leg then crossed:

| back at the spot, whole trip, bench | seed 101 | 102 | 103 | 104 |
|---|---|---|---|---|
| plane + compass + IMU coast | 16.02 m | 5.91 m | 7.02 m | 10.17 m |
| + scale, at any speed (faded by distance) | 21.48 m | 17.96 m | 15.97 m | 13.09 m |
| + scale, only below 2.5 m/s (instant speed) | 15.42 m | 5.57 m | 6.44 m | 9.89 m |
| **+ scale, only below 2.5 m/s averaged over 3 s** (the default; below) | **13.02 m** | **2.66 m** | **4.19 m** | **8.35 m** |

**So it is only for flying slowly:** the hover, the find, and the approach
into the spot. Above 2.5 m/s it is neither measured nor applied, and it
starts afresh when the aircraft slows. There it is a little better on every
seed, from the slow approach over the dock's canopy. The SITL hover on seed
101 was re-run with this version: FOUND THE SPOT AND DOCKED (found from 40 m
5.5 s after arriving; touchdown 0.02 m from the pad's centre).

**"Slowly" means a sustained speed, not an instant one.** Gated on the VIO's
0.5 s velocity, a hover that was already ringing fell into a trap:

- its swings, which the VIO reads 1.4x too large, crossed 2.5 m/s;
- each crossing reset the estimate, so it never converged;
- and the hover went on ringing.

The first full-trip film on that version arrived 10.5 m off and swung into
the spot. In 150 s it settled for only 5 looks, never got close enough to
confirm, and touched down 17.4 m from the pad. **NEVER FOUND THE SPOT.**
The gate now uses the velocity averaged over 3 s
(`ScaleParams::travelTauS`): a ringing hover averages to almost nothing,
and a cruise does not.

Over the whole trip this gate is better than the baseline on every seed:
-2.73 m at the spot on average (the last row of the table above). The
full-trip film with it: **FOUND THE SPOT AND DOCKED** (below, section 9).

The four-dock hover A/B at the top of this section was flown on the first
version, which applied the correction at any speed. On the hover alone that
version and this one behave the same, since the hover never averages 2.5
m/s. Only seed 101 has been re-flown since, on the instant-speed version:
found the spot and docked.

## 9. The aircraft's own map, and the path in 3D

The revisit film's main view used to be the chase camera, 4.5 m behind the
aircraft and looking the way it flies. Its trail lay behind that camera, so
all that ever showed of it was a stub. The main view is now a map, drawn the
way ground-robot SLAM pictures are.

### The map: motion stereo on the downward camera (`nav-sim/point_map.hpp`)

A downward camera that has moved B metres sideways is a stereo pair with a
B-metre baseline.

1. **A new keyframe** is taken each time the aircraft has moved 12% of its
   height (4.8 m at 40 m).
2. **The pair is rectified.** The last keyframe and the new frame are both
   turned by the IMU's attitude (a pure-rotation homography) to look
   straight down, with the image's x axis along the move.
3. **Semi-global matching** gives a disparity d per pixel, and the depth is
   f·B/d.
4. **Every third pixel goes into the world** with its grey level, one point
   per 0.3 m cell.

**It is built at the ESTIMATED poses:** the VIO's position (with the place
fixes), the IMU's attitude and the baro's height, never the truth. A scale
error stretches the map, a drift shears it, and ground seen twice lands
twice.

`point_map_check` (ctest) flies a straight pass over a region at 40 m on the
true poses, which tests the stereo alone. It got 17 pairs and 201k points.
Each point's distance to the nearest true surface: **median 0.22 m, p90
1.81 m, 91% within 2 m.** The trees stand up in 3D: crowns, gaps, the
forest's edge. It costs one SGBM run per pair, about every 5 m, and only
while a film is being made.

### The views

- **Splats.** Each point is a square sized and faded by distance, the
  nearest winning.
- **Fog for the unknown.** The background is a grey fog, so what nothing
  saw is never drawn as open ground.
- **Paths clipped at the near plane.** A path running past the eye is drawn
  up to the eye instead of vanishing.

The main view is that map seen from behind and above: 0.9H + 25 m back, 0.5H +
20 m up, following the direction of travel. On it are:

- black: where the aircraft believes it flew;
- orange: where it truly flew;
- green, dashed: the route ahead, from the target now through the legs
  still to fly and back to the spot;
- the ground tracks of both, and the spot as a ring with a pole.

Two insets sit at the bottom, as in the ground-robot pictures. Left: **the
map drawn from where the VIO thinks the camera is.** Right: **what the
camera sees.** The route ahead is drawn on the ground in both.

### What it is for

- **A check on the estimate that needs no truth.** The two insets line up
  only if the pose and the scale are right. Drift slides one against the
  other; a scale error makes the map breathe in and out against the live
  frame. Section 8's x1.57 would have been plain to see. On real hardware
  there is no orange line, and this comparison is what is left.
- **The gap between belief and truth** shows as black against orange.
- **Intent.** The route ahead, in 3D and on the camera's own picture, says
  where it is going next.

**What it is not:** a better estimate. Nothing in the flight reads the map.

**The step that would change that:** the same motion-stereo depth handed to
the VIO in place of the rangefinder's flat plane. The plane is the root of
the clearing error that section 8 had to measure out against the IMU. That
step is not taken here.

### The film, a whole sortie

`kestrel sitl --world region --seed 101 --revisit --alt 40 --trip
"0,-60;-40,-60;-40,0" --video ...`, real sensors, everything above on:

- **The map:** 787k points from 80 stereo pairs.
- **The trip:** back on the VIO alone 2.32 m off the spot, after 449 m.
- **The find:** found from 40 m (truly 1.96 m off), then over the spot from
  15 m, truly 0.71 m off. 12 of 12 looks matched.
- **The landing:** touched down 0.01-0.02 m from the pad's centre.
  **FOUND THE SPOT AND DOCKED.**
- **The insets agree:** the spot's ring sits on the dock both in the map
  drawn from the estimated camera and in the live frame.

