# Drone in a box: precision landing into a dock on one downward camera

2026-12-10. ArduCopter SITL lands into a box; the box is judged on SITL's
TRUE position. The landing is ArduPilot's own precision landing (PLND_TYPE 1,
MAVLink), steered by `LANDING_TARGET` messages from a downward camera that
reads a marker on the pad. The baseline is the same sortie with no camera:
GNSS alone.

```
kestrel dock [--seed N] [--gps-error M] [--wind M/S] [--no-camera] [--sun EL,AZ]   (the window: DOCK)
kestrel sitl --dock [--video FILE] [--gps-error M]                                 (patrol + dock, the whole stack)
kestrel sitl --world region --tour --belly-vio [--video FILE --look both]          (the woods and the town, no GPS)
nav-sim/sitl/ci_dock.sh SEED...                         (camera and no-camera per seed; CI runs seeds 1 2)
```

Start SITL with `nav-sim/sitl/kestrel_dock.parm` on top of `kestrel_sitl.parm`.

## The box, and what counts as docked

| part | size |
|---|---|
| opening | 1.6 m square (`dockHalfM` 0.8) |
| walls | 0.12 m thick, 0.45 m high |
| pad | 1.4 m, the marker printed on it |
| rotors | a 0.33 m disc round the airframe's centre (`--radius`) |

So a perfectly centred aircraft has **0.47 m** between its rotor tips and
each wall. That is the whole error budget, and GNSS drift spends it.

SITL knows nothing about the box; to SITL the box is ground. So `kestrel dock`
judges the box itself, at every SIM_STATE:

- **HIT THE RIM**: the rotor disc overlaps a wall while below the wall's top.
  Motors would cut, as in a crash.
- **MISSED THE BOX**: it touched down outside the opening.
- **DOCKED**: inside, no contact, and within 30 deg of square. Pushers can
  square an X quad to the nearest 90 deg from that far; further, they jam.

## The marker

`navcore/fiducial.hpp`. Core + imgproc only, because the Windows OpenCV
prebuilt ships without aruco.

- **Two markers, one inside the other.** The big one is 8x8 cells and 1.2 m
  across, for range. The small one is 6x6 cells and 0.24 m, set in a 2x2 hole
  in the big one's middle. The big marker fills the frame and runs off its
  edges in the last metre. `padFix` hands over to the small one once it
  spans 40 px.
- **Cells decided in log brightness.** The walls throw hard shadows across the
  pad. A linear threshold reads a shadowed white cell as black; in log space,
  a shadow is an offset and not a decision.
- **Corners by edge-line fitting.** Each corner is the intersection of Huber
  `fitLine`s along the quad's edges, not `cornerSubPix`, which was off by 3-5 px
  at the frame's edge.
- **The centre via the homography**, not the quad's mean.

`fiducial_check` (ctest, Linux and Windows) renders 160 frames of the box from
0.8-10 m up, with sun, the walls' shadows, the aircraft's own shadow, exposure
and noise. Landing needs the centre within 3 cm, or 1 % of the height:

- found 160/160;
- centre error 0.16 px mean;
- the small marker read on every frame below 1.6 m;
- 0 false positives.

Its scenes are drawn with a portable generator, because MSVC's
`uniform_real_distribution` produced different scenes and a different answer.

## The sortie

1. Lid opens. Take off straight out of the box.
2. Fly out `--out` m (default 120) at `--alt` m (default 20).
3. Come home on GNSS. GNSS has drifted by `--gps-error` m since takeoff:
   SITL's GPS glitch (`SIM_GPS1_GLTCH_X/Y`), ramped in over 60 s as real
   drift is.
4. **HOLD** over home at `--approach` m (default 8). The camera, if any,
   finds the pad. The aircraft **turns square to the box**: with the camera,
   from the marker's own heading; without, from the box yaw the dock was
   surveyed at. It goes on once within 3 deg, no sooner than 6 s (the lid) and no later
   than 20 s.
5. **LAND**: ArduPilot's precision landing, from `LANDING_TARGET` (msg 149,
   BODY_FRD angles, the distance from the marker's size, since there is no
   rangefinder) at the camera's 20 fps.

The parameters that matter (`kestrel_dock.parm`): `PLND_ENABLED 1`,
`PLND_TYPE 1`, `PLND_EST_TYPE 1`, and `PLND_ALT_MIN 0`, `PLND_ALT_MAX 0`.
The ALT limits must be 0 without a rangefinder, or the target is ignored.
`PLND_STRICT 1` and `PLND_RET_MAX 4` make a lost target a retry, not a blind
landing. `PRX1_TYPE 0`, because the dock parm runs without the proximity
sensor and arming refuses with "PRX1: No Data" otherwise.

## Results

Four seeds per arm. Seed sets the box's yaw, the sun, and the drift's
bearing. Final code, 2026-12-10; raw: [dock_matrix.txt](dock_matrix.txt).
**The winds here are at 60 m** (SITL's own rule, found 2026-12-25): "8 m/s" was 2.9
at the 8 m hold and 1.5 at 2 m, its gusts as they stand. Since then `--wind` is at 10 m.

| condition | arm | docked | off centre | off square | rotors' nearest wall | outcome |
|---|---|---|---|---|---|---|
| 2.5 m drift, 3 m/s wind | camera | **4/4** | 0.01-0.05 m | 1-2 deg | 0.41-0.46 m | |
| 2.5 m drift, 3 m/s wind | GNSS only | 0/4 | 2.47-2.54 m | | | MISSED THE BOX x4 (*) |
| 0.8 m drift, 3 m/s wind | camera | **4/4** | 0.01-0.04 m | 0-1 deg | 0.43-0.45 m | |
| 0.8 m drift, 3 m/s wind | GNSS only | 0/4 | 0.80-0.86 m | 1 deg | -0.09 to -0.33 m | HIT THE RIM x4 |
| 2.5 m drift, 8 m/s wind | camera | **4/4** | 0.05-0.07 m | 0-2 deg | 0.40-0.42 m | (before squaring: 3/4, one at 44 deg) |
| 2.5 m drift, low sun (15 deg) | camera | **4/4** | 0.01-0.03 m | 0-1 deg | 0.43-0.46 m | |

(*) From the run before squaring. Squaring changes the heading, not where
GNSS puts the aircraft, so a miss at 2.5 m stays a miss.

### What it shows

**GNSS alone does not dock at any drift that was tried.** At 2.5 m it misses
the box. At 0.8 m, well inside ordinary GNSS error, it does
worse than miss: it lands half on the wall. The rotor disc overlapped the rim
by 0.09-0.33 m on every seed. A miss is a bent landing gear; a rim strike is a
rotor into aluminium. The opening is 1.6 m and the aircraft spans 0.66 m, so
any error over 0.47 m is a strike or a miss.

**The camera docks every time: 16 of 16, 1-7 cm from the centre.** The
error does not depend on the drift, because by the time the aircraft is low
the GNSS position is not steering it. Wind is what moves it: 5-7 cm at 8 m/s
against 1-5 cm at 3, and still 0.40 m of the 0.47 m clearance left. A 15 deg
sun, which lays the walls' shadows right across the marker, changed nothing.

**Squaring was missing, and wind found it.** Before the HOLD phase turned the
aircraft to the box, it landed at whatever heading it flew home on: 9-15 deg
off square in calm air. In an 8 m/s wind, one seed came down at 44 deg, past
the pushers' 30. It was on the pad, centred, and could not be docked. Now
every landing is 0-2 deg off square, the 8 m/s wind included.

## The film

`kestrel sitl --dock --video FILE` flies the whole aircraft stack
(MissionController, VoxelNavModule, MAVLink) on a short patrol from the dock
and back, then the same precision landing. The film is 1920x1080 at 10 fps:

- the chase view;
- both D435i IR images, and the depth;
- the voxel map over the camera image, and the map from above;
- the downward camera with its VIO tracks and the marker found;
- the dock panel: true position, the camera's fix and the GNSS position,
  in the box's frame.

The patrol is planned before takeoff (`kvid::planPatrol`). Two waypoints sit
7-13 m out, each with 3 m clear at patrol height, and every segment is
checked against the true world with 2 m of room. It is flown `nav direct` on
one persistent map. The certified-leg planner dithered between waypoints this
close to buildings.

Seed 101, town: docked 0.02 m from the centre, 4 deg off square, rotors no
nearer a wall than 0.45 m, with 123 `LANDING_TARGET`s sent.

## The woods and the town, with no GPS

`kestrel sitl --world region --seed 2 --tour --belly-vio --ardupilot auto`
(the window: sitl, "region", "dock: woods and town", "no GPS: belly VIO").

**The route** (`kvid::planWoodsTour`). Out of the box, in between the trees
to the deepest place it can reach, out by another gap where there is one,
round a few streets, home by the road. Nothing is cleared for it. The planner
measures the free room round every point in 3D, tries heights from 2 to 5 m,
and keeps the route with the most wood in it: "in the wood" means 7 m or more
from its edge. It keeps 1.3 m from everything among the trees and 2 m
elsewhere, and every segment is re-checked against the exact clearance. It is
flown `nav direct`: the lines are planned on the true world, and in flight
only the depth brake checks them. It is not the aircraft finding its own way
through a wood it has never seen.

**The position** (`--belly-vio`). ArduPilot has no GPS. It flies on the
downward camera's VIO, set up as `--revisit` flies it: heading from the
compass, a lost frame carried by the IMU, the scale measured against the IMU.
When the dock's marker comes back into view it says where home is, and the
correction is slewed in at 1 m/s.

The forward stereo VIO (`--vio`) cannot fly this. Over the dock's meadow the
nearest thing it sees is about 20 m away, too far for a 5 cm baseline: 0
points tracked, and ArduPilot's EKF failsafe landed it 10 s into the trip.

**Measured**, region seed 2, ideal sensors, no wind. An earlier version of the
planner counted the wood's edge as wood; its route ran beside the trees, and
was flown twice:

| | the wood's edge (2 flights) | through the wood (1 flight) |
|---|---|---|
| flown | 284 m, 283 m | 318 m, 47 m of the route 7 m or more inside the wood, 31 m at its deepest |
| height | 3.8 m | 2.2 m |
| closest to anything | 1.24 m, 1.27 m | 0.97 m |
| belly VIO against the truth at the end | 2.47 m, 2.34 m (0.9 %, 0.8 %) | 2.07 m (0.7 %); at most 0.75 m in the wood |
| the estimate, off home when the marker came into view | 2.44 m, 2.31 m | 2.19 m |
| landing | docked, 0.01 m and 0.02 m from the pad's centre | docked, 0.02 m |

Three flights on one seed show that it can be done, not how often. The route
keeps 1.3 m from the trees, and it came to 0.97 m of one.

**CORRECTED 2026-12-23: those flights steered by the simulator's true position.**
ArduPilot held itself on the belly VIO, but where the next turn was and which way
to go came from the truth. They show the VIO's drift, ArduPilot steady on it and
the landing on the marker. They do NOT show the aircraft finding its way home.

**Flown on its own estimate, it does not get home.** `kestrel sitl` now steers on
the FC's telemetry and the aircraft's own estimator (`SitlPlant::telemetry`).
Region, ideal sensors, no wind, four flights, none home:

| seed | room asked of the route | flown | estimate off by then | ended |
|---|---|---|---|---|
| 2 | 1.3 / 2.0 m (the old route) | 44 m | 0.44 m | braked in the wood, landed there |
| 2 | 1.5 / 2.5 m | 289 m of 315 | 3.66 m (1.3 %) | braked 38 m from the dock, landed there |
| 1 | 1.3 / 2.0 m (none wider) | 123 m of 323 | 1.77 m (1.4 %) | braked, landed there; 0.46 m from something |
| 3 | 1.3 / 2.0 m (none wider) | 38 m of 278 | 0.47 m (1.3 %) | braked in the wood; came down on a bush |

All four end the same way. `nav direct` flies straight lines, and its depth brake
stops for anything within 0.8 m of the track; it stands still for good, the goto
times out after 120 s, and the script LANDS WHERE IT IS.

**What was really there**, measured in the true world at each stop:

| seed, stop | in the 0.8 m corridor | nearest thing beside it | a sidestep that opens the next 4 m |
|---|---|---|---|
| 2, 44 m | NOTHING, facing the next waypoint (a trunk 3 m ahead while it was still turning) | a trunk 2 m on, 0.8-1.2 m to the left | none needed; 1.1 m as it first braked |
| 2, 289 m | timber, 3.0 m ahead, dead centre | | 0.8 m |
| 1, 123 m | NOTHING | a branch 2 m on, about 0.8 m to the left and 0.4 m up | none needed |
| 3, 38 m | a trunk, 3.4 m ahead, dead centre | | 0.9 m |

- **Two of the four held for a tree just OUTSIDE the corridor.** The brake reads
  5 degree sectors by their middle, so at 2-3 m it can be 0.1 m out sideways, and
  it has no second look: what it once stopped for it must see clear.
- **A sidestep of about a metre opens all four.** Nothing tries one.
- The dead-centre ones come of the estimate's error added to corners cut within
  the waypoint's radius (0.6 m in the wood, 1.2 m outside).
- The landing on seed 3 brushed the top of a leafy bush half a metre high, by
  1 cm. A spot with 1 m of room all the way down was 0.25 m away; nothing looks
  for one. (Until 2026-12-23 the simulator stopped scoring when a script ended.)

From 2.2 m the downward camera sees 1.8-2.6 m to each side, and the estimate
came home 2.19 m off: flying on it, the marker would just have been in view. The last leg now climbs to as much as
4.5 m where the air over it is clear.

**Found on the way, and fixed:**

- **The depth brake looked past the turn.** It stopped the aircraft for
  anything within 4 m ahead, even past the waypoint it was about to turn at.
  A tree 2.5 m beyond a turn held it 1.4 m short, for good. It now looks no
  farther than 1.2 m past the place it is going to (`ScriptMode`,
  `directStopM`; `test_script`).
- **The region's dock had grass on its pad.** Its floor is a cell above the
  ground, and only what already stood there was painted: tufts stayed on the
  pad, with holes between them and gaps under the walls. The floor is now one
  level layer (`carveDock`; `world_hd_check`).

## Not modelled

- **Ground effect and the box's own downwash recirculation** in the last
  0.5 m. SITL has neither. The walls will make the last half-metre gustier
  than this.
- **A dirty or wet marker.** The detector has been tested against shadow,
  not against occlusion by leaves or water.
- **Night.** The marker needs light; a real dock would light the pad or use an
  IR-reflective print.
- **The lid and pushers** are verdicts, not mechanisms: a lid that closes on
  a rotor is not simulated.

## The no-GPS tours, home (2026-12-24)

`kestrel sitl --world region --seed N --tour --belly-vio`: through the wood and the
town 3-5 m up on the downward camera's VIO, `nav direct`, ideal sensors, no wind.

| world | with the brake alone | now |
|---|---|---|
| 1 | stopped for good after 123 m | docked, 340 m, no contact, 0.70 m at the nearest |
| 2 | after 289 m | docked, 331 m, no contact, 0.63 m |
| 3 | after 44 m | docked, 334 m, no contact, 0.80 m |

One full run of each on (nearly) the last version; the flights before them found
what had to be fixed:

- **A careful leg ended at cruise** and ran on 0.9-1.1 m: into a tree on world 1.
  It ends standing now (`nav.vox_slow_m`).
- **A route point in a tree.** On a VIO 3 m off, a point on the way lay against a
  trunk; 1.1 m from it the drone looked for a way to it for five minutes. With
  another goto after it, a blocked point counts as passed from 2.5 m.
- **Home was where the VIO said.** World 3 landed 4.7 m beside its box. With the
  marker out of sight at the script's `land` it looks for it in small circles, at
  the height it came at: found 4.3 m off after 14 s, docked 0.01 m from the centre.

Going back to an earlier place with another way open (`ScriptMode::branchAt_`) was
never needed on these three; it is tested in `test_script` alone.
