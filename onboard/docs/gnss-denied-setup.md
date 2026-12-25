# GNSS-denied ArduPilot setup

> **Flying on the D435i's visual odometry (`--voxel-vio-fc`)? Use the table in
> section 11, not the one in section 2**, which is for an aircraft that
> estimates no position at all.

Written 2026-08-17 to close the open item that said this was "unwritten, and the
symptom looks like a broken link". It is the configuration side of architecture
**C** in `MAVLINK_BRIDGE_PLAN.md`: **nobody estimates position.**

> **Verify every enum value against the docs for YOUR firmware version.** These
> numbers move between releases, and a wrong source enum fails in a way that
> looks exactly like dead hardware. The *reasoning* below is stable; the
> integers are not.

---

## 1. Why GUIDED will refuse, and what to expect

The failure mode to expect first is **not** a crash or an error message. It is
mode entry being silently denied, or a pre-arm refusal that names something
apparently unrelated. ArduPilot will not enter a position-controlled mode
without a position solution it trusts, and GNSS-denied it does not have one.

So: use **GUIDED_NOGPS**, not GUIDED. It exists precisely for attitude-only
offboard control and it is the mode the `SET_ATTITUDE_TARGET` uplink targets.

With `fc.uplink=auto` (the default) the Pi follows the mode switch: in
GUIDED_NOGPS it sends `SET_ATTITUDE_TARGET`, in ALT_HOLD it sends sticks, and
in GUIDED -- once VIO is the ExternalNav source and ArduPilot accepts the mode
-- velocity setpoints. On connect it reads ArduPilot's parameters and prints a
report; any line starting `!!` is something to fix before flying (above all a
`MAV_GCS_SYSID` / `SYSID_MYGCS` that is not the Pi's 255, which makes ArduPilot
ignore every command). `kestrel --fc=mavlink --bench-test` shows it on the
bench, with the control path the current mode would use.

## 2. The EKF source set

The point of this section is that the claim "no satellite information reaches
the navigation solution" becomes **checkable by grep** rather than trusted.

| parameter | set to | why |
|---|---|---|
| `AHRS_EKF_TYPE` | 3 | EKF3 |
| `EK3_ENABLE` | 1 | |
| `EK3_SRC1_POSXY` | **None** | nobody estimates horizontal position |
| `EK3_SRC1_VELXY` | **None** | ...or velocity, until optical flow exists |
| `EK3_SRC1_POSZ` | Baro | altitude is the one thing available |
| `EK3_SRC1_VELZ` | None | |
| `EK3_SRC1_YAW` | Compass | **the weak link — see §5** |
| `GPS1_TYPE` (before 4.7: `GPS_TYPE`) | 0 | no driver at all, if no receiver is fitted |

Log `EK3_SRC1_*` with every flight. If none of them ever reads GPS, the
exclusion claim is evidence rather than assertion.

**If a receiver IS fitted for logging only:** leave `GPS1_TYPE` at its driver
value, keep every `EK3_SRC*` off GPS, and confirm `GPS_RAW_INT` is received,
written to the black box, and routed nowhere else. One grep proves it.

## 3. Pre-arm checks

`ARMING_CHECK` is a bitmask. Do **not** set it to 0 — that disables the checks
that are still meaningful (battery, RC, INS, compass) along with the GPS ones.
Clear only the GPS/position bits and leave the rest armed.
**On 4.7 it is `ARMING_SKIPCHK`, and the other way round:** it lists the checks
to SKIP, so there you SET the GPS/position bits and nothing else.

Expect to iterate here. Read the pre-arm text the FC emits rather than guessing:
it names the failing check, and the name is usually the answer.

## 4. Serial and streams

For whichever port the Pi is wired to (SERIAL2 shown):

    SERIAL2_PROTOCOL = 2      # MAVLink2
    SERIAL2_BAUD     = 921    # 921600; 115 is too slow for visual odometry
    SR2_RC_CHAN      = 10     # Hz -- 0 means never sent
    SR2_EXTRA1       = 50     # ATTITUDE, the rate the control loop wants
    SR2_EXTENDED_STATUS = 2   # SYS_STATUS, EKF_STATUS_REPORT
    # On 4.7 these are MAVn_RC_CHAN, MAVn_EXTRA1 and MAVn_EXT_STAT, n being the
    # MAVLink channel. kestrel asks for its rates itself when it connects.

**`rc_probe` exists to test exactly this.** If the link is up and heartbeats
arrive but no RC frames do, the stream rate is the cause and the tool says so by
name rather than showing an empty table.

## 5. The genuinely weak link: yaw

GNSS-denied, **heading comes from the compass alone**. ArduPilot's GPS-derived
yaw fallback is not available to you.

A compass on a small frame, near motor currents, under a carbon plate, in a
forest, is the least trustworthy sensor in the aircraft — and a yaw error
rotates the entire world model, because `SET_ATTITUDE_TARGET` commands yaw
ABSOLUTELY as heading plus an increment.

Budget real time for compass calibration and interference checking. `COMPASS_*`
offsets and a CompassMot run are not optional here. `EKF_STATUS_REPORT`'s
`compass_variance` is now decoded and is the honest place to watch it.

## 6. Failure and handover — mostly free

* **Pi stops sending** → in GUIDED and GUIDED_NOGPS ArduPilot stops and holds
  after `GUID_TIMEOUT` (set it to 1), and STAYS in that mode: **the pilot has to
  switch**. In a stick mode the overrides run out after `RC_OVERRIDE_TIME` and
  the sticks are the pilot's again.
* **`SYSID_MYGCS` gating** → already implemented in `mavlink_backend.cpp`.
* **Pilot takes over** → the RC override path deliberately writes 0 to every
  channel it is not driving, so the mode switch is always the pilot's.
* **Stale command** → `FcLink` substitutes a NEUTRAL hover rather than repeating
  the last motion command.

## 7. Order of bring-up

1. **SITL first.** Get GUIDED_NOGPS to engage and hold an attitude on a laptop
   with nothing to crash. This converts the scariest unknown into a desk task.
2. `rc_probe` against the real FC — confirms wiring, protocol and stream rates.
3. Attitude decode: confirm roll/pitch/yaw track the airframe when tilted.
4. `SET_ATTITUDE_TARGET` on the bench, **props off**, watching the FC's own
   attitude target in the logs.
5. Only then fly, with the pilot on the switch.

## 8. What is NOT solved by any of this

Position still drifts without bound, because nothing measures it. Architecture C
does not fix that — it declines to pretend otherwise. Optical flow plus a
downward rangefinder is the v1.5 upgrade that bounds velocity error and makes
`EK3_SRC1_VELXY = OpticalFlow` meaningful; external nav is v2.

## 9. Optical flow is not optional for the voxel mission (measured, 2026-09-23)

§8 called flow "the v1.5 upgrade". Two findings move it to **required** for
`--voxel`:

1. **The mission cannot fly a leg without a displacement.** The Pi-side
   estimator initialises from a GPS fix only, so GNSS-denied `estValid` never
   became true and the move-stop-sense cycle sat in `SETTLE(no-est)` for ever.
   `fc_odometry.hpp` now takes the FC's own `LOCAL_POSITION_NED` as the
   displacement **only when EKF3 vouches for it** (`POS_HORIZ_REL` set,
   `CONST_POS_MODE` clear). With no horizontal source EKF3 never sets that
   flag, so the aircraft hovers -- the safe failure, now a stated one.
2. **The per-stop map assumes a stationary hover; ALT_HOLD is not stationary.**
   In `test_voxel_nav`'s closed loop, unmeasured hover drift gave collisions
   that grew with it -- 1 / 3 / 15 at 0.05 / 0.1 / 0.2 m/s on perfect depth,
   3 / 3 / 16 on simulated stereo, 4 worlds x 150 s each -- and **all but two
   happened while HOVERING**, not on certified legs. Nothing at the Pi can stop
   an aircraft sliding into a pillar while it thinks; position hold can.
   Estimates for tilt-only hover drift under a canopy are 0.1-0.5 m/s and
   more in wind; flow-aided LOITER holds to roughly 5-10 cm (1 sigma).

Parameters (flow + downward rangefinder, e.g. MicoAir MTF-01, which is one
unit with an 8 m ToF -- prefer it to a VL53L0X-based board, whose ~2 m range
caps the altitude EKF3 can use flow at):

| param | value | why |
|---|---|---|
| `FLOW_TYPE` | per sensor (MAVLink for MTF-01) | |
| `RNGFND1_TYPE` | per sensor | flow needs height above ground |
| `EK3_SRC1_VELXY` | **5 (OpticalFlow)** | the velocity source |
| `EK3_SRC1_POSXY` | 0 (None) | EKF3 integrates flow velocity into a relative position |
| `EK3_SRC1_POSZ` | 1 (Baro) or 2 (RangeFinder) | |

Known weak spots, from ArduPilot issues: flow needs light (>60 lux on the
MTF-01) and texture -- grass and leaves moving in prop wash are the forest's
version of a blank floor; above rangefinder range flow position is dropped;
position-controller scaling can let flow LOITER drift in wind (#28242). Test
over real forest litter before trusting it.

## 10. A second, independent avoidance path: OBSTACLE_DISTANCE

`--voxel` now computes, from EVERY depth frame, 72 horizontal distances
clockwise from the nose (`obstacleDistanceFromFrame`: a level band of the
depth image, the 12th-nearest return per 5 deg sector so a lone speckle is
not an obstacle, unknown where nothing returned). It needs only attitude, so
unlike the per-stop map it stays valid WHILE MOVING. `FcLink` forwards it as
`OBSTACLE_DISTANCE` at <= 10 Hz while fresh and never repeats a stale set, so
ArduPilot's own avoidance runs underneath our planner with different code and
different failure modes -- the same shape ArduPilot's own RealSense script
sends.

| param | value | why |
|---|---|---|
| `PRX1_TYPE` | 2 (MAVLink) | proximity from the companion |
| `AVOID_ENABLE` | 7 | fence + proximity |
| `AVOID_MARGIN` | 1.0-1.5 m | keep-out distance from the proximity boundary |
| `AVOID_BEHAVE` | 1 (Stop) to start | slide only once trusted |

Where ArduPilot applies it (its simple-avoidance docs): LOITER shortens the
commanded velocity (stop or slide), ALT_HOLD adds a lean-away angle, GUIDED
applies it through the velocity controller. Whether it constrains
`SET_ATTITUDE_TARGET` in GUIDED_NOGPS is NOT verified here -- check it on the
bench before relying on it with the attitude uplink. The RC-override uplink in
ALT_HOLD or LOITER is covered by the documented behaviour.

## 11. Visual odometry from the D435i itself (`--voxel-vio`, `--voxel-vio-fc`)

§9 made a flow sensor required because the mission needs a displacement and
the hover needs position hold. The D435i can supply both without one:
`navcore/vio.hpp` (`DepthVio`) runs keyframe visual odometry on the camera's
**left IR image**, which is registered with depth by construction, so every
tracked corner has a metric 3D point the moment it is seen: no triangulation,
no scale to estimate. The IMU gives roll and pitch (locked, never re-solved)
and a yaw prior; vision solves yaw and position (4 DOF, robust Gauss-Newton
from a constant-velocity prior, LK tracks seeded at the predicted pixel, both
images high-passed so lighting that moves with the camera is not read as
texture). A solve that jumps or turns further than a frame allows is LOST, not
reported; a lost frame coasts and says so.

**The projector must not reach the tracker.** Its dots are fixed to the
camera and track as zero motion. With `--voxel-vio` or `--voxel-slam` the live
source sets `RS2_OPTION_EMITTER_ON_OFF` (`nav.vox_emitter = strobe`, the
default): lit frames keep blank walls in the depth map, dark frames go to the
tracker, which therefore runs at half the depth rate -- use `--voxel-fps=30`.
Lit and dark are told apart **from the image** (`navcore/emitter_gate.hpp`:
the dots add fine-scale energy), not from librealsense's frame metadata, whose
polarity has been reported inverted in exactly this mode (realsense-ros
#3040) and which Linux only delivers with the RSUSB backend. A frame the gate
is unsure of is skipped, never used. `nav.vox_emitter = off` is the simpler
choice outdoors, where the sun swamps the dots anyway.

Three flags:

| flag / key | what it does |
|---|---|
| `--voxel-vio` / `nav.vox_vio` | VIO is the mission's displacement when neither the Pi estimate nor the FC's flow position exists. The FC does **not** hold on it: hover drift (§9.2) remains. |
| `--voxel-slam` / `nav.vox_slam` | **ORB-SLAM3** instead of the built-in VIO: stereo (or stereo-inertial) SLAM on the IR pair, in its own process (`onboard/orbslam/`, GPLv3 kept out of `kestrel`). Its poses land in the same place, so both rows around this one apply unchanged. Start `kestrel-orbslam` first. |
| `--voxel-vio-fc` / `nav.vox_vio_to_fc` | also sends it to EKF3 as ExternalNav, as `ODOMETRY` (below), at <= 30 Hz, valid frames only, never repeated once stale. The FC then holds position on it, and the mission reads the FC's own local position (§9.1) -- one filter. |

**What goes to the FC, and why it is shaped this way.** Read from
ArduPilot's own source (master, 2026-10), not its user wiki, because the
plain reading of the wiki got four things wrong here:

- **`ODOMETRY`, not `VISION_POSITION_ESTIMATE` + `VISION_SPEED_ESTIMATE`.**
  ArduPilot hard-wires the quality of the latter pair to 0 ("unknown"), so
  there was no way to say "tracking is thin". ODOMETRY carries a real quality
  (1-100 from tracked features here) and a position sigma. It is dropped
  silently unless `frame_id` is `LOCAL_FRD` and `child_frame_id` `BODY_FRD`,
  exactly; velocity goes in the BODY frame. Pinned in `test_mavlink`
  (pymavlink golden) and `test_mavlink_backend`.
- **VIO re-anchors never reach the FC as jumps.** The VIO counts a re-anchor
  (tracking lost and regained, a SLAM map change) as a reset. ArduPilot reads
  a reset_counter change as "snap your position to mine" (`VISO_TYPE` 1) or
  "freeze where I was" (3) -- neither is what happened. The Pi absorbs it
  instead (`VioFrameAligner`): the track continues at its last velocity
  across the gap, and the counter sent never changes.
- **The VIO heading is held to the FC's.** With compass yaw, EKF and VIO
  headings drift apart, and position hold then circles ("toilet bowling").
  ArduPilot aligns VIO yaw once at most. The Pi snaps the VIO frame to the
  FC's heading at the first sample and then slews it toward the FC's
  (2 deg/s max), rotating about the current position so nothing jumps.
  With `EK3_SRC1_YAW = 6` the FC's heading IS the VIO's, and this is off.
- **The EKF origin is set.** Without GPS the FC has none, and GUIDED and
  LOITER have no frame. The Pi asks for it after connecting and, if there is
  none, sends `fc.origin_lat` / `fc.origin_lon` / `fc.origin_alt_m` until
  the FC confirms (kestrel.conf). Use a point near where you fly: the EKF
  takes magnetic declination from it. On 4.7+ `AHRS_OPTIONS` can also save
  and restore one.

ArduPilot parameters for `--voxel-vio-fc` (the connect-time parameter report
flags the ones that matter with `!!`; bench-check before flight):

| param | value | why |
|---|---|---|
| firmware | **ArduCopter 4.7.1 or later** | external-nav covariance and variances only fused correctly from 4.7.0; `VISO_DELAY_MS` was ignored before 4.5.2 |
| `VISO_TYPE` | **3** (VOXL) | the backend that aligns yaw to the AHRS and refuses to arm on a >10 deg VIO/AHRS attitude mismatch. 1 also accepts ODOMETRY but checks nothing |
| `VISO_POS_X/Y/Z` | camera offset from CG, m | lever arm; the Pi sends the camera's position |
| `VISO_DELAY_MS` | ~50-70 | exposure + USB + VIO latency; tune by minimising innovations in dynamic flight |
| `VISO_POS_M_NSE` | 0.1-0.2 | the FLOOR under the sigma the Pi sends (5 cm well-tracked to 0.5 m barely); set from logs |
| `VISO_QUAL_MIN` | 0 | frames below it are dropped; the Pi already sends nothing when lost |
| `EK3_SRC1_POSXY` | 6 (ExternalNav) | |
| `EK3_SRC1_VELXY` | **0 (None)** | position only. **Not 6**: measured in ArduCopter 4.7.2 SITL (`kestrel sitl --vio`, 4 seeds, below), fusing kestrel's VIO velocity -- smoothed over ~0.3 s -- made the EKF diverge (20-141 m) and the aircraft hit walls in every run; 0 hit nothing. 5 if a flow sensor is fitted |
| `EK3_SRC1_POSZ` | 1 (Baro) | VIO height drifts; baro does not walk |
| `EK3_ALT_M_NSE` | 0.5 | how far the filter doubts the barometer. At the default 2.0, leaning 20-30 deg into wind on a VIO that is off, the height read 1-2 m (once 4.6) too high (SITL, `nav-sim/docs/sorties.md`); check in the logs that the real barometer is that quiet in the prop wash |
| `EK3_SRC1_VELZ` | 0 (None) | the VIO sends no vertical velocity; 6 would fuse a constant 0 |
| `EK3_GLITCH_RAD` | **0** | trims an implausible step instead of rejecting it. At the default 25, SITL's EKF threw the VIO out for 13-44 % of every no-GPS station trip (its scale is off for seconds at a forest's edge), flew on inertia, then jumped 10-44 m with a wrong velocity. `nav-sim/sitl/ekf_gate.py`, 4 seeds: home 1/4 -> 3/4, worst FC-to-VIO disagreement 109/27/71/42 m -> 7/25/13/4 m |
| `EK3_SRC1_YAW` | 1 (Compass) | the Pi holds the VIO heading to it |
| `FS_EKF_ACTION` | 1 (Land), or 2 (AltHold) with a pilot | with VIO gone there is no position: RTL is impossible |
| `ATC_ANGLE_MAX` (`ANGLE_MAX` before 4.7) | 25 deg | the lean is what holds it against the wind; at 15 a trip hung at 0.2 m/s in 9 m/s of it |
| `WP_SPD` (`WPNAV_SPEED`) | 5 m/s | a mission's own speed holds in AUTO only: steered by the Pi it flew at the default 10, the downward camera went blind, and the position went 5 -> 22 m off |
| `WP_YAW_BEHAVIOR` | 1 | the nose where it flies, home too: the forward camera is what stops it before a treetop |
| `BATT_CAPACITY`, `BATT_CRT_MAH`, `BATT_FS_CRT_ACT` | the pack's, ~5 % of it, 1 (Land) | the Pi turns for home while the charge lasts and comes down before it ends; this is for when the Pi is dead. Without it SITL's aircraft fell from 20 m at 13 m/s |
| `MAVx_OPTIONS` | 2 (4.7+) | do not forward 30 Hz odometry to the GCS link (was `SERIALx_OPTIONS` 1024) |

**VELXY 6 FAILS, MEASURED TWICE.** `kestrel sitl --vio` flies this stack
against ArduCopter SITL with GPS off (nav-sim/sitl/kestrel_vio.parm), the VIO
on the simulated IR the only horizontal source; seeds 101-104, 40 s, fresh
SITL per run, `--keep-going` so a contact does not end the run.

On the RELEASE, Copter-4.7.2, with soft lockstep (no late frames) and
kestrel's depth as ArduPilot's proximity sensor
(raw: nav-sim/docs/sitl_vio_velxy_ab_4.7.2.csv):

| | collisions | worst EKF error | hold, true speed RMS | net |
|---|---|---|---|---|
| GPS (control) | 0 (0/4 runs) | 0.1 m | 0.04 m/s | 8.4 m |
| VIO, `EK3_SRC1_VELXY` 6 | **14 (4/4 runs)** | **20-141 m** | 0.47 m/s | 38.9 m |
| VIO, `EK3_SRC1_VELXY` 0 | **0 (0/4 runs)** | 0.7-4.1 m | 0.15 m/s | 9.7 m |

With 6 the EKF DIVERGES -- tens of metres from the truth -- and the aircraft
runs away: its large net displacement is the runaway, not exploration (every
run also hit walls 3-5 times). With 0, net is indistinguishable from GPS
(+1.3 +/- 1.0 m, paired) and the EKF stays within 4 m.

On 4.8.0-dev (master of 2026-10-24), paced to the wall clock (frames late),
no proximity, the same arms failed differently (raw:
nav-sim/docs/sitl_vio_velxy_ab.csv):

| | hold, true speed RMS | net displacement | cells | collisions |
|---|---|---|---|---|
| GPS (control) | 0.02 m/s | 8.1 m | 13 | 0/4 |
| VIO, `EK3_SRC1_VELXY` 6 | **1.07 m/s** | 3.5 m | 10.5 | 0/4 |
| VIO, `EK3_SRC1_VELXY` 0 | **0.08 m/s** | 10.5 m | 22 | 0/4 |

-- a ~1 m/s oscillation in the hold (1.00 +/- 0.09 worse, 4/4 seeds).
Two firmware versions, two timing regimes, two failure modes, one cause:
VisualPose's velocity is an EXPONENTIALLY SMOOTHED finite difference
(~0.3 s), and fused as a measurement it puts that lag inside the FC's
velocity loop and its filter. The VIO itself was fine in every arm. With 0
the EKF takes velocity from its own IMU between position fixes. An
unsmoothed velocity might make 6 work; that is a separate experiment, not a
setting to fly.

**When VIO fails, RTL cannot work** -- ArduPilot refuses RTL without a
position estimate. kestrel's own failsafe asks for RTL; if the FC has not
entered it within 2.5 s, the Pi asks for LAND instead (tested in
`test_mavlink_backend`). Treat an in-flight VIO loss as the end of the flight.

**OBSTACLE_DISTANCE does not steer you in ALT_HOLD or GUIDED_NOGPS.** 4.7
turned lean-angle avoidance off by default, so outside the position modes
(LOITER, GUIDED with a position) the FC's avoidance only limits climb. The
Pi's own veto is the only horizontal protection there (§10).

Measured in simulation only (`test/test_vio.cpp`, the navcore IR and stereo
models, IMU with 0.3 deg tilt noise and a 0.5 deg/s gyro bias). Drift as a
fraction of path, 424x240 / 848x480:

| case | truth depth | stereo depth |
|---|---|---|
| straight 8 m | 1.8 / 1.0 % | 2.8 / 0.5 % |
| 5x5 m square, turns in place | 0.9 / 0.5 % | 0.7 / 0.5 % |
| slalom with climb | 0.9 / 0.2 % | 1.4 / 0.1 % |
| 3 m/s, 90 deg/s, 15 Hz | 0.9 / 1.3 % | 1.6 / 1.0 % |
| flying at a blank wall | coasts | **lost** 29 / 26 of 104 frames, no wrong step |

3-10 ms per frame on the desk.

**In the loop** (`VOXTEST_VIO=1`, the same 4 worlds x 150 s as §9, the
estimate from `DepthVio` instead of a drift model, FC holding on it; raw in
`docs/vio_sweep_2026-09-24.txt`), stereo depth:

| arm | travel | cells | collisions | stuck | VIO error at end |
|---|---|---|---|---|---|
| per-stop maps, no drift (§9 baseline) | 38.5 m | 38 | 0 | 2 | -- |
| one map, placed by VIO | 58.4 m | 48 | 0 | 0 | 1.3-5.8 % |
| ... and mapping during legs | 59.9 m | 64 | 0 | 1 | 0.7-5.7 % |

No collision in any of the 16 runs (truth and stereo depth), nearest approach
0.53 m; 18 of ~46,000 VIO frames lost. That is the synthetic 1-3 % odometry
arm of the earlier sweep, reached by the real estimator. What is NOT known: behaviour with real IR
(auto-exposure, motion blur, the dots if the strobe misbehaves), real latency,
and the Pi 5's cost. It has not flown.
