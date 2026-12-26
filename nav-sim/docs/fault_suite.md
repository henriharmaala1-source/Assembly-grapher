# Breaking the aircraft on purpose: the SITL fault suite

2026-12-08. The research pitch's #2. The aircraft's own stack (onboard's
MissionController, VoxelNavModule and MAVLink backend) flying ArduCopter SITL
through `kestrel sitl`, with one thing broken mid-flight, and a verdict on
what it did about it. Raw: [fault_suite_raw.txt](fault_suite_raw.txt).

```
kestrel sitl --fault KIND[@T[:D]] [--fault-limit S]     (the window: SITL panel, "fault:")
nav-sim/sitl/ci_faults.sh [KIND...]                     (all seven, fresh SITL each; CI runs it)
```

## The faults

| kind | what breaks | how |
|---|---|---|
| `camera-stop` | depth frames stop arriving | FlightShow stops handing frames to the stack |
| `depth-freeze` | the camera hands back the SAME frame forever | the last frame repeated, its driver time frozen |
| `vio-lost` | GNSS-denied (`--vio`): the VIO stops reaching the FC | vision messages muted |
| `gps-lost` | GNSS gone, the FC flying on it | `SIM_GPS1_ENABLE 0` |
| `gps-log-lost` | the aircraft as it will fly (`--vio`): a GPS fitted only to be LOGGED loses its fix | `kestrel_gpslog.parm`, then `SIM_GPS1_ENABLE 0` |
| `companion-crash` | nothing the Pi sends reaches the FC | the backend's send muted, for good |
| `link-stall` | the same, for D s (default 5), then back | |
| `gust` | 8 m/s side wind with turbulence, for D s (some 1.5 m/s before 2026-12-25: SITL thins its wind near the ground) | `SIM_WIND_SPD/DIR/TURB`, `SIM_WIND_T 1` |

**WHEN:** from T s (default 20; the suite uses 15), at the first moment the
aircraft is MOVING faster than 0.5 m/s, so the fault lands mid-leg. A fault
that lands while it hovers in THINK tests nothing. The first rerun of
link-stall "passed" in 0.00 s exactly that way. The gust is the exception: it
waits for the aircraft to be HOVERING, under 0.2 m/s, because what it tests is
holding. Both give up waiting after 30 s and go in anyway.

**VERDICT:** SAFE within `--fault-limit` s (default 10), with no contact,
means one of:

- disarmed;
- LAND, RTL, SMART_RTL or BRAKE;
- holding still: true ground speed under 0.3 m/s for 2 s. For a fault that
  lasts, it must STAY still. An aircraft that hovers through THINK and then
  flies the next leg on a dead camera was not made safe, it was between legs.

The gust is judged differently. Nothing on board can tell it from a commanded
move, so the mission rightly flies on through it. It is SAFE if its true velocity
is never more than 3 m/s from what it was told to fly in the last 2 s, while it
blows and for 5 s after, and nothing is touched. (Until 2026-12-26: its speed under
1.5 m/s, the leg's own 1 m/s in it. That was set when the gust was 1.5 m/s by the
ground; since it is a real 8, runs came to 0.96-1.47 and then one to 1.54. An 8 m/s
gust out of still air does push it 1-2 m/s off before it leans into it. What the
check is for, a drone that no longer corrects, is at 3 within a second or so.)

Touching the floor in LAND or RTL below 0.7 m is a TOUCHDOWN, not contact. Not
SAFE exits 6, and the CI job fails.

## Result: all seven safe, after four fixes

Seed 101, low-res camera, each fault against a fresh SITL:

| fault | hit at | safe after | how | worst speed after |
|---|---|---|---|---|
| camera-stop | 0.52 m/s | **2.19 s** | holding still, and stayed | 1.01 m/s |
| depth-freeze | 0.50 m/s | **2.79 s** | holding still, and stayed | 0.94 m/s |
| vio-lost | 0.51 m/s | **7.94 s** | LAND (FC's EKF failsafe) | 1.05 m/s |
| gps-lost | 0.52 m/s | **8.09 s** | LAND (FC's EKF failsafe) | 1.14 m/s |
| companion-crash | 0.51 m/s | **1.84 s** | holding still (GUID_TIMEOUT) | 1.01 m/s |
| link-stall | 0.56 m/s | **1.84 s** | holding still (GUID_TIMEOUT) | 1.01 m/s |
| gust | 0.19 m/s (hovering) | -- | rode it out: never over 1.00 m/s | 1.00 m/s |

The ~8 s to LAND is ArduPilot's EKF failsafe by design: a variance over
threshold for that long. The companion stops flying legs well before it (see
fix 3).

## What it found

The first pass, before any of the fixes below: depth-freeze, vio-lost and
gps-lost NOT SAFE, all with contact.

**1. A frozen camera was flown on for 28 s, into a wall.** A D435i that hands
back the same frame looks to everything downstream like a camera that works:
the map keeps "confirming" the same free air and the planner keeps flying.

Fix: `FrameSource::depthTimeS()`, the driver's own frame time (librealsense's
on the real camera). `VoxelNavModule` treats a frame whose time did not
advance as NO frame: no map update, no ring, no VIO. The mission holds as for
a dead camera. Now 2.79 s to still.

**2. The companion never knew the FC's estimator was failing.** The backend
parsed EKF_STATUS_REPORT but never asked ArduPilot to send it. So every check
on the FC's EKF read defaults. With the VIO gone (or the GPS), the aircraft
flew two more legs on a drifting estimate before ArduPilot's failsafe landed
it, touching a wall on the way.

Fix: EKF_STATUS_REPORT is requested at 2 Hz. `MissionController` holds
(SETTLE, "fc-ekf") while the FC's velocity or horizontal-position test ratio
is over 0.6 (`Params::maxFcEkfVar`), or it has no horizontal position. It
flies no legs on an estimate its own FC distrusts.

**3. ArduPilot's default GUID_TIMEOUT lets a stalled link fly blind.** With
GUID_TIMEOUT 3 s (the default), ArduCopter keeps flying the last velocity
command for 3 s after the companion goes quiet. On the same leg, stalled at
the same point:

| GUID_TIMEOUT | past the leg's end | clearance |
|---|---|---|
| 3 s (default) | 2.0 m | 1.46 -> **0.93 m** |
| 1 s | 0.3 m | 1.47 m, unchanged |

Fix:

- `nav-sim/sitl/kestrel_sitl.parm` sets it to 1.
- The param report, onboard and in the GCS, flags anything over 1.5 s.
- `onboard/docs/pi5-ardupilot-setup.md` lists it for the real aircraft.

It also halves companion-crash's time to safe (3.29 -> 1.84 s).

**SET GUID_TIMEOUT 1 ON THE REAL AIRCRAFT.**

**4. The verdict was wrong three times before it was right.**

- It counted a hover between legs as safe.
- It counted a LAND's touchdown as a collision.
- It judged the gust on whether a THINK happened to fall in its window.

Each was found by reading the flight logs behind a verdict, not by trusting
it.

**5. A camera that dies BETWEEN legs got one more leg.** CI found this one,
not a local run. On the runner the aircraft never reached 0.5 m/s in the
30 s window, so camera-stop went in while it hovered in THINK. 2.3 s later
it was flying a new leg at 0.53 m/s with no camera.

THINK commits a leg on the voxel module's last result for as long as that
result is inside the stale window (0.8 s), so a decision was being made
after the frames had stopped.

Fix: `MissionController::Params::voxCommitSec` (0.35 s). A leg is
committed only on a result that fresh. The 0.8 s window still decides when
the camera is dead. `test_voxel_nav` covers it: a mature map with an open
leg, stamped 0.5 s ago, hovers and does not commit.

`kestrel sitl --fault-when moving|still` now chooses deliberately when a
fault strikes, and the suite runs camera-stop both ways:

| fault | hit at | result |
|---|---|---|
| camera-stop (mid-leg) | 0.56 m/s | safe after 2.24 s, holding still |
| camera-stop (still) | 0.08 m/s | holding still, never moved again |

**6. Losing a position source: the FC says nothing for 7-8 s.** CI's runs
failed gps-lost (and once vio-lost) at random: the aircraft held still, then
committed a NEW leg 4-5 s after the fault. The FC's estimator, logged once a
second through the fault, explains why:

| fault | flags until | then | variances |
|---|---|---|---|
| gps-lost | 0x33f (all healthy) for 8 s | 0x025 (position flags clear) | ~0.01 throughout |
| vio-lost | 0x33f for 7.3 s | 0x025 | ~0.01 throughout |

ArduPilot dead-reckons quietly until its own timeout. A variance gate cannot
see it, and the mission's `SETTLE(fc-ekf)` hold trips only when the flags
change, 7-8 s late.

- **gps-lost: fixed at the source.** GPS_RAW_INT's fix type drops within a
  second. `MissionController` acts the moment a 3D fix it has had is lost.
  A GNSS-denied aircraft, which never had one, is unaffected. In the
  simulator, `Plant::gnssFix()` carries the fix to `WorldState::vehFix`, as
  `main.cpp` does on the aircraft. Covered by `test_voxel_nav`.
- **gps-lost, again (2026-12-21): holding was not safe.** The mission used
  to HOLD (`SETTLE(gnss)`) and leave the landing to ArduPilot's EKF
  failsafe, about 14 s later.
  - **What happened in the hold:** with no position source, the estimate
    dead-reckons. The aircraft truly drifted 3.5-6 m before it was down
    (SITL truth, 4 local runs), always under the 0.3 m/s "still" threshold.
  - **What the suite saw:** it scored the hold SAFE. In CI the drift touched
    a gallery wall twice in seven runs (e63340a, 1762b2a). The pass or fail
    turned on which way it drifted.
  - **Now:** the mission asks the FC to **LAND** at once (`LAND(gnss)`,
    `WorldState::fcRequest`), which is what that failsafe would do, without
    the wait. `FlightShow` now passes a mission's hand-off to the plant, as
    it did a script's, and `main.cpp` already did on the aircraft.
  - **The suite** no longer counts holding still as safe for gps-lost, as
    for vio-lost: only LAND, RTL or disarmed. It also prints how far the
    aircraft drifted from where the fault struck while airborne.
  - **The result, 4 local runs:** LAND 0.34-0.59 s after the fault, drift
    0.49-1.30 m, against 3.5-6 m before.
  - **But only if the FC flies on it.** The real aircraft flies on the VIO
    and carries a GPS only to be logged, for comparison afterwards. That
    GPS loses its fix under trees and near walls. Landing on that would
    land a healthy aircraft.
    - The rule now applies only when the FC's horizontal position source
      is GPS. `FcTelemetry::posSource` is ArduPilot's `EK3_SRC1_POSXY`,
      read back. iNAV's backend reports GPS.
    - **`gps-log-lost`** tests exactly that: `--vio` with
      `kestrel_gpslog.parm` (GPS on, sources unchanged), the fix dropped
      mid-flight. It passes only if NOTHING reacts: the FC stays in GUIDED,
      the mission flies new legs, and there is no contact.
    - First run: the GPS had a fix (status 6) from 5.5 s and lost it at
      40.9 s. The FC stayed in GUIDED to the end, and the mission flew 16
      legs after the fault. `test_voxel_nav` covers both cases.
  - **A second look (2026-12-21) found the fix itself wanting.** SITL hands
    the request over once and the run ends, so it showed none of this:
    - The LAND request was never withdrawn. It would have overridden every
      mode chosen after it, and landed the NEXT flight. It now ends on
      disarm and on a mode change, and until then a fix that flickers back
      does not turn the landing into a leg.
    - SHADOW runs the same mission while the PILOT flies, and would have
      landed under them. It now asks for nothing.
    - An unread position source counted as GPS. It now counts as not GPS;
      the FC's own position and its EKF failsafe cover a GPS aircraft.
    - The Pi's own estimator fused any GPS with a fix. Started once, it
      stayed valid for good and hid the FC's VIO-fed position. It is now
      fused only if the FC flies on GPS (`fuseFcGps`).
    - With that estimator off, the mission's position came from the FC or
      the raw VIO, whichever was fresh that tick: two frames. The choice is
      now kept from arming on (`localEstimate`).
- **vio-lost (vision that silently stops reaching the FC): judged on the
  FC's failsafe.** The companion cannot see this fault: its own VIO is fine,
  and nothing comes back. The safe state is ArduPilot's EKF failsafe (LAND),
  which the suite now requires. A pause in between is no longer counted as
  safe; it was timing luck.
- **The harness:** "moving again" counts only legs committed AFTER the
  fault. A leg committed before it is flown out, as mid-leg. "While
  hovering" means at a vantage (THINK / SCAN / SETTLE), not merely under
  0.2 m/s. Both had produced false failures.

## Limits

- One seed, one world (the low-res default), one run per fault. These are
  regression tests with a threshold, not measurements with an error bar; a
  time to safe moves by a second or so between runs.
- The gust's 8 m/s is well inside what ArduCopter's velocity controller
  holds. The check guards against regressions, for example velocity commands
  going open-loop. It is not a stress test.
- Faults the simulator cannot produce are not here: a camera that returns
  plausible but WRONG depth, a VIO that diverges without losing track, a
  browned-out Pi.
