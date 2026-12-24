# Whole-codebase review, 2026-12-23

Reviewed at `abb6e89`: architecture, bugs, Raspberry Pi performance, and what is
out of date. No code was changed by the review.

> **FIXED SINCE, the same day: all 13 items of part 1, the smaller ones under
> them, and part 2.** Each has a test that fails on the code reviewed here:
> `test_flight_loop`, `test_live_source` (a stand-in librealsense),
> `attitude_check`, `bearing_field_check`, and additions to `test_modes`,
> `test_script`, `test_config`, `test_black_box`, `test_mavlink_backend`,
> `test_nav_map` and `test_voxel_nav`. Of part 5, items 1 and 2 are done; of
> part 6, the service, its command line and the setup guides. Exceptions are
> marked below. Part 4 (the ground station) was
> fixed after that, the same day, and part 3 (the simulator) after that. **Still
> open: the rest of 5 and 6, and what part 3's fixes brought to light.**

**P** = proved by running the real sources. **T** = traced through the code, not
run. Nothing here was run on a Pi or a real D435i; the project has neither in
this environment. Desktop times are from one x86-64 machine.

## 1. Fix before a real flight

| # | Where | What happens | |
|---|---|---|---|
| 1 | `onboard/src/main.cpp:542-551` | **One failed frame from the FPV camera cancels a failsafe.** That branch sends "hold" whatever was in force, so `FcLink` drops the RTL or LAND and asks for RESUME, the mode before it. With the camera lost for good, the return never comes back: battery failsafe, abort and the radio's mode switch are not read in that branch either. | P |
| 2 | same | **In FLY mode it takes the sticks from the pilot.** With `--allow-control`, a lost camera sends neutral sticks (50 frames/s) over a pilot flying ALT_HOLD, LOITER or POSHOLD. The way out is an FC mode kestrel does not fly in, e.g. STABILIZE. | P |
| 3 | `onboard/src/main.cpp:583` | **Script heights are above sea level, not above the ground** (`GLOBAL_POSITION_INT.alt`). At a field 300 m up, `climb 12 m` descends into the ground, and the 1 m floor does not stop it. Tests fill the field by hand and cannot see it. | P |
| 4 | `navcore/frame_source.cpp:198-223` | **The camera's roll and pitch are nearly frozen at the default 15 fps.** The code expects every 200 Hz IMU sample in each frameset; librealsense's `wait_for_frames` keeps only the last one, and gaps over 50 ms are skipped. Against a stand-in SDK: 6.0 deg rms, 11.8 deg worst while pitching 12 deg (0.2-0.5 deg rms at 30 fps). It feeds the map, the obstacle ring and the VIO. | P |
| 5 | `navcore/attitude_filter.hpp:104` | **Yawing while tilted invents roll**, because body rates are summed as Euler angles. 10 deg nose-down in a 40 deg/s SCAN runs away past 100 deg and does not recover, with the IMU as really delivered (1.2 deg with every sample). | P |
| 6 | `onboard/src/voxel_nav.cpp:97, 231` | **A camera dropout during a leg carries the old map to the new place.** The module certified a 3.0 m leg through a wall 1.5 m ahead that returned no depth. | P |
| 7 | `onboard/src/script_mode.cpp:1312` | **GO off, then on, during `run MODE for T` crashes the program** (null delegate). | P |
| 8 | `onboard/src/mission_compile.cpp:1306, 1338` | **A script state can fall into the next one's code.** `if seen door { -> thru }` as a state's last step, with no door in view, runs the next state's `land`. | P |
| 9 | `onboard/src/script_mode.cpp:606` | **`nav direct`, `cruise`, `fly`, `steer` and `follow` skip the lost-position checks**, which live inside `MissionController`. 10 s after losing GNSS with a failed EKF it still flew forward. With no estimate the fence is silently off: 120 m commanded with `fence 10 m`. | P |
| 10 | `onboard/src/control_mode.cpp:44` | **The low-battery failsafe flickers**: not latched, not debounced. 14 % returns home, 16 % after the load drops flies out again. It also replaces a LAND in progress with RTL. | P |
| 11 | `onboard/src/config.cpp:60` | **Bad settings are accepted.** `safety.rtl_batt_pct = 0,20` reads as 0 and turns the failsafe off; `nav.grid_cell_m = 0` hangs the fly loop. | P |
| 12 | `onboard/src/mavlink_backend.cpp:262` | **LAND is sent once.** A lost frame leaves the aircraft hovering on neutral setpoints. RTL has a check and a fallback; LAND, and RTL's own fallback to LAND, have neither. | T |
| 13 | `navcore/realsense_dyn.cpp:465` | **A D435i that disconnects is not restarted** by this program, and nothing is printed. If the SDK reconnects it by itself, the emitter strobe is not reapplied and the VIO can track the projector's dots as "not moving". | T |

Also proved, lower risk: a state whose steps run out ends the mission although
the compiler says its triggers stay live; `run AUTONOMY for T` leaves GO off;
`resume` repeats a relative step (`up 5 m` climbed 8.9 m); a remembered object is
dragged along with the aircraft (2.5-5 m of error); one GPS sample is fused on
every tick, so the glitch gate opens after one bad fix; the corridor planner's
bearing is up to 42 deg wrong on an empty map (`nav.use_map`; the voxel path does
not use it); with `persistMap`, losing the estimate carves FREE into a mapped
wall (off by default).

*(Fixed too, except that a detection is still placed from where the aircraft is when
it is published, not where it was when the picture was taken.)*

*(And flown: `kestrel` itself against ArduCopter 4.7.2 SITL with no camera, at a
field 1500 m up. `climb 12 m`, `altitude 6 m`, `land`: up to 12.0 m, down to 6.0,
landed and disarmed.)*

## 2. Performance on the Pi

Same decisions, bit for bit: the fingerprints of three recorded flights
(`voxnav_bench`: every published output, every frame) did not change, and one is
the hash already in `onboard/docs/pi-performance.md`.

| wobbling town, 225 frames, desktop | now | prototype |
|---|---|---|
| `run()`, mean of two rounds | 11.8 ms | **9.1 ms** |
| `run()`, worst frame | 58-63 ms | **19-20 ms** |
| instructions, woodland, all threads | 74.7 G | **58.9 G (-21 %)** |

Two changes make that, both tried in a scratch copy:

- **The bearing table** (about a quarter of all the work) runs `atan2` and `asin` for
  each of 407,040 pixels on every still frame. `pi-performance.md` says it cannot
  get cheaper exactly. It can: a polynomial decides every pixel that is not
  within 0.004 of a bin's edge, and only the other 1.5 % take the old path. 0
  entries differed over 60 attitudes on x86 and 12 on aarch64 (under QEMU, built
  for the Cortex-A76). 14-18 ms -> 5.2 ms on one thread, with `-fno-math-errno
  -fno-trapping-math`, which change no result.
- **Starting a map at each new vantage** recounts 5.5 M cells that are all
  unknown: about 43 ms, and the worst frame of every stop. The counts are the
  block sizes and can be written directly.

And, not prototyped:

| | | |
|---|---|---|
| **OpenCV's workers run at the fly loop's real-time priority.** The first parallel OpenCV call after `make_realtime` starts the pool, and the threads inherit SCHED_FIFO 10. The map's heavy work then competes with flight control as an equal, on by default. Start the pool before raising the priority: with that, all workers were normal. | `main.cpp:538` | P |
| **The black box syncs to the SD card inside the fly loop**, once a second, in the shipped configuration. A slow card stalls control. Give it its own thread. | `black_box.cpp:170` | T |
| **The VIO and the map take each other's cores.** While one is in a parallel section the other's runs on one thread. *(Not changed: measured at 1.7 ms of 9.1.)* | `voxel_nav.cpp`, `voxel_map.cpp:909` | P |
| **115200 baud is too slow for VIO to the FC.** ODOMETRY at 30 Hz, the ring at 10 Hz and setpoints at 50 Hz need about 11.8 kB/s of 11.5; at 15 Hz VIO about 75 %. One ODOMETRY frame takes 21 ms. Use 921600. | `kestrel.env`, setup docs | T |
| Road-following runs on every frame for a mode that is rarely on: 2.2 ms here. | `main.cpp:628` | P |
| The corridor map and its 160x160 search re-run on the same scan every tick, under the world-model lock: 0.4-0.5 ms here. | `mission.cpp:68` | P |
| Depth to range takes a square root per pixel; a table gives 1.18 -> 0.24 ms, same output. | `frame_source.cpp:237` | P |
| No CPU governor is set (the Pi's default is `ondemand`); `LimitMEMLOCK` does nothing without `mlockall`. | `deploy/` | T |

**First thing to do on a real Pi:** `voxnav_bench` before and after, then
`kestrel --perf 5`. Every number above is a desktop's.

## 3. The simulator: what its numbers can carry

- **The bench misses contacts** (`nav-sim/rl_env.cpp:23`, P). `trueClearance`
  measures to voxel centres, the same mistake `sphereClear` had. Maze seeds 101-106,
  one flight each, 3000 steps, flights that touched something:

  | | freeM | freeG | novelG | cover | random |
  |---|---|---|---|---|---|
  | the bench | 0 / 6 | 0 / 6 | 0 / 6 | 0 / 6 | 0 / 6 |
  | exact geometry | 2 / 6 | 2 / 6 | 4 / 6 | 2 / 6 | 1 / 6 |

  freeM's overlaps are under 4 cm of a 0.6 m body: grazes, not head-on. The crash columns in `CLAUDE.md`, and the woodland
  counts in `hd_worlds_testing.md`, are therefore low. Old and new trees went
  through the same scorer, so that comparison is not biased, but "never
  collides" is not established for any planner.
- **"No GPS" flights follow their route on the true position**
  (`nav-sim/flight_show.cpp:239`, T). ArduPilot flies on the VIO, but which way
  to go and when to turn come from the simulator's truth. So the woods-and-town
  film shows the VIO holding ArduPilot steady and the marker landing; it does
  **not** show the aircraft finding its way round on the VIO, where 2-3 m of drift
  would have moved the route by as much. `--revisit` does fly on the FC's own
  estimate. `dock.md` is corrected.
- `sitl --revisit` and `--gcs-mission` never check for collisions with the world
  (`kestrel_sortie.cpp`, T): flying through a house still ends in "DOCKED".
- The flight clock stops when a script ends (`flight_show.cpp:352`, T), so "it
  would not land in 20 s" can never fire.

*(All four fixed, with `scoring_check`. One exact clearance for every tool,
along the whole step; the maze re-run (`CLAUDE.md`): 21 flights that touched
something became 61 of 108, 46 of them the ground no planner is told of. `kestrel
sitl` steers on the FC's telemetry and the aircraft's own estimator, and the
four no-GPS tours flown that way ALL FAILED (`dock.md`): stuck behind their own
brake, then landed where they stood, one onto something. The five faults the
estimate matters to were flown again on it: all safe.)*

## 4. The ground station

| Where | What happens | |
|---|---|---|
| `kestrel_gcs.cpp:2575` | **START can arm the aircraft long after the click.** The sequence has no timeout. Against a fake autopilot: click, link lost for 40 s, link back, and it armed and started the mission. | P |
| `kestrel_gcs_core.cpp:708` | **An old acknowledgement closes a newer command.** GUIDED then LAND quickly: GUIDED's answer marks LAND "ACCEPTED" and stops its retries. | P |
| `kestrel_gcs.cpp:1420` | **START can fly a plan that is not the one on the map**: editing after UPLOAD does not invalidate it. | P |
| `kestrel_gcs_core.cpp:176` | **Opening the GCS tab empties the last flight's log** (`gcs.tlog`, opened for writing at connect). | P |
| `kestrel_gcs_core.cpp:380` | After an autopilot reboot the old origin and parameters are still shown as current. | P |
| `onboard/src/serial_port.cpp:59` | An unplugged USB radio, or an FC on USB, is never reopened. | T |
| `kestrel_gui.cpp:899` | The Windows build has no serial port at all, yet the window offers "COM3". | T |

*(Fixed. START is one act, now or nothing: `StartSequence` stops for good when a
step has not taken in 8 s, the link is lost, the mode changes under it, anything
else is commanded, or CANCEL START is clicked. An acknowledgement owed to a
replaced or repeated command passes over the newer one. An edit after UPLOAD
turns START off and says so, and LAND AT HOME without a known home is refused
instead of becoming RETURN TO LAUNCH. An earlier log is renamed, never emptied.
A reboot is seen on the autopilot's own clock, and origin, home, parameters and
mission are dropped and asked for again. Windows has a serial port. Found on the
way and fixed: height, speed and climb were judged fresh by another message's
age; ARMED stayed lit after the link was lost; the origin was sent from the
window's thread into the middle of whatever the link was sending. Tests:
`gcs_check`, `gcs_commands_check`.)*

## 5. Architecture

**Keep:** one navigation core shared by the simulator and the aircraft; unknown is
never free; the FC link on its own thread, sending a hover when commands go
stale; results judged by age; missions compiled on the ground; bit-exact
fingerprints for optimisations; near map vetoes, far field only advises. The map
core held up: 720 fuzzed frames under the sanitizers, 144,000 clearance queries,
no difference.

**Change:**

1. **The FPV camera must not be the heartbeat of the aircraft.** The fly loop
   blocks on it, and the D435i's thread only wakes when an FPV frame arrives. No
   FPV camera means no program at all; losing it in the air stops the voxel map,
   the obstacle ring and VIO, as well as the bugs in part 1. Run the loop on a
   clock; give the D435i its own thread; make the FPV camera optional.
2. **Safety checks belong above the modes.** Position health sits inside
   `MissionController`, so every script step that does not use it loses it.
3. **Say what a number means.** Altitude without its datum, telemetry without "is
   this a new sample", and frame, IMU and FC times without a named clock lie
   behind part 1's 3, 4 and 6 and several of the smaller ones.
4. **One clearance function, one flight loop.** True clearance exists in at least
   four files and one is right. Dock verdicts and lockstep pacing are copied
   three times.
5. **Test the seams.** Every serious bug here sits where a test filled in by hand
   what the real program computes: `WorldState`, IMU samples, the mapping in
   `main.cpp`.
6. `kestrel` flies the **legacy** tracker (`perception.hpp:43`); the well-tested
   fused one is never selected. Choose one.
7. `kestrel_gui.cpp` (4080 lines) and `kestrel_gcs.cpp` (3031) hold logic as well as
   drawing. START and the plan belong in the tested core.

## 6. Out of date

**Must change**

- **The installed service does not fly the D435i stack.** `kestrel.env` has no
  `--voxel` and no `--voxel-vio-fc`.
- **systemd gives up** after 10 starts, about 40 s, if the camera is missing at
  boot. The setup guide says it keeps trying.
- `kestrel` has no SIGTERM handler: stopping the service loses up to a second of
  black box and does not hand back stick overrides.
- **ArduCopter 4.7.2 -> 4.7.3** (vibration-failsafe fix; loiter defaults changed,
  so re-run the SITL suites). `.github/workflows/sitl-linux.yml`,
  `RUN_ME_windows.txt`, `gnss-denied-setup.md`.
- **OpenCV 4.10.0 on Windows**: CVE-2025-53644, a crafted JPEG; fixed in 4.12.
- **`pi5-ardupilot-setup.md` leaves out** `PRX1_TYPE = 2` (without it ArduPilot never
  sees the obstacle ring), how to install librealsense and its udev rules, and
  that the Pi's heartbeat masks ArduPilot's GCS failsafe.
- `gnss-denied-setup.md` uses parameter names Copter 4.7 removed (`GPS_TYPE`,
  `ARMING_CHECK`, `SR2_*`), and says control reverts to the pilot when the Pi
  goes quiet. In GUIDED it stops and holds; the pilot must switch.

**Worth changing:** the GitHub Actions (Node 20 majors); pin the Windows runner
image; librealsense and the Python packages are unpinned; no CI job builds on
Debian Bookworm or Trixie, what the Pi runs; Android's build tools.

**Documents that describe an older aircraft:** `ARCHITECTURE.md` ("NOT BUILT" for the
attitude uplink, `navcore` and the obstacle ring, all of which exist),
`MAVLINK_BRIDGE_PLAN.md`, `TECHNICAL_BRIEF.md`, `onboard/docs/introduction.md` (iNAV,
no SLAM); "stub" for the MAVLink backend in `README.md`, `AGENTS.md`, `PROJECT.md`
and `onboard/README.md`; `RL_PILOT_RESULTS.md` still says a learned policy beat freeM.

**Not maintained:** `android/` (July), `android-tracker/` (August), `desktop/`
(October), none in CI. The tracker exists in three hand-kept copies. `main` has 6
commits this branch does not, all to a blog page from June.

**The window rule in `CLAUDE.md` is not met** although `gui --check` passes: it checks
layout, not coverage. Options for `gcs`, `sitl`, `train`, `watch`, `evaluate`, `report`,
`vio` and `sim` cannot be reached from the window.

## 7. What was run, and what was not

- `onboard` built with GCC 13, Release: 27 of 27 tests passed.
- Address and undefined-behaviour sanitizers: nothing found in 26 of the
  27 tests; `test_vio` was not run to the end under them.
- Thread sanitizer: its reports in `FcLink`'s test are the test's own stub. Those
  in the map come from OpenCV's thread library, which was not built for it, so
  the map's threading is not cleared by that tool.
- Not run: the nav-sim suite, ArduPilot SITL. Not read in full: `lock_tracker.cpp`,
  the world generators, `voxel_live`, `kestrel_demo`, `film`, `map_detect`,
  `kestrel_geoloc`, `vio_dataset`.

## 8. Suggested order

1. Part 1, items 1-3 and 7: a few lines each, plus the tests that would have
   caught them.
2. The camera's IMU (4, 5); until then make `preferCameraImu` false in
   `voxel_nav.hpp` (there is no config key), which uses the FC's roll and pitch.
3. Items 6 and 8-13; then the fly loop on its own clock (part 5, 1).
4. The two bit-exact speed-ups, the thread pool, the black box's thread, 921600.
5. The bench's scorer, then the tables that came from it; scripted "no GPS"
   flights on the FC's own position, then the film's flight again.
6. The ground station's START and acknowledgements.
7. The setup guide, versions and old documents.
