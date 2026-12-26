# A MAVLink ground station for ArduPilot: PLAN (`kestrel gcs`)

Status, 2026-12-01: **M0 measured, M1 built** (`kestrel gcs`, read-only).
Written 2026-11-28 as a design; the sections below are kept as written, with
what was measured or built marked where it landed. It replaces ROADMAP **P4b**
("ground view"), which it contains.

| milestone | state |
|---|---|
| M0 measure in SITL | **done**: [gcs_m0_sitl.txt](gcs_m0_sitl.txt), `onboard/tools/gcs_m0_sitl.py` |
| M1 read-only station | **done**: `nav-sim/kestrel_gcs*.{hpp,cpp}`, watched every CI SITL flight |
| map: GPS and 3D, many sources | **done**, 2026-12-01: §8 |
| M2 commands | **done**, 2026-12-04: below, and flown in CI every push |
| M3 parameters | **done**, 2026-12-05: below, checked against pymavlink in CI every push |
| M4–M6 | not started |

---

## 1. What it is for, and what it is not

**Not a Mission Planner or QGroundControl replacement.** Those took a decade
and do things this project should keep using them for:

- firmware flashing;
- accelerometer, compass and radio calibration;
- map tiles and survey planning;
- video;
- dataflash log analysis.

Rebuilding any of that is years of work, with nothing to show for it in the
air.

**What none of them do is the reason to build one:**

1. **Show the companion.** Mission Planner, QGC and MAVProxy show the
   autopilot. What decides whether this aircraft is safe to keep flying is
   mostly on the Pi:
   - VIO health;
   - the `K` line;
   - the OBSTACLE_DISTANCE fan, and how much of it is unknown;
   - the planner's state;
   - frame time.

   Today that reaches the ground only as an OSD line on analog video.
2. **Work with no GNSS.** A tile map with no GPS fix is an empty map. This
   aircraft flies in EKF3's local frame from an origin it was given
   (`gnss-denied-setup.md` §11). The ground view's native frame should be
   local metres, with lat/lon as an optional overlay, not the other way round.
3. **Check the GNSS-denied parameter set.** These are the settings that cost
   afternoons:
   - VISO_TYPE;
   - the EK3 source set (VELXY = 0, not 6: measured);
   - the EKF origin;
   - the GCS sysid.

   `MavlinkBackend::paramReport()` already checks them, but only on the Pi's
   console. The ground station should run the same rules (§6, M3), not a copy.
4. **Be checkable without a display, in CI, against SITL.** CLAUDE.md requires
   this of every window in the tree. None of the established ground stations
   can be asserted on in a CI job.

**The objective is the project's objective: safe travel.** The ground
station's job is to answer "is it still safe to keep flying, and if not, why
not": link, EKF, failsafe state, proximity, battery, the companion's health.
It is not there to plan routes to a goal.

### Against what exists

| | Mission Planner | QGroundControl | MAVProxy | **kestrel gcs** |
|---|---|---|---|---|
| Platforms | Windows (Mono elsewhere, poorly) | all | all (Python) | Windows, Linux (one C++ binary, OpenCV) |
| Setup and calibration, firmware | yes | yes | partial | **no, use MP/QGC** |
| Parameters | yes | yes | yes | yes, plus the GNSS-denied rule check |
| Missions, fence, rally | yes | yes | yes | missions first; fence and rally later |
| Map without GNSS | tiles only | tiles only | tiles only | **local frame native** |
| Companion state (VIO, K line, proximity, perf) | raw messages at best | no | raw messages | **first-class** |
| Scriptable / headless | partly | no | yes | yes (`--do`, `--headless`) |
| CI-assertable (`--shot`, SITL) | no | no | partly | **yes, by construction** |
| Tlog compatible | writes .tlog | writes .tlog | writes .tlog | writes standard .tlog |

**MAVProxy is the closest thing** and the honest alternative for items 1 and
3: a MAVProxy module could show NAMED_VALUE_FLOATs and check parameters. It
loses on items 2 and 4, and it is a second language and a second interpreter
on every machine (CLAUDE.md: "name the interpreter, never python"). The rules
in item 3 already live in C++ in this tree.

---

## 2. The decision that has to come first: who is the GCS

**THIS IS A SAFETY ISSUE IN THE CURRENT ONBOARD CODE, independent of building
anything.**

The companion sends as **sysid 255**, ArduPilot's default `SYSID_MYGCS`
(`MAV_GCS_SYSID` on newer firmware). It has to: ArduPilot accepts
RC_CHANNELS_OVERRIDE only from that sysid, and the RC-override uplink is one of
the three control paths (`mavlink_backend.hpp`).

The cost is in its own heartbeat comment (`mavlink_backend.cpp`
`sendHeartbeat`):

> ArduPilot's GCS failsafe timer is refreshed by a heartbeat arriving on the
> channel, not by the sender's declared type.

So **while the Pi is alive, ArduPilot believes a ground station is
connected.** Lose the real telemetry radio and `FS_GCS_ENABLE` never fires,
because the companion keeps refreshing the timer from inside the airframe. And
a real GCS also at 255 means two senders on one sysid: duplicate sequence
numbers, and a failsafe that can't tell which of them it heard from.

**MEASURED (M0, ArduCopter 4.7.2 SITL).** With a ground station on tcp:5762
and the companion on tcp:5760, the station's heartbeat was cut in flight in
GUIDED with `FS_GCS_ENABLE = 1`:

| companion's ids | result |
|---|---|
| 255/191 (today's onboard default) | **failsafe MASKED**: still GUIDED 20 s later, no failsafe message |
| 1/191 (the proposal) | **"GCS Failsafe" after 5.2 s**, RTL |

ArduPilot's source agrees: `GCS_MAVLINK::handle_heartbeat` refreshes the
failsafe for a heartbeat from the GCS sysid, from any component and of any
declared type, and RC_CHANNELS_OVERRIDE refreshes it too. The hazard is real,
and it is live in every flight `kestrel sitl` makes: the station's companion
panel now says so in red when it sees it.

**Proposal.** The target, confirmed by M0 as far as it was measured:

| who | sysid | compid | why |
|---|---|---|---|
| ground station | 255 (= SYSID_MYGCS) | 190 (MAV_COMP_ID_MISSIONPLANNER) | it is the GCS; its heartbeat is the one the failsafe should time |
| companion | the vehicle's (1) | 191 (MAV_COMP_ID_ONBOARD_COMPUTER) | the standard ArduPilot companion convention |

- From 1/191, measured: mode change, arm and takeoff **accepted**; a 2 m/s
  GUIDED body-velocity setpoint **accepted** (1.98 m/s flown); RC override
  **refused**, as expected. GUIDED_NOGPS attitude targets, ODOMETRY into the
  EKF and OBSTACLE_DISTANCE into proximity were not measured: they need
  VISO_TYPE / PRX setups of their own, and are next for M0.
- **The RC-override path is the casualty.** It needs sysid 255. Two options:
  - keep it only for the no-GCS configuration, chosen in `kestrel.conf`
    (`fc.sysid`), with the parameter report stating that the GCS failsafe is
    masked in that configuration;
  - or retire it in favour of GUIDED_NOGPS, which needs no position estimate
    either.

  That is an onboard decision for the user, flagged here, not made here.

**AND THE RADIO WILL NOT CARRY THE COMPANION (M0, Q3/Q4).** ArduPilot
forwarded **every** frame the companion sent to the ground station's port:
10/10 K-line STATUSTEXTs, 10/10 NAMED_VALUE_FLOATs, 297/297 ODOMETRY at
30 Hz, 99/99 OBSTACLE_DISTANCE at 10 Hz. The ground port then carried
**9.8 kB/s**, against the station's own 1.2 kB/s and the ~5.8 kB/s a 57.6
kbaud SiK radio carries: **1.7x over**. On SITL's TCP it does not matter; on
the aircraft's radio it would drown the link the failsafe depends on. So on
hardware:

- set the don't-forward bit of `SERIALn_OPTIONS` on the **Pi's** port, which
  keeps the 30 Hz ODOMETRY and the proximity fan off the radio;
- and bring the companion's summary to the ground another way, because
  don't-forward stops the K line too. `kestrel_osd.lua` already receives the
  K line on the FC; one `gcs:send_text()` there re-sends it as the
  AUTOPILOT's own text, which reaches every ground station whatever the
  forwarding. Scripting needs a 2 MB-flash FC (F7/H7), as the OSD does.

Neither is done yet. Both are hardware configuration plus a few lines of Lua,
and they should be measured the M0 way, in SITL, before a radio is fitted.

---

## 3. What is reused, and what is new

**Reused as is, no second implementation:**

- `mav::Codec` (`onboard/include/mavlink_v2.hpp`): v2 framing, truncation,
  CRC_EXTRA, zero-extension, pinned byte-for-byte against pymavlink golden
  frames in `test_mavlink.cpp`.
- `ByteLink` (`byte_link.hpp`): serial / `tcp:` / `udpout:` / `udp:`, already
  linked into `kestrel` for `kestrel sitl`, Windows sockets included. A SiK
  radio is a serial port; SITL is `tcp:127.0.0.1:5762` (SERIAL1, so `kestrel
  sitl` keeps 5760).
- The EKF_STATUS_REPORT, ATTITUDE, STATUSTEXT, PARAM_VALUE, HEARTBEAT and
  GPS_GLOBAL_ORIGIN decoders already in `mavlink_backend.cpp`, **moved, not
  copied,** into shared functions both sides call.
- The parameter rules behind `paramReport()`, moved into
  `onboard/include/ap_param_rules.hpp`, so the Pi and the ground say the same
  `!!` lines from the same table.

**Not reused: `MavlinkBackend` itself.** It is an `IFlightController`: it
sends control, assumes it is the only commander, and its link-up logic waits
on parameters a GCS fetches differently. A GCS is a different client of the
same codec.

**New messages for the codec.** Each one gets a golden frame from pymavlink,
the repository's existing rule for hand-rolled MAVLink:

| for | messages |
|---|---|
| state | VFR_HUD (74), BATTERY_STATUS (147), HOME_POSITION (242), EXTENDED_SYS_STATE (245), AUTOPILOT_VERSION (148), VIBRATION (241), RADIO_STATUS (109), SYSTEM_TIME (2) |
| parameters | PARAM_REQUEST_LIST (21) |
| missions | MISSION_SET_CURRENT (41), MISSION_CURRENT (42), MISSION_REQUEST_LIST (43), MISSION_COUNT (44), MISSION_CLEAR_ALL (45), MISSION_ITEM_REACHED (46), MISSION_ACK (47), MISSION_REQUEST_INT (51), MISSION_ITEM_INT (73) |
| companion | NAMED_VALUE_FLOAT (251), NAMED_VALUE_INT (252) |

That takes the codec from 25 messages to about 45.

- `mavlink_v2.hpp` argues for writing messages out by hand rather than
  generating them. That argument still holds at 45 messages.
- If the count passes about 60, generate the subset from `common.xml` and
  `ardupilotmega.xml` once, and commit the output. Do not add mavgen to the
  build.

**One codec change.** `Codec::feed` returns only known, CRC-checked messages
and drops the rest. A tlog must hold everything the link carried, so add a
raw-frame callback: every syntactically complete frame, as bytes, flagged
`crcChecked` when its id is known. The callback also lets the station count
and show unknown message ids, and see signed frames instead of dropping them
silently.

---

## 4. Architecture

```
 SiK radio / tcp:5762 / udp:14550
          │ ByteLink
          ▼
   GcsLink  (I/O thread) ── raw frames ──▶ TlogWriter  (.tlog, standard format)
     │  1 Hz HEARTBEAT as MAV_TYPE_GCS, SET_MESSAGE_INTERVAL stream requests,
     │  link-loss detection, sequence-gap packet-loss counter
     ▼
   Vehicle  (pure state; fed mav::Msg; no I/O, no clock of its own)
     ├─ ParamService     full fetch, gap re-request, set + readback verify
     ├─ MissionService   upload/download state machine, timeouts, retries
     ├─ CommandService   COMMAND_LONG with ACK, retry, result text
     └─ Companion        K line, NAMED_VALUE_*, OBSTACLE_DISTANCE if forwarded
          │ snapshot under a mutex, ~20 Hz
          ▼
   views (OpenCV): HUD | local map | messages | params | mission | companion
```

- **`Vehicle` and the services are pure state machines.** Each takes a
  message and a timestamp and returns the frames to send. So every protocol
  path, timeouts and drops included, is a unit test with no socket, no thread
  and no sleep. Feeding them a `TlogReader` instead of a `GcsLink` is the
  replay mode, and the replay mode is how the views get tested.
- **One I/O thread, one UI thread.** The UI never blocks on the link. Buttons
  enqueue a command and the result arrives as state ("ARM: DENIED, PreArm:
  Need Position Estimate").
- **Rendering follows the tree's rules:**
  - **unknown is fog, never air.** OBSTACLE_DISTANCE sectors at their "unknown"
    value draw as fog;
  - a stale value (no update within its stream period ×3) draws greyed with its
    age, never as current.

**Where the code goes:**

- `onboard/include/ap_param_rules.hpp` and the shared decoders: both sides use
  them.
- `nav-sim/kestrel_gcs.{hpp,cpp}`: `GcsLink`, `Vehicle`, the services, tlog.
  No OpenCV, so it can move to `onboard/` later if the Pi ever needs it.
- `nav-sim/kestrel_gcs_view.cpp`: the panels.
- `nav-sim/test/gcs_*`: the tests.

---

## 5. The command, and the window (CLAUDE.md checklist)

```
kestrel gcs [--connect SPEC] [--baud N] [--sysid N] [--tlog FILE]
            [--replay FILE] [--speed X]
            [--params-save FILE] [--params-load FILE] [--check-gnss-denied]
            [--mission-download FILE] [--mission-upload FILE]
            [--do "STEPS"] [--headless SECONDS] [--shot FILE]
```

- **With no `--headless`, it opens the live station window**, as `sim` and
  `watch` open theirs. **In the kestrel window the station is the GCS TAB**
  (2026-12-07): the same `kgcs::Station` object, drawn in place with the line
  it runs across the top; SETUP / CONNECT change its settings, and it keeps
  its link while another tab is open.
- **`--do`** runs a short command script, either before the window opens or
  in place of it:

  ```
  --do "wait-link; mode GUIDED; arm; takeoff 5; wait alt>4; mode LAND; wait disarmed"
  ```

  Each step must succeed (ACK accepted, condition met before its timeout), or
  the command exits non-zero naming the step. That is the CI interface, and a
  pre-flight checklist anyone can rerun.
- **`--shot FILE`** renders the station's panels to PNG from whatever state
  the session reached, as `watch --shot` does for the live view.

**Per CLAUDE.md, in the same change as the subcommand:**

- `kgui::Actions::gcs`;
- `Mode`/`MODE_NAME` gets `"gcs"`;
- a `panelGcs` launcher panel with a control for every flag above:
  - a connection-string field with presets for SITL tcp:5762, udp:14550 and
    COM/tty;
  - file pickers for tlog, replay, params and mission;
  - the `--do` text field;
  - a "check GNSS-denied params" toggle;
- `buildArgs`, `blocker` (e.g. `--params-load` without `--connect`; `--replay`
  together with `--connect`) and `apply`;
- `gui()` binds the action; `main` and `--help` list the subcommand;
- `RUN_ME_windows.txt` documents it;
- `gui --check` stays at 0 violations.

---

## 6. Milestones

Effort key as ROADMAP: S ≈ hours, M ≈ 1–2 days, L ≈ 3 days+. Each milestone
has an acceptance test, and none counts as done on the strength of "it
compiled and looked right".

### M0: measure before building (S)

Four questions are answered in SITL, not from documentation, because the plan
depends on them. Raw output goes to `onboard/docs/gcs_m0_sitl.txt`.

1. **The failsafe mask (§2).** `FS_GCS_ENABLE = 1`, a GCS on tcp:5762, the
   companion on tcp:5760. Kill the GCS link:
   - does the failsafe fire with the companion at 255?
   - does it fire with the companion at 1/191?
2. **Companion acceptance at 1/191:**
   - GUIDED velocity setpoints, GUIDED_NOGPS attitude targets, mode changes,
     ODOMETRY and OBSTACLE_DISTANCE: each accepted or not;
   - RC override: expected to be refused.
3. **Forwarding.** ArduPilot routes between its MAVLink ports. Does the
   companion's traffic reach the GCS port: the K-line STATUSTEXT, 30 Hz
   ODOMETRY, 10 Hz OBSTACLE_DISTANCE? Measure the bytes per second on the GCS
   port.
4. **The radio budget.** That rate against a 57.6 kbaud SiK link at the
   default stream rates. If the companion's forwarded traffic would saturate
   it, use the don't-forward option on the Pi's port (`SERIALn_OPTIONS`), and
   have the companion send a 1 Hz NAMED_VALUE summary for the ground instead.

**Accept:**
- the four answers are recorded, with ArduPilot's version;
- §2's table is confirmed or corrected;
- the onboard sysid decision is put to the user.

**Done, 2026-12-01.** All four answered (§2). Q4 has a second number: with no
stream requests the ground port carries 186 B/s; with the station's stream set
1,219 B/s. The decision is with the user.

### M1: the read-only station (M)

- **Link:**
  - a 1 Hz HEARTBEAT as MAV_TYPE_GCS;
  - stream requests by SET_MESSAGE_INTERVAL;
  - link-lost after 3 s without the autopilot's heartbeat;
  - packet loss from sequence gaps;
  - RSSI from RADIO_STATUS when a SiK radio is in the path.
- **State:**
  - mode by name and armed state;
  - EKF flags, decoded into the words that matter ("no horizontal position",
    "using external nav");
  - attitude, local NED position and velocity, and global position if one
    exists;
  - battery and GPS fix, or "no GNSS" stated as such;
  - SYS_STATUS sensor health;
  - STATUSTEXT by severity, with "PreArm:" lines collected into a pre-arm
    panel.
- **Views:**
  - a HUD: horizon, heading tape, altitude and speed;
  - a local-frame track map in metres from the EKF origin, with no tiles;
  - a message log;
  - a link panel.
- **Standard .tlog recording** (an 8-byte big-endian µs timestamp, then the
  raw frame), and replay through the same `Vehicle`.

**Accept:**
- **CI:** the SITL job runs `kestrel gcs --connect tcp:127.0.0.1:5762
  --headless 30 --tlog ci.tlog --shot ci_gcs.png` alongside `kestrel sitl` on
  5760;
- it asserts link, mode, EKF flags and attitude from the state dump;
- pymavlink reads `ci.tlog` with the same message count;
- `--shot` from a committed replay tlog is a ctest.

**Done, 2026-12-01**, as built:

- **CI:** `nav-sim/sitl/ci_fly.sh` runs `kestrel gcs` headless on tcp:5762
  beside every `kestrel sitl` flight (GPS and VIO) and stops it by SIGINT
  when the flight ends. The job fails (exit 4) unless the station found the
  autopilot and saw it ARMED. A later step reads both `.tlog`s with pymavlink:
  over 100 messages and 0 bad, or it fails. Locally: 3,611 messages, 0 bad.
- **The ctest is a synthetic log, not a committed one.** `gcs_check` writes a
  20 s flight as a `.tlog` with the station's own writer, and
  `kestrel_gcs_replay` replays it and renders the station. It needs no
  binary in the repository and runs on every platform, Windows included. The
  real-ArduPilot log is the CI one.
- **The tests:**
  - `test_mavlink_msgs`: every new decoder against a pymavlink golden frame;
  - the codec's raw-frame sink, byte-exact for known, unknown-id and signed
    frames;
  - `gcs_check`: the Vehicle state machine, the `.tlog` round trip, replay,
    and the live link against a fake autopilot over UDP loopback. Against
    the fake, the station must heartbeat as a GCS and ask for every stream in
    its set.

**Found while building it:**

- **Loss was over-counted.** The first version counted sequence gaps over
  decoded messages only, so every autopilot frame with no decoder here
  (TIMESYNC, MEMINFO ...) looked lost: 1% "loss" on a TCP link that cannot
  lose. It now counts every frame's header via the codec's raw sink. The SITL
  log reads 0.0%.
- **A signed frame could swallow the next one.** The codec dropped a signed
  frame at its CRC and went back to hunting for 0xFD *inside the 13-byte
  signature*. A 0xFD there started a phantom frame that could eat the real
  frame behind it. It now consumes the signature as part of the frame
  (pinned by a test).

**Not yet:**

- the live window has only been rendered through `--shot`; no display here;
- **a radio on a Windows COM port, for real.** `serial_port_win.cpp` exists
  since 2026-12-23; opening, reading and writing one was run under Wine only,
  and unplugging one not at all (Wine's own server crashes on it).

### M2: commands (M)

- **Commands:**
  - arm and disarm (force-disarm behind a second confirm);
  - set mode by ArduCopter name;
  - takeoff;
  - one-press BRAKE, LOITER, RTL and LAND;
  - set EKF origin (SET_GPS_GLOBAL_ORIGIN, the same encoder the companion
    uses).
- **CommandService:**
  - COMMAND_LONG, matched to COMMAND_ACK by command id;
  - 1 s timeout, three retries with the confirmation field incremented;
  - the result shown in words.
- **Arm and takeoff take two steps in the window** (press, then confirm within
  3 s). `--do` is already explicit.
- **Mode fights:** the companion changes mode only on its battery failsafe and
  its RTL-to-LAND fallback (`setModeConfirmS`). The station shows the last
  mode change and who made it, by source sysid/compid.

**Accept:**
- **CI:** `--do "wait-link; mode GUIDED; arm; takeoff 5; wait alt>4; mode LAND;
  wait disarmed"` passes on SITL;
- a deliberate failure (arming with a pre-arm check failing) exits non-zero
  and prints ArduPilot's PreArm text.

**Done, 2026-12-04**, as built:

- **Commands:**
  - arm, disarm, force-disarm (ArduPilot's 21196);
  - takeoff;
  - any ArduCopter mode by name (`GUIDED`, `alt_hold` and `AltHold` all
    work);
  - setting the EKF origin (`SET_GPS_GLOBAL_ORIGIN`, now one encoder shared
    with the companion, pinned by the companion's existing golden frame).
- **`CommandService`:** COMMAND_LONG matched to its ACK by command and by our
  own ids. It retries after 1 s, three tries with the confirmation field
  counting them; IN_PROGRESS waits up to 10 s. Every outcome is said in
  words.
- **Commands are OFF by default:** `--allow-commands` turns the command bar
  on, as LIVE is a start-time decision on the Pi. `--do` implies it.
- **The window:** a command bar under the display:
  - ARM, DISARM, TAKEOFF (with its altitude), GUIDED and FORCE DISARM take
    two clicks within 3 s;
  - BRAKE, LOITER, ALT HOLD, RTL and LAND take one, because they make the
    aircraft safer;
  - no command is bound to a key;
  - the aircraft's current mode stays lit even when the bar is dead.
- **Mode attribution:** a mode change within 3 s of this station's accepted
  command for that mode is "set by this station" (magenta). Any other is
  "set elsewhere", and becomes an advisory: that is the pilot's switch or a
  failsafe taking over. ACKs to other senders are not routed to this port,
  so "elsewhere" cannot say who.
- **`--do`:**
  - steps: wait-link, wait-ready, mode, arm, disarm, force-disarm, takeoff,
    wait (alt>N, alt<N, armed, disarmed, landed, airborne, position,
    mode=NAME), sleep, origin;
  - exit 4 on the first failure, naming the step and the autopilot's reason;
  - the window's panel offers two presets that fit its command strip.

**What the real autopilot taught**, all measured against ArduCopter 4.7.2
SITL, none of it in the documentation read beforehand:

- **The refusal's reason comes AFTER the ACK.** ArduPilot sends the FAILED
  ACK, then "Arm: Need Position Estimate". The first version looked for the
  reason before the ACK, passed against a fake autopilot written with the
  same assumption, and reported "FAILED" with no reason on the real one.
  The fake now does it ArduPilot's way.
- **…and the next line is not necessarily the reason.** In CI's first run
  the line after an early arm's ACK was "Barometer 1 calibration complete".
  A reason must now be relevant: `Arm`/`PreArm`/`Disarm` for arming, a
  mention of the mode for a mode change, of takeoff for a takeoff,
  otherwise warning severity or worse. The fake now sends that chatter
  between ACK and reason.
- **ArduPilot answers FAILED (4), not DENIED (2),** for a refused arm.
- **"Pre-arm checks pass" is not "can arm in GUIDED".** SYS_STATUS's
  pre-arm bit reports the checks for the CURRENT mode (STABILIZE). GUIDED
  also needs a position estimate, which arrived about 18 s after the
  pre-arm bit did. So `wait position` exists, and the hop waits for both.

**Accept, met:**

- `gcs_commands_check` runs against a scripted fake autopilot over UDP:
  - refusal with reason;
  - accepted on the third try after two drops, with confirmations 0, 1, 2;
  - no reply after three tries;
  - read-only sends nothing;
  - attribution;
  - a full take-off-and-land script, and a refused one.
- **CI, `nav-sim/sitl/ci_gcs_hop.sh`, on real ArduCopter:**
  - an arm the moment the link is up must exit 4 *with* an `Arm:` reason;
  - then on a fresh SITL a hop must fly: wait-ready, wait position, GUIDED,
    arm, takeoff 5, wait alt>4, LAND, wait landed, wait disarmed.
  - Locally: refused with "Arm: System not initialised"; the hop took 22 s
    to pre-arm, 18 s more to a position, 5 s to 5 m and 13 s to land.

### The window, redrawn with it

The station was rebuilt as an instrument, not a dashboard:

- **Type:** B612, the typeface Airbus drew for cockpit displays (OFL 1.1),
  rendered to an atlas compiled into the binary. `nav-sim/fonts/`,
  `kestrel_ui.*`.
- **The PFD:** attitude, ground-speed and altitude tapes, a vertical-speed
  bar, heading.
  - When an instrument's data stops it gets a red failure flag (ATT, SPD,
    ALT, HDG), never a frozen value.
  - A takeoff this station commanded shows as a magenta bug and target on
    the altitude tape.
- **Colour has one meaning each:** green engaged, cyan selected or advisory,
  amber caution, red warning, magenta commanded by this station, white
  measured, grey label.
- **Alerts are one ranked list:** warnings, cautions, advisories, each a
  headline and the line saying what to do. They are derived from the state:
  - lost link;
  - EKF without position;
  - battery;
  - a companion on the GCS sysid;
  - vibration;
  - pre-arm failures;
  - no GNSS, and an assumed drift over 20 m;
  - a mode change from elsewhere.

### M3: parameters (M)

- **Full fetch** with PARAM_REQUEST_LIST, around a thousand on ArduCopter:
  - missing indices re-requested by PARAM_REQUEST_READ until complete;
  - progress shown;
  - cached per vehicle and firmware version, so reconnects are instant.
- **Set** with readback: success only when PARAM_VALUE echoes the value;
  otherwise the row turns red.
- **Files:**
  - load and save `.parm`, Mission Planner's `NAME,VALUE`;
  - read QGC's tab-separated `.params`;
  - diff a file against the vehicle, and apply only the differences, listed
    first.
- **`--check-gnss-denied`** runs `ap_param_rules.hpp`, the same table and
  wording as the Pi's connect-time report: VISO_TYPE, EK3_SRC1_*, VELXY = 0,
  FS_EKF_ACTION, the EKF origin, GCS sysid.

**Accept:**
- the fetch count and values match pymavlink's on SITL;
- a `.parm` round-trips byte-identical;
- setting `EK3_SRC1_VELXY = 6` makes the checker print the `!!` line the Pi
  prints, word for word.

**Done (2026-12-05).**

- `onboard/include/ap_param_rules.hpp` is the one table. The Pi's
  connect-time report (`MavlinkBackend::paramReport`) and the station call
  the same functions; only the sysid lines differ by role ("ours" against
  "this station"). The table gained `EK3_SRC1_POSXY` (not 6 means the VIO
  is ignored).
- The codec gained PARAM_REQUEST_LIST, PARAM_VALUE's decoder and the
  READ/SET encoders, each pinned by pymavlink goldens. A full 16-character
  name, which has no NUL, is among them.
- `ParamService` (in `kestrel_gcs_core`):
  - fetches at every link-up and chases missing indices 10 at a time;
  - gives up on an index after 5 asks, and says how many it gave up on;
  - sets with a 1 s retry, three times;
  - counts a set as VERIFIED only on the echo. It reports NOT TAKEN when
    the vehicle kept another value, NO REPLY, and NOT SENT when the station
    is read-only, a replay, or the name does not exist.
- `.parm` files:
  - reads Mission Planner, MAVProxy and QGC files and writes Mission
    Planner's;
  - a load diffs first and logs every change, skip and unknown, then sets
    8 in flight;
  - a load never copies calibration, sensor ids or the autopilot's own
    counters onto another airframe.
- In the station:
  - a PARAMS tab: type to filter, select, Enter to edit, two clicks on SET
    to send, and a CHECK view;
  - `--params-save`, `--params-load`, `--check-gnss-denied` (exit 5), and
    the `--do` steps `params` and `param NAME VALUE`;
  - all of it in the launcher's gcs panel.

**Changed from the plan:**

- **No cache.** A cache is only as good as the way to know it is still
  current. Over tcp the whole list took 0.6 s; over a radio it will take
  longer, and a stale value shown as the vehicle's is worse than the wait.
- **The count is not fixed.** Setting VISO_TYPE 0 → 3 made 1370 parameters
  1380. The indices shift with it, so a change of count refetches the
  whole list, and names the vehicle no longer has are dropped.

**Measured (ArduCopter SITL 4.7.2):**

- 1370 parameters in 0.6 s over tcp.
- **The first save was wrong in 13 values.** The list was whole 0.6 s after
  the first heartbeat, but ArduPilot was still BOOTING (`system_status` 1
  until 2.0 s). It wrote its gyro offsets, sensor ids, gyro calibration
  temperatures and baro ground pressure at 0.9–1.4 s. It does broadcast
  them, and the table follows, but the save had already been written.
  pymavlink's later fetch caught the difference. The jobs and the `params`
  step now wait until the autopilot leaves BOOT, and the tab says when a
  list was taken during boot.

**Accept, met:**

- `gcs_params_check` runs against a fake autopilot with 600 parameters that
  drops 15% of the list:
  - all 600 arrive, 94 of them asked for by index;
  - VERIFIED, NOT TAKEN on a clamp, NOT SENT for an unknown name and
    read-only;
  - the three file formats;
  - save → load → save, byte for byte;
  - the skip list;
  - the load / save / check jobs;
  - a count change both ways;
  - the companion and the station print the same vision lines, compared as
    strings.
- **CI, `nav-sim/sitl/ci_gcs_params.sh`, on real ArduCopter:**
  - the station's saved file and pymavlink's own fetch, on another port,
    are EQUAL in every name and float32 value;
  - loading that file back changes nothing ("0 to change, 1370 already
    equal"), and saving again gives the same bytes except the STAT_*
    counters, which the autopilot advances itself;
  - a file that sets EK3_SRC1_VELXY 6 and tries to copy INS_ACCOFFS_X: 4 of
    4 verified, the offset refused, the check prints the companion's line
    word for word, and the exit is 5; pymavlink then reads 6, and the old
    offset.

### M4: missions (M/L)

- **Upload and download:**
  - the MISSION_COUNT / MISSION_REQUEST_INT / MISSION_ITEM_INT / MISSION_ACK
    state machine;
  - per-item timeout and retry;
  - out-of-order requests handled;
  - clear and set-current;
  - `mission_type` carried throughout, so fence and rally later reuse it
    unchanged.
- **Files:** `QGC WPL 110` text, which Mission Planner and QGC both read and
  write.
- **Editing in metres from the EKF origin,** converted to lat/lon at upload.
  Without GNSS the origin is the only datum there is.
- **This is not `kestrel mission`.** Those are behaviour scripts the companion
  runs; these are ArduPilot's own AUTO missions. The two must not be merged
  or confused in the window.

**Accept:**
- unit tests drive the state machine against a scripted peer that drops,
  duplicates and reorders requests;
- in SITL, a 10-item mission uploads, downloads field-identical and flies in
  AUTO.

### M5: the companion view (M)

**The view:**
- the `K` line, parsed;
- the companion's 1 Hz NAMED_VALUE summary, whose names are defined here:
  - VIO quality and age;
  - free range ahead;
  - the fraction of the proximity fan that is unknown;
  - frame time p95 (from `perf()`);
  - CPU temperature;
- the OBSTACLE_DISTANCE fan, when M0 says it is forwarded.

**The richer feed is ROADMAP P4b, absorbed here.** It goes over a direct
Wi-Fi or Ethernet link to the Pi (`--kestrel tcp:PI:PORT`), outside MAVLink:
the jsonl state tail, a voxel-map slice and the local track. It is a bench
and short-range feed. The flight link stays MAVLink.

**Accept:**
- in a `kestrel sitl` run, disrupting VIO (the existing dropout scenario)
  shows on the station within 2 s;
- a `--shot` pixel test proves unknown sectors draw as fog, not free;
- the onboard side gets a unit test for the summary's encoding.

### M6: before it flies beyond line of sight (M)

- **MAVLink signing.** An unsigned radio link lets anyone in range command the
  aircraft, so this is required before any long-range radio is used:
  - SETUP_SIGNING;
  - signed frames in the codec, with HMAC-SHA256 and a 48-bit timestamp;
  - the key kept in a file outside the repository.

  The codec rejects signed frames today; it must learn to accept and produce
  them, pinned by pymavlink golden frames like the rest.
- **Fence and rally,** on M4's `mission_type`.

**Accept:**
- with signing on in SITL, unsigned commands from a second client are
  refused, and the station's commands are accepted.

### Not planned

| item | why |
|---|---|
| firmware, calibration | Mission Planner and QGC do them, rarely and once |
| video | the analog OSD already carries it |
| dataflash log download | USB and Mission Planner do it better |
| joystick (MANUAL_CONTROL) | the radio is the manual link |
| a MAVLink router | M0 decides whether ArduPilot's own routing suffices; if not, mavlink-router on the Pi |

---

## 7. Order and size

`M0 → M1 → M2 → M3 → M5 → M4 → M6`

- **M0 first:** it settles the sysid question, which changes onboard code and
  is a safety issue today.
- **M5 before M4:** the companion view is the reason this station exists, and
  ArduPilot missions are the feature the other ground stations already do
  well.
- **Rough total:** two to three weeks of focused work to M5, plus M6.

**Risks:**

- **The codec grows past the point where writing it by hand pays.** §3 sets
  the line at about 60 messages.
- **Two commanders, one aircraft.** The station's mode change always wins,
  and the companion already stands down in any mode it can't command. The
  station shows who changed what (M2).
- **Radio bandwidth,** measured in M0, not guessed.
- **Scope creep toward Mission Planner.** §1's "not" list is the guard. A
  feature request that falls under it gets a pointer to Mission Planner or
  QGC, not code.

---

## 8. The map: GPS and 3D, from many sources (added 2026-12-01)

The plan's first map was local metres only, because this aircraft flies
without GNSS. A GPS map was asked for anyway, with fresh satellite imagery and
3D if it could be had. It can, offline, with every source dated on screen.

**Before the flight,** `kestrel gcs --fetch-map DIR --at LAT LON` (or
`--at-tlog FILE`) runs `nav-sim/python/fetch_map.py` and fills a folder:

| layer | source | resolution | freshness |
|---|---|---|---|
| `sentinel2` | Copernicus Sentinel-2 L2A, AWS open data, no account | 10 m | the newest pass that is CLEAR over the area |
| `hires` | Esri World Imagery, or any `{z}/{x}/{y}` URL (a national orthophoto) | 0.3–1 m | old: Esri's own capture date when its metadata answers |
| `ortho`, `dsm` | your OpenDroneMap GeoTIFFs (`--ortho`, `--dsm`) | cm | the day you flew |
| `terrain` | AWS Terrain Tiles, terrarium PNG | ~30 m | mixed; BARE EARTH |

- **Clear means clear over YOUR area.** A scene's own cloud percentage covers
  110 km. The fetcher reads each candidate's per-pixel classification layer
  (SCL) over the area only, and takes the newest pass that is 90% clear
  there. Measured at CMAC on 2026-12-01: the 29 Nov pass was 32% clear, 24
  Nov 81%, 19 Nov 100%. It took 19 Nov. With a 1 km radius instead of
  1.5 km, 24 Nov was 94% clear and it took that.
- **Scenes are found by listing the bucket**, from the area's MGRS tile id
  (computed, and checked against the bucket: 35VLG Helsinki, 55HFA CMAC,
  30UXC London). There is no search API to depend on. The selftest pins the
  ids, including London's borderline one: 684 m short of the 700 km line.

**In the station,** for each tile drawn, the FRESHEST layer that is sharp
enough at that zoom paints it. Sharp enough means its own resolution within
one zoom level. So:

- the overview is this month's Sentinel-2;
- the close-up is the sharp older layer;
- your own survey beats both wherever it exists.

The legend names every source on screen with its date, and says when a layer
is enlarged past its resolution. Where no layer has a tile: hatched fog.

**Possible change.** The fetcher compares the fresh pass against the older
picture at 10 m:

- standardised per channel over the pixels clear in both, which removes an
  overall shift of season, sun or sensor;
- smoothed;
- thresholded at the median + 6 MAD;
- sieved to patches of 600 m² and up.

What is left is outlined on the map as "possible change since DATE":
outlined, never filled, so the photo stays visible under the warning.
Clouds, shadows and snow are masked by the SCL. With less than 40% of the
area clear in both, it draws nothing and says why. It is not identification:
a felled stand and a harvested field look alike from here. Measured at CMAC:
30 May vs 19 Nov, 99% clear in both, 21 patches over 1.5 km.

**3D** draws the terrain under the area the 2D view shows:

- 72×72 quads, painter's algorithm, software-rendered with OpenCV;
- draped with the same imagery and shaded by slope;
- the track and the aircraft on top, with a drop line to the ground and its
  height above terrain. At CMAC SITL's altitude and the terrain tiles agreed
  to about a metre;
- the terrain is bare earth unless you supply a surface model, and the view
  says which in its first legend line.

**Without GNSS the drawn position is circled.** The circle's size and its
source are stated:

- with GNSS: the receiver's own `h_acc`, a new decoder pinned by a golden
  frame (else HDOP × 2.5 m, said to be assumed);
- without: 2 m + `--drift-pct` (3% by default) of the distance flown, said
  to be ASSUMED.

A satellite photo under a drifting estimate otherwise makes it look exact.

**Tests:**

- `gcs_map_check`: a synthetic map folder of solid-colour layers, so which
  source painted a pixel reads off the pixel. It checks:
  - layer choice by freshness and zoom;
  - fog;
  - terrarium elevation to the metre;
  - the change outline and the legend;
  - the 3D view.
- `kestrel_gcs_map_gps` / `_3d` replay the synthetic flight over it and must
  print "aircraft at -35.36". An origin the station ignored once left the
  aircraft unplaced while the test still passed on exit code alone.
- `fetch_map_selftest` (where the python has the modules): tile ids, tile
  maths, the elevation encoding.

**Not tested from here:** the Esri path. This session's network refuses
Esri, OpenStreetMap and Earth Search; Sentinel-2 and the terrain tiles were
fetched for real.


## 9. Objects from the satellite view (added 2026-12-07)

The GPS tab's DETECT: drag a box, it is cut into squares of the sharpest
imagery in the map folder, each read by a detector as the operator watches
(the square being read flashes), and the buildings, cars, roads, trees and
water found are saved beside the imagery as GeoJSON
(`DIR/objects/objects.geojson`); OBJECTS draws them. Squares with no imagery
are saved as NOT LOOKED AT. Built-in rule detector, or any aerial ONNX model
in the Ultralytics layouts; `--detect-map` runs a scan headless,
`--synth-map` makes a synthetic map folder to try it with no internet. Design
and the measured scores (a rendered town: buildings P 1.00 R 0.93, cars
0.50/0.50, roads IoU 0.68): `nav-sim/docs/map_detect.md`.
