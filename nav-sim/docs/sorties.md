# Sorties ArduPilot flies: a mission from the station, and finding a spot again

Two `kestrel sitl` sorties where **ArduPilot flies** and kestrel rides along as the
companion. Nothing in them is planned on the true world. The truth (SITL's own
state, and the voxel world) is used for two things only:

- the **score**: the dock's verdict, whether a photo shows a vehicle, how far the
  aircraft is from the spot;
- the **pictures** in the film.

Both fly `--world region`, a kilometre of country, and both start and end in
the dock.

## 1. `--gcs-mission`: the mission comes from the ground station

```
kestrel sitl --ardupilot auto --world region --seed 1 --gcs-map gcs_map \
             --video gcs_mission.mp4 --photos photos --gcs-mission default
```

**The ground station.** This is the one `kestrel gcs` runs, connected to SITL's
GCS port (tcp:5762). A scripted operator works it (`kestrel gcs --operator`):
the cursor glides and clicks, through the same code a person's clicks take.

1. GPS tab, then PLAN.
2. Four waypoints over the town, clicked on the map.
3. Height 20 m, speed 6 m/s.
4. END: LAND AT HOME.
5. UPLOAD. This is the MAVLink mission protocol: TAKEOFF, the speed, the
   waypoints, CONDITION_YAW to the heading it stood at, a waypoint over home at
   8 m, and NAV_LAND.
6. START, two clicks: GUIDED, arm, MISSION_START.

**ArduPilot** flies it all in AUTO, including its own precision landing into the
box.

**kestrel never steers** (`SitlParams::passenger`):

- **The gimbal camera, 45° down, and the aerial vehicle ATR.** The ATR is HOG
  with a linear SVM, trained from 17–23 m up (`atr_train --height 17-23 --dist
  12-28`). On a town it never saw, at threshold 1.0, it scores precision 0.78
  and recall 0.40.
- **A photo** is taken of anything seen five times over 20 m of the aircraft's
  travel at one spot on the ground: every sighting within 2.0 m of the mean,
  at least once with a score of 1.0 or more.
  - Where the thing is comes from the companion's own knowledge: the FC's
    position and heading, its height over the take-off point, the gimbal angle,
    and flat ground.
  - The frame is saved, and CAMERA_IMAGE_CAPTURED goes to the FC. ArduPilot
    passes it to the station, which marks it on its map.
- **LANDING_TARGET** from the downward camera's fix on the pad's marker, on the
  way down.

**Why the photo rule is what it is.** The first take photographed house windows:
a bright pane in a dark frame looks car-shaped from 45° up. Seen from H up,
something z up lands z/(H − z) of the camera's distance beyond itself on flat
ground: 18 % for a window 3 m up, seen from 20 m. Over 10 m of travel that moved
its ground spot only 1.8 m; over 20 m it moves 3.5 m. A 1.0 m limit then
refused every car too (take 2: no photos), because the box jitters on partial
detections and the town's ground is not exactly the take-off height. Every
candidate is now printed beside the truth. Measured in take 3:

- real cars photographed at spreads of 0.51–1.81 m;
- false alarms let through at 0.94–1.47 m;
- real cars refused at 2.9–3.1 m, after only 2–7 m of travel.

**The spread is a filter, not a separator: a better detector is what is
missing.**

**Why the mission ends that way.** RETURN TO LAUNCH from 20 m never acquires
the marker: 1.2 m across is about 12 px in the downward camera from there.
Ending over home at 8 m with NAV_LAND does acquire it.

The first take touched down 0.02 m from the pad's centre but 43° off square,
because AUTO lands facing its last leg. That is why CONDITION_YAW is in the
mission.

Measured (region seed 1, the `default` operator: four waypoints over the town,
20 m up, 6 m/s):

| take | photos | of a vehicle (on the truth) | geotag error | touchdown | square |
|---|---|---|---|---|---|
| 1: 3-frame rule, END: LAND, no yaw | 8 | 2 | 1.6 m | 0.02 m | 43°: **pushers jam** |
| 2: 1.0 m spread, CONDITION_YAW | 0 | 0 | -- | 0.02 m | 6°: **docked** |
| 3: 2.0 m spread (the film) | 5 | **3** | 1.4 m | **0.01 m** | 6°: **docked** |

Each take took 99 LANDING_TARGET messages or so, from 8 m down. Geotags use
flat ground at the take-off height.

### Without GPS: `--gcs-mission ... --belly-vio` (2026-12-24)

Eight trips planned and uploaded by the station, flown by ArduPilot on the
downward camera's VIO alone: a town loop at 20 m (worlds 1, 3, 4) or 10 m (2) and
a forest loop at 25 m (1-4), ~500 m each, real sensors, 3 m/s of wind. SITL has no
walls: the aircraft flies on through what it touches, `--spots` lists it, and a
real one might have ended there. Raw: `station_trips_nogps.csv`.

| trip | before | after |
|---|---|---|
| town 20 m, world 1 | docked | docked |
| town 20 m, world 3 | down 29 m off, 3 contacts | docked, 0 |
| town 20 m, world 4 | down 7 m off | docked |
| town 10 m, world 2 | down 35 m off, 7 contacts | **box not found**, hovering 37 m off, 1 contact |
| forest 25 m, world 1 | down 243 m off, 1 contact | docked, 0 |
| forest 25 m, world 2 | down 16 m off, 3 contacts | docked, 0 |
| forest 25 m, world 3 | down 140 m off, 8 contacts | docked, 0 |
| forest 25 m, world 4 | down 9 m off, 1 contact | docked, 0 |

One run of each. The VIO itself is no better: 13-142 m off at worst before,
16-38 m after. What changed:

- **The EKF kept throwing the VIO out.** Its scale is off for seconds where the
  ground's distance jumps by 10-15 m, at the forest's edge. At ArduPilot's
  default the EKF then rejects it, flies on inertia for 7 s and snaps to it, 10-44
  m at once and with a wrong velocity: 13-44 % of every trip. `EK3_GLITCH_RAD 0`
  trims the step instead (5-18 % trimmed, 2 s at most, jumps ~1 m).
  `sitl/ekf_gate.py` measures it without a camera.
- **Nothing looked for the box.** From 8 m up the marker is out of the picture
  beyond 7-9 m. `navcore/home_search.hpp` takes over (GUIDED) where the FC or
  the VIO says home is, at the trip's height: the ground learned at
  take-off, widening circles to 88 m, over the box, down to the marker, LAND.
  Not found: it hovers. `--home-search off` leaves it out.
- **A blind spell ended in a landing.** ArduPilot's EKF failsafe orders LAND and
  stays in it. After 2 s without a VIO frame the search levels the aircraft in
  ALT_HOLD, before the failsafe has anything to act on, and goes on with the
  mission when the camera sees again.
- **The station came home on a slope**, from the last waypoint to 8 m over the
  box, through the trees round the clearing. It comes home at the trip's height.

The search has not climbed since: nothing on the aircraft looks up, so it goes no
higher than its own track. The three town trips at 20 m, which it had taken up to
25, flown again: all docked, 0.01-0.04 m from the centre, no contact.

What still fails is the trip at 10 m: it is below the treetops between the box and
the town, and the clearing learned from 10 m is not recognised from 25. Plan 20 m
or more near this forest.

### Looking for what breaks (2026-12-24/25)

Station trips and obstacle routes flown one after another, no GPS, real sensors,
gusting wind, regions 1-8, until something failed; then that was fixed and the
same trip flown again. Every flight, the failed ones too, one of each:
`station_campaign_wind.csv`. **The versions differ down the table** (`version`):
a docked trip says that version docked it once, not that the last one would.

**The first 145 flights, 70.4 km, in three winds** (76 more after them, see below). (Five were stopped by hand, beyond saving;
they are in the table as what had happened to them.)

| versions | the wind | flights | docked | the rest |
|---|---|---|---|---|
| to k22 | half of what it said, steady | 88 | 72 | 8 with the camera, the Pi or the battery taken from them; 8 failed, each since docked by a later version |
| k23-k28 | as said, steady | 27 | 19 | 6 in 9-12 m/s or among treetops, each led to a rule below; 2 with the camera dead |
| k29-k34 | as said, and gusting | 30 | 29 | 1 blown into a conifer at 12 m/s, before it felt the wind first |

Docked is within 0.17 m of the centre (0.08 before the gusts) with nothing touched on the
way. In the gusts it went out on 18 of the 29 (nine of them the same trips again with
`--lean-speed on`) and docked from all 18, up to 50 m off on the way, seven of them sent home early by the charge that was left (it goes by the second, 0.25 %
of it, and against the wind the metres are slow). The other 11 were turned back over the box: 5 at 8-12 m/s, 6 at
6-7, of which 5 by rules loosened since.

**THE WIND WAS HALF OF WHAT IT SAID.** SITL takes `SIM_WIND_SPD` as the wind at
60 m and scales it by the root of the height below that. Every "12 m/s" up to
version k22, here and in the table, was 6.9 m/s at 20 m and 2.2 at the box; "9" was
5.2, "6" was 3.5 (1.5 on the obstacle route, at 4 m). The table's
`wind_at_that_height_mps` is what they flew in. From k23 `--wind` is the wind at
10 m and above, as a forecast gives it, less below (`SitlPlant::setWind`); so is
`kestrel dock`'s, and `--fault gust` is 8 m/s at the aircraft, not 1.5.

What failed, in the order it was found (winds as they were set then):

| what happened | why | now |
|---|---|---|
| 9 m/s: hung in the air at 0.2 m/s | 15 deg of lean was the limit set here | 25 deg (`kestrel_dock.parm`); no headway for 75 s: home |
| 20 m over a wood: flew into spruces at 18-19 m (regions 3, 4) | 11 and 17 m off its line, and nothing looked ahead | the forward depth camera brakes it, it steps past or goes home (`navcore/ahead_guard.hpp`, `--look-ahead`) |
| "box not found: hovering", then fell at 13.5 m/s | nothing watched the battery; the simulator stopped 15 s into the hover and never showed it | home while the charge lasts for the way, down under control before it ends (`--battery`) |
| downward camera dead for good: 3.5 m/s with the wind, two spruces, fell 553 m away | blind it held level, and level goes with the wind | leans against the wind as the trip has shown it (`navcore/wind_hold.hpp`): 0.2-0.5 m/s, down at 0.5 m/s |
| 9 m/s over the ground on the way home, blind, 5 -> 22 m off | a mission's speed holds in AUTO only; GUIDED flew at ArduPilot's 10 m/s | `WP_SPD 5` |
| 12 m/s: circled its box for two minutes | it looked only when leaning under 12 deg, and standing in that wind takes more: 12 looks | looks at any lean the FC may take |
| 12 m/s: 49 m off, flew by its box at 4 m | it looked only where the odometry said home | looks on the way too; on the last leg straight to the box |
| emergency landing through a spruce, through leaves | straight down where it was; "even ground" was a crown | the nearest even, lowest ground of its own track, checked on arrival |
| obstacle route: 1 -> 31 m off in 120 m over flat grass | the height under it took steps under 0.3 m or over 1.5 m, and the ground had dropped 1.4 m | below 8 m, farther ground that stays even for 2 s is the ground |

The height step, old and new on the same pictures (`kestrel vio export`, 4 m up,
278 m, real sensors, 6 m/s): on regions 4, 5 and 6 the rule never had cause to act,
the same to the centimetre; region 7 was 24 m off at the far end before, 4 m
after. Its END is worse, 13 -> 21 m: both go wrong at one spot on the way
back, and the old one's two errors partly cancel. In the air: region 5's obstacle
route, down 36 m from its box before, docked 4.5 m off after.

**Not above 8 m.** At 20 m (530 m, the same four regions) the same rule changed
nothing on regions 4-6 and took region 7 from 22 to 32 m off. The ground height
it found was right; with it the houses stood just over the 4 m at which
`surfaceAware_`, made for the forest's canopy, takes what is under the beam for the
surface, and 10 m of roof at a time were measured a third short. From 20 m the
camera sees 48 m across and the beam one point: there it is left as it was.

The last of them came out of the wind being less lower down, which is also how the
line above was found. With the camera dead it stood against the wind of 20 m
(0.4 m/s), kept that lean on the way down, and flew into the wind that was no
longer there: 3 m/s at 1.4 m up, into a house. `WindHold` now takes the wind to
fall with the height (the log law over rough ground). In `wind_hold_check`, coming
down blind from 20 m in 9 m/s, it slides at 1.0 m/s at the ground (6.1 with one
lean), and at 1.7 (3.4) where the wind falls off more slowly than it reckons.

**In 9 m/s and more of honest wind a trip did not come back** (k23, lean limit
25 deg). At 9 one stood still 112 m out against it, one went 170 m downwind and
hung there; at 12 one was carried 280 m and on; with the camera dead at 9 it
drifted into a conifer. The lean that standing still takes says so on the
climb (`HomeSearch::Params::windUse`, `windHard`).

*When* it says so is the whole of it (region 4, 12 m/s, lean limit 30 deg):

| decided | then |
|---|---|
| 50 m downwind, 24 s after the box | carried on out, 400 m flown and not back |
| 14 m up, by the wind it was climbing into | rose to 18, blown 16 m off; at 8 m could not get back, into leaves |
| 10 m up, and down to 4 m, where there is 0.6 of the wind | back over the marker in 18 s, down in the box |

**And with real gusts 10 m up is too late too**: region 2, 12 m/s, decided 15 m up in a
gust no lean could stand against, 40 m downwind in 14 s and into a conifer. Now it stops
some 3 m over its box, where there is half the push, and FEELS THE WIND for 6 s
(`Phase::FEEL`): what standing still takes there, carried up to 20 m by the law over
open ground, must stay under 0.75 of the lean; else straight back down. Higher up the mean
over 8 s must too (a gust is not the wind: judged by 0.8 s, two trips of four were turned
back in 6 m/s), and more than 0.9 for 0.8 s turns it at once.

200 take-offs each through the rules, 18 % gusts, SITL's drag, 30 deg:

| wind at 10 m | after feeling it | higher up | blown over 8 m off |
|---|---|---|---|
| 6 m/s | 2 % turned back | 2 % | 0 |
| 7 | 17 % | 13 % | 0 |
| 8 | 40 % | 37 % | 4 % |
| 9 | 70 % | 27 % | 6 % |
| 12 | 96 % | 4 % | 4.5 % (at 5 m over the box: 21 %) |
| 14 | 100 % | 0 | 20 % |

`kestrel dock` docked 4/4 at
8 m/s and 0/4 at 12: it never got back over the box.

With all that, 12 m/s on regions 1, 4 and 7 and 9 m/s on 2: up, back down, docked
0.11-0.14 m off, nothing touched.

**Dodging treetops until the battery ended** (region 4, 20 m, 6 m/s): stepping to and
fro 150 m out for three minutes, home 13 % too late, down through a crown. The rule
that keeps the charge for the way home did not count while it was stepping round
something. Now it does; where it has had to stop for trees it reckons the way home at
1.2 m/s, not 2.5; and 100 s without getting 30 m on is home. `trip_ahead_mass`, now
with a battery: the end came first in 5 trips of 800 before, 1 of 1600 after.

**The height was 1-2 m too high in the FC's mind on every windy trip**, and so the
aircraft 1-2 m too low: leaning 20-30 deg, ArduPilot's filter believed its own
integration over the barometer, which had it right. On region 7 it was 4.6 m, among
the crowns at 14 m instead of 20, and into one at 5.3 m/s. `EK3_ALT_M_NSE` 0.5 for its
2.0 (`kestrel_vio.parm`): 1.0 m off (95 %) -> 0.4, eight seeds of `ekf_gate.py`; in the
air, in gusts, 0.1-0.4 m on nine trips (95 %).

**`ATC_ANGLE_MAX` 30**, ArduPilot's own, for 25: at 25 a trip was turned back in 6 m/s,
and in five pairs of the same trip the position was no worse at 30.

**The wind had no gusts.** SITL's turbulence turns to a new direction at every step and
averages out within a second. From k29 the wind itself goes up and down by 18 % (sd)
over some 8 s and swings 10 deg over 15 (`SitlPlant::setWind`). Every flight before that
flew in a steady stream.

**Tried: the speed by the lean** (`navcore/lean_speed.hpp`, `--lean-speed on`). Over trees
the camera counts 1.4-1.6 m for a metre, for 5-15 s at a time (it sees crowns, the
rangefinder the ground between), and that is most of the drift. The lean knows the speed
through the air. Off-line on the logs: 17.6 m off (rms) -> 13.4 on 81 trips in the steady
wind; 18.1 -> 13.7 on the nine that went out in gusts (better by 4.4 +- 2.1, on 7 of 9;
taking a constant 5 % off the camera: 0.3 +- 1.1). On `lean_speed_check`'s aircraft in
harder gusts it is hardly better than that constant.

FLOWN, the same nine trips with it on (k34, flights 171-179, all docked): 16.0 m off
(rms) -> 14.6, better by 1.4 +- 2.8, on 5 of 9; two went from 12 to 21 m and from 22 to
33. No difference that nine pairs can show, and what the logs promised is not there:
steering by it changes the flight it is learning from. It stays off.

**30 more on the drone's own code, the misses again, and seven it had never flown**
(2026-12-26, flights 211-267, 28.7 km; 6-7 m/s and gusting, three of the 30 trips at 9 or 12;
no GPS, the companion's attitude its own):

| | flights | docked | missed the box | the camera or the Pi dead for good |
|---|---|---|---|---|
| the 30 (k44-k51, fixed as they failed) | 30 | 18: 12 the whole trip, 4 turned home early, 2 stayed home for the wind | 10 | 2 |
| the ten misses again (k52-k54) | 12 | 10: one of each, two at the third try | 2 | |
| routes and maps never flown, k54, no rule touched meanwhile | 7 | **6** | 1 | |

The last line is the one to go by; the others were flown by rules made from them. Seven
is few: 6 of 7 is anything from 42 to 99.6 % (exact, 95 %).

- **None of those seven flew its whole route.** Six turned home for the charge, one for
  trees it could not pass. The six docked with 30-54 % left. The charge kept for looking grew
  that day (`homeSperM`, k53), and four of the five north and cross routes since were cut short
  by it; before it, 217, 229 and 214 finished theirs and docked with 25-30 %. It buys time to look with distance.
- **The long route is 1.6 km round, not the 1 km it was called**, and more than this
  battery flies at 5 m/s in wind with anything kept for looking.
- **The one that missed** (263, region 5): 48-52 m off, 170 s of looking 30-90 m from the
  box, 35 of 402 looks answered; the last, where it turned back, was 142 m wrong on 27 points
  (not believed: over 80). Down through leaves with 13 % left. A
  wood not known again, once more; that is what is left to cure.

**What the camera had never seen it could not know** (2026-12-26, after those flights). Of the
looks that failed on their way home three in four were more than 20 m to the side of what it had
learned, and it learns a strip: 0-10 m from it 97 answers were logged for 67 failures, at 20-30 m 8 for 81, beyond 50 m 4
for 222 (a line is logged every 4 s, not every look). So it goes **once round its box** now before
it sets off, 1.25 times its height wide (20-40 m), nose first, and learns from there too
(`HomeSearch::Phase::LAP`): some 45-60 s and 160-280 m of the pack. On pictures from eight maps, attitude
and drift as wrong as they fly, right answers of 192 looks:

| from the box | the strip | and the lap |
|---|---|---|
| 10 m | 169 | 183 |
| 20 m | 109 | 143 |
| 30 m | 56 | 102 |
| 40 m | 31 | 90 |
| 50 m | 18 | 54 |

One was wrong with the strip, none with the lap. Maps 4, 7 and 8 (20 m up, trees 5 m below) gain least.
A look takes 2-3 times as long, there being more to compare with (up to 0.35 s on this machine; not
measured on a Pi). Tried and left out: three or six pictures laid together (44 -> 48 of 48 and 29 -> 36
at 20 and 30 m on one map, 35 -> 42 and 9 -> 8 on another, twice the time or more), and looking coarse first
(5-20 times quicker, half the answers).

Its first version flew the lap with the nose on the box's heading, not where it was going, and gave up the
aircraft after four trees: `trip_ahead_mass` touched a treetop on 134 trips of 300. 0 now, as before.
And the height it was to keep followed the height it flew at: five or six metres lower at the end of
the lap than at its start on all of the first three laps looked at, and in `home_search_check`, flying a metre under
what it is asked, into the ground. It keeps the height it set off at now.

**More of the route, less in hand** (same day, chosen by the one who flies it): the charge kept for looking
is half of what it was (`homeSperM` 0.1, `homeSmax` 30, `homeCharge` 15 %), and the simulated pack is
6000 mAh unless `--battery` says otherwise; its weight is not simulated.

Flown with the lap, that pack and that reserve: 311 (region 5, 700 m, k57), the route 263 had missed on,
43 m off at the end, known within 2 s of looking, docked with 58 % left; and 312 (region 1, 1.6 km, k56), missed
twice before, the whole route, 51 m off, known after 80 s of circling, docked with **10 %** left. That
is as far as this pack goes in 6 m/s.

**A route nothing had been made from, one version (k59), all eight maps** (321, 324-328, 332, 333: 0.6 km at 25 m,
6 m/s): **8 of 8 docked**, 1-8 cm off the middle, nothing touched, 44-66 % left; seven were on the last leg when they turned
for the box, map 4 went home after two dark seconds on the leg before. 24-39 m off at the worst on
the way, 8-27 at the marker; six knew the ground within 3 s of turning to it, the slowest took 44. 8 of
8 is anything from 63 % up (exact, 95 %), and 6 of 7 before it from 42: no proof that it is better,
but nothing here speaks against it. (Two more, 322 and 323, on k57, docked as well.)

What the lap learns is as wrong as its position is by then: on map 1 the first answers were 8-17 m off, and right
as it came over the box, where it had learned first. Two of the twelve flights had lost their lap to two dark
seconds; it goes on with it now.

**Home early for blinking.** Six trips of the fifteen flown since the lap went home on a dark spell of 1.5-2 s, most
with half the battery left. The rule was 15 s in the dark, all told, and it counted every blink over a treetop. It counts
from the second second of a spell now, and goes back to the mission up to six times. Flown (351-354, k61, a second
new route, 0.75 km at 25 m, regions 1, 3, 6 and 7): all four the whole route, through one to six dark spells, 15-40 m
off at the marker, docked with 35-48 % left. The same route on 3 and 7 with the version before was cut short on both.

**Since the lap: 20 trips of 20 docked**, nothing touched, 18.7 km (311, 312, 321-328, 332, 333, 341-344, 351-354; not
the two with the camera dead). k56 to k61, four routes, all in 6 m/s: not one version's score, and 20 of 20 is 83 % at the least
(exact, 95 %).

What is left:

- **The Pi dead**: ArduPilot's EKF failsafe lands it where it is, blind, going
  with the wind: 117 m from the box, through leaves. Nothing here can help it.
- **The camera dead for good**: it cannot find the box. In a steady wind it held its
  place at 0.1-0.5 m/s; in gusts it cannot, for it stands against the wind it learned:
  2-3 m/s on region 2, 170 s of it, into a conifer 380 m out. On 150 blind spells each
  (18 % gusts, 6 m/s, median): 62 m off after a minute, 178 after 170 s. The IMU's word
  on the gusts, high-passed over 8, 15 and 30 s, made it no better. So it waits a minute now
  and comes down, slowly, against the wind it knows (`Phase::DARK`); seeing again before it is
  3 m lower it goes home, lower down it lands where it is.
  Flown (313, region 5, 6 m/s): blind on the lap, 59 m slid in its minute (0.4 m/s in a
  lull, 3-4 in gusts); then, starting down, a crown 2.5 m under it was taken for the
  ground, 17 m up, and it was told LAND, which is level: through two treetops and down 245 m
  away. It asks for LAND only near the lowest ground it has lately seen now.
  Flown again with that (314): no better. 100 m slid in the minute and 90 more coming down, five
  treetops, 231 m away. The gusts are part of it; the lean is another: it was the right one by
  the companion's own attitude, asked of an FC whose heading, once it had no position, was 8-12
  deg off and its tilt 3-5. By the logs of seven blind spells, asking by the companion's own
  heading and tilt instead would leave the push 0.31 m/s2 off (rms) for 0.44, better on three and
  worse on four: not shown, not done.
- **The position itself** still goes 10-50 m off on a trip. The search makes up
  for it; it is not cured.
- **The ground not known again in a wood** (region 1, 2026-12-26): 53 m off, 100 s of
  circling, one look answered of 297, down into a tree as the battery ended. Every
  picture was laid out by the rangefinder, over trees a crown one second and the ground
  the next; now by the height over the box. On six regions 92 looks of 144 answered
  against 71 (the four with trees on the line: 44 of 96 against 29). Not cured: crowns lean by where they are seen from.
- **Right, and not believed** (region 1, town, the camera dark for 20 s): 90 m off after
  it, told so by one good look after another (38-70 points, 1-2 m from the truth), and
  every one refused by the rule of the same afternoon that no drift is over 80 m. The
  limit grows by 6 m for every second flown blind now.
- **Home by the rule, and 35 s to look** (region 3, 1.6 km route, a small pack): 33 m off, two
  of 218 looks answered, down into a tree. It turns home with 0.2 s more in hand for every
  metre flown now, a minute at most.
- **Dark for 20 s, and on with the trip** (region 4, wood): 107 m off at the worst, 100 s
  more of mission, 90 s left to look for the box, none of 269 looks answered, down into a
  tree 42 m from it. After 15 s dark, all told, it goes home from there now. (Counting on
  while dark, replayed on nine logged spells: 20-40 m off mostly, by the last speed and
  the IMU as by a speed that dies away. Nothing in it to choose by.)
- **Known, 27 m from the box, and 25 was as far as it would go** (region 7, 9 m/s, the
  Pi's own program): down where it was, into a conifer, with 23 % left. How far is worth it
  goes by the height now: 40 m from 28 m up, 29 from 20, 15 from 10.
- **One gust taken for the wind** (region 2, 9 m/s, 2026-12-26): 6 s over the box felt
  60 % of its lean, 92 at 24 m, 26 m downwind and into a tree on the way back down. The
  same 6 m/s has felt 28 to 79 on 32 trips. From 55 % on it feels for up to 20 s and goes
  with 70 or less: in 9 m/s wrongly up 22 times in 100 for 34, in 6 m/s 98 as before
  (a sketch of the gusts, not flights).
  Flown again the same: 52 % over the box, 95 at 24 m, 24 m downwind into a conifer. It
  stops once more at 12 m now, 4 s, where the wind is nearly all there and the way back
  is short.
- **Two minutes among treetops of its own height** (region 8, town, 20 m up): none of 355
  looks answered 20-45 m from the box; then to open ground for want of charge, with
  the tree stop off, into a conifer, the camera knowing the ground at last and not
  asked. It stops there too now, and is asked.
- **A place known that was another** (region 2, 6 m/s, 2026-12-26): an answer 102 m wrong,
  no marker there, and the rest of the battery flown round that place, the odometry
  itself only 5-46 m off. Of 86 answers logged on 13 trips, against the truth: 84 on 20
  matching points and more, all right (1-2 m); two on 12 and 15, 87 and 102 m wrong.
  It takes 20 now (on the look bench's four wooded regions 40 looks of 96 answered for
  44, and 1 wrong for 3: rarer, not gone); a place without its marker takes its correction with it; and no
  drift over 80 m is believed (the worst of any trip: 58).
- **Sure of its position, and 28 m off** (region 1, 7 m/s, same day): seven right
  answers from the way out, "0 m off", were still counted two minutes later and outvoted
  the first ones on the way home; "over the box by the camera", and down into a tree. An
  answer is forgotten after 8 s without another, and in any case after 16. And going down without the
  marker in view it stays 5 m over whatever is under it: the box stands in the open.
- **Known, 13 m from the box, and landed beside it** (region 5, same day): the battery's
  end came eight seconds after the camera knew the ground. It goes over the box first
  now, which is also the shorter way down: `home_search_check`, 42 of 42 against 36.
- **The companion is the aircraft's own now** (2026-12-26): `onboard/src/station_trip.cpp`,
  and with `--companion auto` its whole program, a process of its own. The flights in the
  table above were flown before that, and in one thing they were too kind: every picture's
  attitude was the true one with a small error put on it. The Pi has only what the FC's
  sensors say, and ArduPilot's own answer was 2.5 deg off in tilt (rms) and 8.5 in heading
  on the first trip flown that way (region 5, 6 m/s), with the position 42 m off at worst
  against 18 on the same trip with the kind one. It docked all the same. Since then the
  companion has a filter of its own (`navcore/own_attitude.hpp`). On the logged IMUs of
  seven trips, rms: 1.65 deg in tilt, no better than ArduPilot's 1.71; 2.6 in heading
  against 6.0.

## 2. `--revisit`: find the same spot again by camera, with no GPS at all

```
kestrel sitl --ardupilot auto --world region --seed 1 --revisit --video revisit.mp4
```

- **No GPS.** `kestrel_vio.parm`: `GPS1_TYPE 0`, and ExternalNav is the EKF's
  source. ArduPilot's only horizontal position is the downward camera's VIO,
  sent as ODOMETRY. The VIO starts on the pad's marker.
- **Learn.** Out of the dock to 40 m. The ground is learned into the place
  memory (`navcore/geo_memory.hpp`) every second of the climb, and over the dock
  at the top.
- **Trip.** `--trip` gives the legs, N,E metres from the spot. kestrel sends
  ArduPilot position targets, which it flies on its own drifting estimate. Then
  back to where the estimate says the spot is.
- **Find.** The camera's frame is matched against the memory; the match says
  how far off it really is, and that difference is flown.
  - Far off (more than 5 m), each fix is flown at once.
  - Close in, the median of three fine fixes is flown.
  - First from 40 m, then again from 15 m at the finer level.
- **Land.** Down to 8 m and LAND, on ArduPilot's precision landing. Once the
  marker is in view it is the odometry: offset to stay continuous, and carried
  on the VIO's motion between fixes.

Measured (seed 1, the default trip, 40 m):

| | take A | take B (the film) |
|---|---|---|
| trip flown | 368 m | 501 m |
| VIO lost and recovered (ALT_HOLD) | 0 | 2 |
| back on the VIO alone, off the spot | 5.49 m | **32.40 m** |
| found from 40 m | 0.68 m | 0.25 m |
| found from 15 m | **0.09 m** | **0.12 m** |
| camera fixes (ok / tried) | 10 / 10 | 15 / 114 |
| touchdown from the pad's centre | 0.77 m: **hit the rim** (before the gap fix) | **0.04 m, docked** |

Take B made many more attempts because, 32 m off, most frames do not overlap
enough of what was learned. The matcher then refuses ("ambiguous"); it does not
guess. Its first two fixes from 32 m had the right direction but the wrong size
(11.5 m and 21 m), and the aircraft closed in on them: 32 → 27 → 11 → 2 m.

**2026-12-24, scored for contact all the way** (it was not, before: a sortie
through a house still "DOCKED"). `--gcs-mission`, region seed 2: docked, 0.01 m
from the centre, no contact. `--revisit`, seed 1, real sensors, one flight of the
new build and one of the build before it: no contact, and **neither finished
finding the spot in its 150 s**:

| | new build | the one before |
|---|---|---|
| back on the VIO alone, off the spot | 9.79 m | 2.98 m |
| found from 40 m / from 15 m | 1.76 m / not in time (0.42 m at the last look) | not in time (6.41 m) |
| matches | 39 of 41 | 21 of 21 |
| touchdown from the pad's centre | **0.01 m, docked** | **11.22 m, missed the box** |

The camera matches nearly every time; the aircraft does not settle on what it
says. The VIO's scale wandered between x0.65 and x0.96 while it hovered. One flight
each says nothing about which build is better, only that this is not solved.

**What the downward VIO cannot do, and what that cost.** The VIO takes depth
from one camera plus a rangefinder, as a single plane.

- **The forest.** The region round the dock is forest about 20 m tall. At 25 m
  up, the canopy 5 m below moved too fast and too unevenly for it, and it lost
  16 m in 10 s. Hence 40 m.
- **The canopy rule.** Even at 40 m, mixed canopy and ground breaks the single
  plane. The rangefinder's surface is now used after 2 s of sustained
  disagreement (`DownVio::setSurfaceAware`, off for the dock films).
- **Losing track.** Where it does lose track, the companion switches ArduPilot
  to ALT_HOLD with neutral sticks until it tracks again. Before that, an
  IMU-only EKF ran away at 10 m/s, 178 m wrong.
- **Between takes,** the VIO's error over the same trip ranged from 5.5 m to
  32 m. The camera's finding is what makes the sortie come home either way.

`test/revisit_check` covers the finding on its own: learn the dock from 25 m,
then find it from 3–14 m off (and turned up to 180°). Measured: 5 of 6 found,
0.28–0.78 m out, no wrong fix.

## The downward VIO's depth: what was tried, measured

`test/downvio_bench` flies the downward VIO over the revisit trip (329 m at
40 m, region seeds 1–4). The flight is shaped like ArduPilot's: 1 m/s² legs at
5 m/s, the ~10° lean SITL's quad holds, and sway. The sensors are a baro with
drift, an IMU with noise and bias, and the raycast rangefinder. Every frame is
rendered once and stepped through every version, so the comparisons are
paired. Raw data: `downvio_bench_40m.csv`.

**Why depth at all.** The VIO solves each frame's motion from tracked corners
whose 3D position it knows. One camera cannot see depth, so it is inferred.

- **plane** (the films): one flat plane at the rangefinder's height. Readings
  more than 0.3 m from the baro's prediction are rejected as "a car passing
  underneath". Over a 20 m forest that rejects the canopy and scales motion as
  if the ground were 40 m below.
- **fused**:
  - The surface under the beam is the baro minus the rangefinder, filtered. A
    step is believed after three agreeing readings.
  - The beam's measured track is remembered: a 256 × 256 grid of 1 m cells
    that wraps round, each hit filling 2 m around it.
  - A pixel's ray uses the remembered surface where it lands; otherwise the
    current surface, within 15 m of the beam; otherwise it gets no depth.
  - Depth is computed on an 8-pixel grid.

| version | end error | mean over the trip | vs plane, mean (paired, se) | ms/frame |
|---|---|---|---|---|
| plane | 7.61 m | 5.90 m | — | 8.1–9.4 |
| **fused** (the default) | **3.20 m** | **2.28 m** | **−3.63 ± 0.65** | 3.5–4.0 |
| fused, coasting on the IMU while a step is unconfirmed | 4.63 m | 2.94 m | −2.96 ± 0.96 | 3.8–4.3 |
| the surface filter alone, no remembered track | 13.10 m | 6.00 m | worse | 4.2–4.8 |
| + an IMU gate at 4 m/s (refuse frames the accelerometer did not feel) | 19.15 m | 13.51 m | worse | 3.5–4.0 |
| + the IMU gate at 2.5 m/s | 31.26 m | 18.57 m | worse | 3.5–4.0 |

What these numbers say:

- **The remembered track is what works.** The surface filter alone is no better
  than the plane.
- **Fused is also cheaper than plane:** about 2,700 rays a frame against
  172,800.
- **Coasting on an unconfirmed step loses** against not coasting: end error
  −1.43 ± 0.22 m, better on every seed.
- **The IMU gate loses badly.** The frames it refused were the VIO's
  frame-to-frame noise, which averages out; coasting on the IMU's integrated
  velocity drifts. A jump the accelerometer did not feel is a good idea in
  principle, but it needs a proper filter (the camera's velocity measured
  against the IMU's propagation), not accept-or-refuse. ArduPilot's EKF does
  that already with the ODOMETRY it is sent.

**In SITL with fused depth** (seed 1, 40 m, the default trip; ArduPilot
navigating on the VIO alone):

| take | VIO back at the spot | VIO losses | found from 40 m / 15 m | touchdown | square |
|---|---|---|---|---|---|
| fused, no heading hold | 4.72 m after 396 m | 0 | 0.63 / 0.55 m | 0.01 m | 38°: pushers jam |
| fused, the dock's heading held (the film) | **4.75 m after 325 m (1.4 %)** | 0 | 1.00 / **0.14 m** | **0.03 m** | 20°: **docked** |

The plane-model takes of the same trip came back 5.5–32 m off, with two VIO
losses in the worst. One SITL take per arm is not a measurement; the bench
above is.

### AND WITH REAL SENSORS, THE WIN MOSTLY GOES

The same bench with `--real --wind 5`:

- **The camera:** rolling shutter over a 20 ms readout, motion blur, and the
  canopy swaying with the wind.
- **The rangefinder:** a 1.5° cone, with no return off water or glass.
- **The IMU and compass:** a tilt bias of 0.3°, a compass bias of 1.5° that
  wanders 0.5°/min, 20 ms of latency, and 3 ms of frame jitter.
- **Wind:** 5 m/s from 240°, gusting. The lean is drag on the airspeed.

Raw data: `downvio_bench_40m_real_wind5.csv`.

| version | end error | mean over the trip | vs plane, paired (se) |
|---|---|---|---|
| plane | 9.84 m | 8.91 m | — |
| fused | 13.71 m | 7.95 m | mean −0.96 ± 0.67; **end +3.87 ± 1.74**; max +1.52 ± 0.61 |
| the surface filter alone | 10.50 m | 8.27 m | mean −0.64 ± 0.57; end +0.66 ± 1.60; max −1.48 ± 0.31 |
| + IMU gate at 4 m/s | 23.21 m | 14.73 m | much worse |

**The ideal bench's result was mostly the simulator being too clean.** With
the rangefinder as a cone, a reading over a canopy lands on a crown or in a
gap. The remembered track fills with that scatter, and depths built on it
inherit it. The fused model's mean error is no better than the plane's, and
it ends 3.9 m worse, so the revisit's default is back to `plane`.

Next for the depth model, measured on this realistic bench and not the ideal
one: make the remembered track robust to the cone (a per-cell median, cells
whose readings scatter ignored). Better still, triangulate each corner's
depth from its parallax between frames, which is what full VIO systems do.

### THE TWO FIXES, MEASURED: NEITHER WORKS

A per-cell median or upper quartile, and depth from parallax (even used
only as a verifier of the plane), were both tried on this bench, four seeds,
ideal and real. Neither beats plain fused depth, and the plane still ends
closest with real sensors. Tables and reasons: `place_and_vio.md`, section 4.

