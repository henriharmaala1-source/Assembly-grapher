# `kestrel --station`: a drone in a box, with no GPS

The ground station plans a mission, ArduPilot flies it, and this program is the
aircraft's eyes and its way home. It is the simulator's companion moved onto the
aircraft, not a copy of it: `src/station_trip.cpp` is the class `kestrel sitl
--gcs-mission --belly-vio` flies too. **No real aircraft has flown it.** Everything
below that is a number was measured in the simulator (`nav-sim/docs/sorties.md`).

```
kestrel --station --fc=mavlink --fc-port=/dev/ttyAMA0 --fc-baud=921600 \
        --config=kestrel.conf                          # dry run: says what it would ask
kestrel --station ... --allow-control                  # live
```

Dry, nothing is sent, **not even the position**; ArduPilot then refuses to arm
("VisOdom: not healthy"), which is right.

## What it does

| | how | when |
|---|---|---|
| Where it is | the downward camera's motion over the ground, the rangefinder for its scale, the compass for its heading, sent as ODOMETRY ten times a second; over the box the marker instead | always |
| Which way is up | its own filter on the FC's raw gyro, accelerometer and compass (`navcore/own_attitude.hpp`), 100 samples a second; not ArduPilot's attitude, which without a GPS bends to agree with this program's own position | always |
| The wind | stops some 3 m over the box and feels it for 6 s, up to 20 when that is not clear, and once more at 12 m; too much to come back against: straight down again | on the way up |
| The lap | once round the box, 1.25 times its height wide (20-40 m), nose first, to learn the ground there; not with under 60 % in the pack | before it sets off |
| Trees | the forward depth camera stops AUTO before one, steps past, goes on; no way past: home | on the way |
| The charge | breaks off for home while it lasts for the way, and comes down under control before it ends | on the way |
| Home | learns the ground round the box on that lap and the way out, knows it again, circles out to 88 m for it | on the last leg, or when it breaks off |
| The landing | to the marker, then ArduPilot's precision landing on LANDING_TARGET | over the box |
| The program dies in the air | systemd starts it again in 3 s; it goes on from where ArduPilot has it, or home if it was steering. The ground round the box is not known on that flight, the marker is | any time |
| The camera dead | holds against the wind it has learned, goes on when it sees again; dark for a minute: down slowly where it is | any time |

**It lets go.** If anyone else changes the flight mode -- the pilot's switch, the
ground station -- it asks for nothing more on that flight. It goes on sending the
position.

It asks ArduPilot for GUIDED, BRAKE, ALT_HOLD, LAND and AUTO, and in ALT_HOLD it holds
the sticks (RC_CHANNELS_OVERRIDE). Nothing else in the program runs beside it: the fly
loop and its modes are not started.

## What it needs

- **Downward camera**, global shutter, mono, about 100 degrees across, looking straight
  down. `station.camera`: a path under `/dev/v4l/by-id/`, or for a CSI camera
  `gst:libcamerasrc ! video/x-raw,format=GRAY8,width=1280,height=800,framerate=60/1 ! appsink drop=true max-buffers=1`
  (OpenCV built with GStreamer). **Calibrate it** (OpenCV; fisheye over 110 degrees) and
  give `station.cam_*`: a 100-degree lens taken for a pinhole is off by a tenth of the
  picture at its edge, and that is the position's scale. `station.cam_turn_deg` says how
  it is mounted.
- **Downward rangefinder on the flight controller** (`RNGFND1_ORIENT 25`), reaching
  farther than the trip is high: see `bom.md`. The FC sends it on as DISTANCE_SENSOR.
- **The D435i forward**, for the trees. Missing, the trip goes on and it says so.
- **The box's marker**: `kestrel dock --shot` draws it; 1.2 m, a smaller one in it.
- **ArduPilot 4.7** with `nav-sim/sitl/kestrel_vio.parm` and `kestrel_dock.parm`:
  position from ExternalNav, height from the barometer (`EK3_ALT_M_NSE 0.5`), 30 degrees
  of lean, precision landing. And `fc.origin_lat` / `fc.origin_lon` in `kestrel.conf`:
  without a GPS nobody else tells it where on Earth it is, and the compass needs that.
- `SERIALn_BAUD` 921 or more.

## Before it flies

1. `--station` dry, on the bench: `[station] ... pictures/s, ... ms each, ... % without a
   height`. Ten a second, well under 100 ms each, a height most of the time. On a Pi 5
   this has not been measured.
   Leave it standing still, disarmed, for some seconds after the program starts: that is
   when it learns the gyro's offset and what the compass shows over the box.
2. Carry it, props off, 20 m out and back at arm's length over the ground you will use:
   the line's east and north should come back to within a metre or two.
3. Over the marker, by hand, at 1, 3 and 8 m: "THE BOX'S MARKER IN VIEW" and the
   position to a few centimetres.
4. With props, a pilot and GPS-free LOITER first; then a mission of one short leg.

`station.log` writes ten lines a second for afterwards.

## What it cannot do

- Above some 7 m/s of wind (at 10 m) it mostly stays home. A wind gauge on the box would
  know that with the lid shut.
- With the Pi dead, ArduPilot lands it where it is, drifting. With the downward camera
  dead for good it cannot find the box: it holds for a minute, sliding with the gusts, and
  comes down slowly where it is.
- The position is 10-50 m off on a trip; the search near the box makes up for it.
- Over a wood it often does not know the ground again. That is why it misses the box when it
  does: 1 trip in 7 on routes it had never flown, down in a tree 83 m away.
  It circles its box once before it sets off since, to know more of the ground there, and
  docked 8 times of 8 on another new route, all on one version.
- It turns home early, for time to look: none of those seven finished 0.5-1.6 km of route, on
  a pack that lasts 400 s. Half as much is kept for looking now (`HomeSearch::Params`),
  and with a 6000 mAh pack seven of eight 0.6 km routes were flown to their last leg; 1.6 km
  left 10 %.
- Nothing looks up. It never climbs where it has not itself been.
