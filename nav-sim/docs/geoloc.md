# Flying home without GNSS, on what the ground looks like

2026-12-09. A downward camera matched against one memory that holds both
**satellite imagery** of the area and **places learned on the fly**. The
learned places include home, which every climb-out learns at every height.

The localiser is navcore's (`navcore/geo_memory.hpp`): the code the Pi would
run. The bench is `kestrel geoloc`, which is also the `geoloc` mode in the
window. Raw: [geoloc_matrix.csv](geoloc_matrix.csv), one row per seed and arm.

## The idea, and what it borrows

It borrows from terrain-relative navigation modules, the kind with a neural
descriptor, a FAISS index of satellite tiles, clustering and RANSAC with at
least 12 inliers. The verification rules are copied: geometric agreement,
12 inliers, and refusing a place that has a near-equal rival.

Most of the rest is unnecessary here, because this aircraft knows three
things such a box does not:

- **Heading**, from the IMU and compass. The frame is turned north-up before
  it is described, so there is no rotation invariance to pay for and no
  heading sweep.
- **Height**, from a downward rangefinder. The frame is scaled to the
  memory's metres per pixel, so there is no scale search. It is projected
  onto what the rangefinder sees: over a wood that is the canopy, which is
  the textured surface.
- **Roughly where**, from VIO. The search is a window, not a country.

What remains is a 2D translation search, small enough for a CPU. The
descriptor is a dense grid of unsigned gradient-orientation histograms
(RootSIFT, 16 px cells every 8 px, 128 numbers). Unsigned means mod
180°: snow reverses every edge's polarity but not its direction.

**One memory, two sources.**

- **Satellite entries** are cut before the flight, at 0.5, 1, 2 and 4 m per
  pixel.
- **Learned entries** are added whenever the position is trusted (GNSS
  today), at the frame's own level and the next coarser one. A place already
  known in the same condition is refreshed, not duplicated. Up to three
  conditions are kept per spot; after that the oldest is replaced.
- **The climb out of home writes home at every height**, so the descent back
  down is recognised all the way to the ground. Satellite imagery cannot do
  that: below about 30 m it has nothing finer than its own pixels.

## The bench

Each seed is a sortie over a 1.5 km procedural landscape (`geo_world.hpp`):

- **The world:** fields with rows, tramlines and mowing stripes; hedges and
  woods with 3D crowns; villages with pitched roofs; roads; a river.
- **What changes it:** a SEASON, a YEAR (crops rotate) and a SUN.
- **Rendering:** rays are marched into a 2.5D world. Trees lean in an oblique
  frame, roofs have a lit side, and shadows follow the sun.
- **The satellite:** looks down leaning 8°, as real imagery does.

1. **SATELLITE:** the area at 0.5 m, summer, a year older than the flights,
   with a 55°/150° sun.
2. **TEACH:** a flight with GNSS that climbs over home, flies a loop and
   lands, learning every frame.
3. **TEST:** out with GNSS to a far point, where GNSS is LOST. Then home on
   its own ESTIMATE (VIO plus every fix the fusion gate lets in) and down
   onto home. The sun is 35°/230°.
4. **BASELINE:** the same test flight on VIO alone.

The aircraft **steers on its estimate**, so a bad estimate flies it
somewhere wrong. The landing error is a real outcome, not a computed
residual.

VIO is a drift model rather than DepthVio on the frames: a heading bias
around 1°, a 1 % scale error and a random walk, giving 2–3 % of distance,
about what [downward_vio.md](downward_vio.md) measured.

**The number that matters most is WRONG fixes ACCEPTED.** A fix is wrong if
it is more than max(5 m, 3 sigma) off. A wrong fix taken in is worse than
none, because it moves the aircraft confidently to the wrong place. Any such
fix makes the bench exit 7, and ctest `kestrel_geoloc_sortie` fails on one.

## Results: 4 seeds per arm, 60 m cruise unless stated

| arm | landed off, VIO alone | **landed off, with map** | worst in flight, VIO / map | fixes found (sat + learned) | wrong found / **accepted** |
|---|---|---|---|---|---|
| summer, satellite + learned | 7.9 ± 3.5 m | **0.3 ± 0.0 m** | 8.0 / 5.6 m | 320 (17 + 303) | 1 / **1** |
| satellite only | 7.9 ± 3.5 | **1.1 ± 0.6** | 8.0 / 5.4 | 72 (72 + 0) | 1 / **1** |
| learned only | 7.9 ± 3.5 | **0.3 ± 0.1** | 8.0 / 7.4 | 299 (0 + 299) | 2 / 0 |
| autumn flight | 7.9 ± 3.5 | **0.3 ± 0.1** | 8.0 / 5.4 | 310 (9 + 301) | 0 / 0 |
| winter flight | 7.9 ± 3.5 | **0.2 ± 0.0** | 8.0 / 6.4 | 319 (15 + 304) | 1 / **1** |
| snow flight | 7.9 ± 3.5 | **0.2 ± 0.0** | 8.0 / 6.7 | 273 (3 + 270) | 1 / 0 |
| taught in summer, flown in autumn | 7.9 ± 3.5 | **0.4 ± 0.1** | 8.0 / 5.4 | 308 (9 + 299) | 0 / 0 |
| cruise 120 m | 8.3 ± 3.2 | **0.3 ± 0.1** | 8.3 / 5.8 | 655 (26 + 629) | 0 / 0 |
| cruise 40 m | 8.1 ± 3.7 | **0.3 ± 0.0** | 8.1 / 7.0 | 189 (8 + 181) | 0 / 0 |

Fix errors, all fixes, wrong ones included:

| arm | satellite mean / worst | learned mean / worst |
|---|---|---|
| summer, both | 1.4 / 3.5 m | 0.8 / 6.0 m |
| satellite only | 1.4 / 8.4 | |
| learned only | | 1.1 / 51.5 (refused) |
| snow | 1.3 / 1.7 (only 3) | 1.2 / 101.6 (refused) |
| cruise 120 m | 3.0 / 10.1 | 1.3 / 11.8 |

### What it says

**1. Learning home is what lands it.**

- Learned memory only: **0.3 m**. Satellite only: **1.1 ± 0.6 m**.
  VIO alone: **7.9 ± 3.5 m**.
- The difference is the last 30 m of the descent, where satellite imagery
  has nothing finer than its own pixels and the climb-out's memory of home
  has every height.
- In every arm the test flight learns its own GNSS climb-out. So "taught in
  summer, flown in autumn" barely differs: **each takeoff relearns home in
  today's conditions**. That is the on-the-fly learning working, and it means
  this arm does not isolate how well a season-old memory ages.

**2. Satellite matching is sparse and degrades with season, as warned.**

| flight | satellite fixes |
|---|---|
| summer | 17 |
| autumn | 9 |
| snow | 3 |

Against a summer image a year older, at another sun, about 1 in 6
satellite attempts fix in summer, and almost none in snow. It still matters
off-route. With learned memory only, the worst in-flight error was 7.4 m,
because there is nothing learned out there; with both it was 5.6 m.

The worst in-flight error is set by the stretch right after GNSS is lost,
before the first fix. That is drift a fix can only end, not undo.

**3. The gate does real work.** Learned fixes 51 m and 101 m off (snow;
learned only) were found and refused: they disagreed with where VIO said the
aircraft was.

**4. Three wrong fixes got in: 3 of 2,745 found, 0.1 %.** All three were 6–9
m off, and the estimate recovered on later fixes. Every landing in those arms
was within 0.4 m.

## Found on the way, by not trusting the flight numbers

The first 4-seed run landed just as well (0.3 m) but took in **7 wrong
fixes**, so the worst in-flight error did not improve at all. A probe that
scores random frames against the satellite memory, with several matcher
settings tried on the same frames, showed the flight numbers had been hiding
a weak matcher. At the SAME year and sun, 7 of 44 fixes were wrong.

- **Not shadows.** Giving the satellite the flight's own sun left the bias in
  place.
- **The periodic-field trap.** The wrong fixes were off in one axis only.
  The frames were mowing stripes crossed by a road: pinned across the road,
  free along it in 10 m steps.
  - The rival-peak test looked only beyond 3 vote bins, and the twin was at
    2.5. It now considers any separate local peak 2 or more bins away.
  - A stripe field votes in a **ridge** with no second peak at all. So the
    fitted pose is also **slid 6–20 m in every direction** and re-scored. If
    a shift explains nearly as many cells, it is a family of places, not a
    fix.
- **Parallax.** Inliers within a whole stride let trees that lean in the
  frame pull fixes 5–12 m. Half a stride took wrong fixes from 5 to 1 in 60.
- **Recall.** A similarity floor of 0.75 with 6 candidates per cell, not
  0.80 with 4, raised cross-season satellite recall from 4 to 12 of 80
  frames, still with none wrong.
- **An honest sigma.** Every cell of a frame shares one sub-stride offset
  against the satellite's grid, a uniform error of stride/√12 per axis that
  no number of inliers averages away. It is now in the fix's sigma; a 1 m
  level fix 6.2 m off had claimed 1.4 m.

Net effect on the same 4 seeds: **wrong found 20 → 2, accepted 7 → 1**. The
landing is unchanged.

## A rule found, checked on seeds it had not seen, and NOT adopted

All the accepted wrong fixes above had a peak ratio between 1.62 and 1.78,
just over the 1.6 floor. That pattern came from these same runs, so a 2.0
floor was tested on **held-out seeds 5–8**, default arm, against 1.6:

| ratio floor | landed off | worst in flight | satellite fixes | wrong found / accepted |
|---|---|---|---|---|
| **1.6 (kept)** | 0.3 ± 0.1 m | **4.2 ± 0.9 m** | 11 | 0 / 0 |
| 2.0 | 0.3 ± 0.1 m | 6.6 ± 1.6 m | 2 | 0 / 0 |

(VIO alone on these seeds: landed 8.5 ± 2.2 m off, worst 8.6 ± 2.2 m.)

On seeds it had not seen, 2.0 prevented nothing and cost most of the
satellite fixes, which is most of the in-flight improvement. The floor stays
at 1.6. The tail it was aimed at (3 in 2,745) is left to the gate, and to the
recovery on the next good fix.

## Real imagery

`kestrel geoloc --map DIR` flies the same sortie over a fetched map folder
(`kestrel gcs --fetch-map`):

- The memory comes from one imagery layer, by default the sharpest.
- The camera sees another: another date, or your own drone's orthophoto.
- With one layer, the camera sees the memory's own pixels. That is the most
  optimistic case there is, and the run says so.
- The ground is flat and the area's centre is home.

The procedural landscape exists because the imagery hosts are not reachable
from the machine these numbers came from. Run it on your own area.

## Limits

- **Flat ground.** Relief is not modelled: a hillside foreshortens the frame
  and moves its fix. Trees and houses are modelled.
- **A VIO model, not VIO.** The point was what fixes do to drift, not the
  drift itself.
- **One camera.** 400×300, 80° HFOV, global shutter, straight down. Rolling
  shutter and motion blur are not in this bench.
- **No neural descriptor.** A learned one (SuperPoint, DINO-class) would
  very likely raise cross-season satellite recall, the weakest number here.
  The verification and fusion around it would not change.
- **Not on the aircraft yet.** The localiser, memory, save/load and fusion
  are in navcore, which onboard links. What the Pi still needs:
  - a downward camera driver;
  - feeding fusion corrections into the VIO pose the FC receives;
  - saving the memory after landing, so home is still known next flight.
