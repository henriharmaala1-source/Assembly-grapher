# Per-frame cost of the voxel navigation module, and what was done about it

2026-12-07. The aircraft's per-frame work -- `VoxelNavModule::run`
(`onboard/src/voxel_nav.cpp`) -- measured with `tools/voxnav_bench`, made
faster without changing a single output, and one cost found that no bench
here had ever shown.

## The bench

    voxnav_bench [town|woodland|gallery] [stops] [--no-vio] [--serial] [--level]
                 [--width W] [--cache FILE]

The real module at the aircraft's settings (848x480 stereo depth, 87 deg,
5 cm baseline, VIO on the IR image) over a scripted flight through an HD
world: at each stop a SCAN of twelve headings, five frames each (map,
bearing field and planner run), then a 2.5 m leg in fifteen moving frames
(obstacle ring and VIO only). Every frame is rendered before the clock starts.
It prints each stage's mean / p95 / max (the numbers `kestrel --perf` prints)
and a **fingerprint**: an FNV-1a hash of every published output on every
frame -- bearing, speed, free length, the leg, all 72 obstacle distances, the
VIO pose. Same fingerprint = the same decisions, bit for bit.

**Run it on the Pi.** Every number below is a desktop x86-64 core in a shared
container; the Pi 5's Cortex-A76 is roughly 2-2.5x slower per core. Build with
the onboard CMake on the Pi and both `kestrel` and `voxnav_bench` get
`-mcpu=cortex-a76` (as does `navcore` now -- before this, the map, planner,
VIO and obstacle ring were built for a generic ARMv8).

## The finding: the bearing field's table was rebuilt on every frame

`BearingField` turns each pixel into a bearing bin through a table that costs
an `atan2` and an `asin` per pixel (407k at 848x480) and is cached on the
camera's roll and pitch. The comment above it said "built once". On the
aircraft roll and pitch come from the camera's IMU, and a hovering multirotor
wobbles a few tenths of a degree -- so they differ on every frame and the
table was rebuilt on every still frame.

The first version of this bench flew a perfectly level script and could not
see it. With +-0.4 deg of deterministic wobble (now the default; `--level`
for the old script), same frames otherwise, before any change:

| | level | wobbling |
|---|---|---|
| map + plan, mean | ~8-11 ms | **25-31 ms** |
| run(), mean / p95 | ~11 / 19 ms | **28-34 / 43-57 ms** |

On a Pi at 2-2.5x that is the whole 33 ms frame budget in one stage.

## What changed -- all bit-exact

Fingerprint `b4aad1ea620d2999` (wobbling) and `ddc7341efbdbd7e5` (level)
before and after every change, on x86-64. FMA contraction on aarch64 can in
principle move the last bit differently, so the first thing to do on the Pi
is run the bench from the previous commit and this one and compare.

1. **The VIO runs on its own core.** Within a frame the VIO and the map are
   independent: the map is placed by the FC's attitude (or, with
   `persistMap`, the estimator's last pose, read before either starts), never
   by this frame's VIO. So the VIO runs on a persistent worker thread while
   the obstacle ring, map and planner run on the module's thread, and is
   joined on every way out of `run()`. The frame costs the longer of the two
   instead of their sum. `VoxelNavModule::Params::parallelVio` (default on);
   the bench's `--serial` turns it off. The worker is started by the first
   `run()`, so it inherits the Deliberator's scheduling, never the fly loop's.
2. **The LK pyramid is built once per frame.** The forward and backward
   `calcOpticalFlowPyrLK` calls each built pyramids for both their images --
   four builds and two Sharr passes a frame. Now each frame's pyramid (with
   derivatives) is built once by `buildOpticalFlowPyramid` -- what those
   calls run internally, same borders -- and kept for the next frame.
3. **The bearing table is rebuilt across cores**, each pixel's bin being its
   own; and it stores each pixel's elevation row and azimuth separately, so
   the per-pixel `/` and `%` in `update` are gone.
4. **The camera rotation is built once per frame, not per pixel.** `rayFor`
   called `camToWorld`, which took six sines and cosines of the same three
   angles for every pixel. `CamRot` holds them; `camToWorld` is now
   `CamRot(pose).apply(...)`, one definition still. Used by the map's
   integration, the obstacle ring, the scan matcher and the simulator's
   renderers (whose images are unchanged too).
5. **The map's ray walk**: the parameters it reads are copied out of the
   loop (they are floats like the cells it writes, so the compiler had to
   reload them every step), the cell index moves with the walk, and the carve
   guard's pyramid rows are fetched once per image row.

## Result

Wobbling town, 300 frames, desktop core, two alternating rounds each:

| | before | after |
|---|---|---|
| run(), mean | 29.6 ms | **16.1 ms** |
| run(), p95 | 47.7 ms | **24.1 ms** |
| map + plan, mean | 27.3 ms | 16.7 ms |

**Most of that is cores, not less work.** Instruction counts over the same
run (callgrind, which is deterministic and counts every thread's work):

| | before | after |
|---|---|---|
| whole run | 81.8 G | 74.5 G (-9%) |
| bearing table rebuild | 25.6 G | 23.0 G |
| VIO (`DepthVio::step`) | 28.9 G | 25.0 G |
| of which LK | 23.8 G | 18.2 G |
| map integration | 15.3 G | 11.0 G |
| obstacle ring | 3.7 G | 2.1 G |
| planner | 2.9 G | 2.9 G |

The latency halved because the VIO now overlaps the map and the table
rebuild is split four ways; the total work fell 9%. On the Pi that matters:
the four cores are also what the camera driver, the fly loop and the GCS
link run on, so the headroom the latency gain implies is not all free.

**THE TABLE REBUILD IS STILL 31% OF ALL THE WORK** -- about 96 M instructions
per still frame, perhaps 20 ms of one A76 core. It is the next thing to cut
(and was, on 2026-12-23, without changing an entry: below).

## Then: the map's integration across cores, the same map to the bit

(2026-12-07, after the research deck's slide 6: wavemap's README claims "up
to 10x faster" from multi-threaded integrators; its integrators are
projective -- each cell updated once per frame, order-free -- which would be
a different map. This keeps ours and splits it.)

Log-odds updates clamp, so a cell's value depends on the ORDER of its hits
and misses -- but only for a cell that takes a hit this frame. Misses are all
one operation; k of them give one value in any order. So
`VoxelMap::integrateBanded` (`VoxelMapParams::integrateBands`, default 8):

1. in parallel over bands of whole image rows: each ray's carve and unit
   direction -- the same functions as the serial loop (`carveLimit`,
   `walkRay`, `endpointCell`) -- and a mark on every cell some ray ENDS in;
2. in parallel: the walks. A miss on an unmarked cell is applied atomically
   (a compare-and-swap; skipped once the cell is at the floor, where a miss
   changes nothing); every operation on a marked cell is logged per band;
3. the logs replayed band after band. Bands are contiguous rows, so band 0's
   rays all come before band 1's in the serial loop: that IS each marked
   cell's serial history.

`nav-sim/test/integrate_bands_check` compares every cell's log-odds, serial
against banded, after every frame: town and woodland, a turning, wobbling,
moving camera, 3/8/13 bands, the fine map and a strided coarse one --
identical. Broken on purpose (marked cells' misses sent down the order-free
path) it fails on the first frame: a cell at -4 where the serial loop has
-3.15.

| wobbling town, desktop | before | after |
|---|---|---|
| map + plan, mean | 16.7 ms | 12.1 ms |
| run(), mean | 16.1 ms | 12.2 ms |
| level: map + plan | ~9.7 ms | 6.8 ms |

Fingerprints unchanged (`b4aad1ea620d2999`, `ddc7341efbdbd7e5`). Against the
start of the day: run() 29.6 -> 12.2 ms mean on the wobbling flight.

**Not done: ROG-Map's inflated layer** (one lookup per collision query
instead of a ball scan). The planner is ~12 M instructions per frame, about
a sixth of the critical path, and the layer must be kept in step by every
writer of the map -- recentre, decay, seeding, import, imprint, both
integrators. One missed writer is a collision check that answers "clear"
when it is not. It earns that risk when SUPER-style backup-trajectory checks
multiply the queries; build it with them, under the same cell-by-cell test.

## On aarch64: the same answers (2026-12-08)

voxnav_bench cross-compiled for the Pi's CPU (`aarch64-linux-gnu-g++ -O3
-mcpu=cortex-a76`, against Ubuntu's arm64 OpenCV 4.6) and run under QEMU
on the same rendered frames, the optimised code against the code before any
of it (commit 6767f6c):

| flight | before | after |
|---|---|---|
| wobbling town | `5a2d750462723f8c` | `5a2d750462723f8c` |
| level town | `e6e8468f03cf9730` | `e6e8468f03cf9730` |

Bit-identical on the Pi's instruction set too. (Different from x86's own
hashes -- the compiler fuses multiply-adds on ARM and the libm differs -- which
is why the comparison has to be made on ARM.) Per-stage instruction counts on
ARM were not taken: they need QEMU's TCG plugins, which this QEMU was built
without, and its source could not be fetched here. The x86 counts above
stand in until the bench runs on a Pi.

## The table tolerance: measured, and left at 0

`BearingFieldParams::tableTolDeg` (`NavPipelineParams::bearingTableTolDeg`;
voxnav_bench `--table-tol`) rebuilds the pixel table only when roll or pitch
has moved more than the tolerance from the table's own. Four flights (town
3, 7; woodland 5, 9), 225 frames each, the bench's +-0.4 deg wobble; what
the aircraft DECIDED on every frame compared with the exact table
(`--trace`):

| tolerance | rebuilds / 225 frames | frames with the same bearing | same leg | worst difference |
|---|---|---|---|---|
| 0 (exact) | 180 | -- | -- | -- |
| 0.05 deg | 178 | 100% | 100% | none |
| 0.2 deg | 121 | 97.8-100% | 98.9-100% | 92 deg of bearing, 0.87 m of leg (woodland 5) |

0.05 deg buys nothing against this wobble; 0.2 deg buys a third of the
rebuilds and CHANGES decisions -- not necessarily for the worse, but "adopt
only if decisions don't get worse" cannot be claimed for one that alters
them. Left at 0. The bench's wobble (about 3 Hz) is harsher than a real
hover's; on the Pi, measure the rebuild rate on a real hover before
revisiting.

## The table made cheap, exactly (2026-12-23)

"Exactly, it cannot get cheaper" (below, until today) was wrong. The table
stores which BIN a pixel falls in, not its angle, so the angle is needed only
well enough to tell the two sides of a bin's edge apart. A polynomial angle
decides every pixel that is not within 0.004 of an edge; the other 1.5 % go
through the same `atan2` and `asin` as before. **0 of 8 x 407,040 entries
differ** (`bearing_field_check`, tilts to 80 deg), nor on aarch64 under QEMU.

With it:

- **A new vantage's map** counted its 5.5 M cells back to find that none was
  known: about 43 ms, and the worst frame of every stop. The counts are the
  block sizes; they are written directly.
- `-fno-math-errno -fno-trapping-math` for navcore: neither changes a result,
  and without them the loops above are not vectorised.
- Smaller, same answers: the bands' output vectors no longer share cache lines
  while they grow; depth to range is a table (1.18 -> 0.24 ms); the strobe
  gate's sum is in whole numbers (0.33 -> 0.09 ms).

| wobbling town, 225 frames, desktop, two rounds | before | after |
|---|---|---|
| run(), mean | 12.2 ms | **10.0 ms** |
| run(), worst frame | 59-87 ms | **21-22 ms** |
| map + plan, mean | 11.7 ms | 9.1 ms |

Instructions over the woodland flight, every thread, on the prototype of the
first two changes: 74.7 G -> 58.9 G (-21 %). Fingerprints unchanged on three
flights (`b4aad1ea620d2999` among them), and on aarch64 under QEMU
(`5a2d750462723f8c`, as on 2026-12-08).

**Around it, in `kestrel` itself:**

- **OpenCV's worker threads took the fly loop's real-time priority.** The pool
  is made by the first parallel call, and that was the fly loop's, just after
  it had raised itself: the map's heavy work then ran as flight control's
  equal. The pool is started first now (`cv_pool.hpp`).
- **The black box** wrote and fsynced to the SD card from the fly loop, once a
  second. It has its own thread; `log()` took 0.2 ms at worst with a disk that
  had stopped answering.
- **The road follower** ran on every frame of every flight (2.2 ms here); it
  runs for the mode that uses it. The corridor grid is updated and searched
  once per scan, not once per tick (0.5 ms, under the world model's lock).
- **The D435i has its own thread**, so a depth network or a detector no longer
  holds the obstacle ring back.
- The service sets the CPU governor to `performance`.

None of this has run on a Pi yet. **Do that first**: `voxnav_bench` at 6767f6c,
at `eeda389` and at the head, then `kestrel --perf 5`.

## What is left, in order

- **The VIO and the map take each other's cores**: OpenCV lets one parallel
  section run at a time, and whichever starts second runs on one thread. The
  map and planner took 7.4 ms with the VIO off and 9.1 with it on, so a pool of
  the map's own could win back 1.7 ms of the mean; the frame's p95 is the VIO's.
- **The planner** (5% of instructions) could evaluate primitives in
  parallel; small.
