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
(below).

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

## What is left, in order

- **The bearing table**: 31% of all work, ~4-5 ms of latency on four desktop
  cores. Exactly, it cannot get cheaper (an `atan2` and an `asin` per pixel).
  Inexactly it can: rebuild only when roll or pitch move more than ~0.05 deg
  -- below the camera IMU's own noise -- which turns a hover's
  rebuild-every-frame into one every few frames. Not bit-exact, so it wants
  an A/B of what the planner decides (four seeds), not this bench.
- **The planner** (5% of instructions) could evaluate primitives in
  parallel; small.
