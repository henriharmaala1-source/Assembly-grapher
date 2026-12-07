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

Instruction counts (callgrind, deterministic): being measured.

## What is left, in order

- **The map's integration** is now the largest serial cost (~3.5 M DDA steps
  per still frame). It is not trivially parallel: log-odds updates clamp, so
  a cell's result depends on the order of its hits and misses. It can be
  split exactly by contiguous ROW BANDS -- serial order is then band 0's rays,
  then band 1's -- if each band records its per-cell operations and they are
  applied in band order; on a 5.5 M-cell map that is ~22 MB of private state
  per thread, so measure on the Pi before building it.
- **The bearing table** still costs ~4-5 ms of a desktop core per still
  frame, split across cores. Exactly, it cannot get cheaper (an `atan2` and an
  `asin` per pixel). Inexactly it can: rebuild only when roll or pitch move
  more than ~0.05 deg -- below the camera IMU's own noise, but not bit-exact,
  so it wants an A/B on the planner bench, not this one.
- **The planner** (5% of instructions) could evaluate primitives in
  parallel; small.
