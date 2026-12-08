# A stop in confirmed-free air (SUPER-style) -- and the inflated layer

2026-12-08. The research pitch's #1: SUPER (Ren et al., Science Robotics
2025) flies into unknown space for speed but only while a stop inside
KNOWN-FREE space stays available. Tested on freeM in the HD worlds, with the
inflated collision layer (ROG-Map's idea) built alongside. Raw:
[backup_bench_raw.txt](backup_bench_raw.txt); the baseline is
[hd_worlds_truth_101_112.txt](hd_worlds_truth_101_112.txt), reproduced
exactly on seeds 101-104 before the arms ran.

## The rule

`EnvConfig::backupCore` (bench `--backup CORE`; the window's bench "Stop
path"): a primitive is admissible only if, from the start through the next
replan point and on for the braking distance at its OWN speed
(`v*reactS + v^2/(2*decel)`), every sample's body has no occupied cell and a
CORE of `backupCore x robotR` confirmed FREE. Past the braking distance the
primitive may run into unknown as before. Variants: the core as a ball
(`--backup-ball`) or a disc at the body's height (default); demanded only
near occupied cells (`--backup-near M`) or only where the camera sees clutter
(`--backup-clutter F`: that fraction of the pixels within 10 deg of the
horizon return something nearer than 3 m).

## Result: it does not win, and the sensor is why

freeM, truth depth, 3000 steps; crashes per world, 12 seeds unless stated.

| arm | town | woodland | travel |
|---|---|---|---|
| freeM (baseline) | 1 / 12 | 4 / 12 | town ~270 m, wood ~100-150 m |
| ball 0.5 | FROZEN (net 0.2 m, 1 cell) | -- | -- |
| disc 0.5, everywhere | FROZEN | 4 / 12 | wood lower |
| disc 0.5, near occupied (1.5 m) | 0 / 4, half the travel | 2 / 4 | lower |
| disc 0.5, in clutter (0.15) | 1 / 12, travel 16-162 m | **5 / 12** | far lower |
| disc 1.0 (the whole body) | -- | 0 / 12, **0 m flown** | none |

No setting reduces crashes while still flying.

- **A ball freezes it wherever there is sky.** Close to the aircraft a
  ball's top and bottom are outside a forward camera's vertical field of
  view (+-28 deg at 424x240: 0.3 m above a point 0.4 m ahead is 37 deg off
  axis), and open sky returns nothing for a ray to carve with. Unknown is
  not free -- so it is never confirmed.
- **A disc at the body's height freezes it in the open too.** With no
  surface within the camera's range at body height, no ray passes through
  that air with a return behind it: nothing confirms it. The town's
  junctions are exactly that.
- **Gating by clutter does not help.** By the map ("occupied within 1.5 m")
  it rarely fires in the woodland, whose foliage the map holds as UNKNOWN,
  almost never occupied (hd_worlds_testing.md part 2); by the camera it
  fires, but a core of half the body does not cover the band where the
  crashes are -- the body's OUTER 0.3-0.6 m brushing leaves beside a
  confirmed-free centre.
- **Covering that band (disc 1.0) stops the aircraft outright**: the outer
  edge of the body beside the camera is never in view.

SUPER does this with a 360-degree LiDAR seeing 70 m: its "known free" is
dense. A forward stereo camera's is not, and demanding it is demanding
paralysis. The woodland's foliage crashes want something that SEES the edge
of the body (a wider camera, a second one, or the learned-depth channel of
pitch #2), not a stricter veto over what one camera cannot see.

The rule stays in the bench, off by default, so these numbers can be
reproduced.

## What did come out of it: the inflated layer (on, exact)

`VoxelMap` keeps, per 8-cell block aligned to the WORLD, counts of occupied
cells and of cells not confirmed free -- incrementally, in every writer
(init, imprint, seedFree, import, both integrators -- atomically in the
banded one -- and recentre, which touches only the slabs that scroll in and
out). `sphereClear` answers "clear" from at most 27 blocks when no block under
the ball holds an occupied cell (and, with a core, no block under the core a
non-free one); every other case is the cell scan, so the answer cannot
change.

- `test/inflated_layer_check`: through a randomised life of a map on both HD
  worlds (stereo frames serial and banded, recentres of a cell and of tens of
  metres, seedFree, imprint), after every operation the counts equal a
  recount and 186,000 balls (radii 0.3-1.1 m, cores 0 / 0.5 / 1, centres
  across the window's edges) agree with the cell scan. Broken on purpose --
  one writer's upkeep dropped -- it fails on the first banded frame.
- **The planner on a scanned town map: 13.0 ms -> 0.46 ms (x28; x44 on a
  quiet machine), every primitive's evaluation identical.**
