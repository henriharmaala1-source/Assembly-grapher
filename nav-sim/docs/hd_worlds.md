# High-definition worlds: town and woodland

`navcore/voxel_world_hd.cpp`. Two worlds built at 0.125 m -- half the cell
of the forest and the maze -- with a MATERIAL on every voxel, so the
footage reads as a street and a wood rather than as blocks. The six older
worlds are untouched, bit for bit: every number measured on them stands.

## What is in them

**town** (96 x 96 m, 14 m high, ~140 MB): a residential grid. Asphalt
streets with dashed centre lines and zebra crossings; raised pavements and
kerbs. Detached houses -- brick or plaster, one or two storeys, gable roofs
in terracotta or slate with overhanging eaves, framed glass windows
recessed one voxel, a door, a chimney -- set back on lawns behind picket
fences and hedges, with a driveway or a garden path. Parked cars with glass
cabins and tyres. Street trees and garden trees with limbs. Lamp posts.
Wooden utility poles carrying three overhead wires along each street, and
service drops from the poles down to the houses' eaves.

**woodland** (80 x 80 m, 22 m high, ~150 MB): mixed wood on rolling ground
(about 1.7 m of relief). Spruce built in whorls of drooping branches with
needles on their outer parts and dead twigs low on the trunk; broadleaf
trees whose trunks fork into limbs that fork again into gappy canopies,
some with a low limb at head height; leaning birch. Saplings, bushes,
fallen logs with branch stubs, stumps and boulders. A stream between banks,
level water over a gravel bed; a dirt trail; grassy clearings. The floor is
moss, litter, grass, rock and dirt by place, with low bilberry and fern.

## Hard to map, on purpose

What a sensor gets is still geometry plus the texture byte the stereo model
matches on, and it follows what real stereo does: bark, leaves, litter and
brick are rich; **plaster walls and glossy car paint are poor; glass and
water are almost featureless.** In the demo's depth pane a plaster house
reads as grey ("no match") through most of its wall, and the windows not
at all -- as a D435i would. The wires are one voxel thick (12.5 cm, coarser
than a real wire, so conservative for collision) and overhead.

## Rendering

`renderFootage` colours a voxel by its material when the world has them:
a palette with per-voxel variation and sub-voxel grain; brick courses with
half-bond mortar, roof-tile courses, plank lines, birch flecks, at real
scale and fading out with range before they alias; glass and water
reflecting the sky, more at grazing angles; contact shading in corners; and
cast sun shadows (`FootageStyle::shadows`, on in `materialStyle()`).
960 x 540 renders in 90-260 ms on 4 cores. Worlds without materials render
exactly as before.

Two rendering faults were found by looking at the woodland and fixed:
the hit face was guessed from the nearest cell boundary, which picks a face
pointing INTO the solid near a voxel's edges (black specks, and black lines
across a terraced floor) -- it is now the nearest face whose neighbour on
the ray's side is empty; and the stream's surface followed its bed, leaving
a one-voxel step down the middle that caught the sky as a white line.

## Where they fly

- `kestrel bench --worlds town woodland` (bench, watch, evaluate, report:
  the window's world rows, off by default)
- `kestrel demo --world town|woodland`: the aircraft's own stack, as for
  the gallery (not in the tour)
- `kestrel sitl --world town|woodland`, `kestrel mission sim ... --world`
- `world_hd_check --shot PREFIX` (nav-sim tests): builds both, checks them,
  and writes street, junction, overhead, garden, trail, stream and canopy
  views -- the way to look at them without flying.

**Tested in depth: [hd_worlds_testing.md](hd_worlds_testing.md)** -- the
generator faults below, what stereo and the map make of each material, the
planners on 24 runs each, and the aircraft's own stack in SITL.

## Generator fixes from testing (2026-12-06)

A sweep of 40 seeds per world (spawn room, 3D reachability of the goal with
0.6 m of clearance, isolated voxels, overlaps, wire heights) and overhead
renders found:

- **Every town seed had the same street grid** -- the same junction to
  start at and the same 79 m route to the goal; only the houses varied.
  Street spacing and offset are now drawn per seed and per axis.
- **The town was sparse** (~10 houses): lots deeper than half a block let
  one side of a block take all of it, and lots stepped 3 m at a time past
  anything taken. Lots now fit two rows per block, and each block side is
  split evenly. Moving the streets off whole metres then exposed an
  off-by-one in the lot test (edges rounded outward into the pavement's
  margin), which refused nearly every lot.
- **Thin rods broke into floating fragments**: wires and dead twigs drawn at
  the minimum ball radius dropped cells on a diagonal (2-38 isolated voxels
  per world). Rods thinner than a cell are now drawn as connected lines.
- **The woodland trail was roofed with spruce** at flight height (whorls
  reach 2.75 m from a trunk kept 1.8 m away), and on 1 seed in 40 the goal
  sat inside a spruce. The trail is now cut back to 2.6 m over 2.1 m.
- **Street trees hung over the carriageway** to ~2 m; they are now lifted
  as real street trees are.

After the fixes: 0 of 80 seeds with an unreachable goal or no room at the
spawn, no floating fragments in the town, at most 2 lone leaf voxels in the
wood.

## First numbers (SUPERSEDED: measured on the generators before the fixes above)

`kestrel bench --worlds town woodland --seeds 101 104 --steps 3000`, truth
depth, four seeds per world. Raw: [hd_worlds_3000.txt](hd_worlds_3000.txt).

| planner | crashes | travel | net | cells | paired vs freeM: net x cells |
|---|---|---|---|---|---|
| random | 5 / 8 | 61.9 m | 18.3 m | 39 | -3946 +/- 1377 |
| freeM | **4 / 8** | 165.2 m | 32.2 m | 146 | -- |
| goal | 1 / 8 | 86.9 m | 46.0 m | 57 | -932 +/- 1776 |
| egoM | 2 / 8 (0 / 4 in town) | 172.5 m | 38.0 m | 180 | +3389 +/- 2167 |

- **These worlds bite where the older six do not.** freeM crashed in 1 of
  48 runs on the six worlds' seeds 101-108 (frontier_bench.md); here it
  crashed in 4 of 8. All four were into space its map had never seen.
- **What it hit** (the nearest true voxel at contact):
  - town 101: a white picket fence, 1.2 m up;
  - town 103: a pale PLASTER house wall at 5.6 m -- the featureless-wall
    failure, which stereo cannot see;
  - woodland 101: a broadleaf canopy's edge at 4.5 m;
  - woodland 102: spruce branches at 3.7 m.
  None was a wire.
- egoM leads freeM again (+3389 +/- 2167, 1.6 se on 8 pairs): consistent
  with frontier_bench.md, not resolved here.
- Four seeds per world is the minimum (CLAUDE.md); the crash column needs
  more before it says anything precise.

## How they are drawn (`nav-sim/film.hpp`)

The world stays 12.5 cm voxels. Two looks draw it for the views people watch,
in the same light: a south-west sun, sky light, haze, linear light, exposure
and a film curve.

| look | where | what is drawn | 640x360 on 4 cores |
|---|---|---|---|
| fast | the live window | the voxels: one ray to the face, one to the sun, corners shaded from the cells round them | 86-161 ms (the old one: 60-145 ms, before the aircraft was painted on) |
| film | `--video`, `--shot`, L in the live window | what the voxels stand for: the smooth surface through them, a ground without terraces, a leaf in every part of a leaf voxel, grass blades near by, cables at their real thickness, soft shadows | about 600 ms |

**Neither is an input.** The sensors, the planner and the collision test use
the voxels, so a run without a picture costs what it did. The vehicle
detectors were trained on `sim::renderFootage` and are still fed by it; the
maps from above, the downward camera and the stereo pair are untouched.

**The film look is held to the world it is a picture of** (`film_check`, ctest).
On a street and in a wood, 99 % of the surface points it draws lie in or
against a solid voxel and none is over two cells from one; 1.5-2.6 % of the
solid voxels a ray would meet are not drawn there (rounded edges, gaps between
leaves). The same call gives the same picture.

**Past the world's edge** fields, a tree line and clouds are painted. They are
scenery: nothing measures them and nothing can fly there.

**Spruce tops.** Until 2026-12-22 a spruce looked sawn off: `genWoodland` ran
the trunk at full width to the top, and the aircraft's sensors saw the same
stump. The trunk now keeps its full width for the lowest 35 % and tapers to
one cell at the tip. Nothing below 3.9 m changed and no other tree moved. The
planner benches were run again on both; the comparison is in
[hd_worlds_testing.md](hd_worlds_testing.md), part 5.
