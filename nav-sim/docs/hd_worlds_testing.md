# Testing the high-definition worlds: problems and revelations

2026-12-06. Town and woodland (`navcore/voxel_world_hd.cpp`, `hd_worlds.md`)
tested at four levels: the generators across seeds, what stereo and the
aircraft's map make of each material, the planners in the bench, and the
aircraft's own stack (kinematic, then ArduCopter 4.7.2 SITL). Every run
below is on the generators AFTER the fixes in part 1, except that fences
were still drawn with the window-frame material (fixed afterwards, part 4).

## 1. The generators: five faults, fixed

A 40-seed sweep per world -- room at the spawn, the goal reachable in 3D
with 0.6 m of clearance on a 0.5 m lattice, detached voxels, houses on
streets, wire heights -- and overhead renders. Raw:
[hd_generator_sweep.txt](hd_generator_sweep.txt) (after the fixes).

| fault | how it showed | fix |
|---|---|---|
| every town seed had the SAME street grid | path 79 m / straight 57 m on all 40 seeds | spacing and offset drawn per seed and axis |
| the town had ~10 houses, not ~45 | overhead render (the door-cell count that said 45 was wrong) | two rows of lots per block, sides split evenly; then an off-by-one in the lot test that fractional street positions exposed |
| wires and twigs broke into floating fragments | 2-38 isolated voxels per world | rods thinner than a cell drawn as connected lines |
| spruce roofed the woodland trail at flight height | 1 seed in 40 had its goal inside a spruce | trail cut back to 2.6 m over 2.1 m |
| street trees hung to ~2 m over the carriageway | 3000-5000 solid voxels over the road at 1.6-4 m | lifted, as real street trees are |

After: 0 of 80 seeds with an unreachable goal or no room at the spawn.

## 2. Perception: what the map knows

A camera configured as the aircraft's (848x480, 87 deg, 5 cm baseline) at
24 stops chosen 0.9-2.5 m from the nearest surface, holding three frames on
each of twelve headings, integrated into the aircraft's fine map (0.10 m).
Raw: [hd_percept_town.txt](hd_percept_town.txt),
[hd_percept_woodland.txt](hd_percept_woodland.txt).

**Stereo is right about what it can see, and silent about what it cannot.**

| material | pixels matched | overshoot past the surface |
|---|---|---|
| bark, leaves, brick, moss, roof, grass | 98-100% | ~0.35% |
| asphalt | 47% | 0.33% |
| door / wood | 64% / 84% | 0.35% |
| tyre | 31% | 0.4% |
| car paint | 3-4% | 0.4% |
| window frame | 2.8% | 0.4% |
| glass | 1.0% | 0.47% |
| plaster | 0.9% | 0.31% |
| road paint, water | 0.5% | 0.4-0.6% |

Overshoot -- depth beyond the true surface, which would carve free space
through it -- is ~0.35% for every material, glass and water included.

**REVELATION: the aircraft's map represents obstacles as UNKNOWN, almost
never as OCCUPIED.** After 864 frames the town map had 5 occupied cells and
the woodland 239, against ~10^6 and ~3x10^5 free. Its occupied marking only
reaches 2.24 m, and a featureless surface returns no depth at all, so the
space in front of a plaster wall is neither carved nor marked: it stays
unknown. How safe the aircraft is near such a wall is entirely how its veto
treats unknown at the edge of the body.

**Free space reaches into foliage, a little.** True solid voxels whose
centre lies in a map cell called FREE: 28 in the town (19 window frames),
130 in the woodland (90 spruce needles) -- about 0.04% of free cells. The
camera sees between needles and leaves.

## 3. The planners in the bench

Seeds 101-112, both worlds, 3000 steps, 24 runs per planner. Every
collision now says what it hit. Raw:
[hd_worlds_truth_101_112.txt](hd_worlds_truth_101_112.txt),
[hd_worlds_stereo_101_112.txt](hd_worlds_stereo_101_112.txt),
[hd_worlds_brake_101_112.txt](hd_worlds_brake_101_112.txt).

Truth depth:

| planner | crashes (town / wood) | travel | net | cells | vs freeM, net x cells |
|---|---|---|---|---|---|
| freeM | 5 (1 / 4) | 205.0 m | 44.2 m | 196 | -- |
| egoM | 9 (1 / 8) | 152.4 m | 42.8 m | 168 | +81 +/- 1962 |
| novelG | 3 (1 / 2) | 153.7 m | 44.9 m | 127 | -3180 +/- 811 |
| cover | 3 (0 / 3) | 160.3 m | 39.3 m | 127 | -2381 +/- 1616 |
| goal | 10 | 68.0 m | 35.9 m | 47 | -6081 +/- 1100 |
| random | 14 | 70.8 m | 24.4 m | 56 | -6886 +/- 1367 |

Stereo depth: freeM 4 / 24 (all wood), egoM 7 / 24 (all wood), egoM level
on net x cells (+35 +/- 1785). Brake mask: freeM 8 / 24, egoM 8 / 24.

- **REVELATION: the woodland reverses egoM.** On the six older worlds egoM
  beat freeM, 0 crashes in 24 on fresh seeds (frontier_bench.md). Here it
  crashed 8 times in 12 woodland runs against freeM's 4, and its edge on
  coverage is gone. Its woodland crashes were 3 dead twigs, a limb, 2
  spruce, 2 leaves: a smooth trajectory passes closer to things than
  maximising confirmed-free length does, and twigs are thin and mostly
  unknown to the map. The older forest has no twigs, so it could not show
  this. In the town -- no twigs -- the two do not differ.
- **Every crash, every planner, was into UNKNOWN**, and what was hit
  follows the planner: freeM only foliage (spruce, leaves); goal blank
  walls (plaster 3, brick 1) and foliage; random the GROUND (grass 9,
  asphalt 2 of its 11 town crashes) -- the forward camera never sees the
  ground under and just ahead of the aircraft, so descending moves fly into
  it.
- **The brake mask does not help here** (freeM 5 -> 8, within noise, not an
  improvement). On the older worlds it halved crashes; these are not
  stopping-distance crashes but the body's edge brushing foliage beside a
  confirmed-free centreline -- the corefrac question (below).
- **Stereo costs little**: freeM 4 against 5 on truth, and no town crashes
  at all for either planner even with walls and glass invisible.

**The corefrac test: how much of the body must be confirmed free.** freeM,
truth depth, the same 24 runs. Raw:
[hd_worlds_corefrac05.txt](hd_worlds_corefrac05.txt),
[hd_worlds_corefrac10.txt](hd_worlds_corefrac10.txt).

| corefrac | town: crashes / travel / cells | woodland: crashes / travel / cells |
|---|---|---|
| 0 (default) | 1 / 12, 263 m, 274 | 4 / 12, 147 m, 117 |
| 0.5 | 0 / 12, 130 m, **1** | **1 / 12**, 162 m, 101 |
| 1.0 | 0 / 12, 0 m, 1 | 0 / 12, 0 m, 1 |

- **REVELATION: no single setting works in both worlds.** In the wood,
  demanding half the body be confirmed free removes the foliage crashes
  (4 -> 1) for almost nothing (117 -> 101 cells). In the town it PARALYSES
  the aircraft: it never leaves its first cell, because in an open junction
  nothing around the body is ever confirmed free (sky, half-matched
  asphalt). At 1.0 nothing moves anywhere.
- So the foliage crashes ARE the body's edge in unknown space -- confirmed
  -- and the right amount of caution depends on the surroundings: the veto's
  attitude to unknown wants to follow how cluttered the place is, not be a
  constant. That is the next thing worth building and measuring.

## 4. The aircraft's own stack

**Kinematic** (`flight_show_check`, FLIGHT_WORLD=town|woodland, 848x480,
120 s, seeds 101-104; raw: [hd_flight_show_848.txt](hd_flight_show_848.txt)):
8 of 8 flown with no contact, 34-53 m and 21-28 legs each; closest
approach 0.38 m in the town, 0.56 m in the wood.

- **The 0.38 m was a picket fence**, passed 0.38 m above at 1.5 m. Fences
  were drawn with the window frames' material, which stereo matched 2.8% of
  the time -- a modelling error: slats against a lawn are edges, and stereo
  matches those. Fixed: `M_FENCE`, texture 0.50. (flight_show_check now
  reports what the closest approach was to.)

**REVELATION: at 424x240 the aircraft cannot leave a town junction.**
Seeds 101 and 102 at 424x240, kinematic and in ArduCopter SITL alike: 0
legs, STUCK after 43 s of scanning. Its map's honest range is ~1.9 m at that
resolution; in an open junction the only things in range are asphalt
(47% matched), road paint (0.5%) and sky -- nothing to confirm a leg on.
At 848x480 the same seeds fly (kinematic 34-47 m; SITL seed 101: 42.4 m,
22 legs, closest 0.65 m, no contact; seed 102: 40.2 m, 20 legs, closest
0.58 m, no contact -- SITL slowed to x0.2-0.24 of real time to render it). A car park or a plaza is the same
place to this camera.

**REVELATION: ArduPilot will not arm in the woodland.** Both SITL seeds
(424x240): 120 s of "Arm: Proximity 320 deg, 0.45m (want > 0.6m)". On the
ground the camera is low enough that the rolling ground at the edge of its
view (320 deg is the left edge of 87 deg) fills the obstacle ring at 0.45 m,
and ArduPilot's proximity pre-arm check refuses. On the real aircraft that
is no take-off from rough ground or undergrowth. Options, each a decision
for whoever flies it: take off from a clear patch; the companion holds the
obstacle ring back until airborne; returns below some height dropped from
the ring; or that arming check skipped.

**Followed up (2026-12-07): the ground hold.** The check has no
`ARMING_SKIPCHK` bit of its own -- it is filed under PARAMETERS, so skipping
it skips every parameter check -- and sending no ring at all is "PRX1: No
Data", which also refuses. So the companion keeps sending, with every bearing
"no reading", until armed and 1 m up (`onboard/include/prox_ground_hold.hpp`;
`kestrel sitl --prx-hold`, aircraft `--prx-ground-hold`; off by default).
Same two seeds, 424x240 (raw: [hd_prx_hold_sitl.txt](hd_prx_hold_sitl.txt)):
live ring, neither armed in 120 s; held, both armed and flew -- 28.1 m and 12
legs to a contact at 82 s (1.8 m up, 80 s after the hold had released: a
woodland crash at low resolution, not the hold), and 25.0 m, 15 legs, no
contact, closest 0.52 m. What it costs is ArduPilot's refusal to arm with
something within 0.6 m.

## 5. The spruce tops, old trees against new (2026-12-22)

Spruce trunks used to run at full width to a flat top; they now taper to one
cell. The change removes about 40-55k solid voxels a wood, none of them lower
than 3.88 m, and takes no random draw, so the rest of each wood is identical.
Everything measured in the woodland was run again on both generators with the
same seeds. The old arm reproduced the truth-depth rows recorded above, 72 of
72. Raw: [hd_spruce_tops_ab.txt](hd_spruce_tops_ab.txt).

| woodland | runs | crashes old -> new | travel, paired | cells, paired |
|---|---|---|---|---|
| freeM, truth, seeds 101-112 | 12 | 4 -> 8 | -4.2 +/- 24.2 m | +9.8 +/- 21.7 |
| **freeM, truth, seeds 113-136** | 24 | **10 -> 10** | +0.2 +/- 12.1 m | +3.6 +/- 14.9 |
| egoM, truth | 12 | 8 -> 9 | -9.2 +/- 9.2 m | -5.3 +/- 5.3 |
| random / goal / novelG / cover | 12 each | 3 / 6 / 2 / 3, unchanged | within noise | within noise |
| freeM, stereo, seeds 101-112 | 12 | 4 -> 2 | -36.0 +/- 31.7 m | -59.2 +/- 19.5 |
| **freeM, stereo, seeds 113-136** | 24 | **12 -> 9** | +0.2 +/- 20.8 m | -6.5 +/- 22.0 |
| egoM, stereo | 12 | 7 -> 5 | +5.1 +/- 26.8 m | +13.2 +/- 24.5 |
| freeM / egoM, brake mask | 12 each | 5 -> 5 / 7 -> 6 | within noise | within noise |
| freeM, corefrac 0.5 | 12 | 1 -> 3 | -17.4 +/- 9.1 m | -4.8 +/- 6.8 |
| freeM, backup 0.5 | 12 | 4 -> 1 | +13.0 +/- 14.7 m | -12.5 +/- 16.4 |

- **freeM's 4 -> 8 did not repeat.** All four changes went the wrong way
  (p = 0.12), so it got 24 fresh seeds: 10 -> 10. Pooled over 36, 14 -> 18
  (p = 0.22), and 17 flights are identical in every column. No effect was
  found; an effect of a few crashes in 36 could not have been seen.
- **Stereo freeM's drop in coverage did not repeat either.** It was the one
  comparison of about forty to stand out, so it got the same 24 fresh seeds:
  -6.5 +/- 22.0 cells. Pooled over 36: -24.1 +/- 16.4 cells, crashes 16 -> 11
  (p = 0.33). On stereo no flight came out the same on both generators,
  against 17 of 36 on truth depth, so there is more noise to see through.
- The generator sweep (40 seeds) is the same: every goal reachable, the same
  stray voxels. So is perception on seed 3: 1.060 % -> 1.053 % of the map's
  FREE cells truly solid.
- `flight_show_check`, seeds 101-104: no contact in any of the 8. On the new
  trees seed 103 stopped after 65 s, STUCK and clear of everything.

**The downward VIO**, 40 m up over the region world, seeds 1-4 (its forests
grow the same spruces). Error back at the spot, and the mean over the trip;
the differences are paired, new minus old. Raw:
[downvio_bench_40m_spruce_tops_ab.csv](downvio_bench_40m_spruce_tops_ab.csv).

| flight | method | end, old -> new | difference | mean, difference |
|---|---|---|---|---|
| real sensors, wind 5 | plane + compass | 4.35 -> 4.50 m | +0.14 +/- 0.10 | -0.02 +/- 0.12 |
| | plane + compass + IMU | 4.36 -> 4.50 m | +0.13 +/- 0.11 | -0.02 +/- 0.12 |
| | fused + compass | 7.59 -> 7.72 m | +0.14 +/- 0.42 | +0.11 +/- 0.28 |
| real IMU, turns at speed | + mid-trip place fixes | 2.03 -> 2.09 m | +0.06 +/- 0.55 | +0.07 +/- 0.23 |
| the same, 30 s blind | plane + compass + IMU | 19.09 -> 19.00 m | -0.09 +/- 0.97 | +0.06 +/- 0.57 |
| | + mid-trip place fixes | 1.87 -> 2.19 m | +0.32 +/- 0.40 | +0.04 +/- 0.74 |
| ideal sensors | plane + compass | 6.90 -> 6.51 m | -0.39 +/- 0.30 | -0.14 +/- 0.11 |
| | fused, no compass | 7.59 -> 7.04 m | -0.55 +/- 0.23 | -0.38 +/- 0.09 |

- **No change that matters.** Sixteen arms were compared. One stands out,
  fused without the compass on ideal sensors, better by 0.38 m; the same arm
  on real sensors went the other way (+0.49 +/- 0.32), so nothing is claimed.
- The old arm reproduced every row recorded here before, 56 of 56; the
  other 8 are two methods that had no recorded row for this flight.

So the older woodland numbers in this directory still stand for comparing
planners, but they were measured on the old trees, and a single flight from
them will not always reproduce.

## 6. Still to note

- Service drops sag to 3.06 m over gardens on 28 of 40 town seeds -- real
  (they land on a one-storey eave), and inside the band the aircraft flies.
  No crash into a wire has been recorded in any run.
- Four seeds per world per arm is the minimum (CLAUDE.md); the crash
  columns are counts of 1-14 in 24 and differences of 2-3 are noise.

## 7. Scored on the real surface (2026-12-23)

**Every crash count above is too low.** The bench measured clearance to the
centres of cells, and only where a step ended. Seeds 101-112, both worlds, truth
depth, 3000 steps, contact now judged on the cells' surfaces along the whole
step. Raw: [hd_worlds_exact_101_112.txt](hd_worlds_exact_101_112.txt).

| planner | touched (town / wood) | the ground | travel | net | cells | net x cells |
|---|---|---|---|---|---|---|
| freeM | 16 / 24 (5 / 11) | 3 | 137.8 m | 37.3 m | 142 | 6337 |
| egoM | 16 (4 / 12) | 3 | 101.7 m | 34.3 m | 118 | 5866 |
| cover | 12 (4 / 8) | 2 | 111.6 m | 36.9 m | 91 | 4564 |
| novelG | 12 (4 / 8) | 2 | 117.5 m | 39.0 m | 105 | 4508 |
| goal | 20 (10 / 10) | 3 | 35.9 m | 25.9 m | 35 | 1773 |
| random | 20 (12 / 8) | 14 | 48.2 m | 18.6 m | 38 | 839 |

- **Every contact is a graze of the planner's 0.6 m**: 4 cm into it at the
  deepest. The airframe is 0.3 m. An episode ends there, so this says how often
  the promised room was not kept, not how often an aircraft would have broken.
- freeM still touches foliage above all: leaves 8, conifer 5, bark 2, brick 1.
- **"Every crash was into UNKNOWN" (part 3) is withdrawn.** The bench asked the
  map about the cell under the aircraft's centre. Asked about what was touched,
  11 of the 96 were already mapped (bark 4, conifer 2, hedge 2, leaves, metal and
  dirt 1 each). With the veto on that should not happen; not traced.
