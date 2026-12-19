# Frontier goals and EGO trajectories under freeM, and ArduPilot flying the legs

Three questions from the 2026-12 state check, each asked of the planner that
works (freeM, CLAUDE.md):

1. Does FUEL's "where next" -- the nearest reachable frontier -- help it?
2. Does an EGO-Planner-style smooth trajectory help it?
3. Would ArduPilot's own avoidance, given kestrel's depth as an obstacle
   ring, fly the legs better than the Pi does? (SITL, below.)

**Answers (2026-12-06):**

1. **No.** Leaning freeM toward the nearest frontier lost on every column,
   and EGO flying to frontiers crashed 6 times in 24 on fresh seeds.
2. **Yes -- the first change to freeM that beats it.** EGO-style trajectories
   along freeM's own direction (egoM): +67 +/- 18 cells, +37.0 +/- 13.5 m
   net, 0 crashes on fresh seeds, better in 20 of 24 pairs. The control
   says it is the trajectory, not just holding a heading. Not yet on stereo
   depth or the aircraft's stack.
3. **No.** In ArduCopter SITL, BendyRuler on kestrel's obstacle ring hit a
   wall in 8 of 8 runs, 7 on the first leg; the Pi flying the same legs
   made contact in 0 of 8.

## The bench arms (rl_env.hpp, BaselinePolicy; appended, so earlier rows are unchanged)

- **freeMF**: freeM leaning toward the nearest reachable frontier along the
  path to it (`navcore/frontier_goal.hpp`): score = freeM x (1 + 0.6 cos
  heading error), only among primitives that can stop inside their
  confirmed-free length. With no frontier it is freeM. 0.6 is hand-set.
- **egoF**: the EGO-style optimiser (`ego_planner.hpp`) flying to that
  frontier path's look-ahead point -- the FUEL pairing -- unknown as an
  obstacle.
- **egoM**: the EGO-style optimiser flying 7.5 m along freeM's own chosen
  direction, replanned every 5 steps, unknown as an obstacle.
- **freeMC**: the control for egoM -- freeM that COMMITS: freeM's
  direction every 5 steps, the admissible primitive closest to it in
  between. Designed after egoM's fresh-seed result, before running it.

All three advise through the same mask as every planner: the veto still
stands between them and a collision.

## Protocol

All six worlds, 3000 steps, truth depth, corefrac 0 -- the `ego_bench.md`
protocol. **Development seeds 101-104** were looked at while the frontier
code was debugged (below), so they are reported but are not the verdict.
**Fresh seeds 105-108** were run once, after the code was frozen, and nothing
was changed after seeing them. Four seeds per world per arm, 24 runs per arm.
Paired differences are per (world, seed), mean +/- standard error.
Raw: [frontier_dev_101_104.txt](frontier_dev_101_104.txt),
[frontier_heldout_105_108.txt](frontier_heldout_105_108.txt).

## Results

### Fresh seeds 105-108 -- the verdict

| arm | crashes | travel | net | cells | net x cells | paired vs freeM: net x cells | cells | net |
|---|---|---|---|---|---|---|---|---|
| freeM | 1 / 24 | 205.8 m | 31.2 m | 131 | 7147 | -- | -- | -- |
| freeMF | 4 / 24 | 177.8 m | 18.6 m | 124 | 3028 | -4119 +/- 2866 | -7 +/- 15 | -12.6 +/- 8.3 m |
| egoF | 6 / 24 | 115.0 m | 42.4 m | 70 | 7625 | +478 +/- 4776 | -60 +/- 26 | +11.2 +/- 17.2 m |
| **egoM** | **0 / 24** | 199.8 m | **68.2 m** | **198** | **16696** | **+9549 +/- 3798** | **+67 +/- 18** | **+37.0 +/- 13.5 m** |

egoM beat freeM on net x cells in 20 of 24 pairs (sign test p ~ 0.002).

The control, run afterwards on both seed sets
(raw: [frontier_freeMC_101_108.txt](frontier_freeMC_101_108.txt)):

| seeds | arm | crashes | net | cells | paired vs freeM: net x cells | cells | net |
|---|---|---|---|---|---|---|---|
| 105-108 | freeMC | 2 / 24 | 40.0 m | 137 | +1633 +/- 3153 | +7 +/- 21 | +8.8 +/- 9.9 m |
| 105-108 | egoM | 0 / 24 | 68.2 m | 198 | +9549 +/- 3798 | +67 +/- 18 | +37.0 +/- 13.5 m |
| 101-104 | freeMC | 2 / 24 | 26.3 m | 127 | -5887 +/- 2679 | -38 +/- 15 | -17.6 +/- 8.6 m |
| 101-104 | egoM | 2 / 24 | 77.2 m | 190 | +8471 +/- 5244 | +25 +/- 22 | +33.3 +/- 17.3 m |

Per world, fresh seeds (mean of 4; travel / net / cells / crashes):

| world | freeM | egoM |
|---|---|---|
| forest | 223 / 107.3 / 251 / 1 | 245 / 91.7 / 307 / 0 |
| maze | 231 / 23.3 / 132 / 0 | 180 / 21.9 / 126 / 0 |
| corridor | 206 / 28.3 / 130 / 0 | 210 / 57.5 / 195 / 0 |
| city | 106 / 5.2 / 6 / 0 | 95 / 27.5 / 29 / 0 |
| road | 206 / 10.8 / 126 / 0 | 234 / 174.6 / 265 / 0 |
| culdesac | 262 / 12.3 / 140 / 0 | 235 / 36.2 / 265 / 0 |

### Development seeds 101-104

| arm | crashes | travel | net | cells | paired vs freeM: net x cells |
|---|---|---|---|---|---|
| freeM | 0 / 24 | 235.2 m | 43.9 m | 165 | -- |
| freeMF, first version (bugs, below) | 4 / 24 | 175.9 m | 13.0 m | 111 | -9532 +/- 3943 |
| freeMF | 2 / 24 | 203.5 m | 23.9 m | 154 | -6868 +/- 3605 |
| egoF | 2 / 24 | 132.6 m | 53.6 m | 86 | +27 +/- 6484 |
| egoM | 2 / 24 | 199.3 m | 77.2 m | 190 | +8471 +/- 5244 |

## What it says

- **egoM is the first change to freeM that beats it, and it held on seeds
  nobody looked at.** +67 cells (3.7 se), +37 m net (2.7 se), +9549 net x
  cells (2.5 se), 0 crashes. Most of it is in the open worlds -- road
  (+164 m net), culdesac, corridor -- where freeM loops (6.6x) and egoM
  does not (2.9x). In the maze it is level or slightly worse.
- **Crashes are not resolved either way.** Across both seed sets egoM hit
  something 2 times in 48, freeM once. Four seeds per world cannot separate
  those.
- **It is not commitment.** egoM holds a direction for 0.5 s where freeM
  re-picks every step, so a committing freeM was the obvious alternative
  explanation. freeMC is no better than freeM on the fresh seeds (+1633 +/-
  3153) and worse on the development seeds (-5887 +/- 2679). What the
  optimiser adds is the TRAJECTORY: a collision-aware path to a point
  7.5 m out, unknown treated as a wall, followed by the primitive closest
  to it -- freeM's direction, flown with a plan instead of a step at a
  time. It is the candidate worth taking further (below).
- **Frontier goals do not help freeM, in either form.** freeMF loses on
  every column on both seed sets; egoF covers far less ground and crashed
  6 times in 24 on the fresh seeds. Leaning toward any destination trades
  confirmed-free length for direction -- the same failure every goal-
  leaning planner here has (ego_bench.md). FUEL's frontier choice assumes
  a planner that can safely fly to a point; under this tree's veto, with
  ~3.5 m of honest range, the point is mostly unknown space.
- **The bench is not the aircraft.** Everything here is projected onto the
  bench's ~210 primitives (ego_bench.md says why that is a limit on what
  EGO rows mean).

## Next, for egoM

1. **Stereo depth** (`--stereo`): truth depth is the generous case; the
   brake-mask runs showed stereo costs travel, not safety.
2. **More seeds on the crash column**: 2 in 48 against freeM's 1 in 48 is
   not resolved, and crashes are the failure this project scores.
3. **On the aircraft's stack**: the onboard module flies freeM-style legs
   (`navcore/voxel_planner.hpp`); egoM would sit there as a trajectory
   under the chosen bearing, then `kestrel sitl`.

## Frontier code: the bugs found on the development seeds

Each was found by tracing a run, and each is a comment in
`frontier_goal.cpp`:

1. path length measured in Dijkstra's penalised cost (5x near walls), not
   metres: a frontier 2.2 m away read as 9.5 m;
2. columns beside the aircraft read as unknown -- the camera's vertical
   field of view -- walling the search in;
3. a symmetric altitude band took in the map's floor cell (the map's grid
   is anchored at the spawn, not the world) whenever the aircraft dipped
   0.25 m: the frontier flickered with a 20 cm wobble and pinned the arm in
   a corner.

And one design change: the first version leaned over every admissible
primitive and crashed 4 times in 24; it now leans only among primitives
that can stop inside their confirmed-free length. It still lost.

## ArduPilot flying the legs (`kestrel sitl --oa`)

The Pi maps, sends its 72-bearing obstacle ring and picks each leg's
bearing; ArduPilot gets a position target 8 m along it and its own path
planner, BendyRuler, flies it (`sitl/kestrel_oa.parm`). Arm A is the Pi
flying the same legs itself. ArduCopter 4.7.2 SITL, the same parameters for
both arms, gallery and hall, seeds 101-104, 120 s, 424x240, a fresh SITL per
run. Raw: [sitl_oa_ab_4.7.2.csv](sitl_oa_ab_4.7.2.csv).

| pilot | contact | airborne | flown | net | cells | closest |
|---|---|---|---|---|---|---|
| **the Pi** | **0 / 8** | 120 s (all) | 40.5 m | 12.7 m | 38 | 0.36-0.79 m |
| ArduPilot (BendyRuler) | **8 / 8** | 16 s mean | 21.1 m | 9.2 m | 26 | 0.18-0.30 m |

- **ArduPilot hit a wall in every run, seven of the eight on its FIRST
  target**; one target was reached in 16. The Pi flew the whole two minutes
  every time. Metres before contact, paired: the Pi +19.4 +/- 4.3 m -- and
  the Pi's number is a lower bound, since it was never stopped.
- **Why**, from the logs and from how ArduPilot's avoidance is built:
  - its obstacle database is the proximity ring with a 10 s memory, and the
    ring is 87 degrees wide: whatever the camera is not pointing at is NO
    OBSTACLE to it -- unknown is free;
  - it flies at waypoint speed (2-3 m/s here) into space nobody has
    confirmed free, with no stopping-distance rule;
  - the Pi's veto checks the body's swept volume against a map that keeps
    unknown as unknown, and its legs are only as long as what it has seen.
- **The configuration is ArduPilot's documented one, adjusted only where
  the arm did not work at all** (GUID_OPTIONS 64, WP_YAW_BEHAVIOR 3 -- above)
  and margins cut to room size. Not tried, and each could narrow the gap:
  a lower waypoint speed (`WPNAV_SPEED`), larger margins, `OA_BR_LOOKAHEAD`
  (which a defaults file cannot set), shorter legs (`--oa-leg`). None would
  give BendyRuler a map that keeps unknown space unknown.
- **What it means for the aircraft:** keep ArduPilot's avoidance as the
  SECOND layer it already is (simple avoidance on the same obstacle ring,
  underneath the Pi's commands), not as the pilot. The Pi turning its voxel
  map into outlines for ArduPilot to plan around would hand the decision to
  the planner that measured worst here.

## The Pi's own pace

The Pi's 40.5 m in 120 s is move-stop-sense: it maps at each stop. That is
slow, and the bench says how much a smoother leg could add (egoM). Neither
result says anything yet about the real camera, which has not flown.
