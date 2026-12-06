# Frontier goals and EGO trajectories under freeM, and ArduPilot flying the legs

**IN PROGRESS.** Development-seed results only; the fresh-seed (105-108) bench
and the SITL A/B are running and will be added here.

## The bench arms (rl_env.hpp, BaselinePolicy)

- **freeMF**: freeM leaning toward the nearest reachable frontier
  (`navcore/frontier_goal.hpp`, FUEL's "where next"), only among
  primitives that can stop inside what they have seen.
- **egoF**: the EGO-style optimiser flying to that frontier path; unknown
  is an obstacle.
- **egoM**: the EGO-style optimiser flying along freeM's own direction;
  unknown is an obstacle.

## Development seeds (101-104), all six worlds, 3000 steps, truth depth

These seeds were looked at while three bugs in the frontier code were found
and fixed. They are NOT the verdict: fresh seeds 105-108 are.

| arm | crashes | travel | net | cells | paired vs freeM: net x cells |
|---|---|---|---|---|---|
| freeM | 0 / 24 | 235.2 m | 43.9 m | 165 | -- |
| freeMF (first version, bugs) | 4 / 24 | 175.9 m | 13.0 m | 111 | -9532 +/- 3943 |
| freeMF | 2 / 24 | 203.5 m | 23.9 m | 154 | -6868 +/- 3605 |
| egoF | 2 / 24 | 132.6 m | 53.6 m | 86 | +27 +/- 6484 |
| egoM | 2 / 24 | 199.3 m | 77.2 m | 190 | +8471 +/- 5244 |

The three frontier bugs, each found by tracing a run:

1. path length measured in Dijkstra's penalised cost, not metres;
2. columns beside the aircraft read as unknown (the camera's vertical
   field of view), walling the search in;
3. a symmetric altitude band took in the map's floor cell whenever the
   aircraft dipped 0.25 m, so the frontier flickered with a 20 cm wobble.

And one design change: the first version leaned over every admissible
primitive and crashed 4 times in 24; it now leans only among primitives
that can stop inside their confirmed-free length.
