# Drag shaper

Free tool for small aircraft builders. List the parts that have to fit inside, set the limits and the speed, and it finds the round shape with the least drag in a few seconds. It also shows where the drag is and which part holds the shape back.

**Use it:** open `drag-shaper.html`. One file, nothing to install, works offline. Parts, limits and shapes stay on your computer.

- Limits: parts with a wall around them, a surface that may not move (motor can), longest, widest, no thin spike, tail printable without supports.
- Drag the points to change the shape by hand; the drag updates at once. "Compare from here" keeps the old shape as a dashed line.
- Export: STL (solid), outline CSV, saved job.

## How far to trust it

| Checked against OpenFOAM (k-omega SST, turbulent skin) | Result |
|---|---|
| Shapes where the air stays attached | within 7 % |
| 12 shapes of other sizes and speeds, not used for tuning | 3 to 6.5 % high, all 12 in the right order |
| Shapes where the air separates | up to 46 % too low; the page warns |
| Its best motor pod, re-run in OpenFOAM | 61.7 mm² (hand-tuned 71.0, ten-minute CFD search 60.7) |
| Its best round body, re-run in OpenFOAM | 291.0 mm² (hand-tuned 290.8, CFD search 280.9) |

One constant for friction and one for the wake position were tuned on half of the first 178 runs. OpenFOAM itself has not been checked against a wind tunnel here.

Not covered: arms, propeller wash, flying at an angle, cooling holes, square bodies, compressible air (above about 350 km/h). On the whole speed-shell drone the better pod cut total drag by 3.5 %, not the 15 % it saves on its own.

## Files

- `solver.js`: drag of one shape, about 3 ms (source-ring panels, momentum-integral boundary layer with Head entrainment and Ludwieg-Tillmann friction, Squire-Young wake)
- `optimiser.js`: shape family, limits and search (CMA-ES). `app.js`, `index.html`: the page. `node build.js` makes the single file.
- `check/`: `node check/test.js` (quick), `node check/page.js <folder>` (clicks through the page), `node check/compare.js` (against all CFD runs), `cfd.py`, `make_cases.py` (need OpenFOAM and `../speedshell`)
