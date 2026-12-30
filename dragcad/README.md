# Drag CAD

A Windows program for drawing a shape and testing it in a real CFD solver. One exe, nothing else to install.

![Drag CAD](screenshot.png)

1. **Draw**: pick Bar, Tube or Aerofoil, drag the outline, move the mouse to pull it out, click. Point at a flat face to draw on that face. Round body adds a streamlined body. STL files can be imported.
2. **Change**: drag the arrows or type numbers. Taper, sweep, twist, mirror, move and rotate work on every part.
3. **Turn into aerofoil**: select a bar, press the button, pick one, press Apply.
   - *Same thickness, best length*: keeps the height of the bar.
   - *Same outside size*: the aerofoil fills the same box.
   - *Fit around this bar*: the bar still fits inside, with the wall you choose. Good for a fairing over a carbon arm.

   The nose is turned into the wind for you. You see the new outline, a drag estimate and the stiffness against the old bar. "Back to bar" undoes it later.
4. **Run CFD**: one to five minutes on the Quick grid with four cores, faster with left-right and up-down symmetry. Gives drag area, force, power, pressure and friction, drag per part, colour maps on the skin and air speed in a slice.

The drag number beside a part while you draw is a textbook formula. The CFD run is the real test.

## How far to trust it

Checked against other codes, formulas and one tow-tank model. Drag area in mm², Quick grid unless noted.

| Shape | Program | Reference | |
|---|---|---|---|
| Aerofoil arm, 32 × 8 × 200, 30 m/s | 214 (Normal 206) | 209, XFOIL | +2 % |
| Same arm, 50 m/s | 186 | 171, XFOIL | +9 % |
| NACA 0015 wing, 60 × 240, 100 m/s | 220 | 209, XFOIL | +6 % |
| DARPA SUBOFF hull, 4.36 m, Reynolds 12 million | 18460 (Normal 18610) | about 18820, tow tank (*) | −2 % |
| Motor pod, 180 m/s | 68 | 60.8, fine 2D OpenFOAM | +12 % |
| Teardrop 2.5:1 | 283 | 252.5, fine 2D OpenFOAM | +12 % |
| Bullet 4.5:1 | 294 | 256.5, fine 2D OpenFOAM | +15 % |
| Bar 40 × 10 × 200, 30 m/s | 2311 | about 2000, textbook | +16 % |
| Cube 40, 30 m/s | 1812 | 1680, textbook | +8 % |

XFOIL is a separate aerofoil code from MIT, run with the air tripped to turbulent near the nose. (*) The tow-tank value (87.4 N at 3.05 m/s in water) is from memory and still has to be checked against the report. The usual hull formula (ITTC 1957 line with a form factor) gives 18640.

- **Smooth or rough skin**: the program treats the air as turbulent from the nose. A very smooth aerofoil can have much less drag: XFOIL gives the wing above 113 instead of 209. Small arms gain less, and thick ones can even lose: the arm at 30 m/s goes from 209 to 294. Printed parts lie somewhere in between.
- **Total against split**: the total is better than the split. On the wing, pressure reads too high and friction too low, and they partly cancel.
- **Comparing shapes** is safer than reading one number. Do not trust differences under about 10 %.
- **Tilted wings** (6°) gave about 20 % too much drag and 10 % too little lift, with an earlier version of the skin grid.
- **Blunt shapes** shed whirls. The solver averages them, and the program says so when the number has not settled.
- **Not included**: propellers, and squeezing of the air: above about 100 m/s real drag is a few percent higher.
- The Fine grid has not been tested.

Example: a 200 mm body with two 30 × 8 mm bar arms at 50 m/s gave 1594, and 233 with the bars turned into aerofoils. Of that, the two arms are 116; XFOIL gives about 121 for the length outside the body.

## How it is built

| Folder | What |
|---|---|
| `web/src` | The CAD window (three.js). `shape.js` geometry and aerofoils, `quick.js` instant estimates, `app.js` everything on screen. |
| `foam` | Writes the mesh and solver files, runs the programs, reads the results. |
| `minimpi` | Small replacement for Microsoft MPI using shared memory, so the solver runs on all cores without an installer or a firewall question. |
| `main.go` | Local server on 127.0.0.1 with a random key per start, shown in a WebView2 window or the normal browser. |
| `cmd/try` | Runs known shapes from the command line. |

`./build.sh <OpenFOAM Windows bin folder> <OpenFOAM source folder> <folder with mpi.h>` makes `dist/DragCAD.exe`. It cross-compiles from Linux. The inputs are:

- OpenFOAM v2512 for Windows (`OpenFOAM-v2512-windows-mingw.exe`, unpack with 7z) and the v2512 source from [openfoam.com](https://www.openfoam.com/download)
- `mpi.h` from Microsoft MPI (for example the conda-forge package `msmpi`)
- `npm i three@0.180 esbuild` in `web/`

Tests: `node web/test.mjs` (geometry), `go run ./cmd/try cube 0` (solver).

Drawings, the unpacked solver and the last run are kept in `%LOCALAPPDATA%\DragCAD`. Delete that folder to remove everything.

## Licences

The exe carries unmodified programs from [OpenFOAM v2512](https://www.openfoam.com) by OpenCFD Ltd, under GPL v3. Only debug symbols were removed. Source: <https://dl.openfoam.com/source/v2512/>. The licence text is unpacked with the solver as `COPYING-OpenFOAM.txt`. OpenFOAM is a registered trademark of OpenCFD Ltd, who neither made nor endorse this program. three.js, go-webview2 and xz are under MIT and BSD licences.
