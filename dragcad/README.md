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

Checked against known shapes. Drag area in mm²; the round shapes are compared with fine 2D OpenFOAM runs from `../speedshell`.

| Shape | Program | Reference | |
|---|---|---|---|
| Cube | 1750 | 1680 (Cd 1.05, textbook) | +4 % |
| Bar 40 × 10 × 200, 50 m/s | 2208 | about 2000 (Cd 1.0, textbook) | +10 % |
| Square bar 20 × 20 × 200, 50 m/s | 5151 | about 5600 (Cd 1.4, textbook) | −8 % |
| NACA 0015 wing, 60 × 240, 100 m/s | 219 (216 on Normal) | about 205 (flat plate and form factor) | +7 % |
| Motor pod | 68 | 60.8 | +12 % |
| Motor pod, first version | 78 | 72.7 | +7 % |
| Teardrop 2.5:1 | 283 | 252.5 | +12 % |
| Bullet 4.5:1 | 294 | 256.5 | +15 % |

With the air tilted 6° the same kind of wing (50 m/s) gave a lift area of 5400 against 5500 to 6000 from wing theory, and a drag area of 515 against roughly 400, so tilted wings read clearly high on the Quick grid.

All on the Quick grid unless noted. Example: a 200 mm body with two 30 × 8 mm bar arms gave 1652, and 328 with the bars turned into aerofoils.

- Slim shapes come out too high, so use the program to compare two shapes more than to predict an exact top speed.
- Blunt shapes shed whirls. The solver averages them, and the program says so when the number has not settled.
- The air is treated as turbulent from the nose. Small or slow parts can have less friction in reality.
- No propellers, and no squeezing of the air: above about 100 m/s real drag is a few percent higher.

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
