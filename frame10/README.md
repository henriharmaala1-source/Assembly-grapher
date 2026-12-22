# 10" frames for 3115 900KV motors and 3 kg payload

| Frame | What it is | Status |
|---|---|---|
| **MK4 light** (`cad/mk4_light/`) | Real MK4 V2 plates, new 8 mm arms, no braces | Lightest. Built from the real MK4 STEP |
| **MK4 100 Hz** (`cad/mk4_100hz/`) | MK4 hole pattern, sandwich arms, widened 3 mm plates, no braces | Stiff version, 333 g before standoffs and screws |
| Sandwich-arm frame (`cad/mk4_modified/`) | 1.5 mm carbon skins on a printed core, own plates | Stiffest, 472 g. **Its plates do not match a real MK4**: they were drawn before the STEP was found |
| Printed frame (`cad/p10_printed/`) | PP-CF, all parts fit a Bambu P2S | 429 g |

Everything here is simulation. Nothing has been tested on hardware.

## MK4 light: real plates, 8 mm arms, no braces

Lower, belly and top plate are the original outlines and holes at 3 mm (top plate 200.3 x 40.5 mm). Camera, chin and tail plates and all 8 standoffs stay where they were. Only the arms are new.

| | Stock MK4 with braces | Stock, braces removed | **MK4 light** |
|---|---|---|---|
| Carbon, all plates 3 mm, arms 8 mm | 233 g | 219 g | 234 g |
| First natural frequency | 36 Hz | 35 Hz | 42 Hz |
| Arm-tip bend at full thrust | 3.6 mm | 3.7 mm | 2.6 mm |
| Sideways bend, 200 N side hit | 4.6 mm | **10.2 mm** | 5.3 mm |
| Safety factor, full thrust | 7.9 | 7.8 | 12 |
| Safety factor, 200 N landing on one arm | 2.4 | 2.5 | 2.7 |
| Safety factor, 200 N side hit | 2.8 | 2.8 | 3.2 |
| Gyro shake near hover, 3 kg / empty | 18 / 99 °/s | 12 / - | 9 / 100 °/s |
| Worst gyro shake to 2x hover thrust, 3 kg | 61 °/s | 67 °/s | 24 °/s |

- **What the braces do:** nothing for up-down bending, but they halve sideways flex. The new arm replaces that with width: 17 mm at the root to 11.5 mm at the motor, flared to 21 mm around the two root bolts.
- **Motor spacing is 332.1 x 268.2 mm (427 mm diagonal, the RJX listing).** The STEP has 346.7 x 277.0 mm (443.8 mm). Keeping that spacing gives 40 Hz, 2.9 mm and 5.8 mm sideways: set `M='stock'` in `mk4real.py`.
- **A third bolt on plate ears was tried and dropped:** +10 g for 0.2 mm less sideways bend.
- **8 mm sheet:** 4 arms in 215 x 119 mm. **3 mm sheet:** all plates in 266 x 98 mm. 3 mm gaps, arms parallel to the weave.
- One arm part for all corners: flip it over for front-left and rear-right.
- **Longer screws than stock**, because the arms are 8 mm: M3x20 through belly, arm and lower plate into the four middle standoffs, M3x14 into the four press nuts, M3x12 at the motors (check thread depth). The brace screws and nuts go away.
- Run RPM filtering. Empty hover (86 Hz) lands on arm modes, as on the stock frame.
- Every 0.1 mm matters at the root holes: 3.3 mm of carbon is left beside them.

![light](fig/cad_mk4_light.png)
![nest](fig/nesting_mk4_light.png)

## MK4 100 Hz: sandwich arms on the MK4 hole pattern

| | Stock MK4 with braces | MK4 light | **MK4 100 Hz** |
|---|---|---|---|
| Carbon + printed parts | 233 g | 234 g | 333 g |
| First natural frequency | 36 Hz | 42 Hz | **102 Hz** |
| Arm-tip bend at full thrust | 3.6 mm | 2.6 mm | 0.33 mm |
| Sideways bend, 200 N side hit | 4.6 mm | 5.3 mm | 2.3 mm |
| Safety factor, 200 N landing / side hit | 2.4 / 2.8 | 2.7 / 3.2 | 5.5 / 4.9 |
| Gyro shake near hover, 3 kg / empty | 18 / 99 °/s | 9 / 100 °/s | 15 / 2 °/s |
| Worst gyro shake to 2x hover thrust, 3 kg | 61 °/s | 24 °/s | 63 °/s |

Sensitivity of the first mode: finer mesh 102 Hz, smaller bolt clamp area 101 Hz, printed parts 30 % softer than assumed 95 Hz.

- **Arms:** 20 mm thick. Two 1.5 mm carbon skins bonded to a hollow printed core (17 mm, 1.8 mm walls), 26 to 22 mm wide.
- **Plates:** lower and belly plate keep every original hole but are widened to 60 mm between the arms and get four ears for a third bolt per arm. Top plate is the original. Four press-nut holes at the arm roots become 3.2 mm holes for nyloc nuts.
- **Hub spacer:** printed, fills the gap between the plates and makes the hub a closed box. Bond or screw it to both plates: without it the first mode drops by about 9 Hz.
- **Cutting:** 8 skins in 252 x 216 mm of 1.5 mm sheet, three plates in 299 x 139 mm of 3 mm sheet.
- **Printing:** PETG-CF or PA-CF, 100 % solid. Not PP-CF: epoxy does not hold on it. Four cores (206 mm long) and one spacer fit the P2S.
- **Assembly:** sand and degrease, bond with epoxy, clamp with the two M3x25 through each arm. 3x5 mm sleeves, 17 mm long, in the root and motor holes. M3x30 from below into the four middle standoffs, 8x M3x35 + nyloc for the other arm bolts, M3x25 at the motors (check thread depth).
- The glue line sees about 3 MPa in a 200 N landing; epoxy on sanded PETG-CF is good for roughly 5-8 MPa.
- Belly sits 12 mm lower than on the 8 mm version, and the payload hangs from the four outer arm bolts.
- Prop rotation crosses the arm modes (102-173 Hz) from just below loaded hover upwards: keep RPM filtering on.

![100](fig/cad_mk4_100hz.png)
![100 exploded](fig/cad_mk4_100hz_exploded.png)
![100 nest](fig/nesting_mk4_100hz.png)

## Sandwich-arm and printed frames

| | Sandwich-arm frame | Printed frame |
|---|---|---|
| Frame mass, no screws | 472 g | 429 g |
| First natural frequency | 131 Hz | 140 Hz |
| Arm-tip deflection at full thrust | 0.24 mm | 0.26 mm |
| Safety factor, full thrust | 22 | 16 |
| Safety factor, 200 N landing hit on one arm tip | 4.4 | 4.5 (washers), 5.0 (arm) |
| Safety factor, 200 N side hit at motor | 5.5 | 3.6 |
| Gyro shake near hover, 3 kg payload | 18 °/s | 36 °/s |
| Worst gyro shake, up to 2x hover thrust | 25 °/s | **157 °/s** |
| Worst gyro shake, whole throttle range | 86 °/s | 157 °/s |

"Near hover" is +-10 % around 136 Hz (8 200 rpm). Shake is for 5 g mm residual imbalance on every rotor and 2 % damping, before any gyro filter; it scales linearly with imbalance.

![response](fig/response.png)

## What to know before building

- **The printed frame needs RPM filtering.** Between hover and 2x hover thrust the props cross its arm modes at 140-180 Hz. Use bidirectional DShot with the RPM filter, and balance the props. 
- **The printed frame needs 12 mm washers** on all 16 arm bolts. With 7 mm washers the safety factor in the 200 N landing drops from 4.5 to 1.3.
- **Heat is the printed frame's weak point.** With the material 40 % softer (assumed for a hot frame) the first mode falls to 108 Hz and hover shake rises to 122 °/s. PP also creeps, so every clamped screw runs through a metal sleeve.

## Printed frame (`cad/p10_printed/`)

270 x 270 mm motor spacing. 4 arms, bottom plate with shear webs, top plate. Largest part 169 mm, so each fits the P2S.

- **Arms (x4):** flat side down, long axis along X or Y. 4 walls (1.8 mm), 8 top and 8 bottom layers at 0.2 mm, 6 % infill. Leave solid infill at the default 45°: that puts the skins at ±45° to the arm and raises twist stiffness at no mass.
- **Plates:** 100 % solid, body axes along X/Y, solid infill at 45° so fibres follow the arms. Bottom plate prints webs up, no supports.
- **Material:** Kratir PP-CF, 260 °C nozzle (240-270), 60 °C bed, dry 6-8 h at 60 °C. Hardened nozzle; PP needs a PP-specific adhesive or tape.
- **Screws:** 16x M3x50 + nyloc + 12 mm washers both sides, 16x M3x30 motor screws, 3x5 mm aluminium sleeves in all of them, 4x M3 inserts in the web posts. Steel hardware adds roughly 80 g.
- **Battery** sits on two pads at x = ±53 mm, over the webs, not on the middle of the plate. This halves the hover shake.
- **Payload** hangs from the 8 outer arm bolts, not from the plate.

## Sandwich-arm frame (`cad/mk4_modified/`)

MK4 motor positions (268.18 x 332.07 mm), its own 3 mm plates. Each arm is a 20 mm sandwich: two 1.5 mm carbon skins on a hollow printed core. A printed spacer fills the hub.

- **Sheet 1:** 300 x 400 x 1.5 mm: 8 identical arm skins, top plate, 3 spare skins (`nest_1.5mm_300x400.dxf`).
- **Sheet 2:** 300 x 200 x 3 mm: bottom and mid plate (`nest_3mm_300x200.dxf`). Cutting these at 45° to the weave gives 144 instead of 131 Hz but no less gyro shake, and needs a 323 x 165 mm blank.
- **Core and hub spacer:** print in PETG-CF or similar, 100 % solid (walls are 1.8 / 1.6 mm). **Not in PP-CF:** epoxy does not hold on PP.
- **Assembly:** sand, bond skins to core with epoxy, M3 through the two mid-arm holes. 12x M3x30 arm bolts, 16x M3x25 motor screws through the whole arm, 5 mm sleeves in both.
- Countersink the FC and inner standoff screws from below: they sit over the arm roots.

![mk4](fig/cad_mk4s.png)
![printed](fig/cad_p10.png)

## Inputs

| Input | Value | Source |
|---|---|---|
| Kratir PP-CF along / across layers | flexural E 10.3 / 1.04 GPa, tensile 81.8 / 17.4 MPa | reseller listing (3dgbire), via search; datasheet not opened |
| PP-CF shear modulus and strength, ±45° strength | 0.6 GPa, 12 MPa, 28 MPa | **assumed** |
| MK4 plates 3 mm, arms 8 mm | | given |
| MK4 motor spacing | 268.18 x 332.07 mm | seller listings |
| MK4 geometry | STEP in `mk4_source/` | copied from `frames/mark4-v2-10` on the `cad-software-connection` branch |
| Carbon plate | E 55 GPa, G 4.5 GPa, 1.55 g/cm3 | typical 3K twill |
| Printed core (PETG-CF) | E 4.5 GPa, G 1.0 GPa | **assumed** |
| Motor + prop + screws | 141 g | 3115 listings 110-125 g |
| Max thrust | 5.08 kgf per motor | Hobbywing XRotor 3115 PRO |
| Battery / stack | 1.2 kg / 0.1 kg | **assumed** |
| rpm from thrust | C_T 0.138 | fitted, assumed |

## Sensitivities

First mode / hover shake / worst shake to 2x hover thrust:

| Case | Printed frame |
|---|---|
| Base | 140 Hz / 36 / 157 °/s |
| Finer mesh | 141 / 34 / 162 |
| Arm joint fully bonded | 145 / 22 / 180 |
| Tensile instead of flexural moduli | 151 / 14 / 163 |
| Shear modulus 0.4 GPa | 129 / 138 / 138 |
| Hot: all moduli x 0.6 | 108 / 122 / 122 |
| Skins along the arm instead of ±45° | 128 / 23 / 127 |
| No payload (hover at 89 Hz) | 140 / 2 / 6 |

Sandwich-arm frame: finer mesh 131 / 18 / 25; no payload 131 / 0.6 / 2. MK4 light: finer mesh 42 / 9 / 26. The `mk4*.json` results (not `real_*`) use a guessed stock frame and are superseded.

## Limits

- Not tested on hardware. A tap test on one built arm (motor fitted) is the cheapest check.
- Linear, bonded bolt patches; stress within 9 mm of bolts is excluded and checked by hand in `joints.py` instead.
- No fatigue, impact-energy, long-term creep or blade-passing analysis.

## Re-run

`pip install cadquery gmsh pypardiso scipy matplotlib pyvista shapely ezdxf`, then `python test_fem.py` (solver against beam theory and CalculiX), `python analyse.py p10|mk4s`, `python mk4real.py stock|new|sand TAG`, `python export.py`, `python nest.py`, `python export_mk4.py`, `python export_mk4_100.py`. Parameters are the `P10` and `MK4S` in `frames.py` and `NEW` in `mk4real.py`. `jobs.txt` lists every sensitivity case.
