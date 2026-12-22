# 10" frames: printed PP-CF frame and brace-free MK4

Two frames for 10" props, 3115 900KV motors and a 3 kg payload, each modelled in CAD and analysed with 3D FEM (static, modal, prop-imbalance response).

| | Stock MK4 (baseline) | **Modified MK4, no braces** | **Printed frame** |
|---|---|---|---|
| Frame mass, no screws | 394 g | 472 g | 429 g |
| First natural frequency | 59 Hz | 131 Hz | 140 Hz |
| Arm-tip deflection at full thrust | 1.4 mm | 0.24 mm | 0.26 mm |
| Safety factor, full thrust | 8 | 22 | 16 |
| Safety factor, 200 N landing hit on one arm tip | 2.9 | 4.4 | 4.5 (washers), 5.0 (arm) |
| Safety factor, 200 N side hit at motor | 2.3 | 5.5 | 3.6 |
| Gyro shake near hover, 3 kg payload | 43 °/s | 18 °/s | 36 °/s |
| Worst gyro shake, up to 2x hover thrust | 43 °/s | 25 °/s | **157 °/s** |
| Worst gyro shake, whole throttle range | 43 °/s | 86 °/s | 157 °/s |

"Near hover" is +-10 % around 136 Hz (8 200 rpm). Shake is for 5 g mm residual imbalance on every rotor and 2 % damping, before any gyro filter; it scales linearly with imbalance.

![response](fig/response.png)

## What to know before building

- **The braces are not what makes the MK4 stiff.** Removing them from the stock frame changes the first mode from 59 to 58 Hz. Its soft modes are vertical arm bending and arm twist, which a thin strip between arms does not resist. In a side hit the brace is the most stressed part.
- **The printed frame needs RPM filtering.** Between hover and 2x hover thrust the props cross its arm modes at 140-180 Hz. Use bidirectional DShot with the RPM filter, and balance the props. The modified MK4 is the better flyer.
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

## Modified MK4 (`cad/mk4_modified/`)

Same motor positions (268.18 x 332.07 mm), 3 mm hub plates and standoffs. Each 8 mm arm becomes a 20 mm sandwich: two 1.5 mm carbon skins on a hollow printed core. A printed spacer fills the hub.

- **Sheet 1:** 300 x 400 x 1.5 mm: 8 identical arm skins, top plate, 3 spare skins (`nest_1.5mm_300x400.dxf`).
- **Sheet 2:** 300 x 200 x 3 mm: bottom and mid plate (`nest_3mm_300x200.dxf`). Cutting these at 45° to the weave gives 144 instead of 131 Hz but no less gyro shake, and needs a 323 x 165 mm blank.
- **Core and hub spacer:** print in PETG-CF or similar, 100 % solid (walls are 1.8 / 1.6 mm). **Not in PP-CF:** epoxy does not hold on PP.
- **Assembly:** sand, bond skins to core with epoxy, M3 through the two mid-arm holes. 12x M3x30 arm bolts, 16x M3x25 motor screws through the whole arm, 5 mm sleeves in both.
- Countersink the FC and inner standoff screws from below: they sit over the arm roots.

![mk4](fig/cad_mk4s.png)
![printed](fig/cad_p10.png)

## MK4 with solid 8 mm arms, no braces (`cad/mk4_solid8/`)

The light, easy-to-cut version: four 8 mm arms and three 3 mm plates, nothing printed or glued.

| | Stock MK4 with braces | **Solid 8 mm, no braces** |
|---|---|---|
| Frame mass, no screws | 394 g | **334 g** |
| First natural frequency | 59 Hz | 59 Hz |
| Arm-tip deflection at full thrust | 1.4 mm | 1.4 mm |
| Safety factor, 200 N landing on one arm | 2.9 (brace) | 2.2 (standoff; arm 7) |
| Safety factor, 200 N side hit | 2.3 (brace) | 6.0 |
| Gyro shake near hover, 3 kg / empty | 43 / 50 °/s | 37 / 43 °/s |
| Worst gyro shake to 2x hover thrust, 3 kg / empty | 43 / 116 °/s | 44 / 105 °/s |

- Stiffness comes from a longer root clamp: three bolts out to 61 mm instead of two to 52 mm. Arm taper is 26 to 16 mm.
- Wider arms are poor value: doubling the tip from 16 to 32 mm adds 116 g and only moves the first mode from 61 to 69 Hz (33 mm root).
- Keep the four inner standoffs. Without them (-7 g) the battery rocks and hover shake doubles to 84 °/s.
- **8 mm sheet:** 4 arms in 220 x 131 mm (`nest_8mm_300x150.dxf`); a 300 x 200 sheet takes 6, so 2 spares. **3 mm sheet:** all three plates in 291 x 138 mm (`nest_3mm_300x150.dxf`). 3 mm gaps, arms parallel to the weave.
- Screws: 12x M3x20 + nyloc arm bolts, 16x M3x12 motor screws (check thread depth), 8x 35 mm standoffs. Countersink the FC and standoff screws from below where they pass over an arm root. Hang the payload from the 8 outer arm bolts.
- Run RPM filtering: arm modes (59-122 Hz) sit below loaded hover (135 Hz) but on top of empty hover (88 Hz).

![solid](fig/cad_mk4_solid8.png)

## Inputs

| Input | Value | Source |
|---|---|---|
| Kratir PP-CF along / across layers | flexural E 10.3 / 1.04 GPa, tensile 81.8 / 17.4 MPa | reseller listing (3dgbire), via search; datasheet not opened |
| PP-CF shear modulus and strength, ±45° strength | 0.6 GPa, 12 MPa, 28 MPa | **assumed** |
| MK4 plates 3 mm, arms 8 mm | | given |
| MK4 motor spacing | 268.18 x 332.07 mm | seller listings |
| MK4 arm width (26 to 16 mm), bolt pattern, brace size (10 x 3 mm) and position | | **assumed: measure yours** |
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

Modified MK4: finer mesh 131 / 18 / 25; no payload 131 / 0.6 / 2. Stock MK4: wider arms (30 to 20 mm) 62 Hz, braces further out (165 mm) 58 Hz, no payload 59 / 50 / 116.

## Limits

- Not tested on hardware. A tap test on one built arm (motor fitted) is the cheapest check.
- Linear, bonded bolt patches; stress within 9 mm of bolts is excluded and checked by hand in `joints.py` instead.
- No fatigue, impact-energy, long-term creep or blade-passing analysis.

## Re-run

`pip install cadquery gmsh pypardiso scipy matplotlib pyvista shapely ezdxf`, then `python test_fem.py` (solver against beam theory and CalculiX), `python analyse.py p10|mk4s|mk4f|mk4`, `python export.py`, `python nest.py`, `python export_solid.py`. Parameters are the `P10`, `MK4`, `MK4S` and `MK4F` dicts in `frames.py`; put measured MK4 dimensions there. `jobs.txt` lists every sensitivity case.
