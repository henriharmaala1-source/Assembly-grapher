# Speed shell

A printed, bullet-shaped quadcopter for straight-line speed, the type that holds the speed records. It takes off standing on its tail and flies lying down. It carries a battery, electronics and an FPV camera, and has no payload bay.

![hero](fig/hero.png)

## Result

| | |
|---|---|
| Size | 524 mm long, 49 mm wide body, 229 mm between diagonal motors, 6 in props |
| Mass | about 2.1 kg estimated: 280 g printed, 1 kg battery |
| Drag area, whole aircraft | 834 mm² in ordinary air, **864 mm² with air compression at 180 m/s (Mach 0.52)** |
| Estimated top speed | **about 650-740 km/h**, limited by the props |

The record to beat is 657.6 km/h (Peregreen V4, December 2025). The speed is an estimate from my own prop model, which I could not check against measured prop data. Nothing has been built or flown.

## What the CFD showed

| Step | Drag area, mm² |
|---|---|
| Body alone: plain tube with round ends | 376 |
| Body alone: optimised, round, 63 mm | 291 |
| Body alone: optimised, rounded square, 49 mm | 252 |
| Whole aircraft, first version, printable edges | 874 |
| Body taper moved behind the arms | 879 (rejected) |
| **Slimmer, shorter motor pods** | **834** |

The body-alone figures come from the fast 2D tool. In 3D the same comparison is 274 (rounded square) against 305 (round).

- **Why a rounded square:** see the next section.
- **Where the drag is:** pods 44 %, body 30 %, arms 26 %. About three quarters is skin friction, so a smooth surface matters more than further shaping. Sand and paint it.
- **The flow stays attached** everywhere, and the fastest air is about Mach 0.7, so the shell itself makes no shock waves.
- **The props are the limit.** At 190-205 m/s their tips are at about Mach 1. Going from 834 to 1000 mm² costs only 1-3 % of the speed.

![flow](fig/flow.png)

## Rounded square or round?

![both](fig/square_or_round.png)

For the same frontal area, round is the better shape. Here it is not the same area: the battery is a 43 x 40 mm brick, so a round tube has to be 63 mm wide against 49 mm, with 36 % more frontal area and 11 % more skin.

Whole aircraft in 3D, air at 180 m/s, drag area in mm²:

| Nose-up angle | Rounded square | Round | Round is worse by |
|---|---|---|---|
| 0° | 833 | 884 | 6.1 % |
| 2° | 871 | 924 | 6.1 % |
| 5° | 1076 | 1130 | 5.1 % |

- **It flies at about 1° nose-up.** At 2° either version already lifts 43 N, and the aircraft weighs about 21 N.
- **In speed, the gap is 2-9 km/h**, about 1 %, because the props set the limit.
- **Not tested:** air arriving diagonally across the corners, as in a gust or a hard roll.
- **Round has practical advantages:** M3 instead of M2 screws, and free space beside the battery for wires or cooling air. It weighs about 20 g more.

Both versions are in `cad/`. Take the rounded square for the last 1 %, and round for an easier first build.

## Best length-to-width ratio

Fast 2D CFD of the body alone at 180 m/s, without air compression (`fineness.py`, `fineness_fit.py`).

Contents of any shape, fixed volume of 954 cm³ (the volume of the present square body), best of three shape styles:

| Length : width | 2.5 | 3.5 | 4.5 | **5.5** | 7 | 9 | 11 |
|---|---|---|---|---|---|---|---|
| Drag area, mm² | 253 | 231 | 226 | **226** | 229 | 236 | 243 |

The optimum is about 5 : 1, a teardrop 75 mm wide and 380 mm long. Between 4 and 7 it hardly matters.

With the real battery inside, the body has to grow until the packs fit:

| Battery | Best ratio | Body, mm | Drag area, mm² |
|---|---|---|---|
| Present round body, packs in line | 8.3 | 63 x 524 | 291 |
| **Present rounded square, packs in line** | 10.7 | 49 x 524 | **252** |
| Packs side by side, round | 3.5 | 99 x 347 | 347 |
| Plus-sign custom pack, round | 9 | 58 x 523 | 263 |

## Shape search with limits

![optimised shapes](fig/shapeopt.png)

`shapeopt.py limits/pod.json` searches for the lowest drag with 2D CFD while every listed part keeps fitting. Fine-mesh results:

| Shape on its own | Hand-tuned | Optimised | What 2 mm less would save |
|---|---|---|---|
| Motor pod | 70.8 mm² | **60.1 mm² (-15 %)** | arm 1.4 % |
| Round body | 292 mm² | **283 mm² (-3 %)** | battery 5 %, speed controllers 2 % |

With the new pod on the whole drone in 3D (`aircraft.py`, variant `optpod`) total drag falls from 834 to 805 mm² (-3.5 %). Next to the arm the pod loses part of its gain. **The CAD still has the old pod**: the new one is slimmer behind the motor, so the pod cap joint has to be redrawn first.

The free browser version of this is in `../dragshape/`.

## Cooling the motors

A sealed pod is the fastest shape, but at about 350 W of heat a V3115 would reach roughly 110 °C in 11 s (estimate, no airflow). `ductpod.py` solves the flow outside and through the pod together at 180 m/s:

| pod | drag area | air through the motor |
|---|---|---|
| sealed | 57 mm² | none |
| ring gap behind the spinner (best of 10, `k3`) | 91 mm² | 7.4 g/s |
| hollow tail, 5.2 mm hole (`tail`) | 68 mm² | 1.9 g/s, too little |
| **12 mm hole in the spinner tip, 0.3 mm slot behind the can (`w3`)** | **78 mm²** | **9.6 g/s** |

With `w3` on all four pods the drone goes from 805 to about 887 mm²: 10 % more drag, about 3 % less top speed. The motor would level off near 100 °C.

![Air speed in the sealed pod, the spinner-tip inlet and the ring inlet](fig/ductpod.png)

What this leaves out: the motor's open area is a guess (130 mm²), and the model has no blades, spin, struts or heating of the air. In `w3` the air passes where a normal propeller hub is solid. A real spinner must be a few mm longer so the air goes around the hub; that shape has not been run or drawn. Two more shapes (`e`, `k4`) could not be meshed. The two first ring inlets (`gap12`, `gap12w`) were stopped halfway and have no final result.

Also checked: 5.5 mm arms instead of 7.5 mm give 802 against 805 mm², so keep the stiffer ones. `stability.py`: the side force at 2° acts 59 mm behind the balance point (54 mm on the round body), without propellers.

## How far to trust it

- **Solver:** OpenFOAM, k-omega SST. On a plain ellipsoid it reads 13 % below the published fit to measurements (Hoerner), and 7 % below on a slender body. Expect the real drag to be higher than the table, also because of print layers, gaps, screws and the spinning motor cans. I would plan with 1000 mm².
- **Mesh check:** with 218 000, 457 000 and 972 000 cells the drag area is 912, 834 and 821 mm². The last refinement changes it by 1.6 %, and it goes down, so the mesh is not hiding drag.
- **Not included:** the props' own flow, control tilt, cooling holes. The motors and speed controllers have **no cooling path** in this version, so keep full-power runs to seconds.

| Shaft power per motor | Prop pitch 12.2 in | 13.4 in | 14.6 in |
|---|---|---|---|
| 1500 W | 184 m/s | 191 m/s | 196 m/s |
| 2000 W | 190 m/s | 199 m/s | 206 m/s |

For 1000 mm² drag area, 6 in props, at most 36 000 rpm. Pitches this steep are hard to buy in this size and may need cutting down from 7 in props. They also give poor thrust at take-off, which I have not calculated.

## Parts

![exploded](fig/exploded.png)

| Printed part | Qty | Material |
|---|---|---|
| `nose_cap` | 1 | clear, polished: the camera looks through it |
| `front_shell_a`, `front_shell_b` | 1 each | PET-CF or PA-CF, 1.2 mm wall; glued together |
| `core`: speed controller bay, arms and pods in one piece | 1 | PET-CF or PA-CF, 4 walls, 40 % infill |
| `tail_cone` | 1 | as the shell |
| `pod_cap` | 4 | as the shell |
| `avionics_sled`: camera and board holder | 1 | any |

All parts fit a 256 mm printer. The STL files stand on their flat end. The core needs supports under the arms and pods.

### Mockup

![mockup](fig/mockup.png)

Four ready plates for a 256 mm printer in `cad/display/`, round version, with a stand:

| File | Contents | Supports |
|---|---|---|
| `plate_1_core.3mf` | arms and pods | yes |
| `plate_2_shells_and_caps.3mf` | shells, nose, tail, 4 pod caps, 4 dummy motors | no, but use a brim |
| `plate_3_propellers.3mf` | 2 of each direction | yes |
| `plate_4_stand.3mf` | stand for the tail | no |

PLA, 0.2 mm layers, 15 % infill. The separate parts are in `cad/display/stl/` and `cad/round/stl/`; the dummy motors and propellers also fit the rounded square. The camera sled is left out because it is hidden inside. **For show only:** never put a printed propeller on a powered motor.

### Small mockup (1:3, A1 mini)

![mini](fig/mini.png)

`cad/mini_a1/mini_square_a1mini.3mf`: the rounded-square version, 174 mm long, in two solid parts that are glued together. No supports; use a brim on the tall one. `mini_pegs.3mf` has pegs for the joint in two fits; 11 mm bits of 1.75 mm filament work too. The pods are about 20 mm shorter than true scale, with rounded noses and no motors or props, so that they print without supports.

| Bought part, as modelled | Qty | Status |
|---|---|---|
| T-Motor V3115 900 KV (37.2 x 51.1 mm, 113 g) | 4 | size from shop listings |
| 6S 3300 mAh pack, 130 x 43 x 40 mm, two in series (12S, 147 Wh) | 2 | assumed size: measure yours |
| 12S speed controller, 62 x 26 x 7.5 mm | 4 | assumed size |
| Flight controller, receiver, video sender: 28 mm boards on 20 x 20 mm holes | 3-4 | assumed |
| FPV camera, 14 mm | 1 | assumed |
| 6 in two-blade props, 37 mm spinners | 4 | assumed |

At full power the battery lasts well under a minute.

## Before building

1. **Measure the battery first.** It sets the body width, and whether square or round is better.
2. **Arms:** I estimate their first sideways vibration at 55-80 Hz with a hand formula. That is low, and flutter at this speed has not been checked. Test the arms on the bench before flying fast.
3. **Motor screws:** a 19 mm circle of four M3 is assumed. They are reached from behind with a ball-end key, before the pod caps go on.
4. The tail cone, pod caps, nose cap and sled only push in. Secure them with glue or tape. Only the shell-to-core joint has screws (4 x M2, or 4 x M3 with heat-set inserts on the round version).
5. Prop tips clear each other by 10 mm and the body by about 6 mm.
6. **Rules:** in the EU, EASA says home-built drones faster than 19 m/s may fly only in subcategory A3, far from people, where there is no speed limit. Keeping it in sight still applies, and that is hard at 200 m/s. Check with your aviation authority before flying.

## Files

- `cad/rounded_square/` and `cad/round/`: the whole assembly (`speedshell_*.step`, 37 parts), each printed part, and `stl/` for printing
- `axi.py`, `opt.py`, `scan.py`, `podscan.py`: fast 2D CFD, body search and pod shapes
- `cfd3d.py`, `aircraft.py`: 3D CFD, for example `python3 aircraft.py mesh final && python3 aircraft.py solve final 200 4`
- `angle.py`: the nose-up comparison. `results/`: all drag numbers
- `ductpod.py`, `ductwhere.py`, `ductview.py`: cooled motor pod, where its drag sits, and the picture. `stability.py`: side force
- `display.py`, `plates.py round`, `mini.py`: mockup parts and print plates
- `cad.py export [round]`, `render.py`, `flowfig.py`, `perf.py`, `tests/`
