# Mini UGV

3D-printed rover: two NEMA 17 steppers drive the rear wheels directly, two free wheels in front, Raspberry Pi 5, ESP32, ELRS receiver, 4S LiPo, RealSense D435i.

**Nothing has been printed, wired or driven yet.** The ESP32 firmware compiles and its logic is tested, but it has not run on a board.

![rover](fig/rover.png)
![inside](fig/rover_inside.png)
![drive](fig/rover_drive.png)
![exploded](fig/rover_exploded.png)

| | 48 mm motors (0.59 N m) | 40 mm motors (0.42 N m) |
|---|---|---|
| Torque margin on the flat / 10° / 15° / 20° | 11x / 2.1x / 1.5x / 1.2x | 8x / 1.5x / 1.1x / 0.8x |
| Torque margin turning on the spot | 2.4x | 1.7x |
| Runtime, 4S 5 Ah | about 2.4 h | about 2.8 h |

Size 230 x 226 x 143 mm (217 mm with the antenna), about 3.1 kg, 1 m/s, 25 mm ground clearance. Usable torque is assumed to be 55 % of holding torque (`sizing.py`).

**The front wheels are hard and smooth on purpose.** They are fixed straight, so in a turn they slide sideways. With rubber tyres in front the motors would stall (1.0x margin). Best on floors, paths and short grass.

## Files

| | |
|---|---|
| `cad/mini_ugv_assembly.step` | full assembly: 155 named, coloured parts with boards, plugs, screws and every cable |
| `cad/<part>.step`, `cad/stl/<part>_x<qty>.stl` | printed parts, in print orientation, all fit a Bambu P2S |
| `rover.py`, `parts.py` | parametric model: run `python rover.py` to rebuild and check clashes, loose parts and assembly paths |
| [`WIRING.md`](WIRING.md) | wiring diagram, pins, battery, first power-up |
| `firmware/`, `pi/`, `tests/` | ESP32 firmware (PlatformIO), Raspberry Pi driver, tests |

## Print

| Part | Qty | Material | Notes |
|---|---|---|---|
| tub, deck | 1 each | PETG or PETG-CF | 4 walls, 25 % infill. Motors heat up: no PLA for the tub |
| cover, hatch, mast, cradle, antenna | 1 each | PETG | cover prints upside down |
| rimdrive, rimfree | 2 each | PETG | supports under the web |
| tyre (rear) | 2 | TPU 95A | 2-3 walls, 10-15 % gyroid. Slides on, locks on the ridge |
| slick (front) | 2 | PETG or PLA | hard: not TPU. Stretch over the ridge, or sand it if it is too tight |
| hubcap | 4 | PETG | press fit |

## Already here

Two generic NEMA 17 motors, Raspberry Pi 5, ESP32, D435i. The numbers above assume known motors: check yours against the motor list in "Measure before printing".

## Buy

| Part | Qty |
|---|---|
| 5 mm rigid flange coupling, 22 mm flange, 4x M3 on a 16 mm circle | 2 |
| Front axles: M8 x 45 bolt, lock nut, 608 bearing x2, 8 x 12 mm spacers 3 mm and 7 mm | 2 sets |
| TMC2209 module with heatsink | 2 (+1 spare) |
| ELRS receiver with serial (CRSF) output and a T antenna | 1 |
| 5 V converter, Pololu D36V50F5 | 1 |
| 4S LiPo about 5 Ah, up to 145 x 48 x 38 mm, XT60; balance charger, LiPo buzzer | 1 each |
| 7.5 A fuse and holder, 16 mm main switch (5 A DC), 16 mm normally closed latching STOP button | 1 each |
| Perfboard 70 x 90 mm, 12-way 5 mm screw terminal; capacitors 2x 100 µF 35 V, 1x 470 µF 35 V, 1x 100 nF; resistors 1 k, 10 k, 15 k, 100 k | 1 set |
| Heat-set inserts M3 / M2.5 | 24 / 8 |
| Screws: M3x6 4, M3x8 26, M3x10 8, M3x5 (camera) 2, M2.5x6 8 | |
| Active cooler for the Pi 5, short USB 3 A-to-C cable, USB cable for the ESP32, if missing | 1 each |

## Assemble

1. Inserts in. Motors in from above, shafts inward first, then out through the wall. Connectors face forward.
2. Rear wheels: coupling on the shaft, flange face 15 mm from the body, grub screw on the flat. Four screws hold the rim, then the hubcap.
3. Front wheels: bolt through the tub from inside, 3 mm spacer, bearing, 7 mm spacer, bearing, lock nut. The wheel must spin freely.
4. Drill the perfboard at 62 x 82 mm. Boards on the deck, cables through the slots, deck on the tub.
5. Mast, cradle, camera, then the cover with switch and STOP button.
6. Battery in through the rear door, leads to the rear. Strap it through the floor slots.

## Measure before printing

- Motors: body at most 48 mm long, 5 mm shaft reaching at least 18 mm past the mounting face, M3 holes 31 mm apart, two coils (4 wires).
- ESP32: the firmware is for the original ESP32 (ESP32-WROOM-32). An S3, C3 or C6 needs other pins and firmware changes.
- D435i: rear M3 threads assumed 45 mm apart and at most 3 mm deep. USB-C port drawn on the camera's left end: not confirmed, both ends are open.
- ESP32 DevKit width (28.5 mm assumed), coupling hole circle and length, motor shaft length, and your battery's size.
