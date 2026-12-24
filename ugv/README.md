# Mini UGV

3D-printed 4-wheel skid-steer rover: four NEMA 17 steppers driving the wheels directly, Raspberry Pi 5, 4S LiPo, RealSense D435i.
Mechanical v1. **Nothing has been printed or driven yet, and there is no software here yet.**

![rover](fig/rover.png)
![inside](fig/rover_inside.png)

| | |
|---|---|
| Size | 250 x 214 x 139 mm, wheels 100 mm, ground clearance 25 mm |
| Mass | about 3.0 kg (0.9 kg printed) |
| Speed | 1 m/s at 191 rpm |
| Runtime | about 2 h driving, 3 h parked, on 4S 5 Ah |
| Torque margin | 15° slope 2.3x, 25° slope 1.5x, turning on the spot 2.1x |
| Tips over at | 57° sideways, 52° backwards |

Margins assume 0.25 N m usable per motor and 0.8 tyre friction (`sizing.py`). Turning on the spot on carpet or rubber is the case to test first.

## CAD

- `cad/mini_ugv_assembly.step`: full assembly, 27 named, coloured parts, bought parts included.
- `cad/<part>.step` and `cad/stl/<part>_x<qty>.stl`: printed parts, already turned to their print orientation.
- `rover.py` rebuilds everything from the parameters at the top, and checks for clashes, loose pieces and print size.

| Print | Qty | Material | Notes |
|---|---|---|---|
| tub, deck | 1 each | PETG or PETG-CF | 4 walls, 25 % infill. Motors heat up: no PLA for the tub |
| cover, hatch, mast, cradle | 1 each | PETG | cover prints upside down |
| rim | 4 | PETG | outer face down, supports under the web |
| tyre | 4 | TPU 95A | 2-3 walls, 10-15 % gyroid so it flexes. Slides on, locks on the ridge |

All fit a Bambu P2S.

## Parts to buy

| Part | Qty | Note |
|---|---|---|
| NEMA 17, 40 mm long, 1.5-1.7 A, 5 mm D-shaft 24 mm (17HS4401 type) | 4 | plug-in connector version |
| 5 mm rigid flange coupling, 22 mm flange, 4 holes on a 16 mm circle | 4 | carries the torque, so the print does not |
| BTT SKR Pico | 1 | RP2040 + four TMC2209 drivers on a Pi-sized board |
| 5 V / 5 A or stronger step-down converter, about 25 x 25 mm | 1 | e.g. Pololu D36V50F5 |
| 4S LiPo, up to 145 x 48 x 38 mm with leads | 1 | about 5 Ah |
| 10 A fuse, 16 mm panel switch rated for 10 A DC, XT60, LiPo low-voltage alarm | 1 each | |
| Raspberry Pi 5 + active cooler, D435i, short USB 3 A-to-C cable, USB cable for the SKR Pico | 1 each | |
| Heat-set inserts: M3 x 20 (24 with the accessory grid), M2.5 x 8 | | deck 6, cover 4, hatch 2, mast 4, cradle 4 |
| Screws | | motors 16x M3x8, wheels 16x M3x8, camera 2x M3x5 |

## Wiring

```
4S LiPo - 10 A fuse - switch -+- SKR Pico (motor supply) - 4 motors
                              +- 5 V converter - Pi 5 (GPIO 5 V + GND, two pins each)
Pi 5 - USB   - SKR Pico (step commands)
Pi 5 - USB 3 - D435i
```

- Feeding the Pi through its GPIO pins skips the USB-C power negotiation. Set `usb_max_current_enable=1` in `config.txt`, or USB drops to 0.6 A and the camera may brown out.
- Set the motor current to about 1.1 A rms and halve it at standstill.
- Never plug or unplug a motor with power on: it kills the driver.

## Assembly order

1. Press in the inserts. Bolt the motors in from inside, connectors facing the middle.
2. Fix a coupling on each shaft, flange face 15 mm from the body side, grub screw on the flat. Then bolt on the rim with its tyre.
3. Boards on the deck, cables through the two slots, deck on the tub.
4. Mast, cradle and camera, then the cover. The battery slides in from the rear, up to the stop. Hold it with a strap through the floor slots.

## Check before printing

Drawn from memory or seller data, not from official drawings. Measure yours:

- D435i: rear M3 threads 45 mm apart, at most 3 mm deep. USB-C port position not confirmed; both ends of the camera are left open.
- SKR Pico: assumed to share the Pi's 85 x 56 mm outline and 58 x 49 mm holes. Input voltage range not confirmed for a full 4S pack (16.8 V).
- Coupling hole circle (16 mm) and length, motor shaft length, and your battery's size.

## Next

1. SKR Pico firmware: speed-controlled steps, ramping, stop if the Pi goes quiet. Pins from Klipper's config for this board.
2. Pi driver: drive commands in, wheel odometry out.
3. A rover backend for the Kestrel autonomy stack (`onboard/` on `claude/admiring-goldberg-sbcKz`), which already runs a Pi 5 with a D435i.
