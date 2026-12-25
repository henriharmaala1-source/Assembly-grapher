# Wiring, drivers and battery

![wiring](fig/wiring.png)

## Battery

- **4S LiPo, about 5 Ah, XT60**, up to 145 x 48 x 38 mm. Any C rating works: the rover draws about 2 A, peaks around 5 A.
- 16.8 V full, 14.8 V nominal. The firmware warns below 14.0 V and stops the motors below 13.2 V (3.3 V per cell). It cannot switch off the Pi, so **unplug the battery when you stop**, and fit a cheap LiPo buzzer on the balance plug.
- 7.5 A fuse within 10 cm of the battery plug. Main switch rated for at least 5 A DC.
- Charge outside the rover with a balance charger, at 5 A or less, never unattended. Store at 3.8 V per cell. Bin a puffed or dented pack.

## Motor drivers

Two TMC2209 modules (BTT V1.3 or similar) on a 70 x 90 mm perfboard with an ESP32 DevKit (ESP32-WROOM-32; an S3 or C3 has other pins).

| ESP32 | Goes to |
|---|---|
| IO25 / IO26 | left STEP / DIR |
| IO27 / IO13 | right STEP / DIR |
| IO33 | through the STOP button (normally closed) to EN on both drivers |
| IO35 | directly to EN, to read the button |
| IO17 | through 1 k to the UART pin of both drivers |
| IO16 | directly to the same UART pins |
| IO34 | battery sense: 100 k to battery +, 15 k and 100 nF to GND |
| IO32 / IO23 | ELRS receiver TX / RX. Power it from the ESP32's 5 V pin and GND |
| 3V3 | VIO on both drivers, right MS1, 10 k to EN |
| GND | both drivers, MS2 on both, left MS1, CLK on both |

- **UART pin:** marked PDN, PDN_UART or RX depending on the maker. If the firmware reports a driver fault, try the neighbouring pin first.
- **Capacitors:** 100 µF 35 V right at each driver's VM and GND, 470 µF 35 V where the motor supply comes onto the board.
- **Heatsinks** on both drivers. They sit under the vented cover.
- **Current** is set by `IRUN_A` and `IHOLD_A` in `firmware/include/rover_core.h`. It starts at a cautious 0.8 A, which gives only about half torque on a 1.5-1.7 A motor. Read the rated current on the motor label: go up to about 70 % of it (at most 1.4 A, the module's practical limit), with `IHOLD_A` at half of that. **If the label says less than 0.8 A, lower it before the first power-up.** It assumes 0.11 ohm sense resistors, which I could not confirm for the BTT module: check yours.

| Wire | Size |
|---|---|
| Battery, fuse, switch, converter input | 18 AWG |
| 5 V to the Pi, two wires each way | 20 AWG |
| Motors | 22 AWG |
| Signals | 26-28 AWG |

Feeding the Pi through its GPIO pins skips its power negotiation, so add `usb_max_current_enable=1` to `/boot/firmware/config.txt`. Otherwise USB is held to 0.6 A and the camera can drop out. **Never have USB-C power plugged in at the same time.**

## Radio (ELRS)

Any small serial ELRS receiver (CRSF output), 2.4 GHz or 868 MHz to match your transmitter. Bind it with your phrase as usual. Tape it to the deck beside the ESP32, with the antenna in the printed mast on the cover.

| Channel | Does |
|---|---|
| CH1 (roll) | steer |
| CH2 (pitch) | forward and reverse |
| CH5 | arm: low stops the rover, always |
| CH6 | low: you drive. High: the Pi drives |

- **Losing the radio stops the rover**, in both modes. It then stays stopped until you switch arm off and on again. The same goes for switching it on already armed.
- With no receiver connected the Pi drives alone, so disconnecting it is not a safety stop.
- Pack voltage shows on the radio as the RxBt sensor.

## First power-up, in this order

1. **No battery, nothing connected.** Check with a multimeter: no short between battery + and -, or between 5 V and GND.
2. **Battery on, Pi and drivers unplugged.** The converter must read 4.9-5.2 V.
3. **Find the motor coils.** Two wires with about 1.4 ohm between them are one coil. One coil goes to A1/A2, the other to B1/B2.
4. **Drivers in, right way round, battery off.** A reversed module dies at once. Never plug or unplug a motor with power on.
5. **Flash the ESP32** over USB from a PC: `pip install platformio`, then `pio run -t upload` in `firmware/`.
6. **Wheels off the ground.** On the Pi: `pip install pyserial`, then `python3 pi/drive.py`. Press `w` once: both rear wheels should roll forward at 0.1 m/s. If one runs backwards, flip its `INVERT_` value in `firmware/src/main.cpp`.
7. **Radio:** arm, drive, then switch the transmitter off. The wheels must stop within a second or so.
8. **Press STOP** while they turn. Both must stop, and the status line must say `stop button`.
9. **Quit the program** while they turn. Both must ramp to a stop within a second.
10. **Feel the motors and drivers** after 10 minutes. Motors above about 60 °C soften PETG: lower the current.
