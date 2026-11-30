# ToF Viewer: see what the VL53L5CX sees

An 8×8 distance grid from a VL53L5CX on an ESP32, live on your PC. Two pieces:

- `onboard/firmware/esp32_vl53l5cx/`: the ESP32 sketch.
- `tof_viewer.html` (this folder): the PC app. One file, nothing to install.

## 1. Wire it

ESP32 DevKit. The sensor uses 3.3 V logic, like the ESP32, so no level
shifter.

| sensor | ESP32 |
|---|---|
| GND | GND |
| VIN / VCC | 3V3 (a breakout marked "3–5 V" may use 5V) |
| SDA | GPIO21 |
| SCL | GPIO22 |
| LPn (if the board has it) | 3V3. Held low, the sensor never answers |

ST's bare SATEL board also needs PWREN → 3V3, AVDD and IOVDD → 3V3, and
I2C_RST → GND.

## 2. Flash the ESP32 (Arduino IDE)

1. Boards Manager: install **esp32** by Espressif, then pick your board
   (e.g. "ESP32 Dev Module").
2. Library Manager: install **SparkFun VL53L5CX Arduino Library**.
3. Open `esp32_vl53l5cx.ino` and upload it.
4. **Close the Serial Monitor.** Only one program can hold the COM port.

## 3. View

1. Open `tof_viewer.html` in **Chrome or Edge**. Firefox and Safari have no
   Web Serial.
2. Press **Connect…** and pick the ESP32's COM port.
3. The log shows the sketch starting up. Loading the sensor's firmware takes
   a few seconds, then the image goes live.

Use **Demo data** to try the app with no hardware.

- **The image is the sensor's own pixels:** one square per zone, edge to
  edge, with no smoothing and no interpolation. Each square shows its
  distance; hover over one for its reading and row/column. Above the image:
  the resolution, and what one pixel spans (8×8: 5.6°, about 10 cm at 1 m).
- **Resolution:** the VL53L5CX's two modes, **8×8 at 15 Hz** (64 pixels, the
  most it resolves) or **4×4 at 60 Hz**. The button sends `R8` / `R4` to the
  sketch and lights up when the sketch confirms.
- **Palette:** colour (near warm, far cool) or grey (near bright, like a depth
  camera preview).
- **Hatched grey** zones had no valid return. That means *unknown*, not
  empty: the sensor could not say, so the viewer does not pretend it saw open
  space.
- **Mirror / Flip** match the picture to how the sensor is mounted.
- **Start CSV** records every frame as one row: time in ms, rows, cols, then
  the pixels row-major in millimetres, −1 for unknown.

## If it doesn't work

| symptom | likely cause |
|---|---|
| "Could not open the port… Serial Monitor" | the Arduino Serial Monitor still has the port: close it |
| log repeats "no VL53L5CX at 0x29" | wiring: SDA/SCL swapped, LPn low, or no power |
| "Receiving bytes but no frames" | the baud setting is not 460800 |
| connected, nothing at all | press **Reset ESP32**; some boards start held in reset |
| no COM port listed | USB driver (CP210x or CH340) for the board's USB chip |

The same frames feed the Pi: `McuTofSource` parses this format, and
`onboard/test/test_mcu_tof.cpp` checks the sketch's packer against it byte for
byte.
