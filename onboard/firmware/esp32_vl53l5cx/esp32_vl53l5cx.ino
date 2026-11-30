// VL53L5CX 8x8 ToF on an ESP32 -> USB serial frames for the PC viewer
// (onboard/tools/tof_viewer/tof_viewer.html) or the Pi (McuTofSource).
//
// ARDUINO IDE SETUP
//   1. Boards Manager: "esp32" by Espressif. Pick your board (e.g. "ESP32 Dev Module").
//   2. Library Manager: "SparkFun VL53L5CX Arduino Library".
//   3. Upload. Close the Serial Monitor afterwards: only one program can hold
//      the COM port, and the viewer needs it.
//
// WIRING (ESP32 DevKit; the sensor is 3.3 V logic, like the ESP32 -- no level shifter)
//   sensor GND      -> GND
//   sensor VIN/VCC  -> 3V3   (a breakout whose VIN says "3-5 V" may use 5V instead)
//   sensor SDA      -> GPIO21
//   sensor SCL      -> GPIO22
//   sensor LPn      -> 3V3   if the pin is there: held low, the sensor never answers
//   ST's bare SATEL board also needs PWREN -> 3V3, AVDD + IOVDD -> 3V3, I2C_RST -> GND.
//
// WHAT IT SENDS
//   Text lines starting "# " while it starts up (the viewer shows them in its log),
//   then binary frames, 15 per second, in the format in tof_frame.h.
//   Zones the sensor marks invalid are sent as -1: unknown, not far.
#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <math.h>

#include "tof_frame.h"

static const int      SDA_PIN     = 21;
static const int      SCL_PIN     = 22;
static const uint32_t BAUD        = 460800;   // McuTofSource's default
static const float    MAX_RANGE_M = 4.0f;     // the VL53L5CX's rated range
static const int      HZ          = 15;       // the 8x8 mode's maximum

SparkFun_VL53L5CX   imager;
VL53L5CX_ResultsData res;
int width = 8;

static void say(const char* s) {
    Serial.print("# ");
    Serial.println(s);
}

void setup() {
    Serial.begin(BAUD);
    delay(300);
    say("kestrel tof: ESP32 + VL53L5CX");

    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000);

    // begin() uploads the sensor's own ~86 KB firmware over I2C at every
    // power-up -- the reason an Arduino Uno cannot run this sensor.
    say("loading the sensor's firmware (a few seconds)...");
    while (!imager.begin()) {
        say("no VL53L5CX at 0x29: check SDA=21, SCL=22, 3V3, GND, LPn high");
        delay(2000);
    }
    imager.setResolution(8 * 8);
    width = (int)lround(sqrt((double)imager.getResolution()));
    if (!imager.setRangingFrequency(HZ)) say("could not set 15 Hz; using the sensor's default");
    imager.startRanging();
    say("ranging 8x8");
}

void loop() {
    if (!imager.isDataReady()) { delay(2); return; }
    if (!imager.getRangingData(&res)) return;

    // The ST driver returns zones transposed from the datasheet's map.
    // SparkFun's examples print increasing y, DECREASING x "to reflect
    // reality"; the frame carries that same order, row-major, row 0 at the
    // top. Mounting is the viewer's business (its mirror/flip buttons).
    int16_t mm[64];
    for (int r = 0; r < width; ++r)
        for (int c = 0; c < width; ++c) {
            const int i = (width - 1 - c) + r * width;
            const uint8_t st = res.target_status[i];
            // 5 and 9 are the statuses ST calls fully valid. Anything else is
            // a guess by the sensor, and a guess is not a measurement.
            const bool ok = (st == 5 || st == 9) && res.distance_mm[i] > 0;
            mm[r * width + c] = ok ? (int16_t)res.distance_mm[i] : (int16_t)-1;
        }

    uint8_t buf[2 + 2 + 4 + 2 * 64 + 1];
    const int n = tofPackFrame(buf, (uint8_t)width, (uint8_t)width, MAX_RANGE_M, mm);
    Serial.write(buf, n);
}
