#pragma once
// The ToF serial frame, as the ESP32 sends it. Plain C++ with no Arduino
// headers, so the host test (onboard/test/test_mcu_tof.cpp) packs frames with
// THIS function and parses them with the Pi's McuTofSource: the two halves
// of the link are checked against each other, not against a description.
//
//   0xAA 0x55  rows:u8  cols:u8  maxRangeM:f32  data[rows*cols]:i16 (mm)  crc:u8
//
//   - little-endian (the ESP32 and every PC are);
//   - data in millimetres, -1 where the zone has no valid return. UNKNOWN,
//     not "far": the viewer draws it as fog, never as open space;
//   - crc = XOR of every byte from `rows` through the last data byte.
#include <stdint.h>
#include <string.h>

// Bytes needed for a rows x cols frame.
static inline int tofFrameBytes(int rows, int cols) { return 2 + 2 + 4 + 2 * rows * cols + 1; }

// Writes the frame into `out` (tofFrameBytes() long) and returns its length.
static inline int tofPackFrame(uint8_t* out, uint8_t rows, uint8_t cols, float maxRangeM,
                               const int16_t* mm) {
    int n = 0;
    out[n++] = 0xAA;
    out[n++] = 0x55;
    out[n++] = rows;
    out[n++] = cols;
    memcpy(out + n, &maxRangeM, 4);
    n += 4;
    for (int i = 0; i < rows * cols; ++i) {
        const uint16_t v = (uint16_t)mm[i];
        out[n++] = (uint8_t)(v & 0xFF);
        out[n++] = (uint8_t)(v >> 8);
    }
    uint8_t crc = 0;
    for (int i = 2; i < n; ++i) crc ^= out[i];
    out[n++] = crc;
    return n;
}
