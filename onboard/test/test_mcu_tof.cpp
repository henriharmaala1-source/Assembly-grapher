// The ESP32's frame packer (firmware/esp32_vl53l5cx/tof_frame.h) against the
// Pi's parser (McuTofSource): the two halves of the ToF serial link, checked
// against each other byte for byte rather than each against a description.
#include "mcu_tof_source.hpp"
#include "../firmware/esp32_vl53l5cx/tof_frame.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

static std::vector<uint8_t> frame(const int16_t* mm, int rows = 8, int cols = 8, float range = 4.f) {
    std::vector<uint8_t> b(tofFrameBytes(rows, cols));
    const int n = tofPackFrame(b.data(), uint8_t(rows), uint8_t(cols), range, mm);
    CHECK(n == int(b.size()));
    return b;
}

int main() {
    int16_t mm[64];
    for (int i = 0; i < 64; ++i) mm[i] = int16_t(100 + 37 * i);
    mm[0] = -1;    // a zone with no valid return
    mm[9] = -1;
    mm[63] = 3999;

    // 1. A frame round-trips: values in metres, unknown stays unknown (< 0),
    //    and the range and shape come through.
    {
        McuTofSource s;
        const auto b = frame(mm);
        CHECK(s.feed(b.data(), int(b.size())));
        cv::Mat g;
        CHECK(s.read(g));
        CHECK(g.rows == 8 && g.cols == 8 && g.type() == CV_32F);
        CHECK(g.at<float>(0, 0) < 0.f);
        CHECK(g.at<float>(1, 1) < 0.f);
        CHECK(std::fabs(g.at<float>(0, 1) - 0.137f) < 1e-6f);
        CHECK(std::fabs(g.at<float>(7, 7) - 3.999f) < 1e-6f);
        CHECK(s.maxRangeM() == 4.f);
        CHECK(!s.read(g));   // consumed
    }

    // 2. The ESP32's start-up text in front of a frame, and a frame cut at
    //    every possible byte boundary: same result.
    {
        const auto b = frame(mm);
        for (size_t cut = 0; cut <= b.size(); ++cut) {
            McuTofSource s;
            const char* txt = "# kestrel tof: ESP32 + VL53L5CX\r\n# ranging 8x8\r\n";
            s.feed(reinterpret_cast<const uint8_t*>(txt), int(std::strlen(txt)));
            const bool a = s.feed(b.data(), int(cut));
            const bool c = s.feed(b.data() + cut, int(b.size() - cut));
            CHECK(a != c);   // finishes in exactly one of the two halves
            cv::Mat g;
            CHECK(s.read(g) && std::fabs(g.at<float>(7, 7) - 3.999f) < 1e-6f);
        }
    }

    // 3. One flipped bit anywhere after the sync is refused, and the stream
    //    recovers. A flip in rows/cols makes the parser expect a frame of
    //    another length, so it can swallow the good frames behind it until
    //    that length runs out and the checksum fails: at 8x8 and a worst-case
    //    flip to 24 rows that is a few frames, a fifth of a second at 15 Hz.
    {
        const auto good = frame(mm);
        int refused = 0;
        for (size_t i = 2; i < good.size(); ++i) {
            auto bad = good;
            bad[i] ^= 0x10;
            McuTofSource s;
            if (!s.feed(bad.data(), int(bad.size()))) ++refused;
            int k = 0;
            while (k < 5 && !s.feed(good.data(), int(good.size()))) ++k;
            CHECK(k < 5);
            if (i > 3) CHECK(k == 0);   // only the shape bytes cost a frame
        }
        CHECK(refused == int(good.size()) - 2);   // never a corrupt frame accepted
    }

    // 4. A sync byte inside the text right before the frame (an 0xAA that
    //    is not a sync) does not swallow the real one.
    {
        McuTofSource s;
        const auto b = frame(mm);
        std::vector<uint8_t> v{0xAA};
        v.insert(v.end(), b.begin(), b.end());
        CHECK(s.feed(v.data(), int(v.size())));
    }

    if (fails) { std::printf("test_mcu_tof: %d failure(s)\n", fails); return 1; }
    std::printf("test_mcu_tof: all passed\n");
    return 0;
}
