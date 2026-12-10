// MAVLink v2 codec checks, against GOLDEN FRAMES from pymavlink.
//
// Every expected string below is the exact output of the canonical Python
// implementation for the same arguments, generated with srcSystem 42,
// srcComponent 191, seq 7. This is the whole validation strategy: a hand-written
// MAVLink encoder that is subtly wrong does not error, it just gets ignored by
// the autopilot, and on a bench that is indistinguishable from a bad solder
// joint. Byte equality against the reference implementation is the only check
// that catches a wrong CRC_EXTRA or a transposed field before flight.
//
// Regenerate with pymavlink if a message is added:
//   mav = MAVLink(buf, srcSystem=42, srcComponent=191); mav.seq = 7
//
//   g++ -O2 -std=c++17 -Iinclude test/test_mavlink.cpp src/mavlink_v2.cpp -o /tmp/tm

#include <cmath>
#include <cstdio>
#include <limits>
#include <cstring>
#include <string>
#include <vector>

#include "mavlink_v2.hpp"

using namespace mav;

static int failures = 0;

static std::string hex(const uint8_t* b, int n) {
    static const char* d = "0123456789abcdef";
    std::string s;
    for (int i = 0; i < n; ++i) { s += d[b[i] >> 4]; s += d[b[i] & 0xF]; }
    return s;
}
static std::vector<uint8_t> unhex(const std::string& s) {
    auto v = [](char c) { return c <= '9' ? c - '0' : (c | 32) - 'a' + 10; };
    std::vector<uint8_t> o;
    for (size_t i = 0; i + 1 < s.size(); i += 2) o.push_back(uint8_t(v(s[i]) * 16 + v(s[i+1])));
    return o;
}
static void expectFrame(const char* what, Codec& c, uint32_t id, const Payload& p,
                        const char* want) {
    uint8_t out[300];
    int n = c.frame(id, p, out);
    std::string got = hex(out, n);
    const bool ok = (got == want);
    std::printf("  %-52s %s\n", what, ok ? "ok" : "FAIL");
    if (!ok) {
        std::printf("    want %s\n    got  %s\n", want, got.c_str());
        ++failures;
    }
}
static void check(bool ok, const char* what) {
    std::printf("  %-52s %s\n", what, ok ? "ok" : "FAIL");
    if (!ok) ++failures;
}

// Each test rebuilds the codec so seq is always 7, matching how the goldens
// were generated.
static Codec fresh() {
    Codec c(42, 191);
    Payload dummy; uint8_t o[300];
    for (int i = 0; i < 7; ++i) c.frame(MSG_HEARTBEAT, dummy, o);   // advance seq to 7
    return c;
}

int main() {
    std::printf("MAVLink v2 codec, against pymavlink golden frames\n");

    // --- ENCODE ------------------------------------------------------------
    {
        Codec c = fresh();
        Payload p;
        p.u32(0);                              // custom_mode
        p.u8(6);                               // type = MAV_TYPE_GCS
        p.u8(8);                               // autopilot = INVALID
        p.u8(0);                               // base_mode
        p.u8(4);                               // system_status = ACTIVE
        p.u8(3);                               // mavlink_version
        expectFrame("HEARTBEAT", c, MSG_HEARTBEAT, p,
                    "fd090000072abf00000000000000060800040324e2");
    }
    {
        Codec c = fresh();
        Payload p;
        p.f32(1.f); p.f32(4.f);                // param1 = CUSTOM_MODE_ENABLED, param2 = GUIDED
        for (int i = 0; i < 5; ++i) p.f32(0.f);
        p.u16(CMD_DO_SET_MODE); p.u8(1); p.u8(1); p.u8(0);
        expectFrame("COMMAND_LONG DO_SET_MODE -> GUIDED(4)", c, MSG_COMMAND_LONG, p,
                    "fd200000072abf4c00000000803f000080400000000000000000000000000000000000000000b00001019609");
    }
    {
        Codec c = fresh();
        Payload p;
        p.f32(1.f); p.f32(21196.f);            // arm, force
        for (int i = 0; i < 5; ++i) p.f32(0.f);
        p.u16(CMD_COMPONENT_ARM_DISARM); p.u8(1); p.u8(1); p.u8(0);
        expectFrame("COMMAND_LONG ARM (force magic 21196)", c, MSG_COMMAND_LONG, p,
                    "fd200000072abf4c00000000803f0098a5460000000000000000000000000000000000000000900101013328");
    }
    {
        // The message the autonomy actually flies on: body-frame velocity plus
        // yaw rate, everything else masked off.
        Codec c = fresh();
        Payload p;
        p.u32(123456);
        p.f32(0); p.f32(0); p.f32(0);                   // x y z  (masked)
        p.f32(1.5f); p.f32(-0.25f); p.f32(-0.5f);       // vx vy vz
        p.f32(0); p.f32(0); p.f32(0);                   // afx afy afz (masked)
        p.f32(0.f); p.f32(0.3f);                        // yaw, yaw_rate
        // 0x05C7: bit 11 (YAW_RATE_IGNORE) CLEAR. 0x0DC7 had it set.
        p.u16(0x05C7); p.u8(1); p.u8(1); p.u8(FRAME_BODY_NED);
        expectFrame("SET_POSITION_TARGET_LOCAL_NED vel+yawrate, BODY_NED",
                    c, MSG_SET_POSITION_TARGET_LOCAL_NED, p,
                    "fd350000072abf54000040e201000000000000000000000000000000c03f000080be000000bf00"
                    "0000000000000000000000000000009a99993ec7050101085a93");
    }
    {
        // The OSD status line: severity INFO, 50-char text, NUL-padded and
        // truncated off the wire.
        Codec c = fresh();
        Payload p;
        p.u8(6);
        const char text[50] = "SCRIPT LIVE VEL GO DOOR";
        for (char ch : text) p.u8(uint8_t(ch));
        expectFrame("STATUSTEXT (OSD line)", c, MSG_STATUSTEXT, p,
                    "fd180000072abffd000006534352495054204c4956452056454c20474f20444f4f52f9d3");
    }
    {
        // VIO into EKF3. ArduPilot drops it unless frame_id is LOCAL_FRD (20)
        // and child_frame_id BODY_FRD (12); reset_counter, estimator_type and
        // quality are v2 extensions, at the very end.
        Codec c = fresh();
        Payload p;
        p.u64(123456789);
        p.f32(1.5f); p.f32(-2.0f); p.f32(-0.75f);
        p.f32(0.9238795f); p.f32(0.f); p.f32(0.f); p.f32(0.3826834f);
        p.f32(0.5f); p.f32(0.25f); p.f32(-0.1f);
        p.f32(0.f); p.f32(0.f); p.f32(0.05f);
        float pc[21] = {}; pc[0] = 0.04f; pc[6] = 0.04f; pc[11] = 0.09f;
        for (float f : pc) p.f32(f);
        p.f32(std::numeric_limits<float>::quiet_NaN());
        for (int i = 1; i < 21; ++i) p.f32(0.f);
        p.u8(FRAME_LOCAL_FRD); p.u8(FRAME_BODY_FRD);
        p.u8(0); p.u8(ESTIMATOR_TYPE_VIO); p.u8(87);
        expectFrame("ODOMETRY (VIO, quality 87)", c, MSG_ODOMETRY, p,
                    "fde90000072abf4b010015cd5b07000000000000c03f000000c0000040bf5e836c3f000000000000"
                    "000014efc33e0000003f0000803ecdccccbd0000000000000000cdcc4c3d0ad7233d000000000000"
                    "00000000000000000000000000000ad7233d00000000000000000000000000000000ec51b83d0000"
                    "000000000000000000000000000000000000000000000000000000000000000000000000c07f0000"
                    "00000000000000000000000000000000000000000000000000000000000000000000000000000000"
                    "0000000000000000000000000000000000000000000000000000000000000000000000000000140c"
                    "000357c9e6");
    }
    {
        // PRECISION LANDING: the pad as two angles off the camera axis, in
        // BODY_FRD (12) -- ArduPilot's PLND_TYPE 1 drops any other frame.
        // type 2 = VISION_FIDUCIAL; position_valid 0 (angles, not a vector) is
        // the last byte and is truncated off the wire, as MAVLink v2 does.
        Codec c = fresh();
        Payload p;
        p.u64(123456789);
        p.f32(0.05f); p.f32(-0.1f); p.f32(7.5f); p.f32(0.2f); p.f32(0.15f);
        p.u8(0); p.u8(FRAME_BODY_FRD);
        p.f32(0.f); p.f32(0.f); p.f32(0.f);
        p.f32(1.f); p.f32(0.f); p.f32(0.f); p.f32(0.f);
        p.u8(2); p.u8(0);
        expectFrame("LANDING_TARGET (pad, angles)", c, MSG_LANDING_TARGET, p,
                    "fd3b0000072abf95000015cd5b0700000000cdcc4c3dcdccccbd0000f040cdcc4c3e9a99193e000c"
                    "0000000000000000000000000000803f000000000000000000000000026620");
    }
    {
        // The EKF origin, for flight without GPS: lat/lon 1e-7 deg, alt mm.
        Codec c = fresh();
        Payload p;
        p.i32(601699000); p.i32(249384000); p.i32(25000); p.u8(1);
        expectFrame("SET_GPS_GLOBAL_ORIGIN", c, MSG_SET_GPS_GLOBAL_ORIGIN, p,
                    "fd0d0000072abf300000b832dd23404cdd0ea8610000016e4d");
    }
    {
        // Parameter readback: by name, index -1. 14 characters, so NUL-padded
        // to 16 -- and the truncation strips the padding off the wire.
        Codec c = fresh();
        Payload p;
        p.i16(-1); p.u8(1); p.u8(1);
        const char id[16] = "PILOT_SPEED_UP";
        for (char ch : id) p.u8(uint8_t(ch));
        expectFrame("PARAM_REQUEST_READ PILOT_SPEED_UP", c, MSG_PARAM_REQUEST_READ, p,
                    "fd120000072abf140000ffff010150494c4f545f53504545445f55504983");
    }
    {
        Codec c = fresh();
        Payload p;
        p.u32(123456);
        p.f32(1.f); p.f32(0.f); p.f32(0.f); p.f32(0.f);  // q
        p.f32(0.1f); p.f32(-0.2f); p.f32(0.3f);          // body rates
        p.f32(0.55f);                                     // thrust
        p.u8(1); p.u8(1); p.u8(0x80);
        expectFrame("SET_ATTITUDE_TARGET rates + thrust", c, MSG_SET_ATTITUDE_TARGET, p,
                    "fd270000072abf52000040e201000000803f000000000000000000000000cdcccc3dcdcc4cbe9a"
                    "99993ecdcc0c3f0101800080");
    }
    {
        // OBSTACLE_DISTANCE -- the second, independent avoidance path. 72 bins
        // clockwise from the NOSE, centimetres, 65535 = nothing known on that
        // bearing. angle_offset is 0 because bin 0 is dead ahead; -180 would
        // rotate every bearing half a turn and steer avoidance into the
        // obstacle, so it is worth a golden frame of its own.
        Codec c = fresh();
        Payload p;
        p.u64(123456);
        for (int i = 0; i < 72; ++i) {
            uint16_t v = 65535;
            if (i == 0) v = 350; else if (i == 1) v = 400;
            else if (i == 35) v = 1200; else if (i == 71) v = 900;
            p.u16(v);
        }
        p.u16(20); p.u16(3000);
        p.u8(0); p.u8(0);
        p.f32(5.f); p.f32(0.f); p.u8(12);
        expectFrame("OBSTACLE_DISTANCE 72 bins from the nose", c,
                    MSG_OBSTACLE_DISTANCE, p,
                    "fda70000072abf4a010040e20100000000005e019001ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffb004ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff84031400b80b00000000a040000000000ce4df");
    }
    {
        // VISION_POSITION_ESTIMATE with the v2 extensions, golden from
        // pymavlink (common v2.0): usec 123456, NED x 3 y -1.5 z -2 (2 m UP),
        // roll 0.05 pitch -0.1 yaw 0.5 rad, covariance[0] NaN = unknown, reset
        // counter 9. The VIO path into EKF3; the counter is what tells the EKF
        // a jump is a jump. Laid out as MavlinkBackend::feedVisionPose writes it.
        Codec c = fresh();
        Payload p;
        p.u64(123456);
        p.f32(3.f); p.f32(-1.5f); p.f32(-2.f);
        p.f32(0.05f); p.f32(-0.1f); p.f32(0.5f);
        p.f32(std::numeric_limits<float>::quiet_NaN());
        for (int i = 1; i < 21; ++i) p.f32(0.f);
        p.u8(9);
        expectFrame("VISION_POSITION_ESTIMATE + covariance + reset_counter", c,
                    MSG_VISION_POSITION_ESTIMATE, p,
                    "fd750000072abf66000040e2010000000000000040400000c0bf000000c0cdcc4c3dcdccccbd0000003f0000c07f0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000094e8f");
    }
    {
        // The truncation case, and the reason it has its own test: channels
        // 9-18 are all zero, so twenty bytes vanish from the wire and the
        // length field reads 18 rather than 38.
        Codec c = fresh();
        Payload p;
        p.u16(1500); p.u16(1500); p.u16(1100); p.u16(1500);
        p.u16(0); p.u16(0); p.u16(0); p.u16(0);
        p.u8(1); p.u8(1);
        for (int i = 0; i < 10; ++i) p.u16(0);
        expectFrame("RC_CHANNELS_OVERRIDE (v2 trailing-zero truncation)",
                    c, MSG_RC_CHANNELS_OVERRIDE, p,
                    "fd120000072abf460000dc05dc054c04dc0500000000000000000101b015");
    }
    {
        Codec c = fresh();
        Payload p;
        p.u64(1234567890);
        p.f32(1.f); p.f32(2.f); p.f32(-3.f);
        p.f32(0.01f); p.f32(0.02f); p.f32(0.03f);
        expectFrame("VISION_POSITION_ESTIMATE", c, MSG_VISION_POSITION_ESTIMATE, p,
                    "fd200000072abf660000d2029649000000000000803f00000040000040c00ad7233c0ad7a33c8f"
                    "c2f53c5580");
    }
    {
        Codec c = fresh();
        Payload p;
        p.u64(1234567890);
        p.f32(1.5f); p.f32(-0.5f); p.f32(0.25f);
        expectFrame("VISION_SPEED_ESTIMATE", c, MSG_VISION_SPEED_ESTIMATE, p,
                    "fd140000072abf670000d2029649000000000000c03f000000bf0000803e4bfc");
    }
    {
        Codec c = fresh();
        Payload p;
        p.f32(30.f); p.f32(20000.f);            // ATTITUDE at 50 Hz
        for (int i = 0; i < 5; ++i) p.f32(0.f);
        p.u16(CMD_SET_MESSAGE_INTERVAL); p.u8(1); p.u8(1); p.u8(0);
        expectFrame("COMMAND_LONG SET_MESSAGE_INTERVAL ATTITUDE 50 Hz",
                    c, MSG_COMMAND_LONG, p,
                    "fd200000072abf4c00000000f04100409c460000000000000000000000000000000000000000ff"
                    "0101015cd0");
    }

    {
        // PARAM_SET SIM_SPEEDUP = 0.5 (REAL32) to 1/1: how `kestrel sitl`
        // slows SITL's clock to what it can render (soft lockstep).
        Codec c = fresh();
        Payload p;
        p.f32(0.5f); p.u8(1); p.u8(1);
        const char id[16] = "SIM_SPEEDUP";
        for (char ch : id) p.u8(uint8_t(ch));
        p.u8(9);
        expectFrame("PARAM_SET SIM_SPEEDUP 0.5", c, MSG_PARAM_SET, p,
                    "fd170000072abf1700000000003f010153494d5f53504545445550000000000009b544");
    }

    // --- DECODE ------------------------------------------------------------
    // Same goldens driven the other way: bytes an autopilot would send us.
    auto decode = [](const char* h, Msg& m) {
        Codec c(255, 190);
        auto v = unhex(h);
        bool got = false;
        for (uint8_t b : v) if (c.feed(b, m)) got = true;
        return got;
    };
    {
        Msg m;
        check(decode("fd1c0000072abf1e0000e8030000cdcccc3dcdcc4cbec3f5c83f0ad7233c0ad7a33c8fc2f53cbf02", m)
              && m.id == MSG_ATTITUDE, "decode ATTITUDE");
        check(std::fabs(m.f32(4) - 0.1f) < 1e-6f && std::fabs(m.f32(8) + 0.2f) < 1e-6f
              && std::fabs(m.f32(12) - 1.57f) < 1e-6f, "  roll/pitch/yaw read back");
    }
    {
        Msg m;
        // NOTE the field order here. pymavlink's sys_status_send takes
        // battery_remaining as its SEVENTH argument, not its last, while on the
        // wire it is the last byte at offset 30. Generating this golden
        // positionally put 77 into errors_count4 and the first version of this
        // test then asserted the decoder was broken. The decoder was right.
        check(decode("fd1f0000072abf010000000000000000000000000000fa00b856dc0500000000000000000000"
                     "00004d6b05", m)
              && m.id == MSG_SYS_STATUS, "decode SYS_STATUS");
        check(m.u16(14) == 22200, "  voltage_battery = 22200 mV");
        check(m.i8(30) == 77, "  battery_remaining = 77 % (int8 at offset 30)");
    }
    {
        // LOCAL_POSITION_NED from pymavlink (common v2.0): time 123456 ms,
        // x 1.5, y -2.25, z -3.0, vx 0.5, vy -0.25, vz 0.1. The Pi's leg
        // odometry when EKF3 has an optical-flow source.
        Msg m;
        check(decode("fd1c000000010120000040e201000000c03f000010c0000040c00000003f000080becdcccc3d860b", m)
              && m.id == MSG_LOCAL_POSITION_NED, "decode LOCAL_POSITION_NED");
        check(m.u32(0) == 123456u, "  time_boot_ms");
        check(m.f32(4) == 1.5f && m.f32(8) == -2.25f && m.f32(12) == -3.0f, "  x y z (NED m)");
        check(m.f32(16) == 0.5f && m.f32(20) == -0.25f, "  vx vy");
    }
    {
        Msg m;
        check(decode("fd1c0000072abf210000e8030000871cd623f8dbd30ec0d40100983a00006400ceff19005046e022", m)
              && m.id == MSG_GLOBAL_POSITION_INT, "decode GLOBAL_POSITION_INT");
        check(m.i32(4) == 601234567 && m.i32(8) == 248765432, "  lat/lon read back");
        check(m.u16(26) == 18000, "  hdg = 180.00 deg");
    }
    {
        // HIGHRES_IMU from pymavlink (common v2.0): time 123456789 us, acc
        // 0.1 -0.2 -9.8, gyro 0.01 -0.02 0.03, temperature 25; the zero tail
        // (id) TRUNCATED on the wire, 61 of 63 bytes -- zero-extension again.
        Msg m;
        check(decode("fd3d000000010169000015cd5b0700000000cdcccc3dcdcc4cbecdcc1cc10ad7233c0ad7a3bc8fc2f53c"
                     "0000000000000000000000000000000000000000000000000000c8413f69f0", m)
              && m.id == MSG_HIGHRES_IMU, "decode HIGHRES_IMU");
        check(m.u32(0) == 123456789u && m.u32(4) == 0u, "  time_usec");
        check(m.f32(16) == -9.8f && m.f32(28) == 0.03f, "  zacc, zgyro");
    }
    {
        // SIM_STATE from pymavlink (common v2.0), the shape ArduPilot's
        // SIM::sim_state_send fills: q = 30 deg yaw, roll 0.05 pitch -0.1 rad,
        // lat/lon as floats holding deg*1e7 AND as the int32 extensions, alt
        // 600.5 m MSL, vn 1.5 ve -2 vd 0.25. Only SITL sends it: it is the
        // simulator's truth, which nav-sim renders the cameras from.
        Msg m;
        check(decode("fd5c00000001016c0000ea46773f0000000000000000ee83843ecdcc4c3dcdccccbd920a063f"
                     "cdcccc3dcdcc4c3ecdcc1cc10ad7233c0ad7a33c8fc2f53c0ba0a8cd9ed1b14e00201644000000"
                     "00000000000000c03f000000c00000803e93feebea16cfe858c064", m)
              && m.id == MSG_SIM_STATE, "decode SIM_STATE");
        check(std::fabs(m.f32(12) - 0.258819f) < 1e-5f && m.f32(4) == 0.f, "  q1..q4 (w first)");
        check(std::fabs(m.f32(24) - 0.523599f) < 1e-5f, "  yaw at offset 24");
        check(m.i32(84) == -353632621 && m.i32(88) == 1491652374, "  lat_int/lon_int extensions");
        check(m.f32(60) == 600.5f && m.f32(72) == 1.5f && m.f32(80) == 0.25f, "  alt, vn, vd");
    }
    {
        Msg m;
        check(decode("fd1e0000072abf180000d202964900000000871cd623f8dbd30ec0d401009600c800f4012823030b3f26", m)
              && m.id == MSG_GPS_RAW_INT, "decode GPS_RAW_INT");
        check(m.u8(28) == 3 && m.u8(29) == 11, "  fix_type 3, 11 sats");
    }
    {
        // RC_CHANNELS, and the offset that already bit once. chancount is a
        // uint8 at 40, after all eighteen channels; the backend originally read
        // a uint16 at 38, which is chan18 -- zero on a 16-channel link, so the
        // assist baseline would simply never have latched.
        Msg m;
        check(decode("fd2a0000072abf410000e8030000dc0540064c047805e803d007dc05dc0500000000000000"
                     "0000000000000000000000000008c8f683", m)
              && m.id == MSG_RC_CHANNELS, "decode RC_CHANNELS");
        check(m.u8(40) == 8, "  chancount = 8 (uint8 at offset 40, not u16 at 38)");
        check(m.u16(4) == 1500 && m.u16(10) == 1400 && m.u16(18) == 1500,
              "  channels 1, 4 and 8 read back");
        check(m.u16(38) == 0, "  and offset 38 is chan18, which is what made it look right");
    }
    {
        // The FC's answer when it HAS an origin (and only then).
        Msg m;
        check(decode("fd0a0000070101310000b832dd23404cdd0ea8619394", m) &&
              m.id == MSG_GPS_GLOBAL_ORIGIN, "decode GPS_GLOBAL_ORIGIN");
        check(m.i32(0) == 601699000 && m.i32(4) == 249384000 && m.i32(8) == 25000,
              "  lat/lon/alt read back");
    }
    {
        // ArduPilot's answer: value first, then count, index, the name, type.
        Msg m;
        check(decode("fd19000007010116000000409c44b0044d004c4f49545f535045454400000000000009fa37", m)
              && m.id == MSG_PARAM_VALUE, "decode PARAM_VALUE LOIT_SPEED");
        check(std::fabs(m.f32(0) - 1250.f) < 1e-3f, "  value 1250 (cm/s)");
        check(m.u8(8) == 'L' && m.u8(17) == 'D' && m.u8(18) == 0, "  name at offset 8");
        check(m.u8(24) == 9, "  type REAL32 at offset 24");
    }
    {
        // The heartbeat that tells us the pilot is in ACRO and the aircraft is
        // armed -- the state this whole backend has to coexist with.
        Msg m;
        check(decode("fd090000072abf00000001000000020381040396a8", m) && m.id == MSG_HEARTBEAT,
              "decode HEARTBEAT from ArduCopter");
        check(m.u32(0) == COPTER_ACRO, "  custom_mode = ACRO (1)");
        check((m.u8(6) & MODE_FLAG_SAFETY_ARMED) != 0, "  base_mode says ARMED");
    }
    {
        Msg m;
        check(decode("fd020000072abf4d00009001a876", m) && m.id == MSG_COMMAND_ACK,
              "decode COMMAND_ACK (2-byte truncated payload)");
        check(m.u16(0) == 400 && m.u8(2) == 0, "  ACCEPTED for ARM_DISARM, zero-extended");
    }

    // --- ROBUSTNESS --------------------------------------------------------
    {
        // A corrupted payload byte must be REJECTED, not delivered. If this
        // fails, every telemetry number downstream is unverified.
        Codec c(255, 190);
        auto v = unhex("fd1c0000072abf1e0000e8030000cdcccc3dcdcc4cbec3f5c83f0ad7233c0ad7a33c8fc2f53cbf02");
        v[12] ^= 0x40;
        Msg m; bool got = false;
        for (uint8_t b : v) if (c.feed(b, m)) got = true;
        check(!got && c.crcErrors() == 1, "a flipped payload bit is rejected, not delivered");
    }
    {
        // Resynchronisation after noise. The property is BOUNDED LOSS, not
        // immunity, and being precise about which matters: a stray 0xFD
        // announces a frame, so the parser dutifully swallows the length byte's
        // worth of what follows, and a bogus length can straddle more than one
        // real frame. No MAVLink parser rescans for a start byte nested inside a
        // payload -- one that did would resynchronise onto payload data that
        // happened to contain 0xFD, which is worse. So the check is that the
        // link recovers in a bounded number of frames rather than dying, and
        // the number is printed rather than asserted tightly.
        Codec c(255, 190);
        Msg m;
        const char* hb = "fd090000072abf00000001000000020381040396a8";
        for (uint8_t b : {0x00, 0xFD, 0x11, 0x22, 0xFE, 0x99}) c.feed(b, m);
        int lost = 0;
        bool got = false;
        for (; lost < 8 && !got; ++lost)
            for (uint8_t b : unhex(hb)) if (c.feed(b, m)) got = true;
        check(got && m.id == MSG_HEARTBEAT && lost <= 3,
              "recovers after garbage, losing a bounded number of frames");
        std::printf("    a stray start byte cost %d frame(s) at 1 Hz heartbeat\n", lost);
    }
    {
        // An unknown message id is silently consumed and must NOT count as a
        // CRC error -- an autopilot streams dozens we never asked for.
        Codec c(255, 190);
        Msg m;
        uint8_t f[] = {0xFD, 0x02, 0, 0, 0, 1, 1, 0xEE, 0x00, 0x00, 0xAA, 0xBB, 0x12, 0x34};
        for (uint8_t b : f) c.feed(b, m);
        check(c.crcErrors() == 0 && c.framesRx() == 0, "unknown message id is not a CRC error");
    }

    std::printf("%s (%d failure%s)\n", failures ? "FAILED" : "all checks passed",
                failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
