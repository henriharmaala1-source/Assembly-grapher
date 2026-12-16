// The typed decoders and encoders in mavlink_msgs.hpp, against GOLDEN FRAMES
// from pymavlink (common/ardupilotmega v2.0), and the codec's raw-frame sink.
//
// Every frame below is pymavlink's output for the named field values, built
// with KEYWORD arguments: pymavlink's positional order is the XML order, not
// the wire order, and a positional golden once put a value into the wrong
// field and made a correct decoder look broken (see test_mavlink.cpp).
// Regenerate:
//   mav = MAVLink(buf, srcSystem=1, srcComponent=1); mav.seq = 7
//   MAVLink_vfr_hud_message(airspeed=0.0, groundspeed=3.25, ...).pack(mav).hex()

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "mavlink_msgs.hpp"

using namespace mav;

static int failures = 0;
static void check(bool ok, const char* what) {
    std::printf("  %-56s %s\n", what, ok ? "ok" : "FAIL");
    if (!ok) ++failures;
}
static std::vector<uint8_t> unhex(const std::string& s) {
    auto v = [](char c) { return c <= '9' ? c - '0' : (c | 32) - 'a' + 10; };
    std::vector<uint8_t> o;
    for (size_t i = 0; i + 1 < s.size(); i += 2) o.push_back(uint8_t(v(s[i]) * 16 + v(s[i + 1])));
    return o;
}
static std::string hex(const uint8_t* b, int n) {
    static const char* d = "0123456789abcdef";
    std::string s;
    for (int i = 0; i < n; ++i) { s += d[b[i] >> 4]; s += d[b[i] & 0xF]; }
    return s;
}
static bool decodeHex(const char* h, Msg& m) {
    Codec c(255, 190);
    bool got = false;
    for (uint8_t b : unhex(h)) if (c.feed(b, m)) got = true;
    return got;
}
static bool near(double a, double b, double tol = 1e-6) { return std::fabs(a - b) <= tol; }

struct Captured { std::vector<std::vector<uint8_t>> frames; std::vector<Codec::RawKind> kinds; };
static void capture(void* u, const uint8_t* f, int n, Codec::RawKind k) {
    auto* c = static_cast<Captured*>(u);
    c->frames.emplace_back(f, f + n);
    c->kinds.push_back(k);
}

int main() {
    std::printf("typed MAVLink messages, against pymavlink golden frames\n");

    { Msg m; VfrHud o;
      check(decodeHex("fd1300000701014a0000000000000000504000004841000040bf0f012a448d", m) && decode(m, o),
            "VFR_HUD");
      check(o.groundspeed == 3.25f && o.alt == 12.5f && o.climb == -0.75f && o.heading == 271 &&
            o.throttle == 42, "  groundspeed alt climb heading throttle"); }

    { Msg m; BatteryStatus o;
      check(decodeHex("fd290000070101930000d2040000ffffffff4e0ca041ffffffffffffffffffffffffffffffffffff"
                      "66080101033f08070000017071", m) && decode(m, o), "BATTERY_STATUS");
      check(o.cellsMv[0] == 16800 && o.cellsMv[1] == 0xFFFF, "  voltages[0] 16800 mV, rest absent");
      check(o.current10mA == 2150 && o.consumedMah == 1234 && o.remainingPct == 63, "  current consumed remaining");
      check(o.temperatureCdeg == 3150 && o.timeRemainingS == 1800, "  temperature, time_remaining (extension)"); }

    { Msg m; HomePosition o;
      check(decodeHex("fd1c0000070101f2000093feebea16cfe8589ae908000000000000000000cdccccbd0000803f8471", m)
            && decode(m, o), "HOME_POSITION");
      check(o.latE7 == -353632621 && o.lonE7 == 1491652374 && o.altMm == 584090 && near(o.z, -0.1),
            "  lat lon alt z"); }

    { Msg m; ExtendedSysState o;
      check(decodeHex("fd020000070101f5000000029c2a", m) && decode(m, o) && o.landedState == 2,
            "EXTENDED_SYS_STATE: landed_state = in air"); }

    { Msg m; RadioStatus o;
      check(decodeHex("fd0900000733446d0000b400aa005a280c03075e0b", m) && decode(m, o) && m.sysid == 51,
            "RADIO_STATUS (from a SiK radio, sysid 51)");
      check(o.rssi == 90 && o.remRssi == 40 && o.noise == 3 && o.remNoise == 7 && o.rxErrors == 180 &&
            o.fixed == 170 && o.txBuf == 12, "  rssi remrssi noise remnoise rxerrors fixed txbuf"); }

    { Msg m; NamedValue o;
      check(decodeHex("fd0e00000701bffb0000cd8101000000603f4b5f76696f71e09d", m) && decode(m, o) &&
            m.compid == 191, "NAMED_VALUE_FLOAT (from the companion, compid 191)");
      check(o.name == "K_vioq" && o.value == 0.875 && !o.isInt && o.timeBootMs == 98765u, "  name value");
      Msg m2; NamedValue o2;
      check(decodeHex("fd0f00000701bffc0000cd810100fdffffff4b5f73746174653288", m2) && decode(m2, o2) &&
            o2.name == "K_state" && o2.value == -3 && o2.isInt, "NAMED_VALUE_INT"); }

    { Msg m; AutopilotVersion o;
      check(decodeHex("fd280000070101940000efff0000000000000000000000000000ff02070400000000000000000000"
                      "090009124057a1b2c3d4527b", m) && decode(m, o), "AUTOPILOT_VERSION");
      check(o.flightSw == 0x040702FFu && o.versionString() == "4.7.2", "  flight_sw_version -> \"4.7.2\"");
      check(o.flightCustom[0] == 0xa1 && o.flightCustom[3] == 0xd4 && o.boardVersion == 0x00090000u,
            "  git hash bytes, board version"); }

    { Msg m; Vibration o;
      check(decodeHex("fd1e0000070101f10000404b4c000000000000006040000088400000904101000000020000002c01e49f",
                      m) && decode(m, o), "VIBRATION");
      check(o.x == 3.5f && o.y == 4.25f && o.z == 18.f && o.clip[0] == 1 && o.clip[2] == 300,
            "  x y z clipping"); }

    { Msg m; EkfStatusReport o;
      check(decodeHex("fd160000070101c100000000803e0000003f0000003e0000803d000000003f031308", m) &&
            decode(m, o), "EKF_STATUS_REPORT");
      check(o.flags == 831 && o.velVar == 0.25f && o.posHorizVar == 0.5f && o.compassVar == 0.0625f,
            "  flags (u16 at 20) and variances"); }

    { Msg m; StatusText o;
      check(decodeHex("fd1f0000070101fd00000350726541726d3a204e65656420506f736974696f6e20457374696d6174653ea8",
                      m) && decode(m, o), "STATUSTEXT");
      check(o.severity == 3 && o.text == "PreArm: Need Position Estimate", "  severity and text"); }

    { Msg m; GpsRawInt o;
      check(decodeHex("fd1e00000701011800007b0000000000000093feebea16cfe8589ae908007900ffff45012823030e1d74",
                      m) && decode(m, o), "GPS_RAW_INT");
      check(o.fixType == 3 && o.sats == 14 && o.eph == 121 && o.latE7 == -353632621, "  fix sats eph lat");
      check(o.hAccMm == 0, "  h_acc absent (extension truncated) reads 0");
      Msg m2; GpsRawInt o2;
      check(decodeHex("fd2400000701011800007b0000000000000093feebea16cfe8589ae908007900ffff45012823030e00000000"
                      "3a073c9e", m2) && decode(m2, o2) && o2.hAccMm == 1850,
            "  h_acc = 1850 mm (u32 extension at 34)"); }

    { Msg m; CommandAck o;
      check(decodeHex("fd0a00000701014d00009001040000000000ffbea21c", m) && decode(m, o), "COMMAND_ACK");
      check(o.command == 400 && o.result == 4 && o.targetSys == 255 && o.targetComp == 190,
            "  command result target"); }

    { Msg m; RcChannels o;
      check(decodeHex("fd2a0000070101410000e80300004c04b00414057805dc054006a40608076c07d007f203fc03060410041a"
                      "0424040000000010c8a4ef", m) && decode(m, o), "RC_CHANNELS");
      check(o.count == 16 && o.ch[0] == 1100 && o.ch[9] == 2000 && o.ch[15] == 1060 && o.rssi == 200,
            "  chancount (u8 at 40), channels, rssi"); }

    { Msg m; ParamValue o;
      check(decodeHex("fd19000007010116000000007a44d204370257504e41565f5350454544000000000009eec4", m) &&
            decode(m, o), "PARAM_VALUE");
      check(o.id == "WPNAV_SPEED" && o.value == 1000.f && o.count == 1234 && o.index == 567 && o.type == 9,
            "  id value count index type");
      Msg m2; ParamValue o2;
      check(decodeHex("fd19000007010116000000004040d2040c004142434445464748494a4b4c4d4e4f50029e6c", m2) &&
            decode(m2, o2) && o2.id == "ABCDEFGHIJKLMNOP" && o2.type == PARAM_INT8,
            "  a 16-character name has no NUL, and still reads whole"); }

    { Msg m; Attitude a;
      check(!decode(m, a), "a decoder refuses another message's id"); }

    // --- encoders, as the ground station sends them (255/190) -------------
    {
        Codec c(255, 190);
        Payload d; uint8_t o[300];
        for (int i = 0; i < 7; ++i) c.frame(MSG_HEARTBEAT, d, o);   // seq 7
        int n = c.frame(MSG_HEARTBEAT, heartbeatPayload(MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, 0), o);
        check(hex(o, n) == "fd09000007ffbe0000000000000006080000031f99", "encode HEARTBEAT as a GCS");
        Codec c2(255, 190);
        for (int i = 0; i < 7; ++i) c2.frame(MSG_HEARTBEAT, d, o);
        n = c2.frame(MSG_COMMAND_LONG, commandLongPayload(1, 1, CMD_SET_MESSAGE_INTERVAL, 0, 30, 100000), o);
        check(hex(o, n) == "fd20000007ffbe4c00000000f0410050c3470000000000000000000000000000000000000000ff01010129f0",
              "encode COMMAND_LONG SET_MESSAGE_INTERVAL(ATTITUDE, 10 Hz)");
        // The same golden test_mavlink.cpp pins for the companion's origin
        // (sysid 42/191, seq 7): one encoder, both sides.
        Codec c3(42, 191);
        for (int i = 0; i < 7; ++i) c3.frame(MSG_HEARTBEAT, d, o);
        n = c3.frame(MSG_SET_GPS_GLOBAL_ORIGIN, setGpsGlobalOriginPayload(1, 60.1699, 24.9384, 25.0), o);
        check(hex(o, n) == "fd0d0000072abf300000b832dd23404cdd0ea8610000016e4d",
              "encode SET_GPS_GLOBAL_ORIGIN (60.1699 24.9384 25 m)");
        // The parameter protocol, as the ground station sends it (255/190, seq 7).
        auto at7 = [&](uint32_t id, const Payload& pl) {
            Codec c4(255, 190);
            for (int i = 0; i < 7; ++i) c4.frame(MSG_HEARTBEAT, d, o);
            return hex(o, c4.frame(id, pl, o));
        };
        check(at7(MSG_PARAM_REQUEST_LIST, paramRequestListPayload(1, 1)) == "fd02000007ffbe15000001016a29",
              "encode PARAM_REQUEST_LIST");
        check(at7(MSG_PARAM_REQUEST_READ, paramRequestReadPayload(1, 1, "", 42)) == "fd04000007ffbe1400002a000101f3a3",
              "encode PARAM_REQUEST_READ by index (name empty)");
        check(at7(MSG_PARAM_REQUEST_READ, paramRequestReadPayload(1, 1, "EK3_SRC1_VELXY", -1)) ==
                  "fd12000007ffbe140000ffff0101454b335f535243315f56454c585979b4",
              "encode PARAM_REQUEST_READ by name");
        check(at7(MSG_PARAM_SET, paramSetPayload(1, 1, "FS_GCS_ENABLE", 1.f, PARAM_INT8)) ==
                  "fd17000007ffbe1700000000803f010146535f4743535f454e41424c45000000021754",
              "encode PARAM_SET (INT8)");
        check(at7(MSG_PARAM_SET, paramSetPayload(1, 1, "ABCDEFGHIJKLMNOP", -2.5f, PARAM_REAL32)) ==
                  "fd17000007ffbe170000000020c001014142434445464748494a4b4c4d4e4f5009791a",
              "encode PARAM_SET with a full 16-character name");
    }

    // --- the raw-frame sink ------------------------------------------------
    {
        // A known frame, an unknown id (SYSTEM_TIME, 2, not in the table),
        // a signed frame, and a corrupted copy of the first: the sink sees the
        // first three byte-exact, in order, and not the corrupt one.
        const auto ok  = unhex("fd020000070101f5000000029c2a");
        const auto unk = unhex("fd0c0000070101020000" "000000000000000000000000" "1234");
        const auto sig = unhex("fd1001000701011e0000e8030000cdcccc3dcdcc4cbec3f5c83f539c0040420f000000e8a3f377025f");
        auto bad = ok; bad[11] ^= 1;
        Codec c(255, 190);
        Captured cap;
        c.setRawSink(capture, &cap);
        Msg m;
        int got = 0;
        const std::vector<uint8_t>* all[] = {&ok, &unk, &sig, &bad};
        for (const std::vector<uint8_t>* f : all)
            for (uint8_t b : *f) if (c.feed(b, m)) ++got;
        check(got == 1, "feed() returns only the known, checked, unsigned frame");
        check(cap.frames.size() == 3, "sink saw 3 frames (corrupt one withheld)");
        if (cap.frames.size() == 3) {
            check(cap.frames[0] == ok && cap.kinds[0] == Codec::RAW_OK, "  known frame, byte-exact, RAW_OK");
            check(cap.frames[1] == unk && cap.kinds[1] == Codec::RAW_UNKNOWN_ID, "  unknown id, byte-exact");
            check(cap.frames[2] == sig && cap.kinds[2] == Codec::RAW_SIGNED,
                  "  signed frame, all 13 signature bytes kept");
        }
        check(c.unknownRx() == 1 && c.signedRx() == 1 && c.crcErrors() == 1, "  counters: unknown signed crc");
        check(m.seq == 7, "Msg carries the sender's sequence number");
    }
    {
        // THE SIGNATURE IS CONSUMED, NOT HUNTED THROUGH. A signature that
        // happens to contain 0xFD used to start a phantom frame; whatever
        // followed it was eaten by the phantom. Build a signed frame whose
        // signature bytes include 0xFD and follow it with a real frame.
        auto sig = unhex("fd1001000701011e0000e8030000cdcccc3dcdcc4cbec3f5c83f539c0040420f000000e8a3f377025f");
        sig[sig.size() - 4] = 0xFD;   // inside the 6-byte signature
        const auto ok = unhex("fd020000070101f5000000029c2a");
        Codec c(255, 190);
        Msg m;
        bool got = false;
        for (uint8_t b : sig) c.feed(b, m);
        for (uint8_t b : ok) if (c.feed(b, m)) got = true;
        check(got && m.id == MSG_EXTENDED_SYS_STATE, "a frame right after a signed one is not swallowed");
    }


    // THE MISSION PROTOCOL and the photo report.
    {
        auto enc = [](uint8_t sys, uint8_t comp, uint32_t id, const Payload& p) {
            Codec c(sys, comp);
            uint8_t o[300];
            Payload d;
            for (int i = 0; i < 7; ++i) c.frame(MSG_HEARTBEAT, d, o);   // seq 7
            const int n = c.frame(id, p, o);
            return hex(o, n);
        };
        MissionItemInt it;
        it.targetSys = 1; it.targetComp = 1; it.seq = 3; it.command = CMD_NAV_WAYPOINT; it.p1 = 2.5f;
        it.x = 614123456; it.y = 238765432; it.z = 25.f;
        const char* itemHex = "fd25000007ffbe49000000002040000000000000000000000000c0c79a2478453b0e0000c8410300100001010600018c1e";
        check(enc(255, 190, MSG_MISSION_ITEM_INT, missionItemIntPayload(it)) == itemHex, "MISSION_ITEM_INT encodes");
        Msg m; MissionItemInt back;
        check(decodeHex(itemHex, m) && decode(m, back) && back.seq == 3 && back.command == 16 && back.x == 614123456 &&
              back.z == 25.f && back.frame == MAV_FRAME_GLOBAL_RELATIVE_ALT_INT && back.autocontinue == 1,
              "  and decodes");
        check(enc(255, 190, MSG_MISSION_COUNT, missionCountPayload(1, 1, 6)) == "fd04000007ffbe2c000006000101b5ca",
              "MISSION_COUNT encodes");
        check(enc(255, 190, MSG_MISSION_REQUEST_LIST, missionRequestListPayload(1, 1)) == "fd02000007ffbe2b000001014a79",
              "MISSION_REQUEST_LIST encodes");
        MissionRequest rq;
        check(decodeHex("fd0400000701013300000400ffbefdc8", m) && decode(m, rq) && rq.seq == 4 && rq.isInt &&
              rq.targetSys == 255 && rq.targetComp == 190, "MISSION_REQUEST_INT decodes");
        check(decodeHex("fd0400000701012800000200ffbe610d", m) && decode(m, rq) && rq.seq == 2 && !rq.isInt,
              "MISSION_REQUEST (the older one) decodes");
        MissionAck ack;
        check(decodeHex("fd0200000701012f0000ffbe3ebd", m) && decode(m, ack) && ack.type == MAV_MISSION_ACCEPTED &&
              ack.targetComp == 190, "MISSION_ACK decodes (accepted)");
        MissionCurrent cur;
        check(decodeHex("fd0300000701012a0000050008fac6", m) && decode(m, cur) && cur.seq == 5 && cur.total == 8,
              "MISSION_CURRENT decodes");
        MissionItemReached rc;
        check(decodeHex("fd0100000701012e000004d07a", m) && decode(m, rc) && rc.seq == 4, "MISSION_ITEM_REACHED decodes");
        CameraImageCaptured cam;
        cam.timeBootMs = 123456; cam.latE7 = 614123456; cam.lonE7 = 238765432; cam.altMm = 152300; cam.relAltMm = 20500;
        cam.imageIndex = 3; cam.cameraId = 1; cam.captureResult = 1; cam.fileUrl = "photos/IMG_0003.jpg";
        const char* camHex = "fd4500000701bf070100000000000000000040e20100c0c79a2478453b0eec520200145000000000803f0000"
                             "0000000000000000000003000000010170686f746f732f494d475f303030332e6a7067d47e";
        check(enc(1, 191, MSG_CAMERA_IMAGE_CAPTURED, cameraImageCapturedPayload(cam)) == camHex,
              "CAMERA_IMAGE_CAPTURED encodes");
        CameraImageCaptured cb;
        check(decodeHex(camHex, m) && decode(m, cb) && cb.imageIndex == 3 && cb.fileUrl == "photos/IMG_0003.jpg" &&
              cb.relAltMm == 20500 && cb.q[0] == 1.f, "  and decodes (file url, index, altitude)");
    }

    if (failures) { std::printf("%d FAILURE(S)\n", failures); return 1; }
    std::printf("all passed\n");
    return 0;
}
