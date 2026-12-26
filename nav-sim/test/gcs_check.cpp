// `kestrel gcs`'s core (kestrel_gcs_core.hpp), with no window and no
// autopilot: the Vehicle state machine, the .tlog round trip, replay, and the
// live link against a fake autopilot on a UDP loopback (ByteLink on both
// ends, so the test needs no socket code of its own and runs on Windows too).
#include "kestrel_gcs_core.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

using namespace kgcs;

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

// Payloads in WIRE order, for the messages the tests send. The decoders
// reading them back are pinned against pymavlink (test_mavlink_msgs.cpp), so
// a wrong offset here fails there first.
static mav::Payload hb(uint8_t type, uint8_t ap, uint32_t mode, bool armed) {
    return mav::heartbeatPayload(type, ap, armed ? mav::MODE_FLAG_SAFETY_ARMED : 0, mode, 4);
}
static mav::Payload attitude(uint32_t ms, float r, float p, float y) {
    mav::Payload q; q.u32(ms); q.f32(r); q.f32(p); q.f32(y); q.f32(0); q.f32(0); q.f32(0); return q;
}
static mav::Payload localNed(uint32_t ms, float x, float y, float z) {
    mav::Payload q; q.u32(ms); q.f32(x); q.f32(y); q.f32(z); q.f32(0); q.f32(0); q.f32(0); return q;
}
static mav::Payload statustext(uint8_t sev, const char* s) {
    mav::Payload q; q.u8(sev);
    for (int i = 0; i < 50; ++i) q.u8(*s ? uint8_t(*s++) : 0);
    q.u16(0); q.u8(0); return q;
}
static mav::Payload namedFloat(const char* name, float v) {
    mav::Payload q; q.u32(1); q.f32(v);
    for (int i = 0; i < 10; ++i) q.u8(*name ? uint8_t(*name++) : 0);
    return q;
}

// Frames a payload as (sys, comp) and feeds it to the vehicle the way the
// link does: every frame's header through the raw sink, decoded messages
// through onMsg.
struct Sink { Vehicle* v = nullptr; double t = 0; };
static void sinkFn(void* u, const uint8_t* f, int n, mav::Codec::RawKind) {
    auto* s = static_cast<Sink*>(u);
    s->v->onFrame(f, n, s->t);
}
static void feedFrame(mav::Codec& rx, Sink& sk, Vehicle& v, const uint8_t* b, int n, double t) {
    sk.v = &v; sk.t = t;
    rx.setRawSink(sinkFn, &sk);
    mav::Msg m;
    for (int i = 0; i < n; ++i) if (rx.feed(b[i], m)) v.onMsg(m, t);
}
struct Feeder {
    mav::Codec tx{1, 1}, rx{255, 190};
    Sink sk;
    void to(Vehicle& v, uint8_t sys, uint8_t comp, uint32_t id, const mav::Payload& p, double t) {
        tx.setIds(sys, comp);
        uint8_t b[300];
        const int n = tx.frame(id, p, b);
        feedFrame(rx, sk, v, b, n, t);
    }
};

static void vehicleTests() {
    std::printf("Vehicle\n");
    Vehicle v;
    Feeder f;
    // A companion and another GCS speak first: neither is followed.
    f.to(v, 1, 191, mav::MSG_HEARTBEAT, hb(mav::MAV_TYPE_ONBOARD_CONTROLLER, mav::MAV_AUTOPILOT_INVALID, 0, false), 0.0);
    f.to(v, 254, 190, mav::MSG_HEARTBEAT, hb(mav::MAV_TYPE_GCS, mav::MAV_AUTOPILOT_INVALID, 0, false), 0.1);
    CHECK(!v.locked());
    // The autopilot: followed from here on.
    f.to(v, 1, 1, mav::MSG_HEARTBEAT, hb(2, mav::MAV_AUTOPILOT_ARDUPILOTMEGA, 0, false), 0.2);
    CHECK(v.locked() && v.sysid == 1 && v.compid == 1);
    CHECK(modeName(v.mavType, v.mode) == "STABILIZE" && !v.armed);
    CHECK(v.linkUp(0.2) && v.linkUp(3.1) && !v.linkUp(3.3));
    // Another autopilot (sysid 2) never takes over, and its heartbeat does
    // not keep the link "up".
    f.to(v, 2, 1, mav::MSG_HEARTBEAT, hb(2, mav::MAV_AUTOPILOT_ARDUPILOTMEGA, 5, true), 0.3);
    CHECK(v.sysid == 1 && v.mode == 0 && !v.armed);
    // Mode change, armed, logged once.
    f.to(v, 1, 1, mav::MSG_HEARTBEAT, hb(2, mav::MAV_AUTOPILOT_ARDUPILOTMEGA, 4, true), 1.2);
    f.to(v, 1, 1, mav::MSG_HEARTBEAT, hb(2, mav::MAV_AUTOPILOT_ARDUPILOTMEGA, 4, true), 2.2);
    CHECK(v.armed && modeName(v.mavType, v.mode) == "GUIDED");
    CHECK(v.modeChanges.size() == 1 && v.modeChanges[0].from == 0 && v.modeChanges[0].to == 4);
    CHECK(modeName(1, 4) == "mode 4");    // not a copter: no copter names
    // Attitude from the vehicle is taken; the same id from sysid 2 is not.
    f.to(v, 1, 1, mav::MSG_ATTITUDE, attitude(1000, 0.1f, -0.2f, 1.5f), 2.3);
    f.to(v, 2, 1, mav::MSG_ATTITUDE, attitude(1000, 9.f, 9.f, 9.f), 2.4);
    CHECK(v.attT == 2.3 && v.att.roll == 0.1f && v.att.yaw == 1.5f);
    // The track: at most 10 Hz.
    for (int i = 0; i < 40; ++i) f.to(v, 1, 1, mav::MSG_LOCAL_POSITION_NED, localNed(0, float(i), 0, -2), 3.0 + i * 0.025);
    CHECK(v.track.size() >= 10 && v.track.size() <= 11);
    CHECK(v.localT > 3.9 && v.local.z == -2.f);
    // The companion's K line and named values, from its own ids.
    f.to(v, 1, 191, mav::MSG_STATUSTEXT, statustext(6, "K SCRIPT LIVE RC GO"), 4.0);
    f.to(v, 1, 191, mav::MSG_NAMED_VALUE_FLOAT, namedFloat("K_vioq", 0.875f), 4.1);
    CHECK(v.kLine == "K SCRIPT LIVE RC GO" && v.kComp == 191 && v.kLineT == 4.0);
    CHECK(v.named.count("K_vioq") && v.named["K_vioq"].value == 0.875 && v.named["K_vioq"].compid == 191);
    // The autopilot's own PreArm text lands in the log with its source.
    f.to(v, 1, 1, mav::MSG_STATUSTEXT, statustext(3, "PreArm: Need Position Estimate"), 4.2);
    CHECK(v.texts.size() == 2 && v.texts.back().severity == 3 && v.texts.back().compid == 1);
}

static void lossTest() {
    std::printf("sequence gaps\n");
    Vehicle v;
    mav::Codec tx(1, 1), rx(255, 190);
    Sink sk;
    uint8_t b[300];
    auto push = [&](uint32_t id, const mav::Payload& p, bool deliver) {
        const int n = tx.frame(id, p, b);
        if (deliver) feedFrame(rx, sk, v, b, n, 0.0);
    };
    // Drop one in ten, across a seq wrap. Every fourth delivered frame is an
    // id this codec has no decoder for (SYSTEM_TIME, framed by hand below):
    // it is NOT a loss, though onMsg never sees it.
    for (int i = 0; i < 300; ++i) {
        if (i % 4 == 3) {
            // SYSTEM_TIME (id 2) has no CRC_EXTRA here, so frame it raw.
            uint8_t raw[] = {0xFD, 1, 0, 0, 0, 1, 1, 2, 0, 0, 0, 0x12, 0x34};
            raw[4] = uint8_t(i);           // tx's counter would have been here
            mav::Payload dummy; uint8_t o[300];
            tx.frame(mav::MSG_HEARTBEAT, dummy, o);   // keep tx's seq in step
            if (i % 10 != 5) feedFrame(rx, sk, v, raw, int(sizeof raw), 0.0);
            continue;
        }
        push(mav::MSG_HEARTBEAT, hb(2, 3, 0, false), i % 10 != 5);
    }
    // 30 dropped, each right after a delivered frame, one of them across the
    // 255 -> 0 wrap: all 30 counted, none invented.
    CHECK(v.lostFromVehicle == 30);
    // 270 delivered, but the first is heard before the station has locked on
    // to the autopilot (its heartbeat is what locks it): 30 / (269 + 30).
    CHECK(v.framesFromVehicle == 269);
    CHECK(std::fabs(v.lossFraction() - 30.0 / 299.0) < 1e-9);
}

// In the working directory: ctest runs this in the build tree.
static std::string tmpPath(const char* name) { return std::string(name); }

static void tlogTests() {
    std::printf("tlog\n");
    const std::string p = tmpPath("gcs_check.tlog");
    std::vector<std::vector<uint8_t>> frames;
    {
        TlogWriter w;
        CHECK(w.open(p));
        mav::Codec c(1, 1);
        uint8_t b[300];
        // A synthetic 20 s flight: 1 Hz heartbeat, 10 Hz attitude, 5 Hz
        // position round a 10 m circle.
        const uint64_t us0 = 1764600000000000ull;
        for (int k = 0; k <= 200; ++k) {
            const double t = k * 0.1;
            const uint64_t us = us0 + uint64_t(t * 1e6);
            int n;
            if (k % 10 == 0) {
                n = c.frame(mav::MSG_HEARTBEAT, hb(2, 3, 4, true), b);
                w.write(us, b, n); frames.emplace_back(b, b + n);
            }
            if (k == 1) {
                // An EKF origin at SITL's CMAC, AFTER the first heartbeat (a
                // station only follows an autopilot it has heard): the map
                // ctests place this flight over gcs_map_check's synthetic map.
                mav::Payload q;
                q.i32(-353632621); q.i32(1491652374); q.i32(584090); q.u64(0);
                n = c.frame(mav::MSG_GPS_GLOBAL_ORIGIN, q, b);
                w.write(us, b, n); frames.emplace_back(b, b + n);
            }
            n = c.frame(mav::MSG_ATTITUDE, attitude(uint32_t(t * 1000), 0.05f, 0.f, float(t * 0.3)), b);
            w.write(us, b, n); frames.emplace_back(b, b + n);
            if (k % 2 == 0) {
                n = c.frame(mav::MSG_LOCAL_POSITION_NED,
                            localNed(uint32_t(t * 1000), float(10 * std::cos(t * 0.3)),
                                     float(10 * std::sin(t * 0.3)), -5.f), b);
                w.write(us, b, n); frames.emplace_back(b, b + n);
            }
        }
        CHECK(w.records() == long(frames.size()));
    }
    {
        TlogReader r;
        CHECK(r.open(p));
        uint64_t us = 0, prev = 0;
        std::vector<uint8_t> f;
        size_t i = 0;
        bool same = true, ordered = true;
        while (r.next(us, f)) {
            if (i >= frames.size() || f != frames[i]) same = false;
            if (us < prev) ordered = false;
            prev = us;
            ++i;
        }
        CHECK(i == frames.size() && same && ordered);
    }
    // Replay, flat out: the Vehicle ends where the flight ended, on the
    // LOG's clock -- so the link reads up at its end, 20 s in.
    {
        GcsLink g;
        GcsLink::Options o;
        o.replay = p;
        o.speed = 0;
        std::string why;
        CHECK(g.start(o, why));
        for (int i = 0; i < 200 && !g.replayDone(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        CHECK(g.replayDone());
        double now = 0;
        const Vehicle v = g.snapshot(now);
        CHECK(std::fabs(now - 20.0) < 1e-6);
        CHECK(v.locked() && v.linkUp(now) && v.armed && modeName(v.mavType, v.mode) == "GUIDED");
        CHECK(v.track.size() >= 95 && v.track.size() <= 101);
        CHECK(v.lostFromVehicle == 0);
        CHECK(v.originT >= 0 && v.origin.latE7 == -353632621);
    }
    // Kept, under a fixed name: the kestrel_gcs_replay ctest replays it
    // through `kestrel gcs` and renders the station.
    std::remove("gcs_replay_fixture.tlog");
    std::rename(p.c_str(), "gcs_replay_fixture.tlog");
}

// THE LIVE LINK. A fake autopilot on udp:PORT (ByteLink answers whoever spoke
// last) heartbeats once the station has spoken. Asserts the station's side of
// the conversation: it heartbeats as a GCS, and once linked it asks for every
// stream in its set by SET_MESSAGE_INTERVAL, addressed to the autopilot; and
// the .tlog holds both directions.
static void liveTest() {
    std::printf("live link (UDP loopback)\n");
    const int port = 14650 + int(std::chrono::steady_clock::now().time_since_epoch().count() % 300);
    ByteLink ap;
    if (!ap.open("udp:" + std::to_string(port), 0)) { std::printf("  cannot bind udp:%d: skipped\n", port); return; }
    GcsLink g;
    GcsLink::Options o;
    o.connect = "udpout:127.0.0.1:" + std::to_string(port);
    o.tlog = tmpPath("gcs_check_live.tlog");
    std::string why;
    CHECK(g.start(o, why));

    mav::Codec apTx(1, 1), apRx(1, 1);
    int gcsHeartbeats = 0;
    std::vector<int> asked;
    bool addressed = true;
    const auto t0 = std::chrono::steady_clock::now();
    auto el = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    double lastHb = -1;
    while (el() < 3.5) {
        uint8_t b[2048];
        const int n = ap.read(b, sizeof b);
        mav::Msg m;
        for (int i = 0; i < n; ++i) {
            if (!apRx.feed(b[i], m)) continue;
            if (m.id == mav::MSG_HEARTBEAT) {
                mav::Heartbeat h; mav::decode(m, h);
                if (h.type == mav::MAV_TYPE_GCS && m.sysid == 255 && m.compid == 190) ++gcsHeartbeats;
            }
            if (m.id == mav::MSG_COMMAND_LONG && m.u16(28) == mav::CMD_SET_MESSAGE_INTERVAL) {
                asked.push_back(int(m.f32(0)));
                if (m.u8(30) != 1 || m.u8(31) != 1) addressed = false;
            }
        }
        if (gcsHeartbeats > 0 && el() - lastHb >= 0.5) {      // the station has spoken: answer
            uint8_t o2[300];
            const int k = apTx.frame(mav::MSG_HEARTBEAT, hb(2, 3, 0, false), o2);
            ap.write(o2, k);
            lastHb = el();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    double now = 0;
    const Vehicle v = g.snapshot(now);
    const LinkStats st = g.stats();
    g.stop();
    CHECK(gcsHeartbeats >= 3);
    CHECK(v.locked() && v.linkUp(now));
    bool all = true;
    for (const auto& s : GcsLink::streamSet()) {
        bool found = false;
        for (int a : asked) if (a == int(s.first)) found = true;
        if (!found) { std::printf("  stream %u never requested\n", s.first); all = false; }
    }
    CHECK(all && addressed);
    // Both directions in the log: our heartbeats (255) and theirs (1).
    TlogReader r;
    CHECK(r.open(o.tlog));
    uint64_t us; std::vector<uint8_t> f;
    int from255 = 0, from1 = 0;
    while (r.next(us, f)) { if (f[5] == 255) ++from255; if (f[5] == 1) ++from1; }
    CHECK(from255 >= 3 && from1 >= 3);
    CHECK(st.framesRx >= 3);
    std::remove(o.tlog.c_str());
}

// A TCP LINK TO NOBODY MUST NOT HOLD UP THE CALLER. The GCS tab starts the
// station on the window's thread, and a blocking connect to a SITL that is not
// running took ~2 s to fail on Windows: clicking the tab froze the window.
// start() must return at once (the link thread connects, and keeps retrying),
// stop() within one bounded attempt, and a connect that is never answered (an
// address that drops the SYN) gives up within ByteLink::kConnectMs.
static void tcpNobodyTest() {
    std::printf("tcp link to nobody (never blocks the caller)\n");
    using clk = std::chrono::steady_clock;
    auto since = [](clk::time_point t) { return std::chrono::duration<double>(clk::now() - t).count(); };
    GcsLink g;
    GcsLink::Options o;
    o.connect = "tcp:127.0.0.1:" + std::to_string(15900 + int(clk::now().time_since_epoch().count() % 90));
    std::string why;
    clk::time_point t = clk::now();
    CHECK(g.start(o, why));
    const double started = since(t);
    std::printf("  start %.3f s\n", started);
    CHECK(started < 0.2);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    double now = 0;
    CHECK(!g.snapshot(now).locked());
    t = clk::now();
    g.stop();
    const double stopped = since(t);
    std::printf("  stop %.3f s\n", stopped);
    CHECK(stopped < ByteLink::kConnectMs / 1000.0 + 0.5);

    ByteLink l;
    t = clk::now();
    const bool opened = l.open("tcp:10.255.255.1:5762", 0);      // unrouted: dropped or refused
    const double tried = since(t);
    std::printf("  unanswered connect gave up after %.3f s\n", tried);
    CHECK(!opened);
    CHECK(tried < ByteLink::kConnectMs / 1000.0 + 0.5);
}


// THE MISSION UPLOAD (MissionService): COUNT re-sent until the first request,
// each item asked for answered with its own seq and our targets, ACCEPTED only
// after the last item was asked for, and silence turned into "no reply".
static void missionTests() {
    using P = std::vector<std::pair<uint32_t, mav::Payload>>;
    std::vector<mav::MissionItemInt> items(4);
    items[1].command = mav::CMD_NAV_TAKEOFF; items[1].z = 20;
    items[2].command = mav::CMD_NAV_WAYPOINT; items[2].x = 614000000; items[2].y = 238000000; items[2].z = 20;
    items[3].command = mav::CMD_NAV_RETURN_TO_LAUNCH;
    MissionService ms;
    ms.upload(items, 0.0);
    CHECK(ms.status().state == MissionUpload::SENDING && ms.status().count == 4);
    P out;
    ms.tick(0.0, 1, 1, out);
    CHECK(out.size() == 1 && out[0].first == mav::MSG_MISSION_COUNT);
    out.clear(); ms.tick(1.0, 1, 1, out);
    CHECK(out.empty());                                   // not yet: kRetryS
    out.clear(); ms.tick(1.6, 1, 1, out);
    CHECK(out.size() == 1 && out[0].first == mav::MSG_MISSION_COUNT);   // re-sent
    auto req = [&](uint16_t seq, double t) {
        mav::MissionRequest r; r.seq = seq; r.targetSys = 255; r.targetComp = 190; r.isInt = true;
        ms.onRequest(r, 255, 190, t);
    };
    for (uint16_t k = 0; k < 4; ++k) {
        req(k, 2.0 + k);
        out.clear(); ms.tick(2.0 + k, 1, 1, out);
        CHECK(out.size() == 1 && out[0].first == mav::MSG_MISSION_ITEM_INT);
        mav::Msg m;
        m.id = mav::MSG_MISSION_ITEM_INT;
        std::memcpy(m.pay, out[0].second.b, size_t(out[0].second.n));
        m.len = 38;
        mav::MissionItemInt back;
        CHECK(mav::decode(m, back) && back.seq == k && back.targetSys == 1 && back.targetComp == 1);
        if (k == 2) CHECK(back.command == mav::CMD_NAV_WAYPOINT && back.x == 614000000);
        if (k == 2) {                                     // an early ACCEPTED is not this upload's
            mav::MissionAck a; a.targetSys = 255; a.targetComp = 190; a.type = mav::MAV_MISSION_ACCEPTED;
            ms.onAck(a, 255, 190, 4.5);
            CHECK(ms.status().state == MissionUpload::SENDING);
        }
    }
    mav::MissionAck ok; ok.targetSys = 255; ok.targetComp = 190; ok.type = mav::MAV_MISSION_ACCEPTED;
    ms.onAck(ok, 255, 190, 6.0);
    CHECK(ms.status().state == MissionUpload::ACCEPTED && ms.status().highest == 3);
    // A refusal, in words.
    ms.upload(items, 10.0);
    req(0, 10.5);
    mav::MissionAck bad = ok; bad.type = 4;               // MAV_MISSION_NO_SPACE
    ms.onAck(bad, 255, 190, 11.0);
    CHECK(ms.status().state == MissionUpload::REJECTED && ms.status().why == "no space");
    // Nobody there: four COUNTs, then NO REPLY.
    MissionService quiet;
    quiet.upload(items, 0.0);
    for (double t = 0; t < 10.0; t += 0.25) { out.clear(); quiet.tick(t, 1, 1, out); }
    CHECK(quiet.status().state == MissionUpload::NO_REPLY);
    // The photos: one per image index, the companion's ids kept.
    Vehicle v;
    mav::CameraImageCaptured c;
    c.imageIndex = 3; c.latE7 = 614000123; c.fileUrl = "file:///tmp/IMG_0003.jpg";
    mav::Codec tx(1, 191);
    uint8_t fr[300];
    const int n = tx.frame(mav::MSG_CAMERA_IMAGE_CAPTURED, mav::cameraImageCapturedPayload(c), fr);
    mav::Codec rx(255, 190);
    mav::Msg m;
    for (int i = 0; i < n; ++i)
        if (rx.feed(fr[i], m)) { v.onMsg(m, 1.0); v.onMsg(m, 2.0); }
    CHECK(v.photos.size() == 1 && v.photos[0].c.imageIndex == 3 && v.photos[0].compid == 191 &&
          v.photos[0].c.fileUrl == "file:///tmp/IMG_0003.jpg" && v.photos[0].t == 2.0);
}

// ANOTHER BOOT: what was the last one's is dropped, not shown as current.
static void rebootTests() {
    std::printf("a reboot\n");
    mav::Codec tx(1, 1), rx(255, 190);
    auto feed = [&](Vehicle& v, uint32_t id, const mav::Payload& p, double t) {
        uint8_t f[300];
        const int n = tx.frame(id, p, f);
        mav::Msg m;
        for (int i = 0; i < n; ++i) if (rx.feed(f[i], m)) v.onMsg(m, t);
    };
    auto flown = [&](double upS) {
        Vehicle v;
        feed(v, mav::MSG_HEARTBEAT, hb(2, 3, 4, false), 1.0);
        feed(v, mav::MSG_ATTITUDE, attitude(uint32_t(upS * 1000), 0, 0, 0), 1.0);
        feed(v, mav::MSG_LOCAL_POSITION_NED, localNed(uint32_t(upS * 1000), 1, 2, -3), 1.0);
        v.originT = v.homeT = 1.0; v.origin.latE7 = 473977418; v.firmware = "4.7.2";
        return v;
    };
    Vehicle v = flown(60);
    feed(v, mav::MSG_ATTITUDE, attitude(59500, 0, 0, 0), 1.1);       // overtaken: not a reboot
    CHECK(v.reboots == 0 && v.originT >= 0);
    feed(v, mav::MSG_ATTITUDE, attitude(4000, 0, 0, 0), 9.0);
    CHECK(v.reboots == 1 && v.originT < 0 && v.homeT < 0 && v.firmware.empty() && v.track.empty());
    CHECK(!v.texts.empty() && v.texts.back().text.find("REBOOTED") != std::string::npos);
    feed(v, mav::MSG_ATTITUDE, attitude(4100, 0, 0, 0), 9.1);
    CHECK(v.reboots == 1);
    // During a long silence: 20 s of uptime then, 25 s when next heard, 300 s on.
    v = flown(20);
    feed(v, mav::MSG_ATTITUDE, attitude(25000, 0, 0, 0), 301.0);
    CHECK(v.reboots == 1 && v.originT < 0);
    // The same silence without one; and SITL at a third of real time.
    v = flown(20);
    feed(v, mav::MSG_ATTITUDE, attitude(320000, 0, 0, 0), 301.0);
    CHECK(v.reboots == 0 && v.originT >= 0);
    v = flown(20);
    feed(v, mav::MSG_ATTITUDE, attitude(30000, 0, 0, 0), 31.0);
    CHECK(v.reboots == 0);
    // A message that stopped is not shown on another's age.
    Vehicle w;
    w.globalT = 1.0; w.global.relAltMm = 12000; w.localT = 9.0; w.local.z = -3.f;
    double alt = 0, t = 0;
    CHECK(relAltitude(w, alt, &t) && std::fabs(alt - 3.0) < 1e-6 && t == 9.0);
    w.globalT = 8.8;
    CHECK(relAltitude(w, alt, &t) && std::fabs(alt - 12.0) < 1e-6 && t == 8.8);
}

// AN EARLIER LOG IS NEVER WRITTEN OVER, and connecting to nobody writes none.
static void tlogKept() {
    std::printf("the last flight's log is kept\n");
    const std::string p = tmpPath("gcs_check_kept.tlog");
    auto size = [](const std::string& f) {
        std::ifstream s(f, std::ios::binary | std::ios::ate);
        return s ? long(s.tellg()) : -1L;
    };
    { std::ofstream s(p, std::ios::binary); s << "the last flight"; }
    {
        GcsLink g;
        GcsLink::Options o;
        o.connect = "udpout:127.0.0.1:14999";                      // nobody there
        o.tlog = p;
        std::string why;
        CHECK(g.start(o, why));
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
    }
    CHECK(size(p) == 15);
    std::string moved, moved2;
    TlogWriter w;
    CHECK(w.open(p, &moved) && !moved.empty() && size(moved) == 15);
    const uint8_t b[3] = {1, 2, 3};
    w.write(1, b, 3);
    w.close();
    CHECK(w.open(p, &moved2) && moved2 != moved && size(moved) == 15 && size(moved2) == 11);
    w.close();
    CHECK(!TlogWriter::canWrite("no_such_directory/x.tlog"));
    std::remove(p.c_str()); std::remove(moved.c_str()); std::remove(moved2.c_str());
}

int main() {
    rebootTests();
    tlogKept();
    missionTests();
    vehicleTests();
    lossTest();
    tlogTests();
    liveTest();
    tcpNobodyTest();
    if (fails) { std::printf("gcs_check: %d failure(s)\n", fails); return 1; }
    std::printf("gcs_check: all passed\n");
    return 0;
}
