#include "kestrel_gcs_core.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

namespace kgcs {

namespace {
double steadyS() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

uint64_t nowUsEpoch() {
    return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::system_clock::now().time_since_epoch()).count());
}

bool isCopterType(uint8_t t) {
    // MAV_TYPE: quad 2, coaxial 3, helicopter 4, hexa 13, octo 14, tri 15,
    // dodeca 29, decarotor 35. All fly ArduCopter's mode table.
    return t == 2 || t == 3 || t == 4 || t == 13 || t == 14 || t == 15 || t == 29 || t == 35;
}

std::string modeName(uint8_t mavType, uint32_t m) {
    static const std::map<uint32_t, const char*> kCopter = {
        {0, "STABILIZE"}, {1, "ACRO"}, {2, "ALT_HOLD"}, {3, "AUTO"}, {4, "GUIDED"},
        {5, "LOITER"}, {6, "RTL"}, {7, "CIRCLE"}, {9, "LAND"}, {11, "DRIFT"},
        {13, "SPORT"}, {14, "FLIP"}, {15, "AUTOTUNE"}, {16, "POSHOLD"}, {17, "BRAKE"},
        {18, "THROW"}, {19, "AVOID_ADSB"}, {20, "GUIDED_NOGPS"}, {21, "SMART_RTL"},
        {22, "FLOWHOLD"}, {23, "FOLLOW"}, {24, "ZIGZAG"}, {25, "SYSTEMID"},
        {26, "AUTOROTATE"}, {27, "AUTO_RTL"}, {28, "TURTLE"}};
    if (isCopterType(mavType)) {
        const auto it = kCopter.find(m);
        if (it != kCopter.end()) return it->second;
    }
    return "mode " + std::to_string(m);
}

// ------------------------------------------------------------------ Vehicle
void Vehicle::onMsg(const mav::Msg& m, double t) {
    if (m.id == mav::MSG_HEARTBEAT && m.u8(4) == mav::MAV_TYPE_ONBOARD_CONTROLLER) {
        compHbT = t; compSys = m.sysid; compComp = m.compid;
    }
    if (m.id == mav::MSG_HEARTBEAT && sysid < 0) {
        mav::Heartbeat h;
        mav::decode(m, h);
        // An AUTOPILOT: not another ground station, not a companion computer,
        // not a radio. The first one heard is the one this station follows.
        if (h.autopilot != mav::MAV_AUTOPILOT_INVALID && h.type != mav::MAV_TYPE_GCS &&
            h.type != mav::MAV_TYPE_ONBOARD_CONTROLLER) {
            sysid = m.sysid;
            compid = m.compid;
        }
    }
    const bool fromVehicle = sysid >= 0 && m.sysid == sysid && m.compid == compid;
    if (fromVehicle) lastSeen[m.id] = t;

    switch (m.id) {
    // From anyone: what the companion says arrives under ITS ids, not the
    // autopilot's, whether directly or forwarded by ArduPilot.
    case mav::MSG_STATUSTEXT: {
        mav::StatusText s;
        mav::decode(m, s);
        Text x;
        x.t = t; x.severity = s.severity; x.text = s.text; x.sysid = m.sysid; x.compid = m.compid;
        texts.push_back(x);
        while (texts.size() > kMaxTexts) texts.pop_front();
        if (s.text.size() >= 2 && s.text[0] == 'K' && s.text[1] == ' ') {
            kLine = s.text; kLineT = t; kSys = m.sysid; kComp = m.compid;
        }
        return;
    }
    case mav::MSG_NAMED_VALUE_FLOAT:
    case mav::MSG_NAMED_VALUE_INT: {
        mav::NamedValue v;
        mav::decode(m, v);
        NamedEntry& e = named[v.name];
        e.value = v.value; e.t = t; e.sysid = m.sysid; e.compid = m.compid;
        return;
    }
    case mav::MSG_RADIO_STATUS:          // a SiK radio reports under its own ids
        mav::decode(m, radio); radioT = t;
        return;
    default: break;
    }
    if (!fromVehicle) return;

    switch (m.id) {
    case mav::MSG_HEARTBEAT: {
        mav::Heartbeat h;
        mav::decode(m, h);
        if (hbCount > 0 && h.customMode != mode) modeChanges.push_back({t, mode, h.customMode});
        mode = h.customMode;
        armed = h.armed();
        mavType = h.type;
        autopilot = h.autopilot;
        systemStatus = h.systemStatus;
        hbT = t;
        ++hbCount;
        break;
    }
    case mav::MSG_ATTITUDE:           mav::decode(m, att); attT = t; break;
    case mav::MSG_GLOBAL_POSITION_INT: mav::decode(m, global); globalT = t; break;
    case mav::MSG_GPS_RAW_INT:        mav::decode(m, gps); gpsT = t; break;
    case mav::MSG_VFR_HUD:            mav::decode(m, vfr); vfrT = t; break;
    case mav::MSG_SYS_STATUS:         mav::decode(m, sys); sysT = t; break;
    case mav::MSG_BATTERY_STATUS:     mav::decode(m, batt); battT = t; break;
    case mav::MSG_EKF_STATUS_REPORT:  mav::decode(m, ekf); ekfT = t; break;
    case mav::MSG_HOME_POSITION:      mav::decode(m, home); homeT = t; break;
    case mav::MSG_GPS_GLOBAL_ORIGIN:  mav::decode(m, origin); originT = t; break;
    case mav::MSG_EXTENDED_SYS_STATE: mav::decode(m, ext); extT = t; break;
    case mav::MSG_VIBRATION:          mav::decode(m, vib); vibT = t; break;
    case mav::MSG_RC_CHANNELS:        mav::decode(m, rc); rcT = t; break;
    case mav::MSG_COMMAND_ACK:        mav::decode(m, lastAck); ackT = t; break;
    case mav::MSG_AUTOPILOT_VERSION: {
        mav::AutopilotVersion v;
        mav::decode(m, v);
        firmware = v.versionString();
        break;
    }
    case mav::MSG_LOCAL_POSITION_NED:
        mav::decode(m, local);
        localT = t;
        // 10 Hz, with a hair of slack: 3.1 - 3.0 is 0.0999... in doubles.
        if (lastTrackT_ < 0 || t - lastTrackT_ >= 0.1 - 1e-6) {
            track.push_back({local.x, local.y, local.z});
            lastTrackT_ = t;
            if (track.size() > kMaxTrack) track.erase(track.begin(), track.begin() + kMaxTrack / 10);
        }
        break;
    default: break;
    }
}

void Vehicle::onFrame(const uint8_t* f, int len, double) {
    if (len < 7 || f[0] != 0xFD) return;     // v2 header: STX len incompat compat SEQ SYS COMP
    const uint8_t seq = f[4], sys = f[5], comp = f[6];
    if (sysid < 0 || sys != sysid || comp != compid) { ++framesOther; return; }
    ++framesFromVehicle;
    if (lastSeq_ >= 0) {
        const int gap = (int(seq) - lastSeq_ - 1 + 256) % 256;
        // A gap of more than half the sequence space is the autopilot
        // restarting its counter (a reboot), not 200 lost frames.
        if (gap < 128) lostFromVehicle += gap;
    }
    lastSeq_ = seq;
}

// --------------------------------------------------------------------- tlog
bool TlogWriter::open(const std::string& path) {
    close();
    f_ = std::fopen(path.c_str(), "wb");
    records_ = 0;
    return f_ != nullptr;
}

void TlogWriter::close() {
    if (f_) { std::fclose(f_); f_ = nullptr; }
}

void TlogWriter::write(uint64_t us, const uint8_t* frame, int len) {
    if (!f_) return;
    uint8_t ts[8];
    for (int i = 0; i < 8; ++i) ts[i] = uint8_t(us >> (8 * (7 - i)));   // big-endian
    std::fwrite(ts, 1, 8, f_);
    std::fwrite(frame, 1, size_t(len), f_);
    // Flushed often enough that a station killed mid-flight leaves a log
    // that reads up to the last second, not up to the last buffer.
    if (++records_ % 64 == 0) std::fflush(f_);
}

bool TlogReader::open(const std::string& path) {
    f_ = std::fopen(path.c_str(), "rb");
    return f_ != nullptr;
}

bool TlogReader::next(uint64_t& us, std::vector<uint8_t>& frame) {
    if (!f_) return false;
    uint8_t ts[8];
    if (std::fread(ts, 1, 8, f_) != 8) return false;
    us = 0;
    for (int i = 0; i < 8; ++i) us = (us << 8) | ts[i];
    uint8_t h[3];
    if (std::fread(h, 1, 1, f_) != 1) return false;
    size_t total;
    if (h[0] == 0xFD) {                      // v2: STX len incompat ...
        if (std::fread(h + 1, 1, 2, f_) != 2) return false;
        total = 12 + size_t(h[1]) + ((h[2] & 0x01) ? 13 : 0);
        frame.assign(total, 0);
        frame[0] = h[0]; frame[1] = h[1]; frame[2] = h[2];
        return std::fread(frame.data() + 3, 1, total - 3, f_) == total - 3;
    }
    if (h[0] == 0xFE) {                      // v1: STX len seq sys comp id payload crc
        if (std::fread(h + 1, 1, 1, f_) != 1) return false;
        total = 8 + size_t(h[1]);
        frame.assign(total, 0);
        frame[0] = h[0]; frame[1] = h[1];
        return std::fread(frame.data() + 2, 1, total - 2, f_) == total - 2;
    }
    return false;                            // not a record boundary: stop, do not guess
}

bool tlogPosition(const std::string& path, double& lat, double& lon, std::string& what) {
    TlogReader r;
    if (!r.open(path)) return false;
    mav::Codec c(0, 0);
    Vehicle v;
    uint64_t us = 0;
    std::vector<uint8_t> f;
    double t = 0;
    while (r.next(us, f)) {
        mav::Msg m;
        for (uint8_t b : f)
            if (c.feed(b, m)) v.onMsg(m, t);
        t += 1e-3;
    }
    if (v.homeT >= 0 && (v.home.latE7 || v.home.lonE7)) {
        lat = v.home.latE7 * 1e-7; lon = v.home.lonE7 * 1e-7; what = "home";
        return true;
    }
    if (v.originT >= 0 && (v.origin.latE7 || v.origin.lonE7)) {
        lat = v.origin.latE7 * 1e-7; lon = v.origin.lonE7 * 1e-7; what = "EKF origin";
        return true;
    }
    if (v.globalT >= 0 && (v.global.latE7 || v.global.lonE7)) {
        lat = v.global.latE7 * 1e-7; lon = v.global.lonE7 * 1e-7; what = "last position";
        return true;
    }
    return false;
}

// --------------------------------------------------------------------- link
const std::vector<std::pair<uint32_t, float>>& GcsLink::streamSet() {
    // What the views draw, at the rate they need it. Measured 1219 B/s from
    // ArduCopter 4.7.2 SITL (M0, onboard/docs/gcs_m0_sitl.txt): about a fifth
    // of a 57.6 kbaud SiK radio. The companion's forwarded traffic is what
    // does not fit (9.8 kB/s); see GCS_PLAN.md section 2.
    static const std::vector<std::pair<uint32_t, float>> s = {
        {mav::MSG_ATTITUDE, 10.f},          {mav::MSG_GLOBAL_POSITION_INT, 4.f},
        {mav::MSG_LOCAL_POSITION_NED, 4.f}, {mav::MSG_VFR_HUD, 4.f},
        {mav::MSG_SYS_STATUS, 2.f},         {mav::MSG_BATTERY_STATUS, 1.f},
        {mav::MSG_EKF_STATUS_REPORT, 2.f},  {mav::MSG_GPS_RAW_INT, 2.f},
        {mav::MSG_EXTENDED_SYS_STATE, 1.f}, {mav::MSG_RC_CHANNELS, 2.f},
        {mav::MSG_VIBRATION, 1.f},          {mav::MSG_HOME_POSITION, 0.2f},
    };
    return s;
}

bool GcsLink::start(const Options& o, std::string& why) {
    stop();
    opt_ = o;
    replay_ = !o.replay.empty();
    {
        std::lock_guard<std::mutex> lk(mx_);
        veh_ = Vehicle{};
        st_ = LinkStats{};
        now_ = 0;
    }
    replayDone_ = false;
    if (replay_) {
        TlogReader probe;
        if (!probe.open(o.replay)) { why = "cannot open " + o.replay; return false; }
    } else {
        // A TCP server that is not up YET (SITL still starting) is waited
        // for: the thread retries every 2 s. Anything else that will not open
        // -- a serial port that is not there, a UDP port in use -- is an
        // error now, not a silent retry.
        if (!link_.open(o.connect, o.baud) && o.connect.rfind("tcp:", 0) != 0) {
            why = "cannot open " + o.connect;
            return false;
        }
        codec_.setIds(o.sysid, o.compid);
        codec_.setRawSink(&GcsLink::onRaw, this);
        if (!o.tlog.empty() && !tlog_.open(o.tlog)) {
            link_.close();
            why = "cannot write " + o.tlog;
            return false;
        }
    }
    t0_ = steadyS();
    lastHbTx_ = lastReq_ = -10;
    rateT_ = 0;
    rateBytes_ = 0;
    wasUp_ = false;
    run_ = true;
    th_ = std::thread([this] { replay_ ? runReplay() : runLive(); });
    return true;
}

void GcsLink::stop() {
    run_ = false;
    if (th_.joinable()) th_.join();
    link_.close();
    tlog_.close();
}

Vehicle GcsLink::snapshot(double& now) const {
    std::lock_guard<std::mutex> lk(mx_);
    now = replay_ ? now_ : steadyS() - t0_;
    return veh_;
}

LinkStats GcsLink::stats() const {
    std::lock_guard<std::mutex> lk(mx_);
    return st_;
}

void GcsLink::onRaw(void* self, const uint8_t* f, int n, mav::Codec::RawKind) {
    auto* g = static_cast<GcsLink*>(self);
    g->tlog_.write(nowUsEpoch(), f, n);
    // Called from inside codec_.feed(), which runLive holds mx_ around.
    g->veh_.onFrame(f, n, g->rawNow_);
}

void GcsLink::send(uint32_t msgid, const mav::Payload& p) {
    uint8_t buf[300];
    const int n = codec_.frame(msgid, p, buf);
    if (n <= 0 || !link_.isOpen()) return;
    link_.write(buf, n);
    tlog_.write(nowUsEpoch(), buf, n);       // the log holds both directions
    std::lock_guard<std::mutex> lk(mx_);
    st_.bytesTx += n;
}

void GcsLink::requestStreams(double now, bool all) {
    Vehicle v;
    {
        std::lock_guard<std::mutex> lk(mx_);
        v = veh_;
    }
    if (!v.locked()) return;
    const uint8_t ts = uint8_t(v.sysid), tc = uint8_t(v.compid);
    for (const auto& s : streamSet()) {
        const auto it = v.lastSeen.find(s.first);
        const double period = 1.0 / s.second;
        // Re-ask for anything silent for three of its periods: an autopilot
        // that rebooted has forgotten every interval it was given.
        const bool silent = it == v.lastSeen.end() || now - it->second > std::max(2.0, 3.0 * period);
        if (all || silent)
            send(mav::MSG_COMMAND_LONG,
                 mav::commandLongPayload(ts, tc, mav::CMD_SET_MESSAGE_INTERVAL, 0, float(s.first),
                                         float(1e6 / s.second)));
    }
    // One-shots, until each has been heard once.
    if (v.firmware.empty())
        send(mav::MSG_COMMAND_LONG, mav::commandLongPayload(ts, tc, mav::CMD_REQUEST_MESSAGE, 0,
                                                            float(mav::MSG_AUTOPILOT_VERSION)));
    if (v.originT < 0)
        send(mav::MSG_COMMAND_LONG, mav::commandLongPayload(ts, tc, mav::CMD_REQUEST_MESSAGE, 0,
                                                            float(mav::MSG_GPS_GLOBAL_ORIGIN)));
}

void GcsLink::runLive() {
    uint8_t buf[4096];
    double lastOpenTry = 0;
    while (run_) {
        const double now = steadyS() - t0_;
        int n = 0;
        if (link_.isOpen()) {
            n = link_.read(buf, sizeof buf);
        } else if (now - lastOpenTry > 2.0) {
            // A TCP peer that went away (SITL restarted): try again, quietly.
            lastOpenTry = now;
            link_.open(opt_.connect, opt_.baud);
        }
        if (n > 0) {
            mav::Msg m;
            std::lock_guard<std::mutex> lk(mx_);
            rawNow_ = now;
            for (int i = 0; i < n; ++i)
                if (codec_.feed(buf[i], m)) veh_.onMsg(m, now);
            st_.bytesRx += n;
            st_.framesRx = codec_.framesRx();
            st_.crcErrors = codec_.crcErrors();
            st_.unknownIds = codec_.unknownRx();
            st_.signedFrames = codec_.signedRx();
            st_.tlogRecords = tlog_.records();
            rateBytes_ += n;
        }
        if (now - rateT_ >= 2.0) {
            std::lock_guard<std::mutex> lk(mx_);
            st_.rxBytesPerS = double(rateBytes_) / (now - rateT_);
            rateBytes_ = 0;
            rateT_ = now;
        }
        if (now - lastHbTx_ >= 1.0) {
            lastHbTx_ = now;
            send(mav::MSG_HEARTBEAT, mav::heartbeatPayload(mav::MAV_TYPE_GCS, mav::MAV_AUTOPILOT_INVALID,
                                                           0, 0, mav::MAV_STATE_ACTIVE));
        }
        bool up;
        {
            std::lock_guard<std::mutex> lk(mx_);
            up = veh_.linkUp(now);
        }
        if (up && !wasUp_) { requestStreams(now, true); lastReq_ = now; }
        else if (up && now - lastReq_ >= 5.0) { requestStreams(now, false); lastReq_ = now; }
        wasUp_ = up;
        if (n <= 0) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
}

void GcsLink::runReplay() {
    TlogReader r;
    r.open(opt_.replay);
    mav::Codec c(0, 0);
    uint64_t us = 0, us0 = 0;
    std::vector<uint8_t> f;
    const double w0 = steadyS();
    bool first = true;
    while (run_ && r.next(us, f)) {
        if (first) { us0 = us; first = false; }
        const double t = double(us - us0) * 1e-6;
        if (opt_.speed > 0) {
            while (run_ && (steadyS() - w0) * opt_.speed < t)
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        mav::Msg m;
        std::lock_guard<std::mutex> lk(mx_);
        veh_.onFrame(f.data(), int(f.size()), t);
        for (uint8_t b : f)
            if (c.feed(b, m)) veh_.onMsg(m, t);
        now_ = t;
        st_.bytesRx += long(f.size());
        st_.framesRx = c.framesRx();
        st_.unknownIds = c.unknownRx();
        st_.signedFrames = c.signedRx();
    }
    replayDone_ = true;
}

}  // namespace kgcs
