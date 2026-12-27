#include "kestrel_gcs_core.hpp"
#include "ap_param_rules.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sstream>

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
void Vehicle::bootClock(uint32_t bootMs, double t) {
    // Two seconds of slack: messages can overtake each other, a clock cannot
    // go back. NOR CAN IT STAND STILL: rebooted during a long silence, it may be
    // past its old value again by the time it is heard, but not by as much as
    // the time that went by. (A quarter: SITL may run slower than real time.)
    const double ran = bootMs * 1e-3 - bootMs_ * 1e-3, passed = t - bootT_;
    if (bootMs_ > 0 && (ran < -2.0 || (passed > 10.0 && ran < 0.25 * passed))) {
        ++reboots;
        rebootT = t;
        firmware.clear();
        homeT = originT = ekfT = gpsT = extT = sysT = battT = missionCurT = reachedT = -1;
        home = {}; origin = {}; ekf = {}; gps = {}; ext = {}; sys = {}; batt = {}; missionCur = {};
        reachedSeq = -1;
        track.clear();                       // about another origin
        lastSeen.clear();
        lastSeen[mav::MSG_ATTITUDE] = t;
        Text x;
        x.t = t; x.severity = 4; x.text = "(station) the autopilot REBOOTED: origin, home and parameters fetched again";
        x.sysid = 0; x.compid = 0;
        texts.push_back(x);
        while (texts.size() > kMaxTexts) texts.pop_front();
    }
    bootMs_ = bootMs;
    bootT_ = t;
}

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
    case mav::MSG_CAMERA_IMAGE_CAPTURED: {   // the companion's, forwarded
        Photo ph;
        mav::decode(m, ph.c);
        ph.t = t; ph.sysid = m.sysid; ph.compid = m.compid;
        bool seen = false;
        for (Photo& q : photos)
            if (q.c.imageIndex == ph.c.imageIndex && q.sysid == ph.sysid && q.compid == ph.compid) { q = ph; seen = true; }
        if (!seen) photos.push_back(ph);
        while (photos.size() > kMaxPhotos) photos.erase(photos.begin());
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
    case mav::MSG_ATTITUDE:           mav::decode(m, att); attT = t; bootClock(att.timeBootMs, t); break;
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
    case mav::MSG_MISSION_CURRENT:    mav::decode(m, missionCur); missionCurT = t; break;
    case mav::MSG_MISSION_ITEM_REACHED: {
        mav::MissionItemReached r;
        mav::decode(m, r);
        reachedSeq = r.seq; reachedT = t;
        break;
    }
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
namespace {
bool nonEmpty(const std::string& path) {
    std::error_code ec;
    const auto n = std::filesystem::file_size(path, ec);
    return !ec && n > 0;
}
// "gcs.tlog", written last on 22 December at 15:30 -> "gcs_20261222_153000.tlog".
std::string asideName(const std::string& path) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const auto ft = fs::last_write_time(path, ec);
    // file_clock has no portable conversion before C++20: by the difference
    // from now, on both clocks.
    const auto sys = std::chrono::system_clock::now() +
                     std::chrono::duration_cast<std::chrono::system_clock::duration>(
                         ec ? fs::file_time_type::duration::zero() : ft - fs::file_time_type::clock::now());
    const std::time_t tt = std::chrono::system_clock::to_time_t(sys);
    char stamp[32] = "earlier";
    if (const std::tm* tm = std::localtime(&tt)) std::strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", tm);
    const fs::path p(path);
    for (int k = 0; k < 1000; ++k) {
        fs::path q = p;
        q.replace_filename(p.stem().string() + "_" + stamp + (k ? "_" + std::to_string(k) : std::string()) +
                           p.extension().string());
        if (!fs::exists(q, ec)) return q.string();
    }
    return std::string();
}
}  // namespace

bool TlogWriter::canWrite(const std::string& path) {
    std::error_code ec;
    const bool was = std::filesystem::exists(path, ec);
    std::FILE* f = std::fopen(path.c_str(), "ab");
    if (!f) return false;
    std::fclose(f);
    if (!was) std::filesystem::remove(path, ec);
    return true;
}

bool TlogWriter::open(const std::string& path, std::string* moved) {
    close();
    if (nonEmpty(path)) {
        const std::string aside = asideName(path);
        std::error_code ec;
        if (!aside.empty()) std::filesystem::rename(path, aside, ec);
        if (aside.empty() || ec) return false;       // no log rather than no old log
        if (moved) *moved = aside;
    }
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
        //
        // TCP IS NOT OPENED HERE AT ALL: the thread's first pass does it. This
        // runs on the window's thread when the GCS tab opens, and a connect to
        // a SITL that is not running takes ~2 s to fail on Windows (the
        // refused SYN is retried) -- the window froze on every click.
        const bool tcp = o.connect.rfind("tcp:", 0) == 0;
        if (!tcp && !link_.open(o.connect, o.baud)) {
            why = "cannot open " + o.connect;
            return false;
        }
        codec_.setIds(o.sysid, o.compid);
        codec_.setRawSink(&GcsLink::onRaw, this);
        // Opened with the first thing heard (runLive): a station started on a
        // link with nobody on it leaves the last flight's log where it is.
        if (!o.tlog.empty() && !TlogWriter::canWrite(o.tlog)) {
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
    reboots_ = 0;
    tlogTried_ = false;
    {
        std::lock_guard<std::mutex> lk(mx_);
        outbox_.clear();
        // Another link may be another aircraft.
        par_.forget();
        mis_ = MissionService{};
    }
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
    now = clockNow();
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
    double lastOpenTry = -10;                    // a tcp: link opens on the first pass
    while (run_) {
        const double wall = steadyS() - t0_;
        const double now = vclock_ ? vnow_.load() : wall;
        int n = 0;
        if (link_.isOpen()) {
            n = link_.read(buf, sizeof buf);
        } else if (wall - lastOpenTry > 2.0) {
            // A TCP peer that went away (SITL restarted): try again, quietly.
            lastOpenTry = wall;
            link_.open(opt_.connect, opt_.baud);
        }
        if (n > 0 && !opt_.tlog.empty() && !tlog_.isOpen() && !tlogTried_) {
            tlogTried_ = true;
            std::string moved;
            if (!tlog_.open(opt_.tlog, &moved)) std::printf("[gcs] !! cannot write %s: NOT LOGGING\n", opt_.tlog.c_str());
            else if (!moved.empty()) std::printf("[gcs] logging to %s; the one before it is now %s\n", opt_.tlog.c_str(), moved.c_str());
            std::fflush(stdout);
        }
        if (n > 0) {
            mav::Msg m;
            std::lock_guard<std::mutex> lk(mx_);
            rawNow_ = now;
            for (int i = 0; i < n; ++i)
                if (codec_.feed(buf[i], m)) {
                    // THE VEHICLE'S CLOCK (setVehicleClock): its ATTITUDE's time.
                    if (vclock_ && m.id == mav::MSG_ATTITUDE && veh_.locked() && m.sysid == veh_.sysid &&
                        m.compid == veh_.compid)
                        vnow_ = m.u32(0) * 1e-3;
                    veh_.onMsg(m, now);
                    mav::CommandAck a;
                    if (mav::decode(m, a) && veh_.locked() && m.sysid == veh_.sysid)
                        cmd_.onAck(a, opt_.sysid, opt_.compid, veh_, now);
                    mav::StatusText st;
                    if (mav::decode(m, st) && veh_.locked() && m.sysid == veh_.sysid && m.compid == veh_.compid)
                        cmd_.onText(st.text, st.severity, now);
                    mav::ParamValue pv;
                    if (mav::decode(m, pv) && veh_.locked() && m.sysid == veh_.sysid && m.compid == veh_.compid)
                        par_.onValue(pv, now);
                    mav::MissionRequest mr;
                    if (mav::decode(m, mr) && veh_.locked() && m.sysid == veh_.sysid)
                        mis_.onRequest(mr, opt_.sysid, opt_.compid, now);
                    mav::MissionAck ma;
                    if (mav::decode(m, ma) && veh_.locked() && m.sysid == veh_.sysid)
                        mis_.onAck(ma, opt_.sysid, opt_.compid, now);
                }
            st_.bytesRx += n;
            st_.framesRx = codec_.framesRx();
            st_.crcErrors = codec_.crcErrors();
            st_.unknownIds = codec_.unknownRx();
            st_.signedFrames = codec_.signedRx();
            st_.tlogRecords = tlog_.records();
            rateBytes_ += n;
        }
        if (wall - rateT_ >= 2.0) {
            std::lock_guard<std::mutex> lk(mx_);
            st_.rxBytesPerS = double(rateBytes_) / (wall - rateT_);
            rateBytes_ = 0;
            rateT_ = wall;
        }
        {
            // Commands due now (first sends and retries), framed outside the
            // lock: send() takes it for its byte count.
            std::vector<mav::Payload> due;
            std::vector<std::pair<uint32_t, mav::Payload>> pdue;
            {
                std::lock_guard<std::mutex> lk(mx_);
                cmd_.tick(now, due);
                pdue.swap(outbox_);
                if (veh_.locked()) par_.tick(now, uint8_t(veh_.sysid), uint8_t(veh_.compid), pdue);
                if (veh_.locked()) mis_.tick(now, uint8_t(veh_.sysid), uint8_t(veh_.compid), pdue);
            }
            for (const mav::Payload& p : due) send(mav::MSG_COMMAND_LONG, p);
            for (const auto& q : pdue) send(q.first, q.second);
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
            if (veh_.reboots != reboots_) {
                // Everything this station holds was the last boot's.
                reboots_ = veh_.reboots;
                par_.forget();
                mis_.forget("the autopilot rebooted: upload it again", now);
                wasUp_ = false;                      // asked for all of it, below
            }
        }
        if (up && !wasUp_) {
            requestStreams(now, true);
            lastReq_ = now;
            // The whole parameter list, at every link-up that has not got it
            // yet: a rebooted autopilot is fetched again.
            std::lock_guard<std::mutex> lk(mx_);
            if (!par_.complete()) par_.startFetch(now);
        }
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

// ------------------------------------------------------------------ missions
const char* missionStateName(MissionUpload::State s) {
    switch (s) {
    case MissionUpload::IDLE:     return "NONE";
    case MissionUpload::SENDING:  return "SENDING";
    case MissionUpload::ACCEPTED: return "ACCEPTED";
    case MissionUpload::REJECTED: return "REJECTED";
    case MissionUpload::NO_REPLY: return "NO REPLY";
    }
    return "?";
}

std::string missionResultName(uint8_t type) {
    static const char* k[] = {"accepted", "error", "unsupported frame", "unsupported command", "no space",
                               "invalid", "invalid param1", "invalid param2", "invalid param3", "invalid param4",
                               "invalid x", "invalid y", "invalid z", "out of sequence", "denied",
                               "operation cancelled"};
    return type < sizeof k / sizeof k[0] ? k[type] : "result " + std::to_string(type);
}

void MissionService::upload(const std::vector<mav::MissionItemInt>& items, double now) {
    items_ = items;
    for (size_t i = 0; i < items_.size(); ++i) items_[i].seq = uint16_t(i);
    st_ = MissionUpload{};
    st_.state = items_.empty() ? MissionUpload::REJECTED : MissionUpload::SENDING;
    st_.count = int(items_.size());
    st_.t0 = now;
    if (items_.empty()) { st_.why = "no items"; st_.tDone = now; return; }
    asked_.clear();
    countDue_ = true; anyRequest_ = false; countTries_ = 0;
    lastCount_ = -1e9; lastActivity_ = now;
}

void MissionService::forget(const std::string& why, double now) {
    if (st_.state == MissionUpload::IDLE) return;
    st_.state = MissionUpload::REJECTED;
    st_.why = why;
    st_.tDone = now;
    asked_.clear();
}

void MissionService::onRequest(const mav::MissionRequest& r, uint8_t ourSys, uint8_t ourComp, double now) {
    if (st_.state != MissionUpload::SENDING) return;
    if (r.targetSys != ourSys || (r.targetComp != ourComp && r.targetComp != 0)) return;
    if (r.missionType != mav::MAV_MISSION_TYPE_MISSION) return;
    if (int(r.seq) >= st_.count) return;
    anyRequest_ = true; countDue_ = false;
    lastActivity_ = now;
    st_.highest = std::max(st_.highest, int(r.seq));
    asked_.push_back(r.seq);
}

void MissionService::onAck(const mav::MissionAck& a, uint8_t ourSys, uint8_t ourComp, double now) {
    if (st_.state != MissionUpload::SENDING) return;
    if (a.targetSys != ourSys || (a.targetComp != ourComp && a.targetComp != 0)) return;
    if (a.missionType != mav::MAV_MISSION_TYPE_MISSION) return;
    // An ACCEPTED before the last item was asked for is not this upload's.
    if (a.type == mav::MAV_MISSION_ACCEPTED && st_.highest < st_.count - 1) return;
    st_.state = a.type == mav::MAV_MISSION_ACCEPTED ? MissionUpload::ACCEPTED : MissionUpload::REJECTED;
    if (a.type != mav::MAV_MISSION_ACCEPTED) st_.why = missionResultName(a.type);
    st_.tDone = now;
    asked_.clear();
}

void MissionService::tick(double now, uint8_t ts, uint8_t tc, std::vector<std::pair<uint32_t, mav::Payload>>& out) {
    if (st_.state != MissionUpload::SENDING) return;
    if (!anyRequest_ && (countDue_ || now - lastCount_ >= kRetryS)) {
        if (countTries_ >= kTries) {
            st_.state = MissionUpload::NO_REPLY;
            st_.why = "the autopilot never asked for an item";
            st_.tDone = now;
            return;
        }
        out.push_back({mav::MSG_MISSION_COUNT, mav::missionCountPayload(ts, tc, uint16_t(st_.count))});
        ++countTries_;
        countDue_ = false;
        lastCount_ = now;
        return;
    }
    while (!asked_.empty()) {
        mav::MissionItemInt it = items_[asked_.front()];
        asked_.pop_front();
        it.targetSys = ts; it.targetComp = tc;
        out.push_back({mav::MSG_MISSION_ITEM_INT, mav::missionItemIntPayload(it)});
    }
    if (anyRequest_ && now - lastActivity_ > kQuietS) {
        st_.state = MissionUpload::NO_REPLY;
        st_.why = "the autopilot stopped asking at item " + std::to_string(st_.highest);
        st_.tDone = now;
    }
}

// ------------------------------------------------------------------ commands
namespace {
std::string normMode(const std::string& n) {
    std::string o;
    for (char c : n) if (c != '_' && c != '-' && c != ' ') o += char(std::toupper((unsigned char)c));
    return o;
}
}  // namespace

bool modeNumber(uint8_t mavType, const std::string& name, uint32_t& out) {
    const std::string want = normMode(name);
    for (uint32_t m = 0; m < 40; ++m) {
        const std::string n = modeName(mavType ? mavType : 2, m);
        if (n.rfind("mode ", 0) == 0) continue;
        if (normMode(n) == want) { out = m; return true; }
    }
    return false;
}

const char* stateName(CommandResult::State s) {
    switch (s) {
    case CommandResult::SENDING:       return "SENDING";
    case CommandResult::IN_PROGRESS:   return "IN PROGRESS";
    case CommandResult::ACCEPTED:      return "ACCEPTED";
    case CommandResult::TEMP_REJECTED: return "REJECTED (try again)";
    case CommandResult::DENIED:        return "DENIED";
    case CommandResult::UNSUPPORTED:   return "UNSUPPORTED";
    case CommandResult::FAILED:        return "FAILED";
    case CommandResult::NO_REPLY:      return "NO REPLY";
    case CommandResult::SUPERSEDED:    return "SUPERSEDED";
    case CommandResult::SENT_NO_ACK:   return "SENT";
    case CommandResult::NOT_SENT:      return "NOT SENT";
    }
    return "?";
}

CommandResult* CommandService::get(int id) {
    for (CommandResult& r : res_) if (r.id == id) return &r;
    return nullptr;
}

const CommandResult* CommandService::find(int id) const {
    for (const CommandResult& r : res_) if (r.id == id) return &r;
    return nullptr;
}

void CommandService::owe(uint16_t cmd, int n, double now) {
    if (n > 0) owed_.push_back({cmd, n, now + kOwedS});
}

void CommandService::withdraw(int id, const std::string& why, double now) {
    for (auto it = pend_.begin(); it != pend_.end(); ++it) {
        if (it->id != id) continue;
        if (CommandResult* r = get(id)) {
            r->state = CommandResult::SUPERSEDED;
            r->tDone = now;
            r->why = why;
        }
        owe(it->cmd, it->tries, now);
        pend_.erase(it);
        return;
    }
}

int CommandService::submit(uint8_t ts, uint8_t tc, uint16_t cmd, const std::array<float, 7>& p,
                           const std::string& label, double now, uint32_t mode) {
    for (auto it = pend_.begin(); it != pend_.end(); ++it)
        if (it->cmd == cmd) {
            if (CommandResult* r = get(it->id)) {
                r->state = CommandResult::SUPERSEDED;
                r->tDone = now;
                r->why = "replaced by a newer " + label;
            }
            owe(it->cmd, it->tries, now);
            pend_.erase(it);
            break;
        }
    Pending q;
    q.id = nextId_++;
    q.ts = ts; q.tc = tc; q.cmd = cmd; q.p = p; q.mode = mode;
    pend_.push_back(q);
    CommandResult r;
    r.id = q.id; r.label = label; r.command = cmd; r.t0 = now;
    res_.push_back(r);
    while (res_.size() > 50) res_.pop_front();
    return q.id;
}

int CommandService::note(const std::string& label, CommandResult::State st, const std::string& why, double now) {
    CommandResult r;
    r.id = nextId_++; r.label = label; r.state = st; r.why = why; r.t0 = r.tDone = now;
    res_.push_back(r);
    while (res_.size() > 50) res_.pop_front();
    return r.id;
}

void CommandService::tick(double now, std::vector<mav::Payload>& out) {
    for (auto it = pend_.begin(); it != pend_.end();) {
        Pending& q = *it;
        CommandResult* r = get(q.id);
        if (q.inProgress) {
            // The autopilot said it is working on it: wait, do not resend.
            if (now > q.waitUntil) {
                if (r) { r->state = CommandResult::NO_REPLY; r->tDone = now; r->why = "no final answer after IN PROGRESS"; }
                it = pend_.erase(it);
                continue;
            }
            ++it;
            continue;
        }
        if (q.lastSend < 0 || now - q.lastSend >= kRetryS) {
            if (q.tries >= kTries) {
                if (r) {
                    r->state = CommandResult::NO_REPLY;
                    r->tDone = now;
                    r->why = "no ACK after " + std::to_string(kTries) + " tries";
                }
                it = pend_.erase(it);
                continue;
            }
            // confirmation counts the retries: 0 first, 1, 2 ...
            out.push_back(mav::commandLongPayload(q.ts, q.tc, q.cmd, uint8_t(q.tries), q.p[0], q.p[1], q.p[2],
                                                  q.p[3], q.p[4], q.p[5], q.p[6]));
            q.lastSend = now;
            ++q.tries;
            if (r) r->tries = q.tries;
        }
        ++it;
    }
}

void CommandService::onAck(const mav::CommandAck& a, uint8_t ourSys, uint8_t ourComp, const Vehicle& v, double now) {
    // Ours, or an autopilot that leaves the target blank. An ACK addressed to
    // another sender (the companion's own command) is not ours to close.
    if (a.targetSys && (a.targetSys != ourSys || a.targetComp != ourComp)) return;
    // Owed to a command this station has since replaced: not the new one's.
    for (auto it = owed_.begin(); it != owed_.end();) {
        if (now > it->until) { it = owed_.erase(it); continue; }
        if (it->cmd == a.command) {
            if (a.result != 5 && --it->n <= 0) owed_.erase(it);
            return;
        }
        ++it;
    }
    for (auto it = pend_.begin(); it != pend_.end(); ++it) {
        if (it->cmd != a.command) continue;
        if (it->tries == 0) return;          // not sent yet: nobody can have answered it
        CommandResult* r = get(it->id);
        if (a.result == 5) {                 // MAV_RESULT_IN_PROGRESS
            it->inProgress = true;
            it->waitUntil = now + kInProgressS;
            if (r) r->state = CommandResult::IN_PROGRESS;
            return;
        }
        if (r) {
            static const CommandResult::State map[] = {
                CommandResult::ACCEPTED, CommandResult::TEMP_REJECTED, CommandResult::DENIED,
                CommandResult::UNSUPPORTED, CommandResult::FAILED};
            r->state = a.result < 5 ? map[a.result] : CommandResult::FAILED;
            r->tDone = now;
            if (r->state != CommandResult::ACCEPTED) {
                // A provisional reason: the autopilot's own line from just
                // before (some refusals repeat one); onText() replaces it with
                // the line that follows the ACK, which is where ArduPilot puts it.
                for (auto t = v.texts.rbegin(); t != v.texts.rend(); ++t) {
                    if (now - t->t > kReasonS) break;
                    if (int(t->sysid) == v.sysid && int(t->compid) == v.compid &&
                        relevant(a.command, t->text, t->severity)) { r->why = t->text; break; }
                }
                awaitingReason_.push_back(r->id);
                if (r->why.empty() && a.result > 5) r->why = "MAV_RESULT " + std::to_string(a.result);
            } else if (a.command == mav::CMD_DO_SET_MODE) {
                ownMode_ = it->mode;
                ownModeT_ = now;
            } else if (a.command == mav::CMD_MISSION_START && isCopterType(v.mavType)) {
                ownMode_ = 3;                         // MISSION_START puts a copter in AUTO
                ownModeT_ = now;
            }
        }
        // Sent more than once, it may be answered more than once.
        owe(it->cmd, it->tries - 1, now);
        pend_.erase(it);
        return;
    }
}

bool CommandService::relevant(uint16_t command, const std::string& text, uint8_t severity) {
    std::string t;
    for (char c : text) t += char(std::tolower((unsigned char)c));
    auto starts = [&](const char* p) { return t.rfind(p, 0) == 0; };
    switch (command) {
    case mav::CMD_COMPONENT_ARM_DISARM:
        return starts("arm") || starts("prearm") || starts("disarm");
    case mav::CMD_DO_SET_MODE:
        return t.find("mode") != std::string::npos;
    case mav::CMD_NAV_TAKEOFF:
        return t.find("takeoff") != std::string::npos || t.find("take off") != std::string::npos;
    default:
        return severity <= 4;                    // MAV_SEVERITY_WARNING or worse
    }
}

void CommandService::onText(const std::string& text, uint8_t severity, double now) {
    for (auto it = awaitingReason_.begin(); it != awaitingReason_.end();) {
        CommandResult* r = get(*it);
        if (!r || now - r->tDone > kReasonS) { it = awaitingReason_.erase(it); continue; }
        if (!relevant(r->command, text, severity)) { ++it; continue; }
        r->why = text;
        awaitingReason_.erase(it);
        return;                                  // one line, to one refusal
    }
}

bool CommandService::lastOwnMode(uint32_t& mode, double& t) const {
    if (ownModeT_ < 0) return false;
    mode = ownMode_;
    t = ownModeT_;
    return true;
}

bool ownModeChange(const ModeChange& m, const CommandService& c) {
    uint32_t mode;
    double t;
    return c.lastOwnMode(mode, t) && mode == m.to && std::fabs(m.t - t) < 3.0;
}

int GcsLink::command(uint16_t cmd, const std::array<float, 7>& p, const std::string& label, uint32_t mode) {
    const double now = clockNow();
    std::lock_guard<std::mutex> lk(mx_);
    if (replay_) return cmd_.note(label, CommandResult::NOT_SENT, "this is a replay", now);
    if (!opt_.allowCommands)
        return cmd_.note(label, CommandResult::NOT_SENT, "read-only: start with --allow-commands", now);
    if (!veh_.locked()) return cmd_.note(label, CommandResult::NOT_SENT, "no autopilot heard yet", now);
    return cmd_.submit(uint8_t(veh_.sysid), uint8_t(veh_.compid), cmd, p, label, now, mode);
}

double GcsLink::clockNow() const {
    if (replay_) return now_;
    return vclock_ ? vnow_.load() : steadyS() - t0_;
}

bool GcsLink::uploadMission(const std::vector<mav::MissionItemInt>& items, std::string& why) {
    const double now = clockNow();
    std::lock_guard<std::mutex> lk(mx_);
    if (replay_) { why = "this is a replay"; return false; }
    if (!opt_.allowCommands) { why = "read-only: start with --allow-commands"; return false; }
    if (!veh_.locked()) { why = "no autopilot heard yet"; return false; }
    if (items.size() < 2) { why = "a mission needs at least one item after home"; return false; }
    mis_.upload(items, now);
    return true;
}

MissionUpload GcsLink::missionStatus() const {
    std::lock_guard<std::mutex> lk(mx_);
    return mis_.status();
}

std::vector<mav::MissionItemInt> GcsLink::missionItems() const {
    std::lock_guard<std::mutex> lk(mx_);
    return mis_.items();
}

int GcsLink::setMode(const std::string& name) {
    uint32_t m = 0;
    uint8_t type;
    {
        std::lock_guard<std::mutex> lk(mx_);
        type = veh_.mavType;
    }
    if (!modeNumber(type, name, m)) {
        std::lock_guard<std::mutex> lk(mx_);
        return cmd_.note("mode " + name, CommandResult::NOT_SENT, "no such mode", clockNow());
    }
    // MAV_CMD_DO_SET_MODE: base mode "custom mode enabled", then the mode.
    return command(mav::CMD_DO_SET_MODE, {float(mav::MODE_FLAG_CUSTOM_MODE_ENABLED), float(m), 0, 0, 0, 0, 0},
                   "mode " + modeName(type ? type : 2, m), m);
}

int GcsLink::arm(bool on, bool force) {
    // 21196: ArduPilot's "force" -- disarm in the air, skip the checks.
    return command(mav::CMD_COMPONENT_ARM_DISARM, {on ? 1.f : 0.f, force ? 21196.f : 0.f, 0, 0, 0, 0, 0},
                   force ? (on ? "force arm" : "FORCE DISARM") : (on ? "arm" : "disarm"));
}

int GcsLink::takeoff(float altM) {
    char b[48];
    std::snprintf(b, sizeof b, "takeoff %.1f m", double(altM));
    return command(mav::CMD_NAV_TAKEOFF, {0, 0, 0, 0, 0, 0, altM}, b);
}

int GcsLink::sendOrigin(double lat, double lon, double alt) {
    char b[96];
    std::snprintf(b, sizeof b, "origin %.7f %.7f %.1f", lat, lon, alt);
    int id;
    {
        const double now = clockNow();
        std::lock_guard<std::mutex> lk(mx_);
        if (replay_ || !opt_.allowCommands || !veh_.locked())
            return cmd_.note(b, CommandResult::NOT_SENT,
                             replay_ ? "this is a replay" : !opt_.allowCommands ? "read-only: start with --allow-commands"
                                                                                : "no autopilot heard yet", now);
        const uint8_t ts = uint8_t(veh_.sysid), tc = uint8_t(veh_.compid);
        id = cmd_.note(b, CommandResult::SENT_NO_ACK, "the FC reports the origin back when it takes it", now);
        // Through the link's own thread. Sent from this one, its bytes could
        // land in the middle of another frame, on the wire and in the log.
        outbox_.push_back({mav::MSG_SET_GPS_GLOBAL_ORIGIN, mav::setGpsGlobalOriginPayload(ts, lat, lon, alt)});
        outbox_.push_back({mav::MSG_COMMAND_LONG, mav::commandLongPayload(ts, tc, mav::CMD_REQUEST_MESSAGE, 0,
                                                                          float(mav::MSG_GPS_GLOBAL_ORIGIN))});
    }
    return id;
}

void GcsLink::withdraw(int id, const std::string& why) {
    const double now = clockNow();
    std::lock_guard<std::mutex> lk(mx_);
    cmd_.withdraw(id, why, now);
}

std::deque<CommandResult> GcsLink::commandResults() const {
    std::lock_guard<std::mutex> lk(mx_);
    return cmd_.results();
}

bool GcsLink::lastOwnMode(uint32_t& mode, double& t) const {
    std::lock_guard<std::mutex> lk(mx_);
    return cmd_.lastOwnMode(mode, t);
}

namespace {
// The first source, unless it has gone quiet and the second has not: a value
// that stopped arriving must not be shown on the strength of another's age.
bool firstOf(double t1, double t2) { return t1 >= 0 && !(t2 > t1 + 1.0); }
}  // namespace

bool relAltitude(const Vehicle& v, double& m, double* t) {
    if (v.globalT < 0 && v.localT < 0) return false;
    const bool g = firstOf(v.globalT, v.localT);
    m = g ? v.global.relAltMm / 1000.0 : -double(v.local.z);
    if (t) *t = g ? v.globalT : v.localT;
    return true;
}

bool groundSpeed(const Vehicle& v, double& mps, double* t) {
    if (v.vfrT < 0 && v.globalT < 0) return false;
    const bool h = firstOf(v.vfrT, v.globalT);
    mps = h ? double(v.vfr.groundspeed) : std::hypot(v.global.vxCm, v.global.vyCm) / 100.0;
    if (t) *t = h ? v.vfrT : v.globalT;
    return true;
}

bool climbRate(const Vehicle& v, double& mps, double* t) {
    if (v.vfrT < 0 && v.localT < 0) return false;
    const bool h = firstOf(v.vfrT, v.localT);
    mps = h ? double(v.vfr.climb) : -double(v.local.vz);
    if (t) *t = h ? v.vfrT : v.localT;
    return true;
}

// ------------------------------------------------------------------ START
bool StartSequence::begin(const Vehicle& v, const std::deque<CommandResult>& results, double now) {
    if (state_ == RUNNING) return true;
    state_ = STOPPED;
    if (!v.locked() || !v.linkUp(now)) { status_ = "START not begun: no link"; return false; }
    if (v.armed) { status_ = "START not begun: it is already armed"; return false; }
    state_ = RUNNING;
    step_ = GUIDED;
    sent_ = false;
    stepT_ = now;
    mine_.clear();
    lastId_ = results.empty() ? 0 : results.back().id;
    status_ = "START ...";
    return true;
}

void StartSequence::stop(const Vehicle& v, const std::string& why, const Withdraw& withdraw) {
    if (sent_ && withdraw) withdraw(cmdId_, "START stopped");
    state_ = STOPPED;
    status_ = "START stopped: " + why;
    // Armed on the ground, going nowhere: said, not undone -- ArduPilot disarms
    // by itself (DISARM_DELAY), and a disarm that arrives late is worse.
    if (step_ != GUIDED && v.armed) status_ += " -- IT IS ARMED: click DISARM";
}

void StartSequence::cancel(const Vehicle& v, const std::string& why, const Withdraw& withdraw) {
    if (state_ == RUNNING) stop(v, why, withdraw);
}

void StartSequence::go(Step s, double now, const Send& send, const char* says) {
    step_ = s;
    stepT_ = now;
    cmdId_ = send(s);
    sent_ = true;
    mine_.push_back(cmdId_);
    status_ = says;
}

void StartSequence::tick(const Vehicle& v, const std::deque<CommandResult>& results, double now, const Send& send,
                         const Withdraw& withdraw) {
    if (state_ != RUNNING) return;
    if (!v.linkUp(now)) return stop(v, "the link was lost", withdraw);
    for (const CommandResult& r : results) {
        if (r.id <= lastId_ || std::find(mine_.begin(), mine_.end(), r.id) != mine_.end()) continue;
        return stop(v, "'" + r.label + "' was commanded", withdraw);
    }
    if (!sent_) return go(GUIDED, now, send, "START: GUIDED ...");

    static const char* const kStep[] = {"GUIDED", "arm", "MISSION_START"};
    // Refused, or never answered: in the autopilot's own words.
    for (const CommandResult& r : results)
        if (r.id == cmdId_ && r.done() && !r.ok())
            return stop(v, std::string(kStep[step_]) + ": " + stateName(r.state) + (r.why.empty() ? "" : " -- " + r.why),
                        withdraw);
    if (now - stepT_ > kStepS)
        return stop(v, std::string(kStep[step_]) + " has not taken after " + std::to_string(int(kStepS)) + " s", withdraw);

    const std::string mode = modeName(v.mavType, v.mode);
    switch (step_) {
    case GUIDED:
        if (v.mode == 4) go(ARM, now, send, "START: GUIDED, arming ...");
        break;
    case ARM:
        if (v.mode != 4) return stop(v, "the aircraft went to " + mode + " (RC switch or failsafe)", withdraw);
        if (v.armed) go(MISSION_START, now, send, "START: armed, MISSION_START ...");
        break;
    case MISSION_START:
        if (v.mode == 3 && v.armed) {
            state_ = FLYING;
            status_ = "START: flying the mission in AUTO";
        } else if (v.mode != 4 && v.mode != 3) {
            return stop(v, "the aircraft went to " + mode + " (RC switch or failsafe)", withdraw);
        } else if (!v.armed) {
            return stop(v, "it disarmed", withdraw);
        }
        break;
    }
}

// ------------------------------------------------------------------- --do
namespace {
std::vector<std::string> words(const std::string& s) {
    std::vector<std::string> w;
    std::string cur;
    for (char c : s) {
        if (std::isspace((unsigned char)c)) { if (!cur.empty()) { w.push_back(cur); cur.clear(); } }
        else cur += c;
    }
    if (!cur.empty()) w.push_back(cur);
    return w;
}
bool num(const std::string& s, double& v) {
    char* e = nullptr;
    v = std::strtod(s.c_str(), &e);
    return e && !*e && !s.empty();
}
}  // namespace

bool DoRunner::parse(const std::string& script, std::string& err) {
    steps_.clear();
    std::string cur;
    std::vector<std::string> parts;
    for (char c : script) {
        if (c == ';') { parts.push_back(cur); cur.clear(); }
        else cur += c;
    }
    parts.push_back(cur);
    for (const std::string& part : parts) {
        const std::vector<std::string> w = words(part);
        if (w.empty()) continue;
        Step st;
        st.verb = w[0];
        st.args.assign(w.begin() + 1, w.end());
        for (const std::string& x : w) st.text += (st.text.empty() ? "" : " ") + x;
        const size_t na = st.args.size();
        double v = 0;
        auto bad = [&](const char* why) { err = "'" + st.text + "': " + why; return false; };
        if (st.verb == "wait-link" || st.verb == "wait-ready") {
            st.timeout = st.verb == "wait-link" ? 30 : 120;
            if (na > 1 || (na == 1 && !num(st.args[0], st.timeout))) return bad("takes an optional timeout in seconds");
        } else if (st.verb == "mode") {
            uint32_t m;
            if (na != 1 || !modeNumber(2, st.args[0], m)) return bad("needs a mode name, e.g. mode GUIDED");
        } else if (st.verb == "arm" || st.verb == "disarm" || st.verb == "force-disarm") {
            if (na) return bad("takes no arguments");
        } else if (st.verb == "takeoff") {
            if (na != 1 || !num(st.args[0], v) || v <= 0) return bad("needs an altitude in metres");
        } else if (st.verb == "sleep") {
            if (na != 1 || !num(st.args[0], v) || v < 0) return bad("needs seconds");
        } else if (st.verb == "params") {
            st.timeout = 120;
            if (na > 1 || (na == 1 && !num(st.args[0], st.timeout))) return bad("takes an optional timeout in seconds");
        } else if (st.verb == "param") {
            if (na != 2 || !num(st.args[1], v) || st.args[0].size() > 16) return bad("needs NAME VALUE");
        } else if (st.verb == "origin") {
            double a, b, c;
            if (na != 3 || !num(st.args[0], a) || !num(st.args[1], b) || !num(st.args[2], c))
                return bad("needs LAT LON ALT");
        } else if (st.verb == "wait") {
            // A position estimate can take a while from cold (SITL: ~40 s
            // after the link); everything else, a minute.
            st.timeout = (na >= 1 && st.args[0] == "position") ? 120 : 60;
            if (na < 1 || na > 2 || (na == 2 && !num(st.args[1], st.timeout))) return bad("needs a condition");
            const std::string& c = st.args[0];
            const bool ok = c == "armed" || c == "disarmed" || c == "landed" || c == "airborne" || c == "position" ||
                            ((c.rfind("alt>", 0) == 0 || c.rfind("alt<", 0) == 0) && num(c.substr(4), v)) ||
                            c.rfind("mode=", 0) == 0;
            if (!ok) return bad("conditions: alt>N alt<N armed disarmed landed airborne position mode=NAME");
            uint32_t m;
            if (c.rfind("mode=", 0) == 0 && !modeNumber(2, c.substr(5), m)) return bad("no such mode");
        } else {
            return bad("unknown step (wait-link wait-ready mode arm disarm force-disarm takeoff wait sleep origin "
                       "params param)");
        }
        steps_.push_back(st);
    }
    if (steps_.empty()) { err = "empty script"; return false; }
    i_ = 0; t0_ = -1; cmdId_ = -1; sent_ = done_ = failed_ = false; fail_.clear();
    return true;
}

std::vector<std::string> DoRunner::drainLog() {
    std::vector<std::string> o;
    o.swap(log_);
    return o;
}

void DoRunner::fail(const std::string& why) {
    failed_ = done_ = true;
    fail_ = "step " + std::to_string(i_ + 1) + " '" + steps_[i_].text + "': " + why;
    log_.push_back("[do] FAILED " + fail_);
}

void DoRunner::next(double now) {
    char b[64];
    std::snprintf(b, sizeof b, " (%.1f s)", now - t0_);
    log_.push_back("[do] ok   " + steps_[i_].text + b);
    ++i_;
    t0_ = -1; cmdId_ = -1; sent_ = false;
    if (i_ >= steps_.size()) { done_ = true; log_.push_back("[do] all " + std::to_string(steps_.size()) + " steps done"); }
}

bool DoRunner::tick(GcsLink& g, double /*now*/) {
    if (done_) return false;
    double now = 0;
    const Vehicle v = g.snapshot(now);
    const Step& st = steps_[i_];
    if (t0_ < 0) { t0_ = now; log_.push_back("[do] ...  " + st.text); }
    const double el = now - t0_;
    // A command step: send once, then follow its result, then the state.
    auto commandStep = [&](auto send, auto confirmed, double confirmS) {
        if (!sent_) { cmdId_ = send(); sent_ = true; return; }
        const std::deque<CommandResult> rs = g.commandResults();
        const CommandResult* r = nullptr;
        for (const CommandResult& x : rs) if (x.id == cmdId_) r = &x;
        if (!r) { fail("its result was lost"); return; }
        if (!r->done()) return;
        // A refusal's reason arrives just after it: give it the moment.
        if (!r->ok() && now - r->tDone < CommandService::kReasonS) return;
        if (!r->ok()) { fail(std::string(stateName(r->state)) + (r->why.empty() ? "" : ": " + r->why)); return; }
        if (confirmed()) { next(now); return; }
        if (now - r->tDone > confirmS) fail("ACCEPTED, but the vehicle did not show it within " +
                                            std::to_string(int(confirmS)) + " s");
    };
    const std::string& verb = st.verb;
    if (verb == "wait-link") {
        if (v.linkUp(now)) next(now);
        else if (el > st.timeout) fail("no autopilot heartbeat");
    } else if (verb == "wait-ready") {
        const uint32_t bit = 0x10000000u;            // MAV_SYS_STATUS_PREARM_CHECK
        if (v.sysT >= 0 && (v.sys.present & bit) && (v.sys.health & bit)) next(now);
        else if (el > st.timeout) {
            std::string last;
            for (auto t = v.texts.rbegin(); t != v.texts.rend(); ++t)
                if (t->text.rfind("PreArm:", 0) == 0) { last = t->text; break; }
            fail("pre-arm checks still failing" + (last.empty() ? std::string() : ": " + last));
        }
    } else if (verb == "mode") {
        uint32_t m = 0;
        modeNumber(v.mavType ? v.mavType : 2, st.args[0], m);
        commandStep([&] { return g.setMode(st.args[0]); }, [&] { return v.mode == m; }, 5.0);
    } else if (verb == "arm" || verb == "disarm" || verb == "force-disarm") {
        const bool on = verb == "arm";
        commandStep([&] { return g.arm(on, verb == "force-disarm"); }, [&] { return v.armed == on; }, 5.0);
    } else if (verb == "takeoff") {
        commandStep([&] { return g.takeoff(float(std::atof(st.args[0].c_str()))); }, [] { return true; }, 0.0);
    } else if (verb == "params") {
        const GcsLink::ParamState ps = g.paramState(false);
        if (ps.complete && v.systemStatus != mav::MAV_STATE_BOOT) next(now);   // see ParamJobs::tick
        else if (ps.started && !ps.fetching && ps.givenUp > 0) {
            fail(std::to_string(ps.givenUp) + " of " + std::to_string(ps.count) + " never arrived");
        } else if (el > st.timeout) {
            fail("have " + std::to_string(ps.have) + " of " + std::to_string(ps.count));
        }
    } else if (verb == "param") {
        if (!sent_) {
            cmdId_ = g.setParam(st.args[0], float(std::atof(st.args[1].c_str())));
            sent_ = true;
        } else {
            const GcsLink::ParamState ps = g.paramState(false);
            for (const ParamSet& r : ps.sets) {
                if (r.id != cmdId_ || !r.done()) continue;
                if (r.state == ParamSet::VERIFIED) next(now);
                else fail(std::string(paramSetName(r.state)) + (r.why.empty() ? "" : ": " + r.why));
                break;
            }
        }
    } else if (verb == "sleep") {
        if (el >= std::atof(st.args[0].c_str())) next(now);
    } else if (verb == "origin") {
        const double la = std::atof(st.args[0].c_str()), lo = std::atof(st.args[1].c_str());
        if (!sent_) {
            cmdId_ = g.sendOrigin(la, lo, std::atof(st.args[2].c_str()));
            sent_ = true;
            const std::deque<CommandResult> rs = g.commandResults();
            for (const CommandResult& x : rs)
                if (x.id == cmdId_ && !x.ok()) { fail(std::string(stateName(x.state)) + ": " + x.why); return true; }
        } else if (v.originT >= t0_ && std::fabs(v.origin.latE7 * 1e-7 - la) < 2e-7 &&
                   std::fabs(v.origin.lonE7 * 1e-7 - lo) < 2e-7) {
            next(now);
        } else if (el > 10) {
            fail("the FC did not report the new origin (it keeps an origin once set; reboot to change it)");
        }
    } else if (verb == "wait") {
        const std::string& c = st.args[0];
        double alt = 0;
        double altT = -1;
        const bool haveAlt = relAltitude(v, alt, &altT) && now - altT < 2.0;   // now, not when last heard
        bool okc = false;
        if (c == "armed") okc = v.armed;
        else if (c == "disarmed") okc = !v.armed;
        else if (c == "landed") okc = v.extT >= 0 ? v.ext.landedState == 1 : !v.armed;
        else if (c == "airborne") okc = v.extT >= 0 ? v.ext.landedState == 2 : (haveAlt && alt > 1.0);
        else if (c == "position")
            okc = v.ekfT >= 0 && (v.ekf.flags & (mav::EKF_POS_HORIZ_ABS | mav::EKF_POS_HORIZ_REL)) &&
                  !(v.ekf.flags & mav::EKF_CONST_POS_MODE);
        else if (c.rfind("alt>", 0) == 0) okc = haveAlt && alt > std::atof(c.c_str() + 4);
        else if (c.rfind("alt<", 0) == 0) okc = haveAlt && alt < std::atof(c.c_str() + 4);
        else if (c.rfind("mode=", 0) == 0) {
            uint32_t m = 0;
            okc = modeNumber(v.mavType ? v.mavType : 2, c.substr(5), m) && v.mode == m;
        }
        if (okc) next(now);
        else if (el > st.timeout) {
            char b[96];
            if (haveAlt) std::snprintf(b, sizeof b, " (alt %.1f m, %s, %s)", alt, modeName(v.mavType, v.mode).c_str(),
                                       v.armed ? "armed" : "disarmed");
            else std::snprintf(b, sizeof b, " (%s)", v.armed ? "armed" : "disarmed");
            fail("not met within " + std::to_string(int(st.timeout)) + " s" + b);
        }
    }
    return !done_;
}

// --------------------------------------------------------------- parameters
std::string paramText(float value, uint8_t type) {
    char b[48];
    if (type != mav::PARAM_REAL32 && type != 0) {
        std::snprintf(b, sizeof b, "%ld", std::lround(double(value)));
        return b;
    }
    for (int prec : {7, 8, 9}) {
        std::snprintf(b, sizeof b, "%.*g", prec, double(value));
        if (std::strtof(b, nullptr) == value) break;
    }
    return b;
}

bool paramEqual(float a, double b, uint8_t type) {
    if (type != mav::PARAM_REAL32 && type != 0) return std::lround(double(a)) == std::lround(b);
    const double d = std::fabs(double(a) - b);
    return d <= 1e-6 * std::max({1.0, std::fabs(double(a)), std::fabs(b)});
}

const char* paramSetName(ParamSet::State s) {
    switch (s) {
    case ParamSet::SENDING:  return "SENDING";
    case ParamSet::VERIFIED: return "VERIFIED";
    case ParamSet::MISMATCH: return "NOT TAKEN";
    case ParamSet::NO_REPLY: return "NO REPLY";
    case ParamSet::NOT_SENT: return "NOT SENT";
    }
    return "?";
}

void ParamService::forget() {
    params_.clear();
    got_.clear(); asked_.clear();
    count_ = have_ = givenUp_ = 0;
    started_ = fetching_ = complete_ = listDue_ = false;
}

void ParamService::startFetch(double now) {
    started_ = fetching_ = true;
    complete_ = false;
    listDue_ = true;
    listTries_ = 0;
    t0_ = lastValue_ = lastGap_ = now;
    fetchS_ = 0;
    givenUp_ = 0;
    gapCursor_ = 0;
    std::fill(got_.begin(), got_.end(), 0);
    std::fill(asked_.begin(), asked_.end(), 0);
    have_ = 0;
}

void ParamService::onValue(const mav::ParamValue& v, double now) {
    if (v.id.empty()) return;
    Param& p = params_[v.id];
    p.name = v.id;
    p.value = v.value;
    p.type = v.type;
    p.t = now;
    // MEASURED (SITL 4.7.2): VISO_TYPE 0 -> 3 makes 1370 parameters 1380.
    // Indices shift when the count does, so a list that was whole is
    // fetched again, and names it no longer holds are dropped (onValue's
    // completion, below).
    if (v.count > 0 && v.count != count_) {
        const bool restart = started_ && count_ > 0;
        count_ = v.count;
        got_.assign(size_t(count_), 0);
        asked_.assign(size_t(count_), 0);
        have_ = 0;
        for (const auto& kv : params_)
            if (kv.second.index >= 0 && kv.second.index < count_ && !got_[size_t(kv.second.index)]) {
                got_[size_t(kv.second.index)] = 1;
                ++have_;
            }
        if (restart) {
            for (auto& kv : params_) kv.second.index = -1;
            startFetch(now);
            p.t = now;
        }
    }
    if (v.index < count_) {
        p.index = v.index;
        if (!got_[v.index]) { got_[v.index] = 1; ++have_; }
    }
    if (fetching_) lastValue_ = now;
    if (fetching_ && count_ > 0 && have_ >= count_) {
        fetching_ = false;
        complete_ = true;
        fetchS_ = now - t0_;
        for (auto it = params_.begin(); it != params_.end();)        // gone from the vehicle
            it = it->second.t < t0_ ? params_.erase(it) : std::next(it);
    }
    // A set is verified by the autopilot's echo of the new value.
    for (auto it = pend_.begin(); it != pend_.end(); ++it) {
        if (it->name != v.id) continue;
        for (ParamSet& r : sets_)
            if (r.id == it->id) {
                r.got = v.value;
                r.tDone = now;
                r.state = paramEqual(v.value, it->value, v.type ? v.type : it->type) ? ParamSet::VERIFIED
                                                                                      : ParamSet::MISMATCH;
                if (r.state == ParamSet::MISMATCH)
                    r.why = "the vehicle kept " + paramText(v.value, v.type) + " (out of range, or read-only)";
            }
        pend_.erase(it);
        break;
    }
}

void ParamService::tick(double now, uint8_t ts, uint8_t tc, std::vector<std::pair<uint32_t, mav::Payload>>& out) {
    if (fetching_) {
        if (listDue_) {
            out.push_back({mav::MSG_PARAM_REQUEST_LIST, mav::paramRequestListPayload(ts, tc)});
            listDue_ = false;
            ++listTries_;
            lastValue_ = now;
        } else if (now - lastValue_ > kIdleS) {
            if (count_ == 0) {
                // Nothing at all came back: ask for the list again, three times.
                if (listTries_ < 3) listDue_ = true;
                else { fetching_ = false; fetchS_ = now - t0_; }
            } else if (now - lastGap_ >= kGapS) {
                // The stream has stopped short: ask for the missing indices.
                lastGap_ = now;
                int sent = 0, open = 0;
                for (size_t k = 0; k < size_t(count_) && sent < kBatch; ++k) {
                    const size_t i = (gapCursor_ + k) % size_t(count_);
                    if (got_[i]) continue;
                    if (asked_[i] >= kTriesPerIndex) continue;
                    ++open;
                    ++asked_[i];
                    out.push_back({mav::MSG_PARAM_REQUEST_READ, mav::paramRequestReadPayload(ts, tc, "", int16_t(i))});
                    ++sent;
                    gapCursor_ = i + 1;
                }
                if (!sent) {
                    // Every missing index has been asked for kTriesPerIndex
                    // times: the fetch ends INCOMPLETE, and says how short.
                    givenUp_ = count_ - have_;
                    fetching_ = false;
                    fetchS_ = now - t0_;
                }
                (void)open;
            }
        }
    }
    for (auto it = pend_.begin(); it != pend_.end();) {
        if (it->lastSend < 0 || now - it->lastSend >= kSetRetryS) {
            if (it->tries >= kSetTries) {
                for (ParamSet& r : sets_)
                    if (r.id == it->id) {
                        r.state = ParamSet::NO_REPLY;
                        r.tDone = now;
                        r.why = "no echo after " + std::to_string(kSetTries) + " tries";
                    }
                it = pend_.erase(it);
                continue;
            }
            out.push_back({mav::MSG_PARAM_SET, mav::paramSetPayload(ts, tc, it->name, it->value,
                                                                    it->type ? it->type : mav::PARAM_REAL32)});
            it->lastSend = now;
            ++it->tries;
            for (ParamSet& r : sets_) if (r.id == it->id) r.tries = it->tries;
        }
        ++it;
    }
}

int ParamService::note(const std::string& name, float value, const std::string& why, double now) {
    ParamSet r;
    r.id = nextId_++; r.name = name; r.want = value; r.state = ParamSet::NOT_SENT; r.why = why;
    r.t0 = r.tDone = now;
    sets_.push_back(r);
    while (sets_.size() > 400) sets_.pop_front();
    return r.id;
}

int ParamService::set(const std::string& name, float value, double now) {
    const auto it = params_.find(name);
    if (complete_ && it == params_.end()) return note(name, value, "no such parameter on this vehicle", now);
    pend_.erase(std::remove_if(pend_.begin(), pend_.end(), [&](const PendingSet& q) { return q.name == name; }),
                pend_.end());
    PendingSet q;
    q.id = nextId_++; q.name = name; q.value = value;
    q.type = it != params_.end() ? it->second.type : uint8_t(mav::PARAM_REAL32);
    pend_.push_back(q);
    ParamSet r;
    r.id = q.id; r.name = name; r.want = value; r.t0 = now;
    sets_.push_back(r);
    while (sets_.size() > 400) sets_.pop_front();
    return q.id;
}

bool ParamService::get(const char* name, float& v) const {
    const auto it = params_.find(name);
    if (it == params_.end()) return false;
    v = it->second.value;
    return true;
}

GcsLink::ParamState GcsLink::paramState(bool withTable) const {
    std::lock_guard<std::mutex> lk(mx_);
    ParamState s;
    if (withTable) s.params = par_.params();
    s.sets = par_.sets();
    s.started = par_.started();
    s.fetching = par_.fetching();
    s.complete = par_.complete();
    s.count = par_.count();
    s.have = par_.have();
    s.givenUp = par_.missingGivenUp();
    s.seconds = par_.fetching() ? (steadyS() - t0_) : par_.fetchSeconds();
    return s;
}

int GcsLink::setParam(const std::string& name, float value) {
    const double now = clockNow();
    std::lock_guard<std::mutex> lk(mx_);
    if (replay_) return par_.note(name, value, "this is a replay", now);
    if (!opt_.allowCommands) return par_.note(name, value, "read-only: start with --allow-commands", now);
    if (!veh_.locked()) return par_.note(name, value, "no autopilot heard yet", now);
    return par_.set(name, value, now);
}

void GcsLink::refetchParams() {
    const double now = clockNow();
    std::lock_guard<std::mutex> lk(mx_);
    if (!replay_) par_.startFetch(now);
}

// ------------------------------------------------------------- .parm files
namespace {
std::string trim(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && std::isspace((unsigned char)s[a])) ++a;
    while (b > a && std::isspace((unsigned char)s[b - 1])) --b;
    return s.substr(a, b - a);
}
}  // namespace

bool readParmFile(const std::string& path, std::vector<ParmEntry>& out, std::string& err) {
    std::ifstream f(path);
    if (!f) { err = "cannot read " + path; return false; }
    std::string line;
    int n = 0;
    while (std::getline(f, line)) {
        ++n;
        const size_t hash = line.find('#');
        if (hash != std::string::npos) line = line.substr(0, hash);
        line = trim(line);
        if (line.empty()) continue;
        std::vector<std::string> tok;
        std::string cur;
        for (char c : line) {
            if (c == ',' || c == '\t' || c == ' ') { if (!cur.empty()) { tok.push_back(cur); cur.clear(); } }
            else cur += c;
        }
        if (!cur.empty()) tok.push_back(cur);
        std::string name, val;
        if (tok.size() == 2) { name = tok[0]; val = tok[1]; }                 // Mission Planner, MAVProxy
        else if (tok.size() == 5) { name = tok[2]; val = tok[3]; }            // QGroundControl
        else { err = path + ":" + std::to_string(n) + ": not NAME,VALUE"; return false; }
        char* e = nullptr;
        const double v = std::strtod(val.c_str(), &e);
        if (!e || *e || name.size() > 16) { err = path + ":" + std::to_string(n) + ": '" + line + "'"; return false; }
        out.push_back({name, v, n});
    }
    return true;
}

std::string formatParm(const std::map<std::string, Param>& params) {
    std::string s = "# ArduPilot parameters, written by kestrel gcs: " + std::to_string(params.size()) + "\n";
    for (const auto& kv : params) s += kv.first + "," + paramText(kv.second.value, kv.second.type) + "\n";
    return s;
}

bool skipOnLoad(const std::string& n, std::string& why) {
    auto starts = [&](const char* p) { return n.rfind(p, 0) == 0; };
    auto has = [&](const char* p) { return n.find(p) != std::string::npos; };
    if (starts("STAT_") || n == "FORMAT_VERSION" || starts("SYSID_SW_") || starts("STAT_RUNTIME")) {
        why = "kept by the autopilot";
        return true;
    }
    if (has("_DEVID") || has("_DEV_ID") || (starts("INS_") && has("_ID")) || has("DEVID")) {
        why = "a sensor's identity";
        return true;
    }
    if ((starts("INS_") && (has("OFFS") || has("SCAL") || has("ACC_BODYFIX") || has("CALTEMP") ||
                            has("TCAL"))) ||
        (starts("COMPASS_") && (has("_OFS") || has("_DIA") || has("_ODI") || has("_MOT") || has("_SCALE"))) ||
        starts("BARO1_GND_PRESS") || starts("BARO2_GND_PRESS") || starts("BARO3_GND_PRESS") ||
        starts("GND_ABS_PRESS") || n == "AHRS_TRIM_X" || n == "AHRS_TRIM_Y" || n == "AHRS_TRIM_Z") {
        why = "this airframe's calibration";
        return true;
    }
    return false;
}

std::vector<ParmChange> diffParm(const std::vector<ParmEntry>& file, const std::map<std::string, Param>& vehicle) {
    std::vector<ParmChange> out;
    for (const ParmEntry& e : file) {
        ParmChange c;
        c.name = e.name;
        c.fileValue = e.value;
        std::string why;
        const auto it = vehicle.find(e.name);
        if (it == vehicle.end()) { c.kind = ParmChange::UNKNOWN; c.why = "not on this vehicle"; }
        else {
            c.vehicleValue = it->second.value;
            if (paramEqual(it->second.value, e.value, it->second.type)) c.kind = ParmChange::SAME;
            else if (skipOnLoad(e.name, why)) { c.kind = ParmChange::SKIPPED; c.why = why; }
            else c.kind = ParmChange::CHANGE;
        }
        out.push_back(c);
    }
    return out;
}

// --------------------------------------------------- the GNSS-denied check
std::string gnssDeniedCheck(const std::map<std::string, Param>& params, uint8_t ourSysid, bool originKnown) {
    const aprules::Lookup look = [&](const char* n, float& v) {
        const auto it = params.find(n);
        if (it == params.end()) return false;
        v = it->second.value;
        return true;
    };
    aprules::Context c;
    c.role = aprules::Role::GCS;
    c.ourSysid = ourSysid;
    c.expectVision = true;
    c.originKnown = originKnown;
    std::string r;
    aprules::sysidLines(look, c, r);
    aprules::companionLines(look, c, r);
    aprules::visionLines(look, c, r);
    aprules::gcsLines(look, c, r);
    return r;
}

// ------------------------------------------------------------- the flag jobs
bool ParamJobs::prepare(std::string& err) {
    if (load.empty()) return true;
    if (!readParmFile(load, file_, err)) return false;
    if (file_.empty()) { err = load + ": no parameters in it"; return false; }
    return true;
}

std::vector<std::string> ParamJobs::drainLog() {
    std::vector<std::string> o;
    o.swap(log_);
    return o;
}

void ParamJobs::fail(const std::string& why) {
    failed_ = true;
    if (fail_.empty()) fail_ = why;
    log_.push_back("[params] FAILED: " + why);
}

std::string ParamJobs::status() const {
    char b[200];
    switch (ph_) {
    case FETCH: return "PARAMS: fetching the list";
    case LOAD:
        std::snprintf(b, sizeof b, "PARAMS: loading %s, %d of %zu verified", load.c_str(), verified_, todo_.size());
        return b;
    case SAVE: return "PARAMS: saving " + save;
    case CHECK: return "PARAMS: checking";
    default: break;
    }
    if (failed_) return "PARAMS FAILED: " + fail_;
    if (problems_) return "CHECK: " + std::to_string(problems_) + " problem" + (problems_ == 1 ? "" : "s");
    return "PARAMS DONE";
}

bool ParamJobs::tick(GcsLink& g, const Vehicle& v, double now) {
    if (done_) return false;
    if (t0_ < 0) t0_ = now;
    if (ph_ == FETCH) {
        const GcsLink::ParamState ps = g.paramState(false);
        // MEASURED (ArduCopter SITL 4.7.2): the list is whole 0.6 s after
        // the first heartbeat, but the autopilot is still BOOTING then, and
        // writes its gyro offsets, sensor ids and baro ground pressure at
        // 0.9-1.4 s -- 13 values a save taken at once had wrong. It does
        // send them (the table follows); the jobs wait until it is up.
        const bool booting = v.systemStatus == mav::MAV_STATE_BOOT;
        if (ps.complete && booting) {
            if (!saidBooting_) log_.push_back("[params] the autopilot is still booting: waiting until it is up");
            saidBooting_ = true;
            if (now - t0_ <= fetchTimeoutS) return true;
            fail("the autopilot was still booting after " + std::to_string(int(fetchTimeoutS)) + " s");
        } else if (ps.complete) {
            char b[96];
            std::snprintf(b, sizeof b, "[params] %d of %d in %.1f s", ps.have, ps.count, ps.seconds);
            log_.push_back(b);
            ph_ = LOAD;
        } else if (ps.started && !ps.fetching && ps.givenUp > 0) {
            fail(std::to_string(ps.givenUp) + " of " + std::to_string(ps.count) + " parameters never arrived");
        } else if (now - t0_ > fetchTimeoutS) {
            fail("the parameter list did not complete in " + std::to_string(int(fetchTimeoutS)) + " s (have " +
                 std::to_string(ps.have) + " of " + std::to_string(ps.count) + ")");
        } else {
            return true;
        }
        if (failed_) { ph_ = DONE; done_ = true; return false; }
    }
    if (ph_ == LOAD && load.empty()) ph_ = SAVE;
    if (ph_ == LOAD) {
        if (!diffed_) {
            diffed_ = true;
            const GcsLink::ParamState ps = g.paramState();
            int same = 0, skipped = 0, unknown = 0;
            for (const ParmChange& c : diffParm(file_, ps.params)) {
                const auto it = ps.params.find(c.name);
                const uint8_t ty = it == ps.params.end() ? uint8_t(mav::PARAM_REAL32) : it->second.type;
                if (c.kind == ParmChange::SAME) { ++same; continue; }
                if (c.kind == ParmChange::SKIPPED) {
                    ++skipped;
                    log_.push_back("[params]   skip  " + c.name + " " + paramText(float(c.fileValue), ty) + " (" +
                                   c.why + "; this vehicle keeps " + paramText(c.vehicleValue, ty) + ")");
                } else if (c.kind == ParmChange::UNKNOWN) {
                    ++unknown;
                    log_.push_back("[params]   ????  " + c.name + " " + paramText(float(c.fileValue), ty) + " (" +
                                   c.why + ")");
                } else {
                    log_.push_back("[params]   set   " + c.name + " " + paramText(c.vehicleValue, ty) + " -> " +
                                   paramText(float(c.fileValue), ty));
                    todo_.push_back(c);
                }
            }
            char b[240];
            std::snprintf(b, sizeof b, "[params] %s: %zu to change, %d already equal, %d skipped, %d not on this "
                                       "vehicle", load.c_str(), todo_.size(), same, skipped, unknown);
            log_.push_back(b);
        }
        while (nextSend_ < todo_.size() && int(inFlight_.size()) < kInFlight) {
            const ParmChange& c = todo_[nextSend_];
            inFlight_[g.setParam(c.name, float(c.fileValue))] = nextSend_;
            ++nextSend_;
        }
        if (!inFlight_.empty()) {
            const GcsLink::ParamState ps = g.paramState(false);
            for (const ParamSet& r : ps.sets) {
                const auto it = inFlight_.find(r.id);
                if (it == inFlight_.end() || !r.done()) continue;
                if (r.state == ParamSet::VERIFIED) ++verified_;
                else {
                    ++notTaken_;
                    log_.push_back("[params]   " + std::string(paramSetName(r.state)) + "  " + r.name +
                                   (r.why.empty() ? "" : ": " + r.why));
                }
                inFlight_.erase(it);
            }
        }
        if (nextSend_ < todo_.size() || !inFlight_.empty()) return true;
        char b[200];
        std::snprintf(b, sizeof b, "[params] loaded: %d of %zu verified by the vehicle's echo", verified_,
                      todo_.size());
        log_.push_back(b);
        if (notTaken_)
            fail(std::to_string(notTaken_) + " of " + std::to_string(todo_.size()) + " values from " + load +
                 " were not taken");
        ph_ = SAVE;
    }
    if (ph_ == SAVE) {
        if (!save.empty()) {
            const GcsLink::ParamState ps = g.paramState();
            std::ofstream f(save, std::ios::binary);
            f << formatParm(ps.params);
            f.close();
            if (!f) fail("could not write " + save);
            else log_.push_back("[params] wrote " + std::to_string(ps.params.size()) + " parameters to " + save);
        }
        ph_ = CHECK;
    }
    if (ph_ == CHECK) {
        if (check) {
            const GcsLink::ParamState ps = g.paramState();
            report_ = gnssDeniedCheck(ps.params, g.options().sysid, v.originT >= 0);
            problems_ = aprules::problems(report_);
            log_.push_back("[check] the GNSS-denied setup, from the vehicle's parameters "
                           "(onboard/include/ap_param_rules.hpp):");
            std::istringstream in(report_);
            for (std::string l; std::getline(in, l);) log_.push_back("[check] " + l);
            log_.push_back(problems_ ? "[check] " + std::to_string(problems_) + " problem" + (problems_ == 1 ? "" : "s")
                                     : std::string("[check] no problems"));
        }
        ph_ = DONE;
        done_ = true;
    }
    return !done_;
}

}  // namespace kgcs

