#include "kestrel_gcs_core.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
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
                if (codec_.feed(buf[i], m)) {
                    veh_.onMsg(m, now);
                    mav::CommandAck a;
                    if (mav::decode(m, a) && veh_.locked() && m.sysid == veh_.sysid)
                        cmd_.onAck(a, opt_.sysid, opt_.compid, veh_, now);
                    mav::StatusText st;
                    if (mav::decode(m, st) && veh_.locked() && m.sysid == veh_.sysid && m.compid == veh_.compid)
                        cmd_.onText(st.text, st.severity, now);
                }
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
        {
            // Commands due now (first sends and retries), framed outside the
            // lock: send() takes it for its byte count.
            std::vector<mav::Payload> due;
            {
                std::lock_guard<std::mutex> lk(mx_);
                cmd_.tick(now, due);
            }
            for (const mav::Payload& p : due) send(mav::MSG_COMMAND_LONG, p);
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

int CommandService::submit(uint8_t ts, uint8_t tc, uint16_t cmd, const std::array<float, 7>& p,
                           const std::string& label, double now, uint32_t mode) {
    for (auto it = pend_.begin(); it != pend_.end(); ++it)
        if (it->cmd == cmd) {
            if (CommandResult* r = get(it->id)) {
                r->state = CommandResult::SUPERSEDED;
                r->tDone = now;
                r->why = "replaced by a newer " + label;
            }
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
    for (auto it = pend_.begin(); it != pend_.end(); ++it) {
        if (it->cmd != a.command) continue;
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
            }
        }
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
    const double now = replay_ ? now_ : steadyS() - t0_;
    std::lock_guard<std::mutex> lk(mx_);
    if (replay_) return cmd_.note(label, CommandResult::NOT_SENT, "this is a replay", now);
    if (!opt_.allowCommands)
        return cmd_.note(label, CommandResult::NOT_SENT, "read-only: start with --allow-commands", now);
    if (!veh_.locked()) return cmd_.note(label, CommandResult::NOT_SENT, "no autopilot heard yet", now);
    return cmd_.submit(uint8_t(veh_.sysid), uint8_t(veh_.compid), cmd, p, label, now, mode);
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
        return cmd_.note("mode " + name, CommandResult::NOT_SENT, "no such mode", replay_ ? now_ : steadyS() - t0_);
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
    uint8_t ts = 0, tc = 0;
    {
        const double now = replay_ ? now_ : steadyS() - t0_;
        std::lock_guard<std::mutex> lk(mx_);
        if (replay_ || !opt_.allowCommands || !veh_.locked())
            return cmd_.note(b, CommandResult::NOT_SENT,
                             replay_ ? "this is a replay" : !opt_.allowCommands ? "read-only: start with --allow-commands"
                                                                                : "no autopilot heard yet", now);
        ts = uint8_t(veh_.sysid); tc = uint8_t(veh_.compid);
        id = cmd_.note(b, CommandResult::SENT_NO_ACK, "the FC reports the origin back when it takes it", now);
    }
    send(mav::MSG_SET_GPS_GLOBAL_ORIGIN, mav::setGpsGlobalOriginPayload(ts, lat, lon, alt));
    send(mav::MSG_COMMAND_LONG, mav::commandLongPayload(ts, tc, mav::CMD_REQUEST_MESSAGE, 0,
                                                        float(mav::MSG_GPS_GLOBAL_ORIGIN)));
    return id;
}

std::deque<CommandResult> GcsLink::commandResults() const {
    std::lock_guard<std::mutex> lk(mx_);
    return cmd_.results();
}

bool GcsLink::lastOwnMode(uint32_t& mode, double& t) const {
    std::lock_guard<std::mutex> lk(mx_);
    return cmd_.lastOwnMode(mode, t);
}

bool relAltitude(const Vehicle& v, double& m) {
    if (v.globalT >= 0) { m = v.global.relAltMm / 1000.0; return true; }
    if (v.localT >= 0) { m = -v.local.z; return true; }
    return false;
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
            return bad("unknown step (wait-link wait-ready mode arm disarm force-disarm takeoff wait sleep origin)");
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
        const bool haveAlt = relAltitude(v, alt);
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

}  // namespace kgcs

