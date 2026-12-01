#pragma once
// ---------------------------------------------------------------------------
// The ground station's core, with no OpenCV and no window: what the vehicle
// has said (Vehicle), the link that hears it (GcsLink), and the telemetry log
// (.tlog). onboard/docs/GCS_PLAN.md is the design; this is its M1, the
// read-only station.
//
// VEHICLE IS PURE STATE. It takes a decoded message and a time and changes
// nothing else -- no socket, no clock, no thread -- so every path through it
// is a unit test (test/gcs_check.cpp), and replaying a .tlog through it is
// exactly what hearing the link live does, at another speed.
//
// EVERY FIELD CARRIES ITS AGE. A value the vehicle stopped sending is shown
// as stale with how old it is, never as the present. -1 means never heard.
// ---------------------------------------------------------------------------

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "byte_link.hpp"
#include "mavlink_msgs.hpp"

namespace kgcs {

// ArduCopter's custom_mode as a name; "mode N" for anything else (another
// vehicle type, or a mode this table does not list).
std::string modeName(uint8_t mavType, uint32_t customMode);
bool isCopterType(uint8_t mavType);

struct Text {
    double t = 0;
    uint8_t severity = 6;
    std::string text;
    uint8_t sysid = 0, compid = 0;
};

struct TrackPoint { float n = 0, e = 0, d = 0; };

struct NamedEntry { double value = 0; double t = -1; uint8_t sysid = 0, compid = 0; };

struct ModeChange { double t = 0; uint32_t from = 0, to = 0; };

class Vehicle {
public:
    // Feed one message heard at time t (seconds, any monotonic base).
    void onMsg(const mav::Msg& m, double t);
    // Feed EVERY frame's header (the codec's raw sink), decodable or not.
    // Loss is counted here and only here: counted over decoded messages, every
    // autopilot frame this codec has no decoder for (TIMESYNC, MEMINFO ...)
    // looked like a lost one -- 1 % "loss" on a TCP link that cannot lose.
    void onFrame(const uint8_t* frame, int len, double t);

    // Linked to an autopilot: one has been heard, and its heartbeat is
    // under 3 s old (ArduPilot sends 1 Hz).
    bool linkUp(double now) const { return hbT >= 0 && now - hbT < 3.0; }
    bool locked() const { return sysid >= 0; }

    // --- identity: the FIRST autopilot heard is the one this station
    // follows. Another GCS's heartbeat, or a companion's, never takes over.
    int sysid = -1, compid = -1;
    uint8_t mavType = 0, autopilot = 0;
    std::string firmware;                 // "4.7.2", from AUTOPILOT_VERSION

    // --- heartbeat
    double hbT = -1;
    long   hbCount = 0;
    uint32_t mode = 0;
    bool   armed = false;
    uint8_t systemStatus = 0;
    std::vector<ModeChange> modeChanges;  // every change seen, oldest first

    // --- a companion computer's heartbeat (MAV_TYPE_ONBOARD_CONTROLLER),
    // from any ids: whether the Pi is alive, as far as this link can tell.
    double compHbT = -1; uint8_t compSys = 0, compComp = 0;

    // --- state, each with the time it was last heard
    mav::Attitude att;               double attT = -1;
    mav::LocalPositionNed local;     double localT = -1;
    mav::GlobalPositionInt global;   double globalT = -1;
    mav::GpsRawInt gps;              double gpsT = -1;
    mav::VfrHud vfr;                 double vfrT = -1;
    mav::SysStatus sys;              double sysT = -1;
    mav::BatteryStatus batt;         double battT = -1;
    mav::EkfStatusReport ekf;        double ekfT = -1;
    mav::HomePosition home;          double homeT = -1;
    mav::GpsGlobalOrigin origin;     double originT = -1;
    mav::ExtendedSysState ext;       double extT = -1;
    mav::Vibration vib;              double vibT = -1;
    mav::RcChannels rc;              double rcT = -1;
    mav::RadioStatus radio;          double radioT = -1;
    mav::CommandAck lastAck;         double ackT = -1;

    // --- what was said. STATUSTEXT from anyone (the companion's K line
    // arrives this way, if ArduPilot forwards it), newest last, capped.
    std::deque<Text> texts;
    static constexpr size_t kMaxTexts = 300;
    // The companion: its "K ..." status line and its NAMED_VALUE_* summary.
    std::string kLine; double kLineT = -1; uint8_t kSys = 0, kComp = 0;
    std::map<std::string, NamedEntry> named;

    // --- the local track (NED metres from the EKF origin), at most 10 Hz.
    std::vector<TrackPoint> track;
    static constexpr size_t kMaxTrack = 20000;

    // --- link accounting, for the autopilot's own frames
    long framesFromVehicle = 0;
    long lostFromVehicle = 0;              // sequence-number gaps
    long framesOther = 0;                  // anyone else on the link
    std::map<uint32_t, double> lastSeen;   // msg id -> time, from the vehicle

    // Lost / (received + lost), over everything heard.
    double lossFraction() const {
        const double tot = double(framesFromVehicle + lostFromVehicle);
        return tot > 0 ? double(lostFromVehicle) / tot : 0.0;
    }

private:
    int lastSeq_ = -1;
    double lastTrackT_ = -1;
};

// --------------------------------------------------------------------- tlog
// The format Mission Planner, QGroundControl and MAVProxy all write: each
// record is an 8-byte BIG-endian count of microseconds since the Unix epoch,
// then one raw MAVLink frame. pymavlink reads it (mavutil.mavlink_connection
// on a .tlog), which is how the station's log is checked.
class TlogWriter {
public:
    ~TlogWriter() { close(); }
    bool open(const std::string& path);
    void close();
    bool isOpen() const { return f_ != nullptr; }
    void write(uint64_t usEpoch, const uint8_t* frame, int len);
    long records() const { return records_; }
private:
    std::FILE* f_ = nullptr;
    long records_ = 0;
};

class TlogReader {
public:
    ~TlogReader() { if (f_) std::fclose(f_); }
    bool open(const std::string& path);
    // Next record; false at the end or at a record that does not parse.
    bool next(uint64_t& usEpoch, std::vector<uint8_t>& frame);
private:
    std::FILE* f_ = nullptr;
};

uint64_t nowUsEpoch();

// Where a recorded flight was: its HOME_POSITION, else the EKF origin, else
// the last GLOBAL_POSITION_INT. For fetching a map around a .tlog. False if
// the log has none of the three. `what` says which one it was.
bool tlogPosition(const std::string& path, double& lat, double& lon, std::string& what);

// --------------------------------------------------------------------- link
// One thread that owns the byte stream: reads it into a Vehicle, heartbeats
// as a ground station, asks for the streams the views need, and logs every
// frame both ways to the .tlog. Or, in replay, reads a .tlog instead of a
// link, at `speed` times real time (0: as fast as it parses).
//
// The UI only ever takes a snapshot() under the mutex, so a slow frame on
// screen never holds the link up.
struct LinkStats {
    long bytesRx = 0, bytesTx = 0, framesRx = 0, crcErrors = 0, unknownIds = 0, signedFrames = 0;
    double rxBytesPerS = 0;               // over the last ~2 s
    long tlogRecords = 0;
};

class GcsLink {
public:
    struct Options {
        std::string connect = "tcp:127.0.0.1:5762";
        int baud = 57600;
        uint8_t sysid = 255, compid = mav::MAV_COMP_ID_MISSIONPLANNER;
        std::string tlog;                 // write one here, if set
        std::string replay;               // read this instead of a link
        double speed = 1.0;               // replay only; 0 = flat out
    };

    ~GcsLink() { stop(); }
    // Starts the thread. False (with a reason) if the link or file will not
    // open -- the caller reports it; nothing is retried behind its back.
    bool start(const Options& o, std::string& why);
    void stop();

    // The vehicle as of now, and "now" on the same clock (replay: the log's
    // own time, so ages and link-up read as they did when it was recorded).
    Vehicle snapshot(double& now) const;
    LinkStats stats() const;
    bool replaying() const { return replay_; }
    bool replayDone() const { return replayDone_.load(); }
    const Options& options() const { return opt_; }

    // The streams asked for, message id -> Hz. Exposed for the docs and the
    // M0 measurement, which uses the same set.
    static const std::vector<std::pair<uint32_t, float>>& streamSet();

private:
    void runLive();
    void runReplay();
    void send(uint32_t msgid, const mav::Payload& p);
    void requestStreams(double now, bool all);
    static void onRaw(void* self, const uint8_t* f, int n, mav::Codec::RawKind k);

    Options opt_;
    bool replay_ = false;
    std::thread th_;
    std::atomic<bool> run_{false}, replayDone_{false};

    mutable std::mutex mx_;
    Vehicle veh_;
    double now_ = 0;
    LinkStats st_;

    // owned by the thread
    mav::Codec codec_{255, mav::MAV_COMP_ID_MISSIONPLANNER};
    TlogWriter tlog_;
    double t0_ = 0, lastHbTx_ = -10, lastReq_ = -10, rateT_ = 0;
    long rateBytes_ = 0;
    double rawNow_ = 0;                   // the time onRaw stamps frames with
    bool wasUp_ = false;
    ByteLink link_;
};

}  // namespace kgcs
