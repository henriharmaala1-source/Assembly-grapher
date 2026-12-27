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

#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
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

    // --- the mission: which item AUTO is flying, the last one reached.
    mav::MissionCurrent missionCur;  double missionCurT = -1;
    int reachedSeq = -1;             double reachedT = -1;

    // --- PHOTOS: the companion's CAMERA_IMAGE_CAPTURED reports (forwarded by
    // the autopilot, under the companion's ids), one per image index, oldest
    // first. Where the photographed thing is, and the file.
    struct Photo { double t = 0; mav::CameraImageCaptured c; uint8_t sysid = 0, compid = 0; };
    std::vector<Photo> photos;
    static constexpr size_t kMaxPhotos = 500;

    // --- REBOOTS. The autopilot's own clock (time_boot_ms) going backwards is
    // a new boot, or another aircraft on the same id: what was learned once
    // and asked for no more -- the EKF origin, home, the firmware -- belongs to
    // the old one and is dropped here; the link fetches it all again.
    int reboots = 0;
    double rebootT = -1;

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
    void bootClock(uint32_t bootMs, double t);
    int lastSeq_ = -1;
    double lastTrackT_ = -1;
    uint32_t bootMs_ = 0;
    double bootT_ = -1;                    // when bootMs_ was heard
};

// --------------------------------------------------------------------- tlog
// The format Mission Planner, QGroundControl and MAVProxy all write: each
// record is an 8-byte BIG-endian count of microseconds since the Unix epoch,
// then one raw MAVLink frame. pymavlink reads it (mavutil.mavlink_connection
// on a .tlog), which is how the station's log is checked.
class TlogWriter {
public:
    ~TlogWriter() { close(); }
    // NEVER OVER AN EARLIER LOG: a file already there is moved aside first, as
    // NAME_YYYYMMDD_HHMMSS.tlog by when it was last written, and `moved` says
    // where. Opening the station used to empty the last flight's log.
    bool open(const std::string& path, std::string* moved = nullptr);
    // Could it be written? Changes nothing.
    static bool canWrite(const std::string& path);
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

// ------------------------------------------------------------------ commands
// GCS_PLAN M2. A command is a COMMAND_LONG the autopilot must ACKNOWLEDGE:
// sent, re-sent after 1 s with the confirmation field counted up (MAVLink's
// own retry convention, so the autopilot can tell a retry from a repeat),
// three tries, and then "no reply" -- never silence. The result is said in
// words, with the autopilot's own reason when it refuses: ArduPilot sends a
// STATUSTEXT ("Arm: Need Position Estimate") just before a DENIED ACK, and
// that line is what the operator needs, not the number.

// ArduCopter mode by name: "GUIDED", "alt_hold", "AltHold" all work.
bool modeNumber(uint8_t mavType, const std::string& name, uint32_t& out);

struct CommandResult {
    enum State { SENDING, IN_PROGRESS, ACCEPTED, TEMP_REJECTED, DENIED, UNSUPPORTED, FAILED,
                 NO_REPLY, SUPERSEDED, SENT_NO_ACK, NOT_SENT };
    int id = 0;
    std::string label;
    uint16_t command = 0;
    State state = SENDING;
    int tries = 0;
    double t0 = 0, tDone = -1;
    std::string why;                      // the autopilot's reason, or ours
    bool done() const { return state != SENDING && state != IN_PROGRESS; }
    bool ok() const { return state == ACCEPTED || state == SENT_NO_ACK; }
};
const char* stateName(CommandResult::State s);

class CommandService {
public:
    static constexpr double kRetryS = 1.0;
    static constexpr int kTries = 3;
    static constexpr double kInProgressS = 10.0;

    // Queues a command; the first send goes out on the next tick(). A second
    // command of the same id while one waits supersedes it (MAVLink allows one
    // outstanding per command id). `mode`: the mode a DO_SET_MODE asks for.
    int submit(uint8_t tgtSys, uint8_t tgtComp, uint16_t cmd, const std::array<float, 7>& p,
               const std::string& label, double now, uint32_t mode = 0);
    // Records what was NOT sent, and why: read-only, no autopilot yet.
    int note(const std::string& label, CommandResult::State st, const std::string& why, double now);
    // Stop sending a command nobody wants any more (a cancelled START's ARM).
    void withdraw(int id, const std::string& why, double now);
    // The COMMAND_LONG payloads due now: first sends and retries.
    void tick(double now, std::vector<mav::Payload>& out);
    void onAck(const mav::CommandAck& a, uint8_t ourSys, uint8_t ourComp, const Vehicle& v, double now);
    // A STATUSTEXT from the autopilot. ArduPilot sends a refusal's reason
    // JUST AFTER the ACK (measured in SITL: "Arm: Need Position Estimate"
    // follows the FAILED ACK), so a refused command keeps listening for
    // kReasonS -- and takes the first RELEVANT line, not the first line: at
    // start-up ArduPilot talks constantly, and "Barometer 1 calibration
    // complete" once landed as the reason an arm was refused (CI caught it).
    void onText(const std::string& text, uint8_t severity, double now);
    // Whether a line can be the reason `command` was refused.
    static bool relevant(uint16_t command, const std::string& text, uint8_t severity);
    static constexpr double kReasonS = 1.0;

    const std::deque<CommandResult>& results() const { return res_; }
    const CommandResult* find(int id) const;
    // This station's last ACCEPTED mode change: which, and when. A mode
    // change the vehicle reports that is not this one came from somewhere
    // else -- the pilot's switch, a failsafe, another commander.
    bool lastOwnMode(uint32_t& mode, double& t) const;

private:
    struct Pending {
        int id = 0;
        uint8_t ts = 0, tc = 0;
        uint16_t cmd = 0;
        std::array<float, 7> p{};
        double lastSend = -1, waitUntil = 0;
        int tries = 0;
        bool inProgress = false;
        uint32_t mode = 0;
    };
    CommandResult* get(int id);
    // AN ACK CARRIES THE COMMAND'S ID AND NOTHING MORE: arm and disarm look
    // alike, and so do any two mode changes. When a sent command is replaced,
    // the answers still owed to it are counted here and pass over the new one,
    // which goes on being sent until an answer can only be its own. GUIDED
    // then LAND in one round trip used to show LAND "ACCEPTED" on GUIDED's
    // answer, and stop retrying it.
    struct Owed { uint16_t cmd; int n; double until; };
    static constexpr double kOwedS = 1.5;     // so a third try is always heard
    void owe(uint16_t cmd, int n, double now);
    std::vector<Owed> owed_;
    std::vector<Pending> pend_;
    std::deque<CommandResult> res_;
    int nextId_ = 1;
    uint32_t ownMode_ = 0;
    double ownModeT_ = -1;
    std::vector<int> awaitingReason_;     // refused, still listening for why
};

// ------------------------------------------------------------------ missions
// THE MISSION PROTOCOL, the uploading half: MISSION_COUNT, then each item the
// autopilot asks for (MISSION_REQUEST_INT, or the older MISSION_REQUEST),
// until its MISSION_ACK. The COUNT is re-sent until the first request comes
// (kTries); after that the autopilot drives, and silence for kQuietS is
// "no reply". The items are the caller's, item 0 the home placeholder that
// ArduPilot overwrites. Pure state, like CommandService: test/gcs_check.cpp.
struct MissionUpload {
    enum State { IDLE, SENDING, ACCEPTED, REJECTED, NO_REPLY };
    State state = IDLE;
    int count = 0, highest = -1;          // items, and the highest asked for
    double t0 = 0, tDone = -1;
    std::string why;
    bool done() const { return state == ACCEPTED || state == REJECTED || state == NO_REPLY; }
};
const char* missionStateName(MissionUpload::State s);
// MAV_MISSION_RESULT in words.
std::string missionResultName(uint8_t type);

class MissionService {
public:
    static constexpr double kRetryS = 1.5;
    static constexpr int kTries = 4;
    static constexpr double kQuietS = 5.0;
    void upload(const std::vector<mav::MissionItemInt>& items, double now);
    void onRequest(const mav::MissionRequest& r, uint8_t ourSys, uint8_t ourComp, double now);
    void onAck(const mav::MissionAck& a, uint8_t ourSys, uint8_t ourComp, double now);
    // What is due now: (message id, payload), the targets filled in.
    void tick(double now, uint8_t ts, uint8_t tc, std::vector<std::pair<uint32_t, mav::Payload>>& out);
    const MissionUpload& status() const { return st_; }
    const std::vector<mav::MissionItemInt>& items() const { return items_; }
    // The autopilot rebooted: what it holds is not known to be ours.
    void forget(const std::string& why, double now);

private:
    MissionUpload st_;
    std::vector<mav::MissionItemInt> items_;
    std::deque<uint16_t> asked_;
    bool countDue_ = false, anyRequest_ = false;
    int countTries_ = 0;
    double lastCount_ = -1e9, lastActivity_ = 0;
};

// Was this mode change this station's doing? (Within 3 s of our accepted
// command for the same mode.)
bool ownModeChange(const ModeChange& m, const CommandService& c);

// ---------------------------------------------------------------- parameters
// GCS_PLAN M3. The whole list, fetched on link-up: PARAM_REQUEST_LIST, then
// whatever indices did not arrive are asked for one by one until every one
// has (a radio drops some; the list does not repeat itself). A SET counts
// only when the autopilot echoes the new value back -- not when it is sent.
//
// NO CACHE, on purpose. A cache is only as good as the way to know it is
// still current, and a stale parameter shown as the vehicle's is worse than
// a fetch that takes ten seconds.
struct Param {
    std::string name;
    float value = 0;
    uint8_t type = 0;                     // MAV_PARAM_TYPE
    int index = -1;
    double t = -1;
};
// A value as a .parm file and the table write it: integers as integers,
// floats in the fewest digits that read back as the same float.
std::string paramText(float value, uint8_t type);
// Equal as the vehicle stores it: integers by rounding, floats to their
// precision.
bool paramEqual(float a, double b, uint8_t type);

struct ParamSet {
    enum State { SENDING, VERIFIED, MISMATCH, NO_REPLY, NOT_SENT };
    int id = 0;
    std::string name;
    float want = 0, got = 0;
    State state = SENDING;
    int tries = 0;
    double t0 = 0, tDone = -1;
    std::string why;
    bool done() const { return state != SENDING; }
};
const char* paramSetName(ParamSet::State s);

class ParamService {
public:
    static constexpr double kIdleS = 1.0;     // no value for this long: chase the gaps
    static constexpr double kGapS = 0.15;     // then a batch of index requests this often
    static constexpr int kBatch = 10;
    static constexpr int kTriesPerIndex = 5;
    static constexpr double kSetRetryS = 1.0;
    static constexpr int kSetTries = 3;

    void startFetch(double now);
    // Another boot, or another aircraft: none of these values is its.
    void forget();
    void onValue(const mav::ParamValue& v, double now);
    // The PARAM_* frames due now: (message id, payload).
    void tick(double now, uint8_t ts, uint8_t tc, std::vector<std::pair<uint32_t, mav::Payload>>& out);
    int set(const std::string& name, float value, double now);
    int note(const std::string& name, float value, const std::string& why, double now);

    bool fetching() const { return fetching_; }
    bool complete() const { return complete_; }
    bool started() const { return started_; }
    int count() const { return count_; }
    int have() const { return have_; }
    int missingGivenUp() const { return givenUp_; }
    double fetchSeconds() const { return fetchS_; }
    const std::map<std::string, Param>& params() const { return params_; }
    bool get(const char* name, float& v) const;
    const std::deque<ParamSet>& sets() const { return sets_; }

private:
    std::map<std::string, Param> params_;
    std::vector<uint8_t> got_, asked_;
    int count_ = 0, have_ = 0, givenUp_ = 0, listTries_ = 0;
    bool started_ = false, fetching_ = false, complete_ = false, listDue_ = false;
    double t0_ = 0, lastValue_ = 0, lastGap_ = 0, fetchS_ = 0;
    size_t gapCursor_ = 0;
    struct PendingSet { int id; std::string name; float value; uint8_t type; double lastSend = -1; int tries = 0; };
    std::vector<PendingSet> pend_;
    std::deque<ParamSet> sets_;
    int nextId_ = 1;
};

// ------------------------------------------------------------- .parm files
// Reads Mission Planner's "NAME,VALUE", MAVProxy's "NAME VALUE" and
// QGroundControl's "SYS COMP NAME VALUE TYPE" (tab-separated), # comments.
struct ParmEntry { std::string name; double value = 0; int line = 0; };
bool readParmFile(const std::string& path, std::vector<ParmEntry>& out, std::string& err);
// Mission Planner's format, sorted by name: what every ground station reads.
std::string formatParm(const std::map<std::string, Param>& params);
// Never copied from a file onto a vehicle: values the autopilot owns
// (statistics, versions), sensor identities, and calibrations, which belong
// to THIS airframe's sensors. Copying another aircraft's accelerometer
// offsets onto this one is how a file makes a vehicle worse.
bool skipOnLoad(const std::string& name, std::string& why);
struct ParmChange {
    std::string name;
    double fileValue = 0;
    float vehicleValue = 0;
    enum Kind { CHANGE, SAME, UNKNOWN, SKIPPED } kind = CHANGE;
    std::string why;
};
std::vector<ParmChange> diffParm(const std::vector<ParmEntry>& file, const std::map<std::string, Param>& vehicle);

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
        // COMMANDS ARE OFF unless asked for. A station that can arm an
        // aircraft is a different tool from one that watches it; starting
        // the one you meant should be a decision, as LIVE is on the Pi.
        bool allowCommands = false;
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

    // --- commands (M2). Each returns an id to follow in commandResults();
    // a refused one (read-only, replay, no autopilot yet) is recorded too.
    int command(uint16_t cmd, const std::array<float, 7>& p, const std::string& label, uint32_t mode = 0);
    int setMode(const std::string& name);
    int arm(bool on, bool force = false);
    int takeoff(float altM);
    // SET_GPS_GLOBAL_ORIGIN: not ACKed by ArduPilot; the GPS_GLOBAL_ORIGIN it
    // then reports is the confirmation (DoRunner's `origin` step waits for it).
    int sendOrigin(double latDeg, double lonDeg, double altMslM);
    void withdraw(int id, const std::string& why);
    std::deque<CommandResult> commandResults() const;
    bool lastOwnMode(uint32_t& mode, double& t) const;

    // --- the mission (M4): upload these items (item 0: home, overwritten by
    // ArduPilot). Refused, and said so, when commands are off.
    bool uploadMission(const std::vector<mav::MissionItemInt>& items, std::string& why);
    MissionUpload missionStatus() const;
    std::vector<mav::MissionItemInt> missionItems() const;

    // --- parameters (M3): fetched at link-up, every time.
    struct ParamState {
        std::map<std::string, Param> params;
        std::deque<ParamSet> sets;
        bool started = false, fetching = false, complete = false;
        int count = 0, have = 0, givenUp = 0;
        double seconds = 0;
    };
    ParamState paramState(bool withTable = true) const;
    int setParam(const std::string& name, float value);
    void refetchParams();
    bool commandsAllowed() const { return opt_.allowCommands && !replay_; }
    // THE VEHICLE'S CLOCK instead of the wall's: "now" is the autopilot's
    // own time_boot_ms (its ATTITUDE), so ages, link-up and every retry run
    // on SIMULATED time. For a SITL slowed to what a renderer keeps up with
    // (kestrel sitl's lockstep: 1 Hz heartbeats 5 wall-seconds apart read as
    // a lost link). Set before start().
    void setVehicleClock(bool on) { vclock_ = on; }

private:
    void runLive();
    void runReplay();
    double clockNow() const;
    std::atomic<bool> vclock_{false};
    std::atomic<double> vnow_{0.0};
    // THE LINK THREAD ONLY: the codec's sequence, the socket and the log are
    // its. Anyone else puts a message in outbox_.
    void send(uint32_t msgid, const mav::Payload& p);
    std::vector<std::pair<uint32_t, mav::Payload>> outbox_;   // under mx_
    void requestStreams(double now, bool all);
    static void onRaw(void* self, const uint8_t* f, int n, mav::Codec::RawKind k);

    Options opt_;
    bool replay_ = false;
    std::thread th_;
    std::atomic<bool> run_{false}, replayDone_{false};

    mutable std::mutex mx_;
    Vehicle veh_;
    CommandService cmd_;
    ParamService par_;
    MissionService mis_;
    double now_ = 0;
    LinkStats st_;

    // owned by the thread
    mav::Codec codec_{255, mav::MAV_COMP_ID_MISSIONPLANNER};
    TlogWriter tlog_;
    double t0_ = 0, lastHbTx_ = -10, lastReq_ = -10, rateT_ = 0;
    long rateBytes_ = 0;
    double rawNow_ = 0;                   // the time onRaw stamps frames with
    bool wasUp_ = false;
    bool tlogTried_ = false;
    int reboots_ = 0;                     // of veh_.reboots, handled so far
    ByteLink link_;
};

// ------------------------------------------------------------------ START
// GUIDED, then arm, then MISSION_START, each once the aircraft SHOWS the last
// one took. ArduPilot then flies the uploaded mission in AUTO.
//
// IT IS ONE ACT, NOW, OR NOTHING. It used to wait for each answer for as long
// as it took: with the radio gone at the wrong moment, the aircraft was armed
// and sent off 40 s after the click, on the first heartbeat back. So it stops
// for good -- and says why -- when a step has not taken within kStepS, when the
// link is lost, when the aircraft is put in another mode, when anything else is
// commanded from this station, or when it is cancelled. Pure state, like the
// services above: it sends through what it is given.
class StartSequence {
public:
    enum Step { GUIDED, ARM, MISSION_START };
    enum State { IDLE, RUNNING, FLYING, STOPPED };
    static constexpr double kStepS = 8.0;
    using Send = std::function<int(Step)>;             // returns the command's id
    using Withdraw = std::function<void(int, const std::string&)>;

    // False, with the reason in status(), if the aircraft is not on the
    // ground, disarmed, with a live link.
    bool begin(const Vehicle& v, const std::deque<CommandResult>& results, double now);
    void tick(const Vehicle& v, const std::deque<CommandResult>& results, double now, const Send& send,
              const Withdraw& withdraw);
    void cancel(const Vehicle& v, const std::string& why, const Withdraw& withdraw);
    void clear() { if (state_ != RUNNING) { state_ = IDLE; status_.clear(); } }
    bool running() const { return state_ == RUNNING; }
    State state() const { return state_; }
    const std::string& status() const { return status_; }

private:
    void stop(const Vehicle& v, const std::string& why, const Withdraw& withdraw);
    void go(Step s, double now, const Send& send, const char* says);
    State state_ = IDLE;
    Step step_ = GUIDED;
    bool sent_ = false;
    double stepT_ = 0;
    int cmdId_ = 0, lastId_ = 0;
    std::vector<int> mine_;
    std::string status_;
};

// ------------------------------------------------------------------- --do
// A short command script, `;`-separated, run against the link:
//
//   wait-link [S]          an autopilot heartbeat              (default 30 s)
//   wait-ready [S]         ArduPilot's pre-arm checks pass     (default 120 s)
//   mode NAME              accepted, AND the heartbeat shows it
//   arm | disarm           accepted, AND the heartbeat shows it
//   force-disarm           motors off now, in the air too
//   takeoff ALT            accepted (GUIDED, armed, on the ground)
//   wait COND [S]          alt>N  alt<N  armed  disarmed  mode=NAME
//                          landed  airborne  position  (60 s; position 120 s)
//                          (position: the EKF has a horizontal position --
//                          what GUIDED needs to arm, which wait-ready alone
//                          does not promise: its pre-arm bit is for the
//                          CURRENT mode)
//   sleep S
//   origin LAT LON ALT     SET_GPS_GLOBAL_ORIGIN, then the FC must report it
//   params [S]             the whole parameter list fetched   (default 120 s)
//   param NAME VALUE       set, and the autopilot's echo must match
//
// Every step either succeeds or ends the script, naming the step and the
// reason -- the autopilot's own words when it refused. That is the CI
// interface, and a pre-flight check anyone can rerun.
class DoRunner {
public:
    bool parse(const std::string& script, std::string& err);
    // Advances. False once finished: ok() or failure().
    bool tick(GcsLink& g, double now);
    bool ok() const { return done_ && !failed_; }
    bool finished() const { return done_; }
    const std::string& failure() const { return fail_; }
    size_t stepIndex() const { return i_; }
    size_t stepCount() const { return steps_.size(); }
    std::string stepText(size_t i) const { return i < steps_.size() ? steps_[i].text : std::string(); }
    // What happened, a line per event, for the console.
    std::vector<std::string> drainLog();

private:
    struct Step { std::string verb; std::vector<std::string> args; std::string text; double timeout = 0; };
    void fail(const std::string& why);
    void next(double now);
    std::vector<Step> steps_;
    size_t i_ = 0;
    double t0_ = -1;
    int cmdId_ = -1;
    bool sent_ = false, done_ = false, failed_ = false;
    std::string fail_;
    std::vector<std::string> log_;
};

// --check-gnss-denied, and the window's CHECK view: onboard's
// ap_param_rules.hpp with the ground station's role -- the Pi's connect-time
// report, word for word, plus what losing this station does. "!!" lines are
// problems (aprules::problems counts them).
std::string gnssDeniedCheck(const std::map<std::string, Param>& params, uint8_t ourSysid, bool originKnown);

// What --params-load, --params-save and --check-gnss-denied do, in that
// order, once the whole list is in: load diffs the file against the vehicle,
// sets what differs (8 in flight) and counts a value only on its echo; save
// writes what the vehicle then holds; check prints gnssDeniedCheck.
class ParamJobs {
public:
    static constexpr int kInFlight = 8;
    std::string load, save;
    bool check = false;
    double fetchTimeoutS = 120;
    // Reads the load file now, so a bad file stops before any link is made.
    bool prepare(std::string& err);
    bool any() const { return !load.empty() || !save.empty() || check; }
    // Advances. False once finished.
    bool tick(GcsLink& g, const Vehicle& v, double now);
    bool finished() const { return done_; }
    // 0; 4 a job failed (fetch, a set, the file); 5 the check found problems.
    int exitCode() const { return failed_ ? 4 : problems_ > 0 ? 5 : 0; }
    const std::string& failure() const { return fail_; }
    const std::string& report() const { return report_; }
    std::string status() const;                  // one line, for the window
    std::vector<std::string> drainLog();

private:
    enum Phase { FETCH, LOAD, SAVE, CHECK, DONE };
    void fail(const std::string& why);
    std::vector<ParmEntry> file_;
    std::vector<ParmChange> todo_;
    size_t nextSend_ = 0;
    std::map<int, size_t> inFlight_;             // set id -> todo_ index
    int verified_ = 0, notTaken_ = 0;
    bool diffed_ = false, saidBooting_ = false;
    Phase ph_ = FETCH;
    double t0_ = -1;
    bool done_ = false, failed_ = false;
    int problems_ = 0;
    std::string fail_, report_;
    std::vector<std::string> log_;
};

// Height above home: GLOBAL_POSITION_INT's relative altitude, or -z of the
// local position if that is the one still arriving. False with neither. `t`:
// when the value returned was heard -- its own age, not another message's.
bool relAltitude(const Vehicle& v, double& m, double* t = nullptr);
// The same for ground speed (VFR_HUD, or the global position's velocity) and
// climb rate (VFR_HUD, or the local position's).
bool groundSpeed(const Vehicle& v, double& mps, double* t = nullptr);
bool climbRate(const Vehicle& v, double& mps, double* t = nullptr);

}  // namespace kgcs
