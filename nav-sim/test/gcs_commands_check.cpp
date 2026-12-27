// GCS_PLAN M2, against a FAKE AUTOPILOT on a UDP loopback (ByteLink both
// ends, so no socket code here and it runs on Windows too). The fake behaves
// the way ArduCopter does where it matters to a ground station:
//
//   - it ACKs COMMAND_LONG with the sender's ids as the target;
//   - before it is "ready" it refuses to arm, and says why in a STATUSTEXT
//     just AFTER the FAILED ACK -- ArduPilot's own wording and order, both
//     measured in SITL (an earlier fake sent the reason first, and the
//     station's reason-catching passed here and failed on the real thing);
//   - it can be told to DROP the first N copies of a command, to prove the
//     retries (and that the confirmation field counts them);
//   - it never answers one command id, to prove "no reply" is reported;
//   - it can change mode by itself, as a pilot's switch does.
//
// What is checked: the command results and their words, read-only refusal,
// mode-change attribution, and the --do runner end to end, both a full
// take-off-and-land script and a refused one.
#include "kestrel_gcs_core.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

using namespace kgcs;

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

static double wall() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

class FakeAP {
public:
    explicit FakeAP(int port) { ok_ = link_.open("udp:" + std::to_string(port), 0); }
    ~FakeAP() { stop(); }
    bool ok() const { return ok_; }
    void start() { run_ = true; th_ = std::thread([this] { loop(); }); }
    void stop() { run_ = false; if (th_.joinable()) th_.join(); }

    std::atomic<double> readyAfter{1.0};     // seconds from start
    std::atomic<int> dropArm{0};             // drop this many ARM commands
    std::atomic<uint32_t> forceMode{999};    // set to change mode "by RC"
    std::mutex mx;
    std::vector<int> armConfirmations;
    int armSeen = 0;

private:
    void send(uint32_t id, const mav::Payload& p) {
        uint8_t b[300];
        const int n = tx_.frame(id, p, b);
        link_.write(b, n);
    }
    void ack(uint16_t cmd, uint8_t res, uint8_t ts, uint8_t tc) {
        mav::Payload p;
        p.u16(cmd); p.u8(res); p.u8(0); p.i32(0); p.u8(ts); p.u8(tc);
        send(mav::MSG_COMMAND_ACK, p);
    }
    void text(uint8_t sev, const char* s) {
        mav::Payload p;
        p.u8(sev);
        for (int i = 0; i < 50; ++i) p.u8(*s ? uint8_t(*s++) : 0);
        p.u16(0); p.u8(0);
        send(mav::MSG_STATUSTEXT, p);
    }
    void loop() {
        const double t0 = wall();
        double lastHb = -1, lastPos = -1, lastStep = 0;
        while (run_) {
            const double t = wall() - t0;
            const bool ready = t >= readyAfter.load();
            if (forceMode.load() != 999) { mode_ = forceMode.exchange(999); }
            uint8_t buf[1024];
            const int n = link_.read(buf, sizeof buf);
            mav::Msg m;
            for (int i = 0; i < n; ++i) {
                if (!rx_.feed(buf[i], m) || m.id != mav::MSG_COMMAND_LONG) continue;
                const uint16_t cmd = m.u16(28);
                const uint8_t conf = m.u8(32);
                const float p1 = m.f32(0), p2 = m.f32(4), p7 = m.f32(24);
                if (cmd == mav::CMD_COMPONENT_ARM_DISARM) {
                    {
                        std::lock_guard<std::mutex> lk(mx);
                        armConfirmations.push_back(conf);
                        ++armSeen;
                    }
                    if (dropArm.load() > 0) { --dropArm; continue; }
                    if (p1 > 0.5f && !ready) {
                        // ArduPilot's order, measured in SITL: the ACK, THEN the
                        // reason -- and at start-up, other chatter in between.
                        ack(cmd, 4, m.sysid, m.compid);           // FAILED
                        text(6, "Barometer 1 calibration complete");
                        text(2, "Arm: Need Position Estimate");
                        continue;
                    }
                    armed_ = p1 > 0.5f;
                    ack(cmd, 0, m.sysid, m.compid);
                } else if (cmd == mav::CMD_DO_SET_MODE) {
                    mode_ = uint32_t(p2);
                    ack(cmd, 0, m.sysid, m.compid);
                } else if (cmd == mav::CMD_NAV_TAKEOFF) {
                    if (!armed_ || mode_ != 4) {
                        ack(cmd, 4, m.sysid, m.compid);           // FAILED
                        text(3, "Takeoff: not armed in GUIDED");
                    } else {
                        target_ = p7;
                        ack(cmd, 0, m.sysid, m.compid);
                    }
                } else if (cmd == 31010) {
                    // never answered
                } else {
                    ack(cmd, 0, m.sysid, m.compid);               // stream requests etc.
                }
            }
            // The flight: climb to the take-off target, LAND descends and disarms.
            const double dt = t - lastStep;
            lastStep = t;
            if (armed_ && mode_ == 4 && alt_ < target_) alt_ = std::min(target_, alt_ + 4.0 * dt);
            if (mode_ == 9) {                                      // LAND
                alt_ = std::max(0.0, alt_ - 4.0 * dt);
                if (alt_ <= 0.0 && armed_) { armed_ = false; target_ = 0; }
            }
            if (t - lastHb >= 0.2) {
                lastHb = t;
                send(mav::MSG_HEARTBEAT, mav::heartbeatPayload(2, mav::MAV_AUTOPILOT_ARDUPILOTMEGA,
                                                               armed_ ? mav::MODE_FLAG_SAFETY_ARMED : 0, mode_, 4));
                mav::Payload s;                                    // SYS_STATUS: the pre-arm bit
                const uint32_t bit = 0x10000000u;
                s.u32(bit); s.u32(bit); s.u32(ready ? bit : 0u);
                s.u16(0); s.u16(12600); s.i16(500); s.u16(0); s.u16(0);
                s.u16(0); s.u16(0); s.u16(0); s.u16(0); s.i8(90);
                send(mav::MSG_SYS_STATUS, s);
                mav::Payload e; e.u8(0); e.u8(alt_ > 0.2 ? 2 : 1);  // landed state
                send(mav::MSG_EXTENDED_SYS_STATE, e);
            }
            if (t - lastPos >= 0.1) {
                lastPos = t;
                mav::Payload g;
                g.u32(uint32_t(t * 1000)); g.i32(-353632621); g.i32(1491652374);
                g.i32(int32_t(584000 + alt_ * 1000)); g.i32(int32_t(alt_ * 1000));
                g.i16(0); g.i16(0); g.i16(0); g.u16(0);
                send(mav::MSG_GLOBAL_POSITION_INT, g);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
    ByteLink link_;
    mav::Codec tx_{1, 1}, rx_{1, 1};
    std::thread th_;
    std::atomic<bool> run_{false};
    bool ok_ = false, armed_ = false;
    uint32_t mode_ = 0;
    double alt_ = 0, target_ = 0;
};

static int nextPort() {
    static int p = 14700 + int(std::chrono::steady_clock::now().time_since_epoch().count() % 200);
    return p += 3;
}

// Waits for a command result to finish; returns it (empty label if lost).
static CommandResult waitResult(GcsLink& g, int id, double timeout = 6.0) {
    const double t0 = wall();
    while (wall() - t0 < timeout) {
        for (const CommandResult& r : g.commandResults())
            if (r.id == id && r.done()) return r;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    for (const CommandResult& r : g.commandResults()) if (r.id == id) return r;
    return CommandResult{};
}

static bool waitLink(GcsLink& g, double timeout = 5.0) {
    const double t0 = wall();
    while (wall() - t0 < timeout) {
        double now;
        if (g.snapshot(now).linkUp(now)) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
}

static bool runScript(GcsLink& g, const std::string& script, DoRunner& d, double timeout) {
    std::string err;
    if (!d.parse(script, err)) { std::printf("  parse: %s\n", err.c_str()); return false; }
    const double t0 = wall();
    while (wall() - t0 < timeout && d.tick(g, 0)) {
        for (const std::string& l : d.drainLog()) std::printf("  %s\n", l.c_str());
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    for (const std::string& l : d.drainLog()) std::printf("  %s\n", l.c_str());
    return d.ok();
}

// AN ANSWER GOES TO THE COMMAND IT ANSWERS. An ACK names the command id only.
static void owedAcks() {
    std::printf("an old answer does not close a newer command\n");
    CommandService c;
    Vehicle v;
    std::vector<mav::Payload> out;
    mav::CommandAck a;
    a.command = mav::CMD_DO_SET_MODE; a.result = 0; a.targetSys = 255; a.targetComp = 190;
    auto state = [&](int id) { return c.find(id)->state; };
    // GUIDED, then LAND before GUIDED's answer is back.
    const int guided = c.submit(1, 1, mav::CMD_DO_SET_MODE, {1, 4, 0, 0, 0, 0, 0}, "mode GUIDED", 0.0, 4);
    c.tick(0.0, out);
    const int land = c.submit(1, 1, mav::CMD_DO_SET_MODE, {1, 9, 0, 0, 0, 0, 0}, "mode LAND", 0.2, 9);
    CHECK(state(guided) == CommandResult::SUPERSEDED);
    c.tick(0.2, out);
    c.onAck(a, 255, 190, v, 0.3);                       // GUIDED's
    CHECK(state(land) == CommandResult::SENDING);
    uint32_t m = 0; double t = 0;
    CHECK(!c.lastOwnMode(m, t));
    c.onAck(a, 255, 190, v, 0.5);                       // LAND's own
    CHECK(state(land) == CommandResult::ACCEPTED && c.lastOwnMode(m, t) && m == 9);
    // LAND itself lost: it goes on being sent.
    c.submit(1, 1, mav::CMD_DO_SET_MODE, {1, 4, 0, 0, 0, 0, 0}, "mode GUIDED", 10.0, 4);
    c.tick(10.0, out);
    const int land2 = c.submit(1, 1, mav::CMD_DO_SET_MODE, {1, 9, 0, 0, 0, 0, 0}, "mode LAND", 10.1, 9);
    c.tick(10.1, out);
    c.onAck(a, 255, 190, v, 10.3);
    out.clear();
    c.tick(11.2, out);
    CHECK(out.size() == 1 && state(land2) == CommandResult::SENDING && c.find(land2)->tries == 2);
    c.onAck(a, 255, 190, v, 11.3);
    CHECK(state(land2) == CommandResult::ACCEPTED);
    // The old one's answer never came: the new one's is still heard by its
    // third try, so nothing is reported dead that is not.
    c.submit(1, 1, mav::CMD_DO_SET_MODE, {1, 4, 0, 0, 0, 0, 0}, "mode GUIDED", 20.0, 4);
    c.tick(20.0, out); c.tick(21.0, out); c.tick(22.0, out);
    const int land3 = c.submit(1, 1, mav::CMD_DO_SET_MODE, {1, 9, 0, 0, 0, 0, 0}, "mode LAND", 22.1, 9);
    for (double s : {22.1, 23.1, 24.1}) { c.tick(s, out); c.onAck(a, 255, 190, v, s + 0.05); }
    CHECK(state(land3) == CommandResult::ACCEPTED);
    // Answered twice (it was sent twice): the second is not the next one's.
    const int g4 = c.submit(1, 1, mav::CMD_DO_SET_MODE, {1, 4, 0, 0, 0, 0, 0}, "mode GUIDED", 30.0, 4);
    c.tick(30.0, out); c.tick(31.0, out);
    c.onAck(a, 255, 190, v, 31.1);
    CHECK(state(g4) == CommandResult::ACCEPTED);
    const int land4 = c.submit(1, 1, mav::CMD_DO_SET_MODE, {1, 9, 0, 0, 0, 0, 0}, "mode LAND", 31.2, 9);
    c.tick(31.2, out);
    c.onAck(a, 255, 190, v, 31.3);
    CHECK(state(land4) == CommandResult::SENDING);
    c.withdraw(land4, "not wanted", 31.4);
    out.clear();
    c.tick(32.5, out);
    CHECK(out.empty() && state(land4) == CommandResult::SUPERSEDED);
}

// START IS ONE ACT, NOW, OR NOTHING.
static void startSequence() {
    std::printf("START: in order, or stopped for good\n");
    struct Rig {
        StartSequence s;
        Vehicle v;
        std::deque<CommandResult> res;
        std::vector<int> sent;                          // steps
        int withdrawn = 0, id = 100;
        double now = 0;
        Rig() { v.sysid = 1; v.compid = 1; v.mavType = 2; v.mode = 5; add("mode LOITER", CommandResult::ACCEPTED); }
        int add(const std::string& l, CommandResult::State st) {
            CommandResult r; r.id = ++id; r.label = l; r.state = st; r.t0 = now;
            res.push_back(r);
            return r.id;
        }
        void tick(double t, bool link = true) {
            now = t;
            if (link) v.hbT = t;
            s.tick(v, res, t, [&](StartSequence::Step k) { sent.push_back(int(k)); return add("step", CommandResult::SENDING); },
                   [&](int, const std::string&) { ++withdrawn; });
        }
        bool begin() { v.hbT = now; return s.begin(v, res, now); }
        bool stopped(const char* why) {
            const bool ok = s.state() == StartSequence::STOPPED && s.status().find(why) != std::string::npos;
            if (!ok) std::printf("  status: %s\n", s.status().c_str());
            return ok;
        }
    };
    {   Rig r;                                          // as it should go
        CHECK(r.begin());
        r.tick(0.1); r.tick(0.2);
        CHECK(r.sent == std::vector<int>({0}));
        r.v.mode = 4; r.tick(0.5);
        r.v.armed = true; r.tick(1.0);
        r.v.mode = 3; r.tick(1.5);
        CHECK(r.sent == std::vector<int>({0, 1, 2}) && r.s.state() == StartSequence::FLYING && r.withdrawn == 0); }
    {   Rig r;                                          // THE BUG: the link goes, and comes back 40 s later
        CHECK(r.begin());
        r.tick(0.1);
        for (double t = 0.2; t < 40; t += 0.1) r.tick(t, false);
        CHECK(r.stopped("link was lost") && r.withdrawn == 1);
        r.v.mode = 4;
        for (double t = 40; t < 60; t += 0.1) r.tick(t);
        CHECK(r.sent == std::vector<int>({0})); }       // never armed
    {   Rig r;                                          // a live link, and nothing happens
        CHECK(r.begin());
        for (double t = 0; t < 12; t += 0.1) r.tick(t);
        CHECK(r.stopped("GUIDED has not taken") && r.withdrawn == 1); }
    {   Rig r;                                          // the pilot's switch
        CHECK(r.begin());
        r.tick(0.1); r.v.mode = 4; r.tick(0.2); r.v.armed = true; r.v.mode = 2; r.tick(0.3);
        CHECK(r.stopped("ALT_HOLD") && r.stopped("IT IS ARMED") && r.sent == std::vector<int>({0, 1})); }
    {   Rig r;                                          // any other button
        CHECK(r.begin());
        r.tick(0.1); r.add("mode LAND", CommandResult::SENDING); r.v.mode = 4; r.tick(0.2);
        CHECK(r.stopped("'mode LAND' was commanded") && r.sent == std::vector<int>({0})); }
    {   Rig r;                                          // refused, in the autopilot's words
        CHECK(r.begin());
        r.tick(0.1); r.v.mode = 4; r.tick(0.2);
        r.res.back().state = CommandResult::FAILED; r.res.back().why = "Arm: Need Position Estimate";
        r.tick(0.3);
        CHECK(r.stopped("arm: FAILED -- Arm: Need Position Estimate")); }
    {   Rig r;                                          // cancelled
        CHECK(r.begin());
        r.tick(0.1);
        r.s.cancel(r.v, "cancelled here", [&](int, const std::string&) { ++r.withdrawn; });
        r.v.mode = 4; r.tick(0.2);
        CHECK(r.stopped("cancelled here") && r.withdrawn == 1 && r.sent == std::vector<int>({0})); }
    {   Rig r;                                          // not begun at all
        r.v.armed = true;
        CHECK(!r.begin() && r.stopped("already armed"));
        r.v.armed = false; r.now = 50; r.v.hbT = 10;
        CHECK(!r.s.begin(r.v, r.res, 50) && r.stopped("no link")); }
}

int main() {
    owedAcks();
    startSequence();
    std::printf("parsing\n");
    {
        DoRunner d;
        std::string err;
        CHECK(d.parse("wait-link; wait-ready 60; mode GUIDED; arm; takeoff 5; wait alt>4 20; mode land; wait disarmed",
                      err));
        CHECK(d.stepCount() == 8);
        CHECK(!d.parse("mode FOO", err) && err.find("mode") != std::string::npos);
        CHECK(!d.parse("wait alt>x", err));
        CHECK(!d.parse("takeoff", err));
        CHECK(!d.parse("launch", err) && err.find("unknown step") != std::string::npos);
        uint32_t m = 0;
        CHECK(modeNumber(2, "alt_hold", m) && m == 2 && modeNumber(2, "AltHold", m) && m == 2);
        // Which line can be a refusal's reason.
        CHECK(CommandService::relevant(mav::CMD_COMPONENT_ARM_DISARM, "Arm: System not initialised", 2));
        CHECK(CommandService::relevant(mav::CMD_COMPONENT_ARM_DISARM, "PreArm: Need Position Estimate", 2));
        CHECK(!CommandService::relevant(mav::CMD_COMPONENT_ARM_DISARM, "Barometer 1 calibration complete", 6));
        CHECK(CommandService::relevant(mav::CMD_DO_SET_MODE, "Flight mode change failed", 4));
        CHECK(!CommandService::relevant(mav::CMD_DO_SET_MODE, "EKF3 IMU0 is using GPS", 6));
        CHECK(modeNumber(2, "smart-rtl", m) && m == 21 && !modeNumber(2, "warp", m));
    }

    std::printf("read-only: nothing is sent\n");
    {
        const int port = nextPort();
        FakeAP ap(port);
        if (!ap.ok()) { std::printf("  cannot bind: skipped\n"); return 0; }
        ap.start();
        GcsLink g;
        GcsLink::Options o;
        o.connect = "udpout:127.0.0.1:" + std::to_string(port);
        std::string why;
        CHECK(g.start(o, why));
        CHECK(waitLink(g));
        const CommandResult r = waitResult(g, g.arm(true));
        CHECK(r.state == CommandResult::NOT_SENT && r.why.find("--allow-commands") != std::string::npos);
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        std::lock_guard<std::mutex> lk(ap.mx);
        CHECK(ap.armSeen == 0);
    }

    std::printf("refused, retried, unanswered\n");
    {
        const int port = nextPort();
        FakeAP ap(port);
        ap.readyAfter = 2.5;
        ap.start();
        GcsLink g;
        GcsLink::Options o;
        o.connect = "udpout:127.0.0.1:" + std::to_string(port);
        o.allowCommands = true;
        std::string why;
        CHECK(g.start(o, why));
        CHECK(waitLink(g));
        // Too early: DENIED, with the autopilot's own reason.
        CommandResult r = waitResult(g, g.arm(true));
        std::this_thread::sleep_for(std::chrono::milliseconds(300));   // the reason follows the ACK
        for (const CommandResult& x : g.commandResults()) if (x.id == r.id) r = x;
        CHECK(r.state == CommandResult::FAILED && r.why == "Arm: Need Position Estimate");
        // Ready, and the first two copies are lost: accepted on the third,
        // confirmation 0, 1, 2.
        std::this_thread::sleep_for(std::chrono::milliseconds(2600));
        {
            std::lock_guard<std::mutex> lk(ap.mx);
            ap.armConfirmations.clear();
        }
        ap.dropArm = 2;
        r = waitResult(g, g.arm(true));
        CHECK(r.state == CommandResult::ACCEPTED && r.tries == 3);
        {
            std::lock_guard<std::mutex> lk(ap.mx);
            CHECK((ap.armConfirmations == std::vector<int>{0, 1, 2}));
        }
        // Never answered: NO REPLY after three tries, not silence.
        r = waitResult(g, g.command(31010, {0, 0, 0, 0, 0, 0, 0}, "user command"));
        CHECK(r.state == CommandResult::NO_REPLY && r.tries == 3);
        // Mode by name; then a mode change the station did not make.
        r = waitResult(g, g.setMode("LOITER"));
        CHECK(r.state == CommandResult::ACCEPTED && r.label == "mode LOITER");
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        double now;
        Vehicle v = g.snapshot(now);
        CHECK(v.mode == 5 && !v.modeChanges.empty());
        {
            // attribution needs the service's view; rebuild it from results
            uint32_t mode; double t;
            CHECK(g.lastOwnMode(mode, t) && mode == 5);
            CHECK(std::fabs(v.modeChanges.back().t - t) < 3.0);
        }
        ap.forceMode = 2;                         // the pilot flicks to ALT_HOLD
        std::this_thread::sleep_for(std::chrono::milliseconds(600));
        v = g.snapshot(now);
        uint32_t own = 0; double ownT = 0;
        CHECK(g.lastOwnMode(own, ownT));
        CHECK(v.mode == 2 && !(own == v.modeChanges.back().to && std::fabs(v.modeChanges.back().t - ownT) < 3.0));
    }

    std::printf("--do: take off and land\n");
    {
        const int port = nextPort();
        FakeAP ap(port);
        ap.readyAfter = 1.5;
        ap.start();
        GcsLink g;
        GcsLink::Options o;
        o.connect = "udpout:127.0.0.1:" + std::to_string(port);
        o.allowCommands = true;
        std::string why;
        CHECK(g.start(o, why));
        DoRunner d;
        CHECK(runScript(g, "wait-link; wait-ready 10; mode GUIDED; arm; takeoff 5; wait alt>4 10; mode LAND; "
                           "wait disarmed 10; wait landed 5", d, 40));
        CHECK(d.ok() && d.stepIndex() == 9);
    }

    std::printf("--do: refused, and says why\n");
    {
        const int port = nextPort();
        FakeAP ap(port);
        ap.readyAfter = 100;
        ap.start();
        GcsLink g;
        GcsLink::Options o;
        o.connect = "udpout:127.0.0.1:" + std::to_string(port);
        o.allowCommands = true;
        std::string why;
        CHECK(g.start(o, why));
        DoRunner d;
        CHECK(!runScript(g, "wait-link; mode GUIDED; arm; takeoff 5", d, 20));
        CHECK(d.finished() && !d.ok());
        CHECK(d.failure().find("step 3 'arm'") != std::string::npos &&
              d.failure().find("FAILED: Arm: Need Position Estimate") != std::string::npos);
        // Takeoff while disarmed: FAILED, with its reason.
        DoRunner d2;
        CHECK(!runScript(g, "takeoff 5", d2, 10));
        CHECK(d2.failure().find("FAILED: Takeoff: not armed") != std::string::npos);
    }

    if (fails) { std::printf("gcs_commands_check: %d failure(s)\n", fails); return 1; }
    std::printf("gcs_commands_check: all passed\n");
    return 0;
}
