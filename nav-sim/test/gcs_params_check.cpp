// GCS_PLAN M3, against a fake autopilot on a UDP loopback that serves 600
// parameters and DROPS 15% of the list stream (deterministically), the way
// a radio does. What is checked:
//
//   - the fetch completes anyway, by asking for the missing indices;
//   - a set counts only on the autopilot's echo: VERIFIED, NOT TAKEN when the
//     vehicle keeps another value (clamped), NOT SENT for a name it lacks or
//     a read-only station;
//   - values print as the vehicle stores them, and a .parm file round-trips
//     byte for byte; Mission Planner, MAVProxy and QGC files all read;
//   - a file never copies calibration, sensor ids or the autopilot's own
//     counters onto a vehicle;
//   - the GNSS-denied rules say the same words for the Pi and the ground;
//   - the --do steps `params` and `param NAME VALUE`.
#include "kestrel_gcs_core.hpp"
#include "ap_param_rules.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using namespace kgcs;

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

static double wall() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct FakeParam { std::string name; float value; uint8_t type; };

static std::vector<FakeParam> table() {
    std::vector<FakeParam> t = {
        {"EK3_SRC1_VELXY", 6, mav::PARAM_INT8},   {"EK3_SRC1_POSXY", 6, mav::PARAM_INT8},
        {"VISO_TYPE", 3, mav::PARAM_INT8},        {"MAV_GCS_SYSID", 255, mav::PARAM_INT16},
        {"FS_GCS_ENABLE", 0, mav::PARAM_INT8},    {"INS_ACCOFFS_X", 0.0123f, mav::PARAM_REAL32},
        {"COMPASS_DEV_ID", 97539, mav::PARAM_INT32}, {"STAT_RUNTIME", 4567, mav::PARAM_INT32},
        {"WPNAV_SPEED", 1000, mav::PARAM_REAL32}, {"ATC_RAT_RLL_P", 0.135f, mav::PARAM_REAL32},
        {"CLAMPED", 5, mav::PARAM_INT16},         {"ABCDEFGHIJKLMNOP", 2.5f, mav::PARAM_REAL32},
    };
    for (int i = (int)t.size(); i < 600; ++i) {
        char n[17];
        std::snprintf(n, sizeof n, "P%03d", i);
        t.push_back({n, i % 3 ? float(i) * 0.25f : float(i), uint8_t(i % 3 ? mav::PARAM_REAL32 : mav::PARAM_INT32)});
    }
    return t;
}

class FakeAP {
public:
    explicit FakeAP(int port) : t_(table()) { ok_ = link_.open("udp:" + std::to_string(port), 0); }
    ~FakeAP() { run_ = false; if (th_.joinable()) th_.join(); }
    bool ok() const { return ok_; }
    void start() { run_ = true; th_ = std::thread([this] { loop(); }); }
    std::atomic<int> readsByIndex{0}, lists{0};
    float value(const std::string& n) {
        std::lock_guard<std::mutex> lk(mx_);
        for (auto& p : t_) if (p.name == n) return p.value;
        return NAN;
    }

private:
    void send(uint32_t id, const mav::Payload& p) {
        uint8_t b[300];
        link_.write(b, tx_.frame(id, p, b));
    }
    void value(size_t i) {
        mav::Payload p;
        p.f32(t_[i].value); p.u16(uint16_t(t_.size())); p.u16(uint16_t(i));
        mav::paramId(p, t_[i].name);
        p.u8(t_[i].type);
        send(mav::MSG_PARAM_VALUE, p);
    }
    void loop() {
        double lastHb = -1;
        uint32_t drop = 0;
        std::vector<size_t> stream;
        while (run_) {
            uint8_t buf[2048];
            const int n = link_.read(buf, sizeof buf);
            mav::Msg m;
            for (int k = 0; k < n; ++k) {
                if (!rx_.feed(buf[k], m)) continue;
                std::lock_guard<std::mutex> lk(mx_);
                if (m.id == mav::MSG_PARAM_REQUEST_LIST) {
                    ++lists;
                    for (size_t i = 0; i < t_.size(); ++i) stream.push_back(i);
                } else if (m.id == mav::MSG_PARAM_REQUEST_READ) {
                    const int16_t idx = m.i16(0);
                    if (idx >= 0 && size_t(idx) < t_.size()) { ++readsByIndex; value(size_t(idx)); }
                } else if (m.id == mav::MSG_PARAM_SET) {
                    const std::string name = mav::fixedStr(m, 6, 16);
                    for (size_t i = 0; i < t_.size(); ++i) {
                        if (t_[i].name != name) continue;
                        float v = m.f32(0);
                        if (name == "CLAMPED") v = std::min(v, 10.f);     // ArduPilot clamps some
                        t_[i].value = v;
                        // Like ArduPilot: enabling a feature adds its parameters.
                        if (name == "VISO_TYPE" && v == 1.f) t_.push_back({"VISO_POS_X", 0, mav::PARAM_REAL32});
                        if (name == "VISO_TYPE" && v == 0.f && t_.back().name == "VISO_POS_X") t_.pop_back();
                        value(i);                                        // the echo
                    }
                } else if (m.id == mav::MSG_COMMAND_LONG) {
                    mav::Payload a;
                    a.u16(m.u16(28)); a.u8(0); a.u8(0); a.i32(0); a.u8(m.sysid); a.u8(m.compid);
                    send(mav::MSG_COMMAND_ACK, a);
                }
            }
            {
                // The list streams out a few dozen at a time; 15% are "lost".
                std::lock_guard<std::mutex> lk(mx_);
                for (int k = 0; k < 40 && !stream.empty(); ++k) {
                    const size_t i = stream.front();
                    stream.erase(stream.begin());
                    if (++drop % 7 == 3) continue;
                    value(i);
                }
            }
            const double t = wall();
            if (t - lastHb >= 0.25) {
                lastHb = t;
                send(mav::MSG_HEARTBEAT, mav::heartbeatPayload(2, mav::MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0, 4));
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(4));
        }
    }
    std::vector<FakeParam> t_;
    std::mutex mx_;
    ByteLink link_;
    mav::Codec tx_{1, 1}, rx_{1, 1};
    std::thread th_;
    std::atomic<bool> run_{false};
    bool ok_ = false;
};

static int nextPort() {
    static int p = 14900 + int(std::chrono::steady_clock::now().time_since_epoch().count() % 200);
    return p += 3;
}

static bool waitFor(const std::function<bool()>& f, double timeout) {
    const double t0 = wall();
    while (wall() - t0 < timeout) {
        if (f()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
}

static ParamSet waitSet(GcsLink& g, int id) {
    ParamSet out;
    waitFor([&] {
        for (const ParamSet& r : g.paramState(false).sets)
            if (r.id == id && r.done()) { out = r; return true; }
        return false;
    }, 6);
    return out;
}

int main() {
    std::printf("values as the vehicle stores them\n");
    CHECK(paramText(3.f, mav::PARAM_INT8) == "3" && paramText(-1.f, mav::PARAM_INT16) == "-1");
    CHECK(paramText(0.135f, mav::PARAM_REAL32) == "0.135" && paramText(1000.f, mav::PARAM_REAL32) == "1000");
    CHECK(std::strtof(paramText(0.1f + 1e-8f, mav::PARAM_REAL32).c_str(), nullptr) == 0.1f + 1e-8f);
    CHECK(paramEqual(2.f, 2.4, mav::PARAM_INT8) && !paramEqual(2.f, 2.6, mav::PARAM_INT8));
    CHECK(paramEqual(0.135f, 0.135, mav::PARAM_REAL32) && !paramEqual(0.135f, 0.136, mav::PARAM_REAL32));

    std::printf("files\n");
    {
        std::map<std::string, Param> m;
        for (const FakeParam& p : table()) m[p.name] = Param{p.name, p.value, p.type, -1, 0};
        const std::string a = formatParm(m);
        { std::ofstream("gcs_params_check.parm") << a; }
        std::vector<ParmEntry> e;
        std::string err;
        CHECK(readParmFile("gcs_params_check.parm", e, err) && e.size() == m.size());
        std::map<std::string, Param> back;
        for (const ParmEntry& x : e) back[x.name] = Param{x.name, float(x.value), m[x.name].type, -1, 0};
        CHECK(formatParm(back) == a);                                   // byte for byte
        { std::ofstream("gcs_params_formats.parm")
              << "# Mission Planner\nWPNAV_SPEED,1000\n"
                 "# MAVProxy\nFS_GCS_ENABLE     1\n"
                 "# QGroundControl\n1\t1\tVISO_TYPE\t3\t2\n"; }
        e.clear();
        CHECK(readParmFile("gcs_params_formats.parm", e, err) && e.size() == 3);
        CHECK(e.size() == 3 && e[0].name == "WPNAV_SPEED" && e[1].value == 1 && e[2].name == "VISO_TYPE" &&
              e[2].value == 3);
        { std::ofstream("gcs_params_bad.parm") << "WPNAV_SPEED,fast\n"; }
        e.clear();
        CHECK(!readParmFile("gcs_params_bad.parm", e, err) && err.find(":1") != std::string::npos);
        std::remove("gcs_params_check.parm");
        std::remove("gcs_params_formats.parm");
        std::remove("gcs_params_bad.parm");
    }

    std::printf("what a file never copies\n");
    {
        std::string why;
        CHECK(skipOnLoad("INS_ACCOFFS_X", why) && why.find("calibration") != std::string::npos);
        CHECK(skipOnLoad("COMPASS_OFS_X", why) && skipOnLoad("COMPASS_DEV_ID", why) && skipOnLoad("STAT_RUNTIME", why));
        CHECK(skipOnLoad("INS_ACC_ID", why) && skipOnLoad("BARO1_GND_PRESS", why));
        CHECK(!skipOnLoad("WPNAV_SPEED", why) && !skipOnLoad("COMPASS_USE", why) && !skipOnLoad("INS_GYRO_FILTER", why));
        std::map<std::string, Param> veh;
        veh["WPNAV_SPEED"] = Param{"WPNAV_SPEED", 1000, mav::PARAM_REAL32, 0, 0};
        veh["INS_ACCOFFS_X"] = Param{"INS_ACCOFFS_X", 0.01f, mav::PARAM_REAL32, 1, 0};
        veh["FS_GCS_ENABLE"] = Param{"FS_GCS_ENABLE", 0, mav::PARAM_INT8, 2, 0};
        const std::vector<ParmEntry> file{{"WPNAV_SPEED", 1000, 1}, {"INS_ACCOFFS_X", 0.5, 2},
                                          {"FS_GCS_ENABLE", 1, 3}, {"NO_SUCH", 1, 4}};
        const std::vector<ParmChange> d = diffParm(file, veh);
        CHECK(d.size() == 4 && d[0].kind == ParmChange::SAME && d[1].kind == ParmChange::SKIPPED &&
              d[2].kind == ParmChange::CHANGE && d[3].kind == ParmChange::UNKNOWN);
    }

    std::printf("the rules, in the same words on both sides\n");
    {
        std::map<std::string, float> t{{"EK3_SRC1_VELXY", 6}, {"VISO_TYPE", 3}, {"EK3_SRC1_POSXY", 6},
                                       {"MAV_GCS_SYSID", 255}, {"FS_GCS_ENABLE", 0}};
        const aprules::Lookup look = [&](const char* n, float& v) {
            const auto it = t.find(n);
            if (it == t.end()) return false;
            v = it->second;
            return true;
        };
        aprules::Context pi, gcs;
        pi.role = aprules::Role::COMPANION; pi.expectVision = true;
        gcs.role = aprules::Role::GCS; gcs.expectVision = true;
        std::string a, b;
        aprules::visionLines(look, pi, a);
        aprules::visionLines(look, gcs, b);
        CHECK(a == b);
        CHECK(b.find("!! EK3_SRC1_VELXY 6: fusing kestrel's VIO velocity made the EKF DIVERGE in SITL "
                     "(4.7.2: 20-141 m, walls hit every run). Set 0: position only.\n") != std::string::npos);
        std::string g;
        aprules::gcsLines(look, gcs, g);
        CHECK(g.find("!! FS_GCS_ENABLE 0") != std::string::npos);
        std::string sy;
        aprules::sysidLines(look, gcs, sy);
        CHECK(sy.find("matches this station") != std::string::npos);
        gcs.ourSysid = 254;
        sy.clear();
        aprules::sysidLines(look, gcs, sy);
        CHECK(sy.find("!! GCS sysid is 255, this station is 254") != std::string::npos);
        CHECK(aprules::problems(b + g + sy) == 3);
    }

    std::printf("fetch through 15%% loss, then set\n");
    {
        const int port = nextPort();
        FakeAP ap(port);
        if (!ap.ok()) { std::printf("  cannot bind: skipped\n"); return fails ? 1 : 0; }
        ap.start();
        GcsLink g;
        GcsLink::Options o;
        o.connect = "udpout:127.0.0.1:" + std::to_string(port);
        o.allowCommands = true;
        std::string why;
        CHECK(g.start(o, why));
        CHECK(waitFor([&] { return g.paramState(false).complete; }, 20));
        const GcsLink::ParamState ps = g.paramState();
        std::printf("  %d of %d in %.2f s, %d asked for by index\n", ps.have, ps.count, ps.seconds,
                    ap.readsByIndex.load());
        CHECK(ps.count == 600 && ps.have == 600 && ps.params.size() == 600);
        CHECK(ap.readsByIndex.load() >= 60);                // the 15% had to be chased
        const std::vector<FakeParam> t = table();
        bool same = true;
        for (const FakeParam& p : t) {
            const auto it = ps.params.find(p.name);
            if (it == ps.params.end() || it->second.value != p.value || it->second.type != p.type) same = false;
        }
        CHECK(same);
        CHECK(ps.params.count("ABCDEFGHIJKLMNOP"));         // a full 16-character name

        ParamSet r = waitSet(g, g.setParam("FS_GCS_ENABLE", 1));
        CHECK(r.state == ParamSet::VERIFIED && r.got == 1.f && ap.value("FS_GCS_ENABLE") == 1.f);
        r = waitSet(g, g.setParam("CLAMPED", 50));
        CHECK(r.state == ParamSet::MISMATCH && r.got == 10.f && r.why.find("kept 10") != std::string::npos);
        r = waitSet(g, g.setParam("NO_SUCH_PARAM", 1));
        CHECK(r.state == ParamSet::NOT_SENT && r.why.find("no such parameter") != std::string::npos);

        std::printf("  --do params; param\n");
        DoRunner d;
        std::string err;
        CHECK(d.parse("wait-link; params; param WPNAV_SPEED 850; param CLAMPED 99", err));
        const double t0 = wall();
        while (wall() - t0 < 15 && d.tick(g, 0)) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        for (const std::string& l : d.drainLog()) std::printf("  %s\n", l.c_str());
        CHECK(d.finished() && !d.ok() && d.stepIndex() == 3);
        CHECK(d.failure().find("step 4 'param CLAMPED 99': NOT TAKEN") != std::string::npos);
        CHECK(ap.value("WPNAV_SPEED") == 850.f);

        std::printf("  --params-load, --params-save, --check-gnss-denied\n");
        { std::ofstream("gcs_params_load.parm")
              << "FS_GCS_ENABLE,0\nWPNAV_SPEED,850\nCLAMPED,99\nINS_ACCOFFS_X,0.9\nNOPE,1\nATC_RAT_RLL_P,0.14\n"; }
        ParamJobs j;
        j.load = "gcs_params_load.parm";
        j.save = "gcs_params_saved.parm";
        j.check = true;
        CHECK(j.prepare(err));
        double tnow = 0;
        const Vehicle v0 = g.snapshot(tnow);
        const double t1 = wall();
        while (wall() - t1 < 15 && j.tick(g, v0, wall() - t1)) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        std::string all;
        for (const std::string& l : j.drainLog()) { std::printf("  %s\n", l.c_str()); all += l + "\n"; }
        CHECK(j.finished() && j.exitCode() == 4);                       // CLAMPED was not taken
        CHECK(all.find("3 to change, 1 already equal, 1 skipped, 1 not on this vehicle") != std::string::npos);
        CHECK(all.find("loaded: 2 of 3 verified") != std::string::npos);
        CHECK(ap.value("FS_GCS_ENABLE") == 0.f && ap.value("ATC_RAT_RLL_P") == 0.14f);
        CHECK(ap.value("INS_ACCOFFS_X") == 0.0123f);                     // calibration stays
        std::vector<ParmEntry> saved;
        CHECK(readParmFile("gcs_params_saved.parm", saved, err) && saved.size() == 600);
        bool sawP = false;
        for (const ParmEntry& e : saved) if (e.name == "ATC_RAT_RLL_P") sawP = std::fabs(e.value - 0.14) < 1e-6;
        CHECK(sawP);                                                     // what the vehicle holds AFTER the load
        CHECK(j.report().find("!! EK3_SRC1_VELXY 6: fusing kestrel's VIO velocity") != std::string::npos);
        CHECK(j.report().find("!! FS_GCS_ENABLE 0") != std::string::npos);

        ParamJobs c;                                                     // a check alone: problems -> 5
        c.check = true;
        CHECK(c.prepare(err));
        while (c.tick(g, v0, 0)) {}
        CHECK(c.exitCode() == 5 && aprules::problems(c.report()) == 2);
        ParamJobs bad;
        bad.load = "gcs_params_missing.parm";
        CHECK(!bad.prepare(err));
        std::remove("gcs_params_load.parm");
        std::remove("gcs_params_saved.parm");

        std::printf("  a set that adds parameters, and one that removes them\n");
        // A whole refetch each time (600 took 13.9 s on a Windows runner, 4 tests in
        // parallel): 60 s, not 25 -- it timed out once at 25 with nothing wrong.
        CHECK(waitSet(g, g.setParam("VISO_TYPE", 1)).state == ParamSet::VERIFIED);
        CHECK(waitFor([&] { const auto s = g.paramState(false); return s.complete && s.count == 601; }, 60));
        CHECK(g.paramState().params.count("VISO_POS_X") == 1 && g.paramState().params.size() == 601);
        CHECK(waitSet(g, g.setParam("VISO_TYPE", 0)).state == ParamSet::VERIFIED);
        CHECK(waitFor([&] { const auto s = g.paramState(false); return s.complete && s.count == 600; }, 60));
        CHECK(g.paramState().params.count("VISO_POS_X") == 0 && g.paramState().params.size() == 600);
    }
    std::printf("read-only: no set is sent\n");
    {
        const int port = nextPort();
        FakeAP ap(port);
        ap.start();
        GcsLink g;
        GcsLink::Options o;
        o.connect = "udpout:127.0.0.1:" + std::to_string(port);
        std::string why;
        CHECK(g.start(o, why));
        CHECK(waitFor([&] { return g.paramState(false).complete; }, 20));
        const ParamSet r = waitSet(g, g.setParam("FS_GCS_ENABLE", 1));
        CHECK(r.state == ParamSet::NOT_SENT && r.why.find("--allow-commands") != std::string::npos);
        CHECK(ap.value("FS_GCS_ENABLE") == 0.f);
    }

    if (fails) { std::printf("gcs_params_check: %d failure(s)\n", fails); return 1; }
    std::printf("gcs_params_check: all passed\n");
    return 0;
}
