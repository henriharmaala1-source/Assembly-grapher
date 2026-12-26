#pragma once

#include <limits>

#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "controller.hpp"
#include "control_mode.hpp"
#include "mission.hpp"
#include "rc_command.hpp"

// Runtime configuration — flat `key = value` text, no dependencies.
//
// Gains, thresholds and cadences are otherwise compile-time constants, so field
// tuning means a rebuild. A `--config=kestrel.conf` overrides them at launch;
// `--dump-config` prints the EFFECTIVE values (defaults + overrides) and exits,
// which doubles as the documentation of every knob.
//
//   # comments start with # or ; ; blank lines ignored; `key = value`
//   controller.cruise      = 0.22
//   mission.step_m         = 3.0
//   failsafe.rth_aux       = 4          # 0-based AUX index driven on RTH
//   safety.batt_cells      = 6          # pack cell count (0 = infer); the
//                                       # low-battery RTH is per-cell, so a
//                                       # wrong count disables that failsafe
//
// Precedence: CLI flags (main.cpp) win over the config file, which wins over
// the built-in defaults. Unknown keys in the file are warned about (typo catch).
class Config {
public:
    // Parse a file. Missing file is NOT an error (returns false, keeps defaults);
    // a malformed line is skipped with a warning.
    bool load(const std::string& path);

    // Typed lookup with a fallback. Each call records the key as "known" and the
    // resolved value (for --dump-config and the unused-key warning).
    // A value that is not a number, or is outside [lo, hi], is an ERROR and the
    // default stands: `0,20` used to read as 0 and switch a failsafe off.
    static constexpr float kAny = std::numeric_limits<float>::infinity();
    float       f(const std::string& key, float def, float lo = -kAny, float hi = kAny);
    double      d(const std::string& key, double def, double lo, double hi);   // full precision
    int         i(const std::string& key, int def, int lo = std::numeric_limits<int>::min(),
                  int hi = std::numeric_limits<int>::max());
    bool        b(const std::string& key, bool def);
    std::string s(const std::string& key, const std::string& def);

    bool ok() const { return errors_ == 0; }     // every value parsed and in range
    int  errors() const { return errors_; }

    void warnUnused() const;   // file keys never queried → likely typos
    void dump() const;         // resolved key=value, in query order (effective)

private:
    void record_(const std::string& key, const std::string& val);
    void bad_(const std::string& key, const std::string& val, const std::string& want);
    int  errors_ = 0;

    std::map<std::string, std::string>              raw_;       // from file
    std::vector<std::pair<std::string, std::string>> resolved_; // effective
    std::set<std::string>                           queried_;
};

// The full set of runtime-tunable structs, resolved from a Config. FC link and
// mode wiring stay in main's CLI; this is the perception/control/safety tuning.
struct Tunables {
    Controller::Gains          gains;
    MissionController::Params  mission;
    ModeManager::Params        mode;

    // Failsafe → iNAV RTH via an AUX channel (consumed by the MSP backend, P2.1).
    int  rthAuxIdx = -1;    // 0-based AUX index to drive on RTH; <0 = disabled
    int  rthAuxUs  = 1800;  // µs to write on that channel when RTH is active

    // Battery cell count — the MSP backend only gets pack voltage, so it needs
    // this to compute per-cell state of charge for the low-battery failsafe.
    // 0 = infer from the first reading (~3.8 V/cell). Set it explicitly if the
    // pack can be plugged in already depleted, where inference would guess low.
    int  battCells = 0;

    // MAVLink uplink (mavlink_backend.hpp): auto|rc|attitude|velocity. auto
    // lets the FC's flight mode choose -- GUIDED velocity, GUIDED_NOGPS
    // attitude, ALT_HOLD/LOITER/POSHOLD sticks, anything else nothing.
    std::string fcUplink = "auto";
    // WHAT A FULL STICK MEANS, for every uplink and for SCRIPT mode's own
    // arithmetic: forward/right m/s, climb m/s, yaw deg/s. The nav-sim
    // airframe's numbers, which the gains were tuned on. The backend reads
    // ArduPilot's LOIT_SPEED / PILOT_SPEED_UP / PILOT_Y_RATE and rescales to
    // these, so they are the aircraft's behaviour, not a guess about it.
    float stickMps      = 4.f;
    float stickClimbMps = 1.5f;
    float stickYawDps   = 90.f;
    // The EKF origin to give ArduPilot when it has none (no GPS). NaN = do
    // not set one. Near where you fly: the EKF takes magnetic declination
    // from it, so a far-off point turns the compass heading.
    double originLat = std::numeric_limits<double>::quiet_NaN();
    double originLon = std::numeric_limits<double>::quiet_NaN();
    float  originAltM = 0.f;

    // Camera geometry — FPV cameras are up-tilted; the monocular corridor/grid
    // scan is suppressed when the effective elevation leaves the usable window.
    float cameraMountTiltDeg = 0.f;   // + = up vs airframe forward axis
    float scanCamUpMaxDeg    = 12.f;  // suppress grid scan above this elevation
    float scanCamDownMaxDeg  = 40.f;  // …and below this depression

    RcConfig rc;           // radio-as-command-source (P2.2)

    // SCRIPT mode (script_mode.hpp): the compiled mission it loads at start
    // (--script overrides), and the detection camera's geometry it turns
    // boxes into bearings and ground ranges with.
    std::string scriptPath;
    float scriptDetHfovDeg = 60.f;
    float scriptDetTiltDeg = 0.f;

    // Real-time scheduling for the control threads (F9). SCHED_FIFO priorities
    // (1..99, 0 = leave normal); FcLink higher — RC cadence is the hard deadline.
    // controlCpu >= 0 pins fly+FcLink to that core (default off; see realtime.hpp).
    struct Rt { bool enable = true; int flyPrio = 10; int fcLinkPrio = 20;
                int controlCpu = -1; } rt;
};

// Read every tunable key out of `c` into a Tunables (also populates the dump /
// known-key set). Call warnUnused()/dump() on `c` afterwards.
Tunables load_tunables(Config& c);
