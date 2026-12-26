#pragma once
// ---------------------------------------------------------------------------
// ArduPilot parameter rules, said once, for both sides of the link:
//
//   - the companion's connect-time report (MavlinkBackend::paramReport),
//     printed on the Pi's console when it links to the FC;
//   - the ground station's check (`kestrel gcs --check-gnss-denied`).
//
// THE SAME TABLE AND THE SAME WORDS. Before this file the rules lived only in
// the backend, where nobody at the ground could read them; a second copy in
// the ground station would have been two places for one fact to drift --
// EK3_SRC1_VELXY = 6 is the one that cost an afternoon (it made the EKF
// diverge in SITL), and it must read identically wherever it is checked.
//
// Lines end in '\n'. A problem starts "!! ", information "  ". Nothing here
// knows about links or threads: a lookup is handed in.
// ---------------------------------------------------------------------------

#include <cstdio>
#include <functional>
#include <string>

namespace aprules {

using Lookup = std::function<bool(const char* name, float& out)>;

enum class Role { COMPANION, GCS };

struct Context {
    Role role = Role::COMPANION;
    float ourSysid = 255;              // the sysid this side sends as
    bool expectVision = false;         // flying on VIO into EKF3 (ExternalNav)
    bool originKnown = false;          // the FC has reported an EKF origin
    bool originConfigured = false;     // companion: one is configured to send
};

namespace detail {
template <typename... A>
inline void line(std::string& out, const char* fmt, A... a) {
    char b[320];
    std::snprintf(b, sizeof b, fmt, a...);
    out += b;
}
inline void line(std::string& out, const char* s) { out += s; }
}  // namespace detail

// WHO ARDUPILOT THINKS THE GROUND STATION IS. Measured (gcs_m0_sitl.txt):
// ArduPilot takes RC overrides only from this sysid, and times its GCS
// failsafe on heartbeats from it -- from ANY component. Mode changes and
// GUIDED commands are accepted from other sysids.
inline void sysidLines(const Lookup& p, const Context& c, std::string& out) {
    using detail::line;
    float v;
    const bool newName = p("MAV_GCS_SYSID", v);
    if (!newName && !p("SYSID_MYGCS", v)) {
        line(out, "!! could not read SYSID_MYGCS / MAV_GCS_SYSID: is anything answering?\n");
        return;
    }
    const char* name = newName ? "MAV_GCS_SYSID" : "SYSID_MYGCS";
    if (c.role == Role::COMPANION) {
        if (v != c.ourSysid)
            line(out, "!! GCS sysid is %.0f, ours is %.0f: ArduPilot will IGNORE every RC override "
                      "from us (mode changes and GUIDED commands are still accepted). Set %s = %.0f.\n",
                 double(v), double(c.ourSysid), name, double(c.ourSysid));
        else
            line(out, "  GCS sysid %.0f matches ours: RC overrides accepted -- and our heartbeat is "
                      "what ArduPilot's GCS failsafe times (GCS_PLAN section 2)\n", double(v));
    } else {
        if (v != c.ourSysid)
            line(out, "!! GCS sysid is %.0f, this station is %.0f: ArduPilot's GCS failsafe times "
                      "another sysid's heartbeat, not this station's. Set %s = %.0f, or --sysid %.0f.\n",
                 double(v), double(c.ourSysid), name, double(c.ourSysid), double(v));
        else
            line(out, "  GCS sysid %.0f matches this station: its heartbeat is what the GCS failsafe "
                      "times\n", double(v));
    }
}

// VISION INTO EKF3 (gnss-denied-setup.md section 11). Every "!!" here is a
// setting that was measured to fail, or that silently discards the VIO.
inline void visionLines(const Lookup& p, const Context& c, std::string& out) {
    using detail::line;
    float v;
    if (p("VISO_TYPE", v)) {
        const int vt = int(v);
        if (vt == 3)
            line(out, "  VISO_TYPE 3: VIO re-anchored and yaw-aligned by the FC, attitude pre-arm check on\n");
        else if (c.expectVision && vt == 0)
            line(out, "!! VISO_TYPE 0: the FC ignores vision entirely. Set 3.\n");
        else if (c.expectVision)
            line(out, "!! VISO_TYPE %d: set 3. ODOMETRY is accepted either way, but only 3 aligns "
                      "yaw and refuses to arm on a VIO/AHRS attitude mismatch.\n", vt);
    }
    if (p("VISO_QUAL_MIN", v) && v > 0.f)
        line(out, "  VISO_QUAL_MIN %.0f: frames below it are dropped (kestrel sends 1-100 by "
                  "tracked features)\n", double(v));
    if (c.expectVision && p("EK3_SRC1_POSXY", v) && int(v) != 6)
        line(out, "!! EK3_SRC1_POSXY %.0f: the EKF does not take its position from vision. Set 6 "
                  "(ExternalNav).\n", double(v));
    if (p("EK3_SRC1_YAW", v)) {
        if (int(v) == 6)
            line(out, "  EK3_SRC1_YAW 6: heading FROM the VIO; kestrel does not re-align it\n");
        else if (c.expectVision)
            line(out, "  EK3_SRC1_YAW %.0f: VIO heading is held to the FC's (slewed, 2 deg/s max)\n",
                 double(v));
    }
    // Measured in ArduCopter SITL (gnss-denied-setup.md section 11): the VIO's
    // velocity is smoothed over ~0.3 s, and fused, on 4.7.2 the EKF diverged
    // (20-141 m) and every run hit walls; on 4.8-dev the hold oscillated.
    if (c.expectVision && p("EK3_SRC1_VELXY", v) && int(v) == 6)
        line(out, "!! EK3_SRC1_VELXY 6: fusing kestrel's VIO velocity made the EKF DIVERGE in "
                  "SITL (4.7.2: 20-141 m, walls hit every run). Set 0: position only.\n");
    if (c.expectVision && p("EK3_SRC1_VELZ", v) && int(v) == 6)
        line(out, "!! EK3_SRC1_VELZ 6: kestrel's VIO sends no vertical velocity (it would read "
                  "as 0). Set 0.\n");
    // sitl/kestrel_vio.parm: the default rejected the VIO for 13-44 % of every
    // no-GPS station trip in SITL, then snapped to it, 10-44 m at a time.
    if (c.expectVision && p("EK3_GLITCH_RAD", v) && v > 0.f)
        line(out, "!! EK3_GLITCH_RAD %.0f: the EKF will throw the VIO out for seconds when its scale "
                  "is off, then jump to it. Set 0: it trims the step instead.\n", double(v));
    if (c.expectVision && p("FS_EKF_ACTION", v))
        line(out, "  FS_EKF_ACTION %.0f (%s)\n", double(v),
             int(v) == 2 ? "AltHold: a pilot takes over" : int(v) == 3 ? "Land, even in STABILIZE" : "Land");
    if (c.expectVision)
        line(out, c.originKnown        ? "  EKF origin set\n"
                  : c.originConfigured ? "  EKF origin: not yet -- setting the configured one\n"
                                       : "  EKF origin: none yet (needed for GUIDED / LOITER without GPS)\n");
}

// THE COMPANION'S OWN LINK: what the FC does when the companion goes quiet.
inline void companionLines(const Lookup& p, const Context&, std::string& out) {
    using detail::line;
    float v;
    if (!p("GUID_TIMEOUT", v)) return;
    // Measured in ArduCopter SITL (kestrel sitl --fault link-stall,
    // nav-sim/docs/fault_suite.md): a 5 s stall mid-leg at the 3 s default
    // left the aircraft flying its last velocity, 3.5 m at 1 m/s with no one
    // steering, its clearance falling from 1.46 m to 0.90 m.
    if (v > 1.5f)
        line(out, "!! GUID_TIMEOUT %.1f s: if the companion's link stalls, ArduPilot keeps flying its last "
                  "velocity command this long (SITL: 3.5 m blind at 1 m/s). Set 1.\n", double(v));
    else
        line(out, "  GUID_TIMEOUT %.1f s: a stalled companion link stops the aircraft within it\n", double(v));
}

// The ground station's own: what happens when it is lost.
inline void gcsLines(const Lookup& p, const Context&, std::string& out) {
    using detail::line;
    float v;
    if (p("FS_GCS_ENABLE", v)) {
        static const char* kAct[] = {"off", "RTL", "continue in AUTO, else RTL", "SmartRTL or RTL",
                                     "SmartRTL or LAND", "LAND", "auto-DO_LAND_START or RTL", "BRAKE or LAND"};
        const int a = int(v);
        if (a == 0)
            line(out, "!! FS_GCS_ENABLE 0: losing this station's link does nothing\n");
        else
            line(out, "  FS_GCS_ENABLE %d: losing this station's link -> %s\n", a,
                 a >= 0 && a < 8 ? kAct[a] : "(unknown action)");
    }
    if (p("GPS1_TYPE", v) || p("GPS_TYPE", v))
        line(out, int(v) == 0 ? "  GPS1_TYPE 0: no GNSS receiver configured\n"
                              : "  GNSS receiver configured (type %.0f)\n", double(v));
}

// How many "!!" lines a report holds.
inline int problems(const std::string& report) {
    int n = 0;
    for (size_t i = 0; i < report.size(); i = report.find('\n', i) + 1) {
        if (report.compare(i, 2, "!!") == 0) ++n;
        if (report.find('\n', i) == std::string::npos) break;
    }
    return n;
}

}  // namespace aprules
