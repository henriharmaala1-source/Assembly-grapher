// `kestrel sitl` -- the aircraft's own autonomy, flying ArduPilot.
//
//   kestrel sitl [--connect tcp:127.0.0.1:5760] [--world gallery|hall|town|woodland|region]
//                [--seed N] [--seconds S] [--alt M] [--script FILE.kms|.kmb]
//                [--lowres] [--keep-going] [--speedup X] [--realtime]
//                [--vio | --slam [--slam-socket PATH]] [--oa [--oa-leg M]]
//                [--csv FILE] [--shot PREFIX]
//
// FlightShow -- the same object `demo` and `mission sim` fly, so the same
// VoxelNavModule, MissionController and ScriptMode from onboard/src -- with
// SitlPlant as its airframe: commands go to ArduCopter through onboard's own
// MavlinkBackend, and the simulated D435i is rendered from ArduPilot's TRUE
// pose (sitl_plant.hpp). What this proves that `mission sim` cannot: the
// commands mean what the autonomy thinks once a real flight stack's
// controllers, limits and lag are between them and the airframe.
//
// Scored as everything here is scored (CLAUDE.md): metres flown before a
// collision ends it, the collision itself, cells visited and net
// displacement. A wall is air to SITL, so contact is judged against the true
// voxels and the run ENDS at the first one (--keep-going to fly on). Then
// LAND, and wait for the FC to disarm. Contact cuts the motors (a forced
// disarm), so the airframe falls in SITL as it would off a real wall.
//
// SOFT LOCKSTEP (default). SITL keeps its own clock and cannot be stepped
// from MAVLink -- but it re-reads SIM_SPEEDUP at run time. So this loop
// paces itself on SITL's clock (ATTITUDE time_boot_ms: one tick per 50 ms of
// SIMULATED time) and sets SIM_SPEEDUP to what it can sustain, from the
// measured cost of a tick: a slow render slows the simulated world instead of
// making the frames late. The alternative, ArduPilot's JSON physics backend,
// is true lockstep but replaces ArduPilot's multicopter model with one of
// ours, which is the fidelity this exists to borrow. --realtime: pace to the
// wall at --speedup instead, late frames counted, as before.

#include "kestrel_sitl.hpp"
#include "place_world.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <memory>
#include <thread>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "atr.hpp"
#include "child_proc.hpp"
#include "kestrel_map.hpp"
#include "dock_video.hpp"
#include "flight_show.hpp"
#include "home_search.hpp"
#include "footage.hpp"
#include "flight_view.hpp"
#include "kestrel_mission.hpp"
#include "kestrel_sortie.hpp"
#include "map_synth.hpp"
#include "mission_compile.hpp"
#include "mission_program.hpp"
#include "sitl_plant.hpp"

namespace ksitl {

// kestrel's own SITL parameter files, compiled in (CMakeLists.txt).
const unsigned char* parm_sitlBytes();
std::size_t parm_sitlSize();
const unsigned char* parm_dockBytes();
std::size_t parm_dockSize();
const unsigned char* parm_vioBytes();
std::size_t parm_vioSize();
const unsigned char* parm_oaBytes();
std::size_t parm_oaSize();
const unsigned char* parm_gpslogBytes();
std::size_t parm_gpslogSize();

namespace {

double nowS() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

struct Options {
    SitlParams sitl;
    kshow::FlightParams fp;
    float seconds = 120.f;
    std::string script, shot, csv;
    bool keepGoing = false, realtime = false;
    double speedup = 1.0;
    // ONE FAULT, injected at faultAt seconds of flight, cleared after faultFor
    // (link-stall and gust; the rest stay broken), then judged: how long until
    // the aircraft is SAFE -- disarmed, in LAND / RTL / BRAKE, or holding still
    // (true ground speed under 0.3 m/s for 2 s) -- and whether it touched
    // anything. Exit 6 if not safe within faultLimit seconds, or on contact.
    std::string fault;
    float faultAt = 20.f, faultFor = 5.f, faultLimit = 10.f;
    // When it strikes: "moving" (mid-leg) or "still" (hovering between legs);
    // empty is each fault's own default -- the gust while still, the rest moving.
    std::string faultWhen;
    // DRONE IN A BOX: a dock at the spawn, a patrol planned round it (unless a
    // --script is given), then ArduPilot's precision landing on the downward
    // camera's fix (start SITL with kestrel_dock.parm too). GNSS drifts by
    // gpsError m over the first minute (-1: 1 m with --dock, else none).
    bool dock = false;
    float gpsError = -1.f;
    // --tour: the dock's patrol is a loop of ~180 m round the town instead
    // (kvid::planTour); --intruder: something flies into its track on the
    // way, for nav direct's depth brake (kvid::Intruder).
    bool tour = false, intruder = false;
    // --look: how a --video draws the true world behind the aircraft (film.hpp):
    // "film" (leaves, grass, soft shadows), "blocks" (the voxels themselves, in
    // the same light) or "both": two files of ONE flight, FILE and FILE_blocks,
    // the same frame by frame but for that view.
    std::string look = "film";
    // --belly-vio (with --dock): GNSS-DENIED on the DOWNWARD camera's VIO, the
    // one --revisit flies on. --vio is the forward stereo's: from over a
    // dock's meadow the nearest thing it sees is 20 m off, too far for a 5 cm
    // baseline, and it had 0 points to track (SITL: EKF failsafe, LAND).
    bool bellyVio = false;
    bool homeSearch = true;       // --home-search on|off (--gcs-mission --belly-vio)
    std::string companion;        // --companion auto|PATH: the Pi's own program flies the trip
    bool leanSpeed = false;       // --lean-speed on|off (the same)
    bool lookAhead = true;        // --look-ahead on|off (the same)
    std::string spots;            // --spots FILE (--gcs-mission): where it touched something
    // --gcs-map DIR: write the map folder of THIS flight for the ground station
    // (kmapsynth::writeFlightMap: its world and seed, the dock, the spawn at
    // SITL's home), so `kestrel gcs --tiles DIR` draws the street it flies in.
    std::string gcsMap;
    // --gcs-mission: the ground station's operator script; the mission is
    // theirs and ArduPilot flies it (kestrel_sortie.hpp). --photos: where the
    // companion saves what it photographs.
    std::string gcsMission, photos = "photos";
    // --revisit: GNSS-denied, learn the spot over the dock, a trip, find it.
    bool revisit = false;
    std::string trip = "0,-100;-60,-100;-60,0";
    std::string vioDepth = "plane";
    bool vioCompass = true;
    bool vioScale = true;
    bool realSensors = true;
    bool sensorsSaid = false;     // --sensors was given: a tour's are ideal unless it is
    float windMps = 0.f;
    float batteryMah = 0.f;       // --battery MAH (--gcs-mission): fly until it is empty
    bool faultAtSaid = false, faultForSaid = false;
    // The whole sortie as a video: every sensor at once (dock_video.hpp).
    std::string video;
    // ARDUPILOT ITSELF: "auto" starts the ArduCopter SITL kestrel carries
    // (ardupilot/ beside the exe) if there is one, else connects to one already
    // running; a path starts that binary; "none" only connects. Started here,
    // it is stopped here when the flight ends.
    std::string ardupilot = "none";
    // Where SITL takes off: "LAT,LON[,ALT,HDG]", or a map folder's middle
    // (its ground height from the folder's terrain) -- so the GCS draws the
    // flight over that folder's imagery. Empty: SITL's own (CMAC).
    std::string home, homeMap;
};

const char* const FAULTS[] = {"camera-stop", "depth-freeze", "vio-lost", "gps-lost",
                              "companion-crash", "link-stall", "gust", "gps-log-lost", "belly-stop"};

int usage() {
    std::fputs(usageText(), stderr);
    return 2;
}

bool parse(const std::vector<std::string>& a, Options& o) {
    o.fp.world = "gallery";
    for (size_t i = 0; i < a.size(); ++i) {
        const bool more = i + 1 < a.size();
        if (a[i] == "--connect" && more) o.sitl.connect = a[++i];
        else if (a[i] == "--world" && more) o.fp.world = a[++i];
        else if (a[i] == "--place" && more) { o.fp.placeDir = a[++i]; o.fp.world = "place"; }
        else if (a[i] == "--seed" && more) o.fp.seed = unsigned(std::atoi(a[++i].c_str()));
        else if (a[i] == "--seconds" && more) o.seconds = float(std::atof(a[++i].c_str()));
        else if (a[i] == "--alt" && more) o.fp.altM = float(std::atof(a[++i].c_str()));
        else if (a[i] == "--script" && more) o.script = a[++i];
        else if (a[i] == "--shot" && more) o.shot = a[++i];
        else if (a[i] == "--csv" && more) o.csv = a[++i];
        else if (a[i] == "--speedup" && more) o.speedup = std::atof(a[++i].c_str());
        else if (a[i] == "--lowres") { o.fp.camW = 424; o.fp.camH = 240; }
        else if (a[i] == "--keep-going") o.keepGoing = true;
        else if (a[i] == "--vio") { o.fp.vio = true; o.sitl.vio = true; }
        else if (a[i] == "--slam") { o.fp.slam = true; o.sitl.vio = true; }
        else if (a[i] == "--slam-socket" && more) o.fp.slamSocket = a[++i];
        else if (a[i] == "--slam-inertial") {
            o.fp.slam = o.fp.slamInertial = true; o.sitl.vio = o.sitl.imu = true;
        }
        else if (a[i] == "--realtime") o.realtime = true;
        else if (a[i] == "--oa") o.sitl.oa = true;
        else if (a[i] == "--oa-leg" && more) o.sitl.oaLegM = float(std::atof(a[++i].c_str()));
        else if (a[i] == "--prx-hold") o.sitl.prxHold = true;
        else if (a[i] == "--fault" && more) {
            // KIND[@T[:DURATION]]
            const std::string f = a[++i];
            const size_t at = f.find('@');
            o.fault = f.substr(0, at);
            if (at != std::string::npos) {
                const std::string t = f.substr(at + 1);
                const size_t c = t.find(':');
                o.faultAt = float(std::atof(t.substr(0, c).c_str()));
                o.faultAtSaid = true;
                if (c != std::string::npos) o.faultForSaid = true, o.faultFor = float(std::atof(t.substr(c + 1).c_str()));
            }
        }
        else if (a[i] == "--fault-limit" && more) o.faultLimit = float(std::atof(a[++i].c_str()));
        else if (a[i] == "--dock") o.dock = true;
        else if (a[i] == "--tour") o.tour = o.dock = true;
        else if (a[i] == "--intruder") o.intruder = true;
        else if (a[i] == "--belly-vio") o.bellyVio = o.sitl.vio = o.dock = true;
        else if (a[i] == "--look" && more) {
            o.look = a[++i];
            if (o.look != "film" && o.look != "blocks" && o.look != "both") {
                std::fprintf(stderr, "[sitl] --look is film, blocks or both (got '%s')\n", o.look.c_str());
                return false;
            }
        }
        else if (a[i] == "--gcs-map" && more) o.gcsMap = a[++i];
        else if (a[i] == "--gcs-mission" && more) {
            o.gcsMission = a[++i];
            o.dock = true; o.sitl.passenger = true;
            // THE DEFAULT OPERATOR, for --world region: the town lies west of
            // the dock (genRegion puts the dock 55 m beyond its east edge). A
            // loop over it at 20 m, 6 m/s, and home: over the dock at 8 m (its
            // marker is unreadable from 20) and LAND, on the precision landing.
            if (o.gcsMission == "default")
                o.gcsMission = "wait-home 900; click GPS; click ZOOM-; click PLAN; wp -100 40; wp -230 40; "
                               "wp -230 -90; wp -100 -90; alt 20; speed 6; click END; click UPLOAD; wait-mission 120; "
                               "click START; click START; wait-auto 300; wait-disarmed 3000";
        }
        else if (a[i] == "--photos" && more) o.photos = a[++i];
        else if (a[i] == "--spots" && more) o.spots = a[++i];
        else if (a[i] == "--companion" && more) { o.companion = a[++i]; if (o.companion == "none") o.companion.clear(); }
        else if (a[i] == "--lean-speed" && more) {
            const std::string v = a[++i];
            if (v != "on" && v != "off") { std::fprintf(stderr, "[sitl] --lean-speed takes on or off\n"); return false; }
            o.leanSpeed = v == "on";
        }
        else if (a[i] == "--look-ahead" && more) {
            const std::string v = a[++i];
            if (v != "on" && v != "off") { std::fprintf(stderr, "[sitl] --look-ahead takes on or off\n"); return false; }
            o.lookAhead = v == "on";
        }
        else if (a[i] == "--home-search" && more) {
            const std::string v = a[++i];
            if (v != "on" && v != "off") { std::fprintf(stderr, "[sitl] --home-search takes on or off\n"); return false; }
            o.homeSearch = v == "on";
        }
        else if (a[i] == "--revisit") { o.revisit = true; o.dock = true; o.sitl.vio = true; o.sitl.handsOff = true; }
        else if (a[i] == "--trip" && more) o.trip = a[++i];
        else if (a[i] == "--sensors" && more) {
            const std::string v = a[++i];
            if (v != "real" && v != "ideal") { std::fprintf(stderr, "[sitl] --sensors takes real or ideal\n"); return false; }
            o.realSensors = v == "real";
            o.sensorsSaid = true;
        }
        else if (a[i] == "--battery" && more) o.batteryMah = float(std::atof(a[++i].c_str()));
        else if (a[i] == "--wind" && more) o.windMps = float(std::atof(a[++i].c_str()));
        else if (a[i] == "--vio-heading" && more) {
            const std::string v = a[++i];
            if (v != "compass" && v != "vio") { std::fprintf(stderr, "[sitl] --vio-heading takes compass or vio\n"); return false; }
            o.vioCompass = v == "compass";
        }
        else if (a[i] == "--vio-scale" && more) {
            const std::string v = a[++i];
            if (v != "imu" && v != "off") { std::fprintf(stderr, "[sitl] --vio-scale takes imu or off\n"); return false; }
            o.vioScale = v == "imu";
        }
        else if (a[i] == "--vio-depth" && more) {
            o.vioDepth = a[++i];
            if (o.vioDepth != "plane" && o.vioDepth != "fused") {
                std::fprintf(stderr, "[sitl] --vio-depth takes plane or fused\n");
                return false;
            }
        }
        else if (a[i] == "--gps-error" && more) o.gpsError = float(std::atof(a[++i].c_str()));
        else if (a[i] == "--video" && more) o.video = a[++i];
        else if (a[i] == "--ardupilot" && more) o.ardupilot = a[++i];
        else if (a[i] == "--home" && more) o.home = a[++i];
        else if (a[i] == "--home-map" && more) o.homeMap = a[++i];
        else if (a[i] == "--fault-when" && more) {
            o.faultWhen = a[++i];
            if (o.faultWhen != "moving" && o.faultWhen != "still") {
                std::fprintf(stderr, "[sitl] --fault-when takes moving or still\n");
                return false;
            }
        }
        else { std::fprintf(stderr, "[sitl] unknown argument: %s\n", a[i].c_str()); return false; }
    }
    {
        // The sorties ArduPilot flies are made for the kilometre of country:
        // without --world they fly it, not the gallery.
        bool worldGiven = false;
        for (const std::string& x : a) worldGiven = worldGiven || x == "--world" || x == "--place";
        if ((!o.gcsMission.empty() || o.revisit) && !worldGiven) o.fp.world = "region";
    }
    if (o.fp.world != "gallery" && o.fp.world != "hall" && o.fp.world != "town" && o.fp.world != "woodland" &&
        o.fp.world != "region" && o.fp.world != "place") {
        std::fprintf(stderr, "[sitl] --world takes gallery, hall, town, woodland, region or place (got '%s')\n",
                     o.fp.world.c_str());
        return false;
    }
    if (o.fp.world == "place" && o.fp.placeDir.empty()) {
        std::fprintf(stderr, "[sitl] --world place needs --place DIR (a map folder from kestrel gcs --fetch-map)\n");
        return false;
    }
    if (o.speedup <= 0.0 || o.seconds <= 0.f || o.fp.altM < 0.5f) {
        std::fprintf(stderr, "[sitl] --speedup and --seconds must be > 0, --alt at least 0.5 m\n");
        return false;
    }
    if (o.sitl.oaLegM < 1.f || o.sitl.oaLegM > 50.f) {
        std::fprintf(stderr, "[sitl] --oa-leg is metres, 1 to 50\n");
        return false;
    }
    if (o.sitl.oa && !o.script.empty()) {
        std::fprintf(stderr, "[sitl] --oa flies AUTONOMY's legs; a script commands its own moves\n");
        return false;
    }
    // A STATION TRIP has two of its own: the downward camera gone, the Pi gone.
    const bool tripFault = o.fault == "belly-stop" || o.fault == "companion-crash";
    if (o.fault == "belly-stop" && (o.gcsMission.empty() || !o.bellyVio)) {
        std::fprintf(stderr, "[sitl] --fault belly-stop needs --gcs-mission and --belly-vio (the camera it flies on)\n");
        return false;
    }
    if (o.batteryMah != 0.f && (o.gcsMission.empty() || o.batteryMah < 200.f)) {
        std::fprintf(stderr, "[sitl] --battery is mAh, at least 200, on a --gcs-mission\n");
        return false;
    }
    if (!o.gcsMission.empty() && (o.tour || !o.script.empty() || o.fp.vio || o.fp.slam || o.sitl.oa ||
                                  (!o.fault.empty() && !tripFault))) {
        std::fprintf(stderr, "[sitl] --gcs-mission: the ground station gives the mission and ArduPilot flies it; "
                             "it takes no --tour, --script, --vio, --slam or --oa, and of the faults "
                             "belly-stop and companion-crash\n");
        return false;
    }
    if (o.revisit && (!o.gcsMission.empty() || o.tour || !o.script.empty() || o.fp.vio || o.fp.slam || o.sitl.oa ||
                      !o.fault.empty())) {
        std::fprintf(stderr, "[sitl] --revisit flies its own sortie on the downward VIO; it takes no --gcs-mission, "
                             "--tour, --script, --vio, --slam, --oa or --fault\n");
        return false;
    }
    if (o.look == "both" && (o.revisit || !o.gcsMission.empty())) {
        std::fprintf(stderr, "[sitl] --look both films a --dock flight; --revisit and --gcs-mission take film or blocks\n");
        return false;
    }
    if (o.intruder && o.fp.world == "region") {
        std::fprintf(stderr, "[sitl] --intruder is for the town's tour (--world town): among the trees there is no "
                             "room beside the track for it\n");
        return false;
    }
    if (o.intruder && !o.tour) {
        std::fprintf(stderr, "[sitl] --intruder needs --tour (it is placed on the tour's longest straight)\n");
        return false;
    }
    if (o.bellyVio && (o.fp.vio || o.fp.slam || o.revisit || (!o.fault.empty() && o.gcsMission.empty()))) {
        std::fprintf(stderr, "[sitl] --belly-vio is what a --dock flight's FC navigates on: not with --vio, --slam, "
                             "--fault, --gcs-mission or --revisit (which already flies on it)\n");
        return false;
    }
    if (o.fp.vio && o.fp.slam) {
        std::fprintf(stderr, "[sitl] --vio and --slam are two estimators for one job: pick one\n");
        return false;
    }
    if (o.fp.slam && o.fp.camW < 848)
        std::fprintf(stderr, "[sitl] note: ORB-SLAM3 at %dx%d finds too few corners in dark IR to "
                             "initialise (needs > 500; measured ~10-50). Fly SLAM at 848x480, with "
                             "the bridge on --fast 12 5 (onboard/orbslam/README.md).\n",
                     o.fp.camW, o.fp.camH);
    if (!o.fault.empty()) {
        bool known = false;
        for (const char* k : FAULTS) known = known || o.fault == k;
        if (!known) {
            std::fprintf(stderr, "[sitl] --fault is camera-stop, depth-freeze, vio-lost, gps-lost, companion-crash, "
                                 "link-stall, gust, gps-log-lost or belly-stop (got '%s')\n", o.fault.c_str());
            return false;
        }
        if (o.fault == "vio-lost" && !o.fp.vio && !o.fp.slam) {
            std::fprintf(stderr, "[sitl] --fault vio-lost needs --vio or --slam\n");
            return false;
        }
        if (o.fault == "gps-log-lost" && !o.fp.vio && !o.fp.slam) {
            std::fprintf(stderr, "[sitl] --fault gps-log-lost needs --vio or --slam (the GPS is only logged; the "
                                 "aircraft flies on the vision)\n");
            return false;
        }
        if (o.faultAt < 1.f || o.faultFor <= 0.f || o.faultLimit <= 0.f) {
            std::fprintf(stderr, "[sitl] --fault KIND@T:D needs T >= 1 s and D > 0\n");
            return false;
        }
        // Long enough to see it through: the fault, the limit, and some more.
        o.seconds = std::max(o.seconds, o.faultAt + 30.f + std::max(o.faultFor, o.faultLimit) + 15.f);
    }
    if (o.ardupilot.empty()) o.ardupilot = "none";
    if ((!o.home.empty() || !o.homeMap.empty()) && o.ardupilot == "none") {
        std::fprintf(stderr, "[sitl] --home / --home-map set where SITL STARTS: they need --ardupilot (a SITL "
                             "already running has its home)\n");
        return false;
    }
    if (!o.home.empty() && !o.homeMap.empty()) {
        std::fprintf(stderr, "[sitl] --home or --home-map, not both\n");
        return false;
    }
    o.sitl.takeoffM = o.fp.altM;
    // Released below the take-off height, so the real ring is back before
    // the aircraft reaches the height it flies at.
    o.sitl.prxHoldAltM = std::min(1.0f, 0.7f * o.fp.altM);
    return true;
}

// ------------------------------------------------------------ ArduPilot SITL
namespace fs = std::filesystem;

struct ArduPilotRun {
    std::string exe, cwd;
    std::vector<std::string> args;
    std::string log;
};

// The first of `names` found in any of `dirs`; empty if none.
std::string findIn(const std::vector<std::string>& dirs, const std::string& name) {
    std::error_code ec;
    for (const std::string& d : dirs)
        if (!d.empty() && fs::is_regular_file(fs::path(d) / name, ec)) return (fs::path(d) / name).string();
    return "";
}

// "LAT,LON[,ALT,HDG]" -> SITL's --home, or from a map folder's middle.
bool homeArg(const Options& o, std::string& out, double& lat, double& lon, std::string& why) {
    // A PLACE: SITL starts where the dock is, on the real map, at the
    // terrain's height there -- unless told otherwise.
    if (o.fp.world == "place" && o.home.empty() && o.homeMap.empty()) {
        sim::WorldSpawn sp;
        kmapsynth::Placed at;
        if (!kplace::placeShared(o.fp.placeDir, &sp, &at, why)) return false;
        kmapsynth::toLatLon(at, sp.sx, sp.sy, lat, lon);
        double alt = 0;
        kmap::MapStore m;
        std::string w2;
        if (m.open(o.fp.placeDir, w2)) {
            const int el = m.elevationLayer(false);
            if (el < 0 || !m.elevation(el, lat, lon, alt)) alt = 0;
        }
        char b[96];
        std::snprintf(b, sizeof b, "%.7f,%.7f,%.1f,0", lat, lon, alt);
        out = b;
        return true;
    }
    if (!o.homeMap.empty()) {
        kmap::MapStore m;
        if (!m.open(o.homeMap, why)) return false;
        lat = m.areaLat(); lon = m.areaLon();
        double alt = 0;
        const int el = m.elevationLayer(false);
        if (el < 0 || !m.elevation(el, lat, lon, alt)) alt = 0;
        char b[96];
        std::snprintf(b, sizeof b, "%.7f,%.7f,%.1f,0", lat, lon, alt);
        out = b;
        return true;
    }
    if (o.home.empty()) { out.clear(); return true; }
    double la = 0, lo = 0, al = 0, hd = 0;
    const int n = std::sscanf(o.home.c_str(), "%lf,%lf,%lf,%lf", &la, &lo, &al, &hd);
    if (n < 2 || la < -90 || la > 90 || lo < -180 || lo > 180) { why = "--home is LAT,LON[,ALT,HDG]"; return false; }
    lat = la; lon = lo;
    char b[96];
    std::snprintf(b, sizeof b, "%.7f,%.7f,%.1f,%.0f", la, lo, n >= 3 ? al : 0.0, n >= 4 ? hd : 0.0);
    out = b;
    return true;
}

// WHICH SITL, AND WITH WHAT. The binary: --ardupilot PATH, or the one kestrel
// carries beside itself. The parameter files, wherever they are found: the
// binary's folder first (the zip puts them all there), then nav-sim/sitl, then
// an ArduPilot tree's own default_params. Relative names when they sit in the
// folder SITL runs in: the Windows build is a Cygwin program, and a relative
// name is the one thing it and Windows always agree on.
bool planArduPilot(const Options& o, const std::string& exeDir, ArduPilotRun& r, std::string& why) {
    std::error_code ec;
    if (o.ardupilot == "auto") {
        r.exe = findIn({exeDir + "/ardupilot", "ardupilot"}, "ArduCopter.elf.exe");
        if (r.exe.empty()) r.exe = findIn({exeDir + "/ardupilot", "ardupilot"}, "arducopter");
        if (r.exe.empty()) {
            why = "no ArduPilot SITL beside kestrel (ardupilot/; on Windows `kestrel sitl --get-ardupilot`, or the "
                  "Sitl panel's 'get ArduPilot SITL', fetches ArduPilot's own)";
            return false;
        }
    } else {
        r.exe = o.ardupilot;
        if (!fs::is_regular_file(r.exe, ec)) { why = "no ArduPilot SITL at " + r.exe; return false; }
    }
    r.exe = fs::absolute(r.exe, ec).string();
    const std::string binDir = fs::path(r.exe).parent_path().string();
    const std::vector<std::string> dirs = {binDir, exeDir + "/ardupilot", exeDir + "/sitl", exeDir + "/../sitl",
                                           exeDir + "/../nav-sim/sitl", "sitl", "nav-sim/sitl",
                                           binDir + "/../../../Tools/autotest/default_params"};
    std::vector<std::string> want = {"copter.parm", "kestrel_sitl.parm"};
    if (o.dock) want.push_back("kestrel_dock.parm");
    if (o.fp.vio || o.fp.slam || o.sitl.vio) want.push_back("kestrel_vio.parm");
    if (o.fault == "gps-log-lost") want.push_back("kestrel_gpslog.parm");   // after vio: the GPS on, only logged
    if (o.sitl.oa) want.push_back("kestrel_oa.parm");
    r.cwd = binDir;
    std::string defaults;
    for (const std::string& w : want) {
        std::string f = findIn(dirs, w);
        // KESTREL'S OWN are always written from the copy compiled in, beside
        // SITL: a copy an older kestrel left there would otherwise be found
        // first and win (the gentle-flight limits added to kestrel_dock.parm
        // never reached an ardupilot\ folder that already had one).
        if (w.rfind("kestrel_", 0) == 0) {
            const std::string k = w.substr(8, w.size() - 8 - 5);
            const unsigned char* b = k == "sitl" ? parm_sitlBytes() : k == "dock" ? parm_dockBytes()
                                   : k == "vio" ? parm_vioBytes() : k == "gpslog" ? parm_gpslogBytes() : parm_oaBytes();
            const std::size_t n = k == "sitl" ? parm_sitlSize() : k == "dock" ? parm_dockSize()
                                : k == "vio" ? parm_vioSize() : k == "gpslog" ? parm_gpslogSize() : parm_oaSize();
            std::ofstream out(fs::path(binDir) / w, std::ios::binary);
            out.write(reinterpret_cast<const char*>(b), std::streamsize(n));
            if (out) f = (fs::path(binDir) / w).string();
        }
        if (f.empty()) {
            why = "SITL's parameter file " + w + " is not beside it (" + binDir + ")" +
                  (w == "copter.parm" ? ": kestrel sitl --get-ardupilot fetches it with SITL" : "");
            return false;
        }
        const bool here = fs::equivalent(fs::path(f).parent_path(), fs::path(r.cwd), ec);
        defaults += (defaults.empty() ? "" : ",") + (here ? w : fs::absolute(f, ec).string());
    }
    r.args = {"--model", "+", "--speedup", "1", "-I0", "-w", "--defaults", defaults};
    r.log = (fs::path(r.cwd) / "arducopter.log").string();
    return true;
}

}  // namespace

const char* usageText() {
    return
        "kestrel sitl [--connect SPEC] [--world gallery|hall|town|woodland|region | --place DIR] [--seed N]\n"
        "             [--seconds S]\n"
        "             [--alt M] [--script FILE.kms|.kmb] [--lowres] [--keep-going]\n"
        "             [--speedup X] [--realtime] [--vio | --slam | --slam-inertial]\n"
        "             [--slam-socket P] [--oa [--oa-leg M]] [--prx-hold]\n"
        "             [--fault KIND[@T[:D]]] [--fault-limit S] [--fault-when moving|still]\n"
        "             [--dock [--tour [--intruder]] [--belly-vio]] [--gps-error M] [--video FILE [--look film|blocks|both]]\n"
        "             [--gcs-map DIR]\n"
        "             [--csv FILE] [--shot PREFIX] [--ardupilot auto|none|PATH]\n"
        "             [--home LAT,LON[,ALT,HDG] | --home-map DIR]\n"
        "  The aircraft's own autonomy flying ArduPilot SITL: commands through\n"
        "  onboard's MAVLink backend, the simulated D435i rendered from SITL's TRUE\n"
        "  pose. SITL is ArduCopter, SERIAL0 on tcp:5760 (RUN_ME_windows.txt).\n"
        "  --ardupilot auto  START ArduPilot SITL here: the one kestrel carries\n"
        "              (ardupilot\\ArduCopter.elf.exe beside the exe on Windows,\n"
        "              ardupilot/arducopter elsewhere) with its parameter files, then\n"
        "              connect, fly, and stop it. None there: connect to one already\n"
        "              running. PATH: that binary. none (default): only connect.\n"
        "              SERIAL1 (tcp:5762) is left for the ground station\n"
        "  --get-ardupilot  FETCH ArduPilot's own Windows SITL (the build Mission\n"
        "              Planner's simulator uses, from firmware.ardupilot.org) into\n"
        "              ardupilot\\ beside the exe, once; python\\get_ardupilot.py\n"
        "  --home      where SITL takes off: LAT,LON[,ALT,HDG] (--ardupilot only)\n"
        "  --home-map  ... or a map folder's middle, at its ground height, so the\n"
        "              GCS draws the flight over that folder's imagery\n"
        "  --place     FLY A REAL PLACE: the world built from a map folder (kestrel\n"
        "              gcs --fetch-map DIR): its terrain, OSM's buildings, roads and land\n"
        "              use (forest, water, fields), the imagery where OSM is silent; the\n"
        "              trees and house details are generated. The dock on open level\n"
        "              ground near the middle; SITL's home there (with --ardupilot); a\n"
        "              sortie's ground station shows the folder's own imagery\n"
        "  --connect   tcp:HOST:PORT (default tcp:127.0.0.1:5760), udpout:HOST:PORT, udp:PORT\n"
        "  --seconds   flight time after takeoff (default 120)\n"
        "  --alt       takeoff and flight height above the floor, m (default 1.5)\n"
        "  --script    fly a mission on SCRIPT mode instead of AUTONOMY's wandering\n"
        "  --keep-going  fly on through a collision (default: the first one ends it)\n"
        "  --speedup   the fastest SITL may run (default 1). Soft lockstep slows it\n"
        "              (SIM_SPEEDUP) to what this machine renders: no late frames\n"
        "  --realtime  no lockstep: pace to the wall at --speedup, count late frames\n"
        "  --vio       GNSS-DENIED: kestrel's VIO on the simulated IR is the FC's\n"
        "              position (ODOMETRY into EKF3). Start SITL with\n"
        "              nav-sim/sitl/kestrel_vio.parm (GPS off, ExternalNav on)\n"
        "  --slam      the same with ORB-SLAM3 on the simulated stereo IR pair, via a\n"
        "              running kestrel-orbslam (onboard/orbslam; Linux / WSL2)\n"
        "  --slam-inertial  ORB-SLAM3 stereo-inertial, on ArduPilot's own IMU\n"
        "              (HIGHRES_IMU, 200 Hz, on SITL's clock like the frames)\n"
        "  --oa        ARDUPILOT FLIES THE LEGS: the Pi still maps, sends its 72\n"
        "              obstacle distances and picks each leg's bearing, but ArduPilot\n"
        "              gets a POSITION target --oa-leg M along it (default 8, past\n"
        "              what the Pi has confirmed free) and its own path planner\n"
        "              (BendyRuler) and avoidance fly it. Start SITL with\n"
        "              nav-sim/sitl/kestrel_oa.parm as well\n"
        "  --prx-hold  ON THE GROUND the obstacle ring goes as 'no reading' until armed\n"
        "              and 1 m up (0.7 x --alt if lower): ArduPilot's proximity pre-arm\n"
        "              check refuses to arm on rough ground (the woodland) otherwise.\n"
        "              It costs that check; the aircraft's own is --prx-ground-hold\n"
        "  --fault     BREAK SOMETHING mid-leg, at the first moment from T s (default 20)\n"
        "              that the aircraft is moving, and judge what\n"
        "              the aircraft does: camera-stop, depth-freeze (the same frame\n"
        "              again), vio-lost (with --vio), gps-lost, companion-crash\n"
        "              (nothing it sends reaches the FC), link-stall (that, for D s,\n"
        "              default 5), gust (8 m/s with turbulence, for D s, hitting it while\n"
        "              it hovers rather than mid-leg; SAFE = never over 1.5 m/s and\n"
        "              no contact, through it and 5 s after), gps-log-lost (with --vio:\n"
        "              a GPS fitted only to be LOGGED, kestrel_gpslog.parm, loses its fix;\n"
        "              SAFE = nothing reacts -- the FC stays in GUIDED, the mission\n"
        "              flies on, no contact). Otherwise SAFE = disarmed,\n"
        "              LAND / RTL / BRAKE, or holding still (< 0.3 m/s for 2 s) within\n"
        "              --fault-limit s (default 10) and no contact (touching down in\n"
        "              LAND is landing, not contact); exit 6 otherwise\n"
        "  --fault-when  moving (mid-leg) or still (hovering between legs): when the\n"
        "              fault strikes, overriding each fault's own default\n"
        "  --dock      DRONE IN A BOX: a dock at the spawn; the aircraft takes off from\n"
        "              it, flies a patrol planned round it (or --script), comes back and\n"
        "              lands IN it with ArduPilot's precision landing on the downward\n"
        "              camera's fix of the pad's marker. Start SITL with kestrel_dock.parm\n"
        "              too. The rim and the pushers are judged on SITL's truth.\n"
        "  --tour      (implies --dock) the patrol is a loop of ~180 m round the town,\n"
        "              planned on the true world with 2 m of room and flown nav direct\n"
        "  --intruder  (with --tour) a delivery drone flies into the track mid-tour and\n"
        "              hovers there: nav direct's depth brake must stop for it\n"
        "              With --world region: the woods AND the town -- out under the trees,\n"
        "              between them (nothing is cleared), a loop of the streets, home\n"
        "  --look film|blocks|both  how --video draws the world behind the aircraft:\n"
        "              leaves, grass and soft shadows (default), the voxels themselves in\n"
        "              the same light, or both: two files of one flight, FILE and\n"
        "              FILE_blocks\n"
        "  --belly-vio (implies --dock) no GPS: the FC flies on the downward camera's VIO,\n"
        "              corrected by the dock's marker when it comes back into view (start\n"
        "              SITL with kestrel_vio.parm too; --ardupilot auto does)\n"
        "  --gps-error M  GNSS drifts this far over the first minute (default 1 with --dock)\n"
        "  --gcs-map DIR  write this flight's map folder for the ground station first --\n"
        "              the world from above, the dock, take-off at SITL's home -- then\n"
        "              watch it: kestrel gcs --tiles DIR --map gps (SITL's tcp:5762)\n"
        "  --video FILE   the sortie as a video: the chase view, the voxel map, the\n"
        "              downward camera with its VIO tracks, the VIO's speed and drift\n"
        "              against the truth and the FC's GNSS, the forward RGB camera with\n"
        "              the vehicle ATR's boxes and the landmark learned at the dock,\n"
        "              the dock's positioning. .mp4 needs ffmpeg, else .avi\n"
        "  --gcs-mission STEPS  THE MISSION FROM THE GROUND STATION (implies --dock):\n"
        "              a ground station on SITL's tcp:5762, worked by a scripted\n"
        "              operator (`kestrel gcs --operator`'s STEPS: the cursor clicks\n"
        "              PLAN, waypoints, UPLOAD, START), sends the mission; ArduPilot\n"
        "              flies it in AUTO out of the dock and home, and lands in the\n"
        "              box on its precision landing. kestrel is the companion only:\n"
        "              the gimbal camera's aerial ATR, a PHOTO of each vehicle seen\n"
        "              3 times (saved, and CAMERA_IMAGE_CAPTURED to the station's\n"
        "              map), LANDING_TARGET from the downward camera. Each photo is\n"
        "              checked on the true world. Start SITL with kestrel_dock.parm.\n"
        "              `default`: a loop over --world region's town (west of its dock)\n"
        "              With --belly-vio (and kestrel_vio.parm) the mission is flown\n"
        "              WITHOUT GPS, on the downward camera's VIO\n"
        "  --companion auto|PATH|none  (--gcs-mission --belly-vio) THE PI'S OWN PROGRAM flies\n"
        "              the trip: onboard's `kestrel --station`, a process of its own on SITL's\n"
        "              third port, shown what its sensors would see. auto: the one in\n"
        "              onboard/build beside this tree. none (default): the same class, built in\n"
        "  --lean-speed on|off  (--gcs-mission --belly-vio, default off) the speed the downward\n"
        "              camera reads is checked against the lean: over trees it reads 1.5 times\n"
        "              the metres; better on the logs, not shown to help when flown\n"
        "  --look-ahead on|off  (--gcs-mission --belly-vio, default on) the forward depth\n"
        "              camera watches the line ArduPilot flies: brake before a treetop,\n"
        "              step past it, on with the mission; no way past: home\n"
        "  --home-search on|off  (--gcs-mission --belly-vio, default on) back where the\n"
        "              odometry says home is, kestrel takes over (GUIDED): it finds the\n"
        "              box by the ground learned at take-off, circling wider if it must,\n"
        "              and lands on the marker. Not found: it hovers, it does not land\n"
        "  --photos DIR|off  where the photos go (default photos); off: no gimbal\n"
        "              camera and no ATR, which is nearly half the flight's computing\n"
        "  --spots FILE  (--gcs-mission) a line for every place the aircraft touched\n"
        "              something: metres from the dock, height, what, and whether\n"
        "              the planned line goes through it or drift took it there\n"
        "  --revisit   FIND THE SAME SPOT AGAIN BY CAMERA, GNSS-DENIED (implies --dock):\n"
        "              no GPS at all; ArduPilot's position is the downward camera's\n"
        "              VIO (ODOMETRY). Out of the dock to --alt (default 40 m), learn\n"
        "              the ground below into a place memory, fly --trip on ArduPilot\n"
        "              position targets, come back to where the VIO says the spot\n"
        "              is, match the camera against what it learned and fly the\n"
        "              difference, then land in the box. The truth only scores it.\n"
        "              Start SITL with kestrel_vio.parm and kestrel_dock.parm\n"
        "  --trip      the trip's legs, N,E metres from the spot, ';'-separated\n"
        "              (default 0,-100;-60,-100;-60,0)\n"
        "  --sensors real|ideal  (--gcs-mission, --revisit) real (default): the downward\n"
        "              camera's rolling shutter and blur, the canopy swaying, the\n"
        "              rangefinder's cone and dropouts, IMU and compass biases,\n"
        "              latency and frame jitter; ideal: none of them. A --tour's are\n"
        "              ideal unless `--sensors real` is said\n"
        "  --battery MAH  (--gcs-mission) a pack this big (default 6000, some 730 s; its weight is not simulated):\n"
        "              does it break off for home in time, and come down before it falls?\n"
        "              On a --gcs-mission --fault is belly-stop (with --belly-vio: the\n"
        "              downward camera goes black, T s after lift-off (default 60) for D s,\n"
        "              without :D for good) or companion-crash (nothing more from the Pi)\n"
        "  --wind M/S  (--gcs-mission, --revisit, --tour) SITL's own wind, at 10 m and above (less below), from 240 deg, gusting\n"
        "  --vio-depth plane|fused  the downward VIO's depth (--revisit): plane (default)\n"
        "              is one flat plane at the rangefinder's height; fused, the\n"
        "              baro-and-rangefinder surface plus the rangefinder's remembered\n"
        "              track -- better with ideal sensors, not with real ones\n"
        "              (docs/sorties.md has both benches)\n"
        "  --vio-heading compass|vio  (--revisit) the downward VIO's heading: compass\n"
        "              (default) ties it to the IMU's compass-referenced heading,\n"
        "              10 s low-passed; vio, its own (drifted +5..+10 deg over the\n"
        "              trip: docs/place_and_vio.md, the bench of it)\n"
        "  --vio-scale imu|off  (--revisit) the downward VIO's scale: imu (default)\n"
        "              measures it against the accelerometer and divides it out --\n"
        "              over the dock's clearing the rangefinder's plane read every\n"
        "              metre as 1.2-1.6 and the hover never settled; off, as it is\n"
        "  --csv       append one row of the result to FILE\n"
        "  --shot      write PREFIX_mission.png, _chase.png and _depth.png at the end\n"
        "  exit: 0 flown clean, 1 contact, 2 usage, 3 SITL not reached or not airborne,\n"
        "        6 a --fault the aircraft did not come through safely\n";
}

namespace {
int runFlight(const std::vector<std::string>& args, const std::string& exeDir);
}

// The flight, then the region it shared with its planner and its map let go
// (the window can run several in one process).
int run(const std::vector<std::string>& args, const std::string& exeDir) {
    const int rc = runFlight(args, exeDir);
    sim::regionSharedRelease();
    kplace::placeSharedRelease();
    return rc;
}

namespace {
int runFlight(const std::vector<std::string>& args, const std::string& exeDir) {
    // A run lasts minutes and is mostly read from a log (CI, a pipe): line by
    // line, not in 4 KB blocks at the end.
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    for (const std::string& a : args)
        if (a == "--help" || a == "-h") { std::fputs(usageText(), stdout); return 0; }
    Options o;
    if (!parse(args, o)) return usage();
    if (!o.script.empty()) {
        auto prog = std::make_shared<kms::Program>();
        if (!kmission::loadAny(o.script, *prog, true)) return 1;
        o.fp.script = prog;
    }
    std::vector<cv::Point2f> patrolWps;
    const float patrolAlt = std::max(3.f, o.fp.altM);
    float tourLen = 0.f;
    cv::Point2f crossAt, crossFrom;
    bool haveCross = false;
    if (o.dock) {
        o.fp.dock = true;
        // Straight up out of the box to the patrol's height: the route is
        // checked there, and lower down a street's cars, fences and hedges
        // trapped the planner short of its first waypoint.
        o.fp.altM = patrolAlt;
        o.sitl.takeoffM = patrolAlt;
        o.fp.persistMap = true;
        if (o.gpsError < 0.f) o.gpsError = 1.f;
        o.seconds = std::max(o.seconds, 480.f);
        if (!o.gcsMission.empty()) {
            o.seconds = std::max(o.seconds, 900.f);     // SITL's boot, the planning, the mission
            if (o.gcsMap.empty()) o.gcsMap = "gcs_mission_map";
        } else if (o.revisit) {
            // "Flying higher": --alt is the learning height, 40 m unless given --
            // twice the forest round the dock, whose canopy 5 m under a 25 m
            // aircraft moved too fast for the downward VIO to keep.
            if (o.fp.altM <= 3.f) o.fp.altM = 40.f;
            o.sitl.takeoffM = o.fp.altM;
            o.seconds = std::max(o.seconds, 900.f);
        } else if (o.script.empty()) {
            // THE PATROL, from the world's own free space round the dock: a
            // throwaway flight of the same world (no plant) to read it.
            kshow::FlightParams fp0 = o.fp;
            fp0.plant = nullptr;
            fp0.script = nullptr;
            kshow::FlightShow probe(fp0);
            kvid::Patrol pat;
            std::string why;
            if (o.tour) {
                kvid::Tour tour;
                float woodM = 0.f, tourAlt = patrolAlt;
                if (o.fp.world == "region") {
                    // In the kilometre of country: the woods AND the town.
                    // With room for the estimate to be wrong first; a tighter
                    // one only if there is no other, and said so.
                    static const float room[][2] = {{2.0f, 3.5f}, {1.7f, 3.0f}, {1.5f, 2.5f}, {1.3f, 2.0f}};
                    const float* had = nullptr;
                    for (const auto& r : room)
                        if (kvid::planWoodsTour(probe, 340.f, tour, woodM, tourAlt, why, r[0], r[1])) { had = r; break; }
                    if (!had) {
                        std::fprintf(stderr, "[sitl] --tour: %s\n", why.c_str());
                        return 2;
                    }
                    std::printf("[sitl] TOUR: keeps %.1f m from the trees and %.1f m elsewhere; the brake's corridor is "
                                "0.8 m, so the estimate may be %.1f m and %.1f m off\n", double(had[0]), double(had[1]),
                                double(had[0] - 0.15f - 0.8f), double(had[1] - 0.15f - 0.8f));
                    std::printf("[sitl] TOUR: the woods and the town, %.0f m of it 7 m or more inside the wood, %.1f m up\n",
                                double(woodM), double(tourAlt));
                    o.fp.altM = o.sitl.takeoffM = tourAlt;
                } else if (!kvid::planTour(probe, patrolAlt, 180.f, tour, why)) {
                    std::fprintf(stderr, "[sitl] --tour: %s\n", why.c_str());
                    return 2;
                }
                pat.wps = tour.wps;
                pat.kms = tour.kms;
                tourLen = tour.lengthM;
                if (o.intruder) {
                    if (!tour.haveCross) {
                        std::fprintf(stderr, "[sitl] --intruder: no straight on the tour long enough, with room beside it\n");
                        return 2;
                    }
                    crossAt = tour.crossAt; crossFrom = tour.crossFrom; haveCross = true;
                    std::printf("[sitl] INTRUDER: crosses the track at (%.1f, %.1f), from (%.1f, %.1f)\n",
                                double(crossAt.x), double(crossAt.y), double(crossFrom.x), double(crossFrom.y));
                }
                std::printf("[sitl] TOUR: %.0f m, %zu turns\n", double(tour.lengthM), tour.wps.size());
            } else if (!kvid::planPatrol(probe, patrolAlt, pat, why)) {
                std::fprintf(stderr, "[sitl] --dock: %s\n", why.c_str());
                return 2;
            }
            const kms::CompileResult cr = kms::compile(pat.kms, "dock patrol");
            if (!cr.ok) {
                std::fprintf(stderr, "%s", cr.report("dock patrol").c_str());
                return 2;
            }
            o.fp.script = std::make_shared<kms::Program>(cr.program);
            patrolWps = pat.wps;
            std::printf("[sitl] DOCK at the spawn; the patrol, planned from the world's free space:\n%s",
                        pat.kms.c_str());
        }
    }
    if (o.gpsError < 0.f) o.gpsError = 0.f;
    std::string homeStr;
    double homeLat = 0, homeLon = 0;
    {
        std::string why;
        if (!homeArg(o, homeStr, homeLat, homeLon, why)) { std::fprintf(stderr, "[sitl] %s\n", why.c_str()); return 2; }
    }
    if (o.fp.world == "place" && o.ardupilot == "none")
        std::printf("[sitl] note: connecting to a SITL started elsewhere -- start it with --home %s so its GPS "
                    "agrees with the place\n", homeStr.c_str());
    if (!o.gcsMap.empty() && o.fp.world == "place") {
        // THE STATION SHOWS THE REAL FOLDER: its own imagery under the aircraft,
        // at the coordinates SITL was given.
        o.gcsMap = o.fp.placeDir;
        std::printf("[sitl] GCS MAP: the place's own folder %s (take-off at %.7f %.7f)\n", o.gcsMap.c_str(), homeLat,
                    homeLon);
    } else if (!o.gcsMap.empty()) {
        if (o.fp.world != "town" && o.fp.world != "woodland" && o.fp.world != "region") {
            std::fprintf(stderr, "[sitl] --gcs-map needs --world town or woodland (a map from above of an indoor world is a floor plan)\n");
            return 2;
        }
        kmapsynth::Placed at;
        if (!homeStr.empty()) { at.lat = homeLat; at.lon = homeLon; }     // where SITL is told to start
        std::string why;
        if (!kmapsynth::writeFlightMap(o.fp.world, o.fp.seed, o.dock, o.gcsMap, at, why)) {
            std::fprintf(stderr, "[sitl] --gcs-map: %s\n", why.c_str());
            return 2;
        }
        std::printf("[sitl] GCS MAP: %s (take-off at %.7f %.7f). Watch it: kestrel gcs --tiles %s --map gps\n",
                    o.gcsMap.c_str(), at.lat, at.lon, o.gcsMap.c_str());
    }
    // ARDUPILOT, STARTED HERE (--ardupilot): owned by this run, stopped when
    // it returns -- whichever way it returns.
    ChildProc ardupilot;
    if (o.ardupilot != "none") {
        ArduPilotRun r;
        std::string why;
        if (!planArduPilot(o, exeDir, r, why)) {
            if (o.ardupilot != "auto") { std::fprintf(stderr, "[sitl] %s\n", why.c_str()); return 3; }
            std::printf("[sitl] %s: connecting to one already running\n", why.c_str());
        } else {
            if (!homeStr.empty()) { r.args.push_back("--home"); r.args.push_back(homeStr); }
            std::string line = r.exe;
            for (const std::string& a : r.args) line += " " + a;
            std::printf("[sitl] STARTING ArduPilot SITL: %s\n[sitl]   in %s, its output in %s\n", line.c_str(),
                        r.cwd.c_str(), r.log.c_str());
            if (!ardupilot.start(r.exe, r.args, r.cwd, r.log, why)) {
                std::fprintf(stderr, "[sitl] %s\n", why.c_str());
                return 3;
            }
            // It listens on SERIAL0, instance 0: what it was started as.
            o.sitl.connect = "tcp:127.0.0.1:5760";
        }
    }
    auto plant = std::make_shared<SitlPlant>(o.sitl);
    std::printf("[sitl] connecting to %s ...\n", o.sitl.connect.c_str());
    // A SITL started a moment ago takes a few seconds to open its port.
    bool linked = plant->connect();
    for (double t0 = nowS(); !linked && ardupilot.running() && nowS() - t0 < 60.0;) {
        if (!ardupilot.alive()) {
            std::fprintf(stderr, "[sitl] ArduPilot SITL exited before it answered -- is another SITL (Mission "
                                 "Planner's simulator?) already on port 5760? Its output: see the log above\n");
            return 3;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        linked = plant->connect();
    }
    if (!linked) {
        std::fprintf(stderr, "[sitl] %s\n", plant->failure().c_str());
        return 3;
    }
    o.fp.plant = plant;
    kshow::FlightShow f(o.fp);
    if (!o.gcsMission.empty()) {
        SortieArgs sa;
        sa.operatorSteps = o.gcsMission;
        sa.video = o.video;
        sa.blocks = o.look == "blocks";
        sa.gcsMap = o.gcsMap;
        sa.photoDir = o.photos;
        sa.spotsCsv = o.spots;
        sa.noGps = o.bellyVio;
        sa.homeSearch = o.homeSearch;
        sa.lookAhead = o.lookAhead;
        sa.leanSpeed = o.leanSpeed;
        sa.companion = o.companion;
        if (sa.companion == "auto") {
            const std::string up = exeDir + "/../../onboard/build/";
            sa.companion = findIn({up, exeDir + "/../onboard/build", "onboard/build", "../onboard/build"}, "kestrel");
            if (sa.companion.empty()) {
                std::fprintf(stderr, "[sitl] --companion auto: no onboard/build/kestrel (cmake -S onboard -B onboard/build; it is a Linux program)\n");
                return 2;
            }
        }
        if (!sa.companion.empty() && !o.bellyVio) { std::fprintf(stderr, "[sitl] --companion flies on the downward camera: --belly-vio\n"); return 2; }
        // The station's port on the same SITL: instance N has 5760 + 10 N and the next but one.
        if (o.sitl.connect.rfind("tcp:", 0) == 0) {
            const size_t c = o.sitl.connect.rfind(':');
            const int port = std::atoi(o.sitl.connect.c_str() + c + 1);
            if (port > 0) sa.gcsPort = port + 2;
        }
        sa.realSensors = o.realSensors;
        sa.windMps = o.windMps;
        sa.windSeed = o.fp.seed;
        sa.fault = o.fault;
        if (o.faultAtSaid) sa.faultAt = o.faultAt;
        if (o.faultForSaid) sa.faultFor = o.faultFor;
        sa.batteryMah = o.batteryMah;
        sa.seconds = o.seconds;
        sa.speedup = o.speedup;
        sa.realtime = o.realtime;
        return runGcsMission(sa, *plant, f, o.fp);
    }
    if (o.revisit) {
        SortieArgs sa;
        sa.video = o.video;
        sa.blocks = o.look == "blocks";
        sa.seconds = o.seconds;
        sa.speedup = o.speedup;
        sa.realtime = o.realtime;
        sa.trip = o.trip;
        sa.altM = o.fp.altM;
        sa.vioDepth = o.vioDepth;
        sa.vioCompass = o.vioCompass;
        sa.vioScale = o.vioScale;
        sa.realSensors = o.realSensors;
        sa.windMps = o.windMps;
        sa.windSeed = o.fp.seed;
        return runRevisit(sa, *plant, f, o.fp);
    }
    if (!o.script.empty() && !f.script()) return 1;
    std::printf("[sitl] %s (seed %u), %dx%d stereo depth, %s, up to %.0f s after takeoff\n",
                o.fp.world.c_str(), o.fp.seed, o.fp.camW, o.fp.camH,
                f.script() ? "SCRIPT mode" : "AUTONOMY", double(o.seconds));
    if (o.sitl.oa)
        std::printf("[sitl] ARDUPILOT FLIES THE LEGS: position targets %.1f m along each leg's bearing\n",
                    double(o.sitl.oaLegM));
    if (o.sitl.prxHold)
        std::printf("[sitl] proximity GROUND HOLD: the ring is 'no reading' until armed and %.1f m up\n",
                    double(o.sitl.prxHoldAltM));
    size_t oaLegsSeen = 0;
    // The fault, its window, and the verdict.
    bool faultOn = false, faultCleared = false, faultContact = false;
    double faultT0 = -1, safeT = -1, stillSince = -1, movedAgainT = -1, lastEkfLogT = -1e9;
    double faultE0 = 0, faultN0 = 0, driftM = 0;   // where the fault struck; how far from it, at most, airborne
    std::string reactedHow;                         // gps-log-lost: what reacted to it (should be nothing)
    size_t legsAtFault = 0;
    std::string safeHow;
    float movedAgainV = 0.f;
    float worstSpeed = 0.f, gustTop = 0.f;
    // m/s, of what nobody asked for (GUST, below). 8 m/s of wind out of still air pushes this
    // quad 1-2 m/s before it leans into it; one that did not would be doing 3 within a second or
    // so and 6 in three. (1.5 was from when SITL thinned the gust to 1.5 m/s near the ground.)
    constexpr float kGustMax = 3.0f;
    std::deque<std::array<double, 3>> asked;       // the velocity commanded, north and east, the last 2 s
    auto setFault = [&](bool on) {
        if (o.fault == "camera-stop") f.cameraFault(on ? 1 : 0);
        else if (o.fault == "depth-freeze") f.cameraFault(on ? 2 : 0);
        else if (o.fault == "vio-lost") f.visionMuted(on);
        else plant->fault(o.fault, on);
    };
    if (!o.fault.empty())
        std::printf("[sitl] FAULT %s from %.0f s, once %s%s; safe means disarmed, LAND/RTL/BRAKE or holding still within %.0f s\n",
                    o.fault.c_str(), double(o.faultAt),
                    (o.faultWhen.empty() ? o.fault == "gust" : o.faultWhen == "still") ? "still" : "moving",
                    (o.fault == "link-stall" || o.fault == "gust") ? (" for " + std::to_string(int(o.faultFor)) + " s").c_str() : "",
                    double(o.faultLimit));

    // THE LOOP: one FlightShow tick per kDt of SITL's time.
    const double period = kshow::FlightShow::kDt;
    const double wallPeriod = period / o.speedup;     // --realtime only
    double next = nowS();
    double nextSim = -1.0;                 // SITL time the next tick is due at
    // SIM_SPEEDUP as last set. A SLAM starts SLOW: the bridge loads its
    // vocabulary on the first frame (seconds), and at x1 that is seconds of
    // SITL time between two frames -- which a stereo-inertial ORB-SLAM3 reads
    // as a timestamp jump and resets on. The controller raises it from there.
    double speed = o.fp.slam ? std::min(o.speedup, 0.1) : o.speedup;
    double costSum = 0; int costN = 0;     // tick cost, for the speedup controller
    long ticks = 0, late = 0;
    if (!o.realtime) plant->fc().setParam("SIM_SPEEDUP", float(speed));
    float travelAtCrash = -1.f, crashT = -1.f;
    double lastPrint = 0, tickSum = 0, tickMax = 0;
    std::string lastPhase;
    // VIO against the truth: its frame starts where the first valid pose was.
    bool vioAnchored = false;
    float starvedMax = 0.f;
    bool gaveUpAway = false;                   // the script failed out there: hovering, not landed
    float vioE0 = 0, vioN0 = 0, vioErrMax = 0, ekfErrMax = 0;
    // HOLDING STILL: while the mission holds a vantage (THINK / SCAN) it
    // commands zero velocity, so any true speed there is the FC failing to
    // hold -- the cleanest single number for how well its estimate closes
    // the loop. SITL's truth, not anything the aircraft believes.
    double holdSq = 0; long holdN = 0;
    // THE DOCK AND THE VIDEO (--dock, --video).
    kvid::DownCam down;
    // --wind, and --sensors real when said, for a tour or a patrol too: SITL's
    // gusting wind, the downward camera's blur, rolling shutter and swaying
    // crowns, the rangefinder's cone, the IMU's and the compass's biases.
    const bool tourReal = o.sensorsSaid && o.realSensors;
    if (o.windMps > 0.f) {
        plant->setWind(o.windMps, 240.f, 1.f, o.fp.seed);
        std::printf("[sitl] WIND %.0f m/s at 10 m from 240 deg, gusting\n", double(o.windMps));
    }
    if (tourReal) {
        kvid::DownCam::Realism dr;
        dr.on = true;
        dr.windMps = std::max(1.f, o.windMps);
        down.setRealism(dr);
        std::printf("[sitl] downward camera and sensors: REAL\n");
    }
    kvid::Video vid;
    bool padShown = false;              // the pad, as it arms, is in the film
    kshow::FlightView vview;
    // THE FILM'S TWO BIG RENDERS, cast small and scaled up: measured, the
    // composed frame was 355 ms of every 0.1 s of flight -- 60 % of the work
    // lockstep slows SITL to -- and the chase view most of it. 0.6 casts 36 %
    // of the chase's pixels; the voxel pane 0.75.
    vview.setChaseScale(0.6f);
    vview.setLook(o.look == "blocks" ? kshow::FlightView::Look::FAST : kshow::FlightView::Look::FILM);
    vview.setPaneScale(0.75f);
    // --look both: a second view of the same moments, its own exposure and
    // caches, and a second file.
    const bool twoLooks = o.look == "both" && !o.video.empty();
    kshow::FlightView bview;
    bview.setChaseScale(0.75f);
    bview.setLook(kshow::FlightView::Look::FAST);
    kvid::Video vidB;
    cv::Mat chaseB;                      // the blocks' chase view of the last composed frame
    std::string videoB;
    if (twoLooks) {
        const size_t dot = o.video.rfind('.');
        videoB = dot == std::string::npos ? o.video + "_blocks" : o.video.substr(0, dot) + "_blocks" + o.video.substr(dot);
    }

    kshow::ShowSnap vsnap;
    bool haveSnap = false;
    if (!o.video.empty() && !vid.open(o.video, 10.0, {1920, 1080})) {
        std::fprintf(stderr, "[sitl] cannot write %s\n", o.video.c_str());
        return 2;
    }
    if (twoLooks && !vidB.open(videoB, 10.0, {1920, 1080})) {
        std::fprintf(stderr, "[sitl] cannot write %s\n", videoB.c_str());
        return 2;
    }
    // One composed frame into the file, or the two: the same frame with the
    // other look's view in the big pane.
    auto addFrame = [&](const cv::Mat& fr, const cv::Mat& blocks) {
        vid.add(fr);
        if (!vidB.isOpen()) return;
        cv::Mat b = fr.clone();
        if (!blocks.empty()) blocks.copyTo(b(cv::Rect(0, 0, blocks.cols, blocks.rows)));
        vidB.add(b);
    };
    double nextVideoT = -1e9, nextDownT = -1e9, lastGlitchT = -1e9, flyT0 = -1, lat0 = 0, simStart = -1;
    bool lat0Set = false, liftedOff = false, landStarted = false, touchedDown = false, rimContact = false;
    size_t wpIdx = 0;
    double tdE = 0, tdN = 0, tdYaw = 0, minRimClear = 1e9, gnssNow = 0, scriptEndT = -1, lastLandAskT = -1e9;
    long targetsSent = 0;
    std::string plndText;
    long fcTextSeen = 0;
    const float rotorR = 0.33f;
    std::string dockPhase = "ON THE PAD";
    bool dockLanding = false;
    // The panes FlightView draws carry their own labels (the chase view, the
    // left IR, the depth, the map, the mission); captions go only on the rest.
    // THE FILM'S RECORD, sampled with the downward camera (10 Hz): the true,
    // the VIO's and the FC's (GNSS) speed and position.
    kvid::DownVio dvio;
    dvio.init(down);
    if (tourReal) {
        kvid::DownVio::Sensors sn;
        sn.on = true;
        dvio.setSensors(sn);
    }
    // As --revisit flies it (kestrel_sortie.cpp has the measurements): the
    // heading from the compass, a lost frame carried by the IMU, the camera's
    // scale measured against the IMU.
    dvio.setCompassHeading(true);
    {
        kvid::DownVio::CoastParams cp;
        cp.mode = 3;
        dvio.setCoast(cp);
        kvid::DownVio::ScaleParams sp;
        sp.on = true;
        dvio.setScale(sp);
    }
    // The IMU it is given: SITL's true change of velocity between frames.
    long imuCount = -1;
    double imuT = -1, imuVE = 0, imuVN = 0;
    // THE DOCK'S MARKER FIXES THE ESTIMATE (--belly-vio): the marker is at home,
    // so seeing it on the way back says where the aircraft is. The correction
    // is slewed at 1 m/s: the EKF sees a drift, not a jump.
    double fixE = 0, fixN = 0, fixErr0 = -1;
    // THE SCRIPT'S `land` WITH THE MARKER OUT OF SIGHT (--belly-vio): the tour
    // comes home low, 3-5 m up, where the camera sees as far to each side, and
    // world 3's landed 4.7 m beside its box. nav::HomeSearch, kept inside the
    // dock's clearing and without a place memory: two small circles AT THE HEIGHT
    // IT CAME AT (nothing on it looks up), then the landing -- or it hovers.
    nav::HomeSearch homing([] {
        nav::HomeSearch::Params q;
        q.lookS = 4;
        q.ringStepM = 5; q.ringMaxM = 10; q.giveUpS = 180;
        return q;
    }());
    double hsSendT = -1e9, hsShiftE = 0, hsShiftN = 0, hsShiftT = -1, hsYaw = 0, hsHoverT = -1;
    bool hsSeen = false;
    int hsUnseen = 0;
    long odomSent = 0;
    kvid::Intruder intruder;
    if (haveCross) intruder.setup(crossAt, crossFrom, f.floorZ() + patrolAlt + 0.15f);
    // The dock's heading: nose NORTH on the pad (the script's `yaw to 0`).
    vview.setDock(f.spawnE(), f.spawnN(), 0.f);
    bview.setDock(f.spawnE(), f.spawnN(), 0.f);
    // THE FORWARD RGB CAMERA (the D435i's colour imager) and what runs on it:
    // the vehicle ATR (atr.hpp, trained on simulated towns) and the landmark
    // the aircraft learns at home with its lock-on tracker.
    katr::VehicleAtr atr;
    {
        std::string note;
        if (vid.isOpen() && !atr.loadBuiltin(note)) std::fprintf(stderr, "[sitl] ATR: %s\n", note.c_str());
        else if (vid.isOpen()) std::printf("[sitl] %s\n", note.c_str());
    }
    kvid::Landmark landmark;
    bool lmkShow = false;
    bool vioOnMarker = false;           // the VIO restarted from the pad's marker this frame
    cv::Mat fwd;
    std::vector<katr::Detection> fwdDets;
    long atrFrames = 0, atrBoxes = 0;
    // The truth drawn wide underneath: where the estimates agree with it they
    // cover it, and it shows as a white edge -- or alone, where they do not.
    kvid::Series spTrue{{}, {}, cv::Scalar(255, 255, 255), "truth", 6}, spVio{{}, {}, cv::Scalar(255, 220, 60), "VIO"},
        spEkf{{}, {}, cv::Scalar(60, 160, 255), "FC EKF"};
    kvid::Series erVio{{}, {}, cv::Scalar(255, 220, 60), "VIO"}, erEkf{{}, {}, cv::Scalar(60, 160, 255),
                                                                                 o.bellyVio ? "FC EKF (on the belly VIO)" : o.sitl.vio ? "FC EKF (on the stereo VIO)" : "FC EKF (GNSS)"};
    // What the FC flies on, and so what its error is the error of.
    const char* const fcOn = o.bellyVio ? "FC (no GPS)" : o.sitl.vio ? "FC (stereo VIO, no GPS)" : "GNSS";
    std::deque<cv::Point3d> truthHist;          // (t, e, n) for the true velocity
    double vioT0 = -1, flownM = 0, vioErrNow = -1, ekfErrNow = -1, trueSp = 0, vioSp = 0, ekfSp = 0;
    double ekfD0 = 0, brakeSeenS = 0, brakeNearest = -1;
    bool armedSeen = false;
    cv::Point2f lastTrue(0, 0);
    bool haveLastTrue = false;
    double msTick = 0, msDown = 0, msFrame = 0, msChase = 0, msFpv = 0; long nTick = 0, nDown = 0, nFrame = 0;
    auto composeFrame = [&](double simT) {
        const double tf0 = nowS();
        vsnap = kshow::ShowSnap::of(f, haveSnap ? &vsnap : nullptr);
        haveSnap = true;
        vview.update(vsnap);
        cv::Mat fr(1080, 1920, CV_8UC3, cv::Scalar(18, 20, 22));
        auto put = [&](const cv::Mat& m, int x, int y) {
            if (!m.empty()) m.copyTo(fr(cv::Rect(x, y, m.cols, m.rows)));
        };
        auto cap = [&](const std::string& t, int x, int y) {
            cv::putText(fr, t, {x + 8, y + 20}, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
            cv::putText(fr, t, {x + 8, y + 20}, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(240, 240, 240), 1, cv::LINE_AA);
        };
        // While the FC flies it (on the pad, and the landing) the mission's own
        // state is a stale SCAN: say whose hands the aircraft is in instead.
        if (o.dock && touchedDown) vsnap.phase = "DOCKED  on the pad, motors off";
        else if (o.dock && landStarted) vsnap.phase = "LAND  the flight controller's precision landing";
        else if (o.dock && !liftedOff) vsnap.phase = "ON THE PAD  the flight controller arms and lifts";
        else if (o.dock && f.script() && vsnap.phase == "SCAN") vsnap.phase = "HOLD  over the dock";
        else if (vsnap.phase == "BRAKE") vsnap.phase = "BRAKE  something in the way: stop until it is clear";
        else if (vsnap.phase == "DIRECT") vsnap.phase = "DIRECT  the planned route, the depth brake on";
        {
            const double tc = nowS();
            put(vview.chase(vsnap, 1280, 720), 0, 0);
            if (twoLooks) {
                bview.update(vsnap);
                chaseB = bview.chase(vsnap, 1280, 720);
            }
            msChase += 1000.0 * (nowS() - tc);
        }
        const sim::CamPose& tp = f.truth();
        const float h = tp.u - f.floorZ() - 0.15f;
        const double tNow = simT - simStart;
        // THE STATUS.
        {
            cv::Mat hud(200, 640, CV_8UC3, cv::Scalar(26, 30, 34));
            auto line = [&](const std::string& t, int y, double k, cv::Scalar c, int th = 1) {
                cv::putText(hud, t, {14, y}, cv::FONT_HERSHEY_SIMPLEX, k, c, th, cv::LINE_AA);
            };
            const bool braking = f.phase() == "BRAKE";
            line(dockPhase, 38, 0.95, braking ? cv::Scalar(80, 80, 255) : cv::Scalar(120, 255, 140), 2);
            char b[220];
            const uint32_t m = plant->fc().copterMode();
            const char* mode = m == mav::COPTER_GUIDED ? "GUIDED" : m == mav::COPTER_LAND ? "LAND" : m == mav::COPTER_RTL ? "RTL" : "--";
            std::snprintf(b, sizeof b, "t %5.1f s   height %4.1f m   flown %5.1f m   FC %s", tNow, double(h), flownM, mode);
            line(b, 70, 0.52, cv::Scalar(230, 230, 230));
            std::snprintf(b, sizeof b, "speed  truth %4.2f   VIO %4.2f   FC EKF %4.2f m/s", trueSp, vioSp, ekfSp);
            line(b, 96, 0.52, cv::Scalar(230, 230, 230));
            if (vioErrNow >= 0)
                std::snprintf(b, sizeof b, "%s off by %.2f m (%.1f %% of %.0f m)   %s off by %.2f m",
                              o.sitl.vio ? "belly VIO" : "VIO", vioErrNow,
                              flownM > 1 ? 100.0 * vioErrNow / flownM : 0.0, flownM, fcOn, std::max(0.0, ekfErrNow));
            else
                std::snprintf(b, sizeof b, o.sitl.vio ? "no GPS: the FC flies on the VIO" : "VIO starts at liftoff   GNSS drift %.1f m", gnssNow);
            if (vioOnMarker)
                std::snprintf(b, sizeof b, "VIO anchored on the pad's marker   %s off by %.2f m", fcOn, std::max(0.0, ekfErrNow));
            line(b, 122, 0.52, cv::Scalar(255, 220, 60));
            std::snprintf(b, sizeof b, "VIO inliers %d   height %.2f m (%s)   ATR %zu", dvio.inliers(), dvio.heightUsed(),
                          dvio.rangefinderGated() ? "EKF: rangefinder sees a car" : "rangefinder", fwdDets.size());
            line(b, 148, 0.52, cv::Scalar(230, 230, 230));
            if (intruder.armed() && intruder.present() && brakeNearest >= 0)
                std::snprintf(b, sizeof b, "INTRUDER %s   in the track %.1f m ahead", intruder.phaseName(), brakeNearest);
            else if (intruder.armed() && intruder.present())
                std::snprintf(b, sizeof b, "INTRUDER %s", intruder.phaseName());
            else if (landStarted || touchedDown)
                std::snprintf(b, sizeof b, "LANDING_TARGET sent %ld   %s", targetsSent, plndText.c_str());
            else
                std::snprintf(b, sizeof b, "%s", landmark.status().c_str());
            line(b, 174, 0.52, intruder.present() ? cv::Scalar(80, 80, 255) : cv::Scalar(255, 120, 255));
            line("ArduPilot SITL | kestrel onboard stack | " + o.fp.world + " seed " + std::to_string(o.fp.seed), 194,
                 0.4, cv::Scalar(140, 140, 140));
            put(hud, 1280, 0);
        }
        // SPEED and DRIFT against the truth.
        {
            const double t1 = std::max(40.0, tNow), t0 = t1 - 40.0;
            double top = 2.0;
            for (float v : spTrue.v) top = std::max(top, double(v) + 0.5);
            put(kvid::plotPanel(640, 260, "SPEED, last 40 s", {spTrue, spEkf, spVio}, t0, t1, 0.0, std::ceil(top), "m/s"),
                1280, 200);
            double etop = 1.0;
            for (float v : erVio.v) etop = std::max(etop, double(v) * 1.15);
            for (float v : erEkf.v) etop = std::max(etop, double(v) * 1.15);
            put(kvid::plotPanel(640, 260, "POSITION ERROR vs truth", {erEkf, erVio}, 0.0, std::max(30.0, tNow), 0.0,
                                std::ceil(etop * 2) / 2, "m"),
                1280, 460);
        }
        // THE BOTTOM ROW: downward camera, forward camera + ATR, voxel map, dock.
        put(down.annotated(), 0, 720);
        cap("DOWNWARD CAMERA  yellow: VIO tracks  magenta: the pad", 0, 720);
        if (!fwd.empty()) {
            cv::Mat im = fwd.clone();
            for (const katr::Detection& d : fwdDets) {
                cv::rectangle(im, d.box, cv::Scalar(0, 230, 255), 2, cv::LINE_AA);
                char t[32]; std::snprintf(t, sizeof t, "vehicle %.2f", double(d.score));
                cv::putText(im, t, {d.box.x, std::max(12, d.box.y - 4)}, cv::FONT_HERSHEY_SIMPLEX, 0.42, {0, 0, 0}, 3, cv::LINE_AA);
                cv::putText(im, t, {d.box.x, std::max(12, d.box.y - 4)}, cv::FONT_HERSHEY_SIMPLEX, 0.42, {0, 230, 255}, 1, cv::LINE_AA);
            }
            if (lmkShow) landmark.draw(im);
            put(im, 480, 720);
            cap("FORWARD RGB  yellow: ATR (HOG+SVM, sim-trained)  magenta: landmark", 480, 720);
        }
        {
            const double tc = nowS();
            put(vview.fpv(vsnap, 480, 360), 1120, 720);
            msFpv += 1000.0 * (nowS() - tc);
        }
        {
            kvid::DockMarks dm;
            dm.trueE = tp.e - f.spawnE();
            dm.trueN = tp.n - f.spawnN();
            dm.height = h;
            dm.rotorR = rotorR;
            if (o.sitl.vio) dm.fcLabel = "FC (no GPS)";
            dm.halfM = o.fp.dockHalfM;
            double ce, cn;
            if (down.aircraftFromPad(tp, std::max(0.1f, dm.height + 0.07f), ce, cn)) { dm.camOk = true; dm.camE = ce; dm.camN = cn; }
            FcTelemetry tel;
            plant->fc().poll(tel);
            if (tel.localValid) { dm.gnssOk = true; dm.gnssE = tel.localE; dm.gnssN = tel.localN; }
            dm.status = dockLanding ? "precision landing: camera -> PLND" : "";
            put(kvid::dockPanel(320, dm), 1600, 740);
        }
        msFrame += 1000.0 * (nowS() - tf0); ++nFrame;
        return fr;
    };
    while (true) {
        const double t0 = nowS();
        f.tick();
        const double tickS = nowS() - t0;
        msTick += 1000.0 * tickS; ++nTick;
        if (o.sitl.oa && f.legs().size() > oaLegsSeen) {
            oaLegsSeen = f.legs().size();
            plant->oaLeg(f.legs().back().bearingDeg);
        }
        // Only ticks that did the work count: before SITL's clock is known
        // the module does not run, and 2 ms ticks set SITL to x1 just before
        // the first real frame (and the SLAM's vocabulary load) arrived.
        // (The cost the lockstep paces on is taken below, after everything this
        // tick does -- the video and the downward camera too: counted from the
        // flight tick alone, SITL ran ahead of a filming loop and the
        // companion's control fell behind the airframe.)
        if (plant->stage() == SitlPlant::Stage::FAILED) {
            std::fprintf(stderr, "[sitl] %s\n", plant->failure().c_str());
            return 3;
        }
        if ((o.dock || vid.isOpen()) && plant->timeS() >= 0.0 && plant->stage() != SitlPlant::Stage::LINK) {
            const double simT = plant->timeS();
            if (simStart < 0) simStart = simT;
            const sim::CamPose& tp = f.truth();
            const float h = tp.u - f.floorZ() - 0.15f;
            const MavlinkBackend::SimTruth& tru = plant->fc().simTruth();
            if (!lat0Set && tru.valid) { lat0 = tru.latDeg; lat0Set = true; }
            const uint32_t mode = plant->fc().copterMode();
            FcTelemetry tel;
            plant->fc().poll(tel);
            if (plant->fc().fcTextCount() != fcTextSeen) {
                fcTextSeen = plant->fc().fcTextCount();
                if (plant->fc().fcText().find("PrecLand") != std::string::npos) plndText = plant->fc().fcText();
            }
            if (plant->stage() == SitlPlant::Stage::FLYING && flyT0 < 0) flyT0 = simT;
            if (h > 1.0f) liftedOff = true;
            dockLanding = o.dock && mode == mav::COPTER_LAND && tel.armed;
            if (dockLanding && !landStarted) {
                landStarted = true;
                std::printf("[sitl] t=%.1f s  LAND over the dock, %.2f m from the pad's centre: precision landing\n",
                            simT - simStart, std::hypot(tp.e - f.spawnE(), tp.n - f.spawnN()));
            }
            // GNSS DRIFT: ramped in over the first minute of flight, then held.
            if (o.gpsError > 0.f && !o.sitl.vio && flyT0 >= 0 && lat0Set && simT - lastGlitchT >= 1.0) {
                lastGlitchT = simT;
                const double k = std::min(1.0, (simT - flyT0) / 60.0);
                gnssNow = k * o.gpsError;
                const double brg = 2.4 + 0.7 * double(o.fp.seed % 7);
                plant->fc().setParam("SIM_GPS1_GLTCH_X", float(gnssNow * std::cos(brg) / 111319.49));
                plant->fc().setParam("SIM_GPS1_GLTCH_Y",
                                     float(gnssNow * std::sin(brg) / (111319.49 * std::cos(lat0 * 3.14159265 / 180))));
            }
            // WHERE IN THE SORTIE.
            if (wpIdx < patrolWps.size() &&
                std::hypot(tp.e - patrolWps[wpIdx].x, tp.n - patrolWps[wpIdx].y) < 2.0)
                ++wpIdx;
            if (touchedDown) dockPhase = rimContact ? "HIT THE RIM" : "DOCKED";
            else if (landStarted) dockPhase = "PRECISION LANDING";
            else if (!liftedOff || (wpIdx == 0 && std::hypot(tp.e - f.spawnE(), tp.n - f.spawnN()) < 1.5))
                dockPhase = !liftedOff ? "ON THE PAD: lid open"
                            : landmark.phase() == kvid::Landmark::LEARNING ? "LEARNING the home landmark"
                                                                            : "LIFTOFF: out of the box";
            else if (f.phase() == "BRAKE")
                dockPhase = "BRAKE: something in the way";
            else if (wpIdx < patrolWps.size())
                dockPhase = std::string(o.tour ? "TOUR  turn " : "PATROL  waypoint ") + std::to_string(wpIdx + 1) +
                            " of " + std::to_string(patrolWps.size());
            else
                dockPhase = "RETURN TO THE DOCK";
            // THE INTRUDER, written into the true world every pass.
            if (intruder.armed()) intruder.update(f.worldMut(), simT, tp);
            if (tel.armed && !armedSeen) {
                // The EKF's height is reckoned from here (DownVio's height
                // prior; its rangefinder learns the ground under it).
                armedSeen = true;
                ekfD0 = tel.localValid ? tel.localD : 0.0;
            }
            {
                const MavlinkBackend::SimTruth& st = plant->fc().simTruth();
                if (st.valid && st.count != imuCount) {
                    imuCount = st.count;
                    if (imuT >= 0 && simT - imuT > 1e-3) {
                        const double dt = simT - imuT;
                        dvio.imuAccel((double(st.vE) - imuVE) / dt, (double(st.vN) - imuVN) / dt, simT);
                    }
                    if (imuT < 0 || simT - imuT > 1e-3) { imuT = simT; imuVE = st.vE; imuVN = st.vN; }
                }
            }
            // THE DOWNWARD CAMERA, 10 Hz: the VIO front end always, the pad's
            // marker -> LANDING_TARGET while landing.
            if ((dockLanding || vid.isOpen() || o.bellyVio || o.dock) && simT >= nextDownT) {
                nextDownT = simT + 0.1;
                const double td0 = nowS();
                if (tourReal) {
                    const MavlinkBackend::SimTruth& tr = plant->fc().simTruth();
                    const float k = float(180.0 / CV_PI);
                    down.setMotion(tr.vE, tr.vN, -tr.vD, tr.gyroRadS[0] * k, tr.gyroRadS[1] * k, tr.gyroRadS[2] * k, simT);
                }
                down.render(f.world(), tp, f.floorZ(), f.spawnE(), f.spawnN(), unsigned(simT * 10.0));
                down.track();
                down.findPad();
                if (dockLanding && down.haveFix() &&
                    plant->fc().sendLandingTarget(down.angleX(), down.angleY(), down.fix().distM))
                    ++targetsSent;
                // THE DOWNWARD VIO: from liftoff, until it is down again.
                const double ekfH = tel.localValid ? -(tel.localD - ekfD0) : double(h);
                // ANCHORED ON THE PAD'S MARKER as it leaves: over the dock the
                // downward camera knows exactly where the aircraft is (cm), and
                // the box below breaks the flat-ground depth (walls 0.45 m up),
                // so the VIO is restarted from the marker's fix every frame it
                // has one on the way out, and runs free from there.
                bool anchored = false;
                if (liftedOff && wpIdx == 0 && !landStarted && down.haveFix()) {
                    double ce, cn;
                    if (down.aircraftFromPad(tp, std::max(0.1f, h + 0.07f), ce, cn)) {
                        sim::CamPose a = tp;
                        a.e = float(f.spawnE() + ce); a.n = float(f.spawnN() + cn);
                        dvio.reset(a, ekfH, f.world());
                        anchored = true;
                        if (vioT0 < 0) vioT0 = simT;
                    }
                }
                vioOnMarker = anchored;
                if (liftedOff && !dvio.started()) { dvio.reset(tp, ekfH, f.world()); vioT0 = simT; }
                if (dvio.started() && !touchedDown && !anchored) dvio.step(down, tp, ekfH, f.world(), simT);
                if (o.bellyVio) {
                    // On the pad: at home, still. In the air: the VIO, plus what
                    // the dock's marker has said since it came back into view.
                    double me, mn;
                    if (anchored) { fixE = fixN = 0; }
                    else if (dvio.started() && down.haveFix() &&
                             down.aircraftFromPad(tp, float(std::max(0.3, dvio.rangefinder())), me, mn)) {
                        const double wE = f.spawnE() + me - dvio.e() - fixE, wN = f.spawnN() + mn - dvio.n() - fixN;
                        const double w = std::hypot(wE, wN), k = w > 0.1 ? 0.1 / w : 1.0;   // 1 m/s at 10 Hz
                        if (fixErr0 < 0) {
                            fixErr0 = w;
                            std::printf("[sitl] t=%.1f s  THE DOCK'S MARKER IN VIEW: the estimate was %.2f m off home\n",
                                        simT - simStart, w);
                        }
                        fixE += k * wE; fixN += k * wN;
                    }
                    VisionOdom v;
                    v.rollDeg = tel.rollDeg; v.pitchDeg = tel.pitchDeg; v.yawDeg = tel.yawDeg;
                    v.quality = 80;
                    bool send = true;
                    if (dvio.started() && !touchedDown) {
                        send = dvio.valid() || anchored;
                        v.e = float(dvio.e() + fixE - f.spawnE()); v.n = float(dvio.n() + fixN - f.spawnN());
                        v.u = float(ekfH);
                        v.ve = float(dvio.ve()); v.vn = float(dvio.vn());
                    }
                    if (send) { plant->vision(v); ++odomSent; }
                    const bool wants = f.scriptEnded() && !(f.script() && f.script()->failed()) && !touchedDown;
                    // Seen once since the script came home: the landing has it, and a
                    // frame without it low over the pad is not a box to look for.
                    if (wants && down.haveFix()) hsSeen = true;
                    hsUnseen = wants && !hsSeen ? hsUnseen + 1 : 0;
                    if (o.homeSearch && dvio.started() && !touchedDown &&
                        (homing.steering() || !wants || (hsUnseen >= 5 && h > 1.5f))) {
                        using FM = nav::HomeSearch::FcMode;
                        nav::HomeSearch::In hi;
                        hi.t = simT;
                        hi.fc = !homing.steering() ? (wants ? FM::MISSION : FM::OTHER)
                              : mode == mav::COPTER_GUIDED ? FM::GUIDED : mode == mav::COPTER_ALT_HOLD ? FM::ALT_HOLD
                              : mode == mav::COPTER_LAND ? FM::LAND : FM::OTHER;
                        hi.airborne = liftedOff;
                        hi.e = dvio.e() - f.spawnE(); hi.n = dvio.n() - f.spawnN(); hi.up = ekfH;
                        hi.speed = std::hypot(double(tel.localVn), double(tel.localVe));
                        hi.valid = dvio.valid();
                        // The script's own word is that it is home.
                        hi.fcHomeM = wants ? 0.0 : 1e9;
                        double mkE = 0, mkN = 0;
                        hi.marker = down.haveFix() &&
                                    down.aircraftFromPad(tp, float(std::max(0.3, dvio.rangefinder())), mkE, mkN);
                        hi.markerE = mkE; hi.markerN = mkN;
                        const bool was = homing.steering();
                        const nav::HomeSearch::Out hs = homing.step(hi);
                        if (!was && homing.steering()) hsYaw = tel.yawDeg * CV_PI / 180.0;
                        if (!hs.say.empty())
                            std::printf("[sitl] t=%.1f s  HOME SEARCH: %s (truly %.1f E %.1f N of the box, %.1f m up)\n",
                                        simT - simStart, hs.say.c_str(), tp.e - f.spawnE(), tp.n - f.spawnN(), double(h));
                        if (hs.mode != nav::HomeSearch::Mode::NONE && simT - hsSendT >= 0.3) {
                            hsSendT = simT;
                            plant->fc().setMode(hs.mode == nav::HomeSearch::Mode::GUIDED ? FcMode::OFFBOARD
                                              : hs.mode == nav::HomeSearch::Mode::LAND ? FcMode::LAND : FcMode::ALT_HOLD);
                        }
                        if (homing.phase() == nav::HomeSearch::Phase::BLIND) {
                            ControlCmd hc;
                            hc.valid = true;
                            plant->fc().sendControl(hc);
                        }
                        const double wE = homing.e(hi), wN = homing.n(hi);
                        const double k = hsShiftT < 0 || hi.marker ? 1.0 : std::min(1.0, simT - hsShiftT);
                        hsShiftE += k * ((tel.localE - wE) - hsShiftE); hsShiftN += k * ((tel.localN - wN) - hsShiftN);
                        hsShiftT = simT;
                        if (hs.target && hi.fc == FM::GUIDED && simT - hsSendT >= 0.4) {
                            hsSendT = simT;
                            plant->fc().sendPositionLocal(float(hs.n + hsShiftN), float(hs.e + hsShiftE),
                                                          float(ekfD0 - hs.up), float(hsYaw));
                        }
                        if (homing.steering() && homing.phase() != nav::HomeSearch::Phase::LAND) landStarted = false;
                    }
                }
                msDown += 1000.0 * (nowS() - td0); ++nDown;
                // THE FORWARD RGB CAMERA, the ATR on it, and the landmark.
                if (vid.isOpen()) {
                    fwd = sim::renderFootage(f.world(), tp, katr::kCamW, katr::kCamH, katr::kCamHfov, 60.f,
                                             f.floorZ() + 0.3f, sim::materialStyle());
                    // Not from inside the box: below the walls' top the camera sees
                    // only the wall, and a box-shaped grey wall is what the ATR
                    // calls a vehicle when there is nothing else in view.
                    const bool outOfBox = liftedOff && h > 1.5f;
                    fwdDets = atr.ready() && outOfBox ? atr.detect(fwd, 0.5f) : std::vector<katr::Detection>{};
                    ++atrFrames; atrBoxes += long(fwdDets.size());
                    const double dHome = std::hypot(tp.e - f.spawnE(), tp.n - f.spawnN());
                    const bool outbound = liftedOff && wpIdx == 0 && dHome < 12.0;
                    // Searched for from where it was learned -- over the dock -- so
                    // a car on the way in is not mistaken for it.
                    const bool inbound = liftedOff && wpIdx >= patrolWps.size() && !patrolWps.empty() && dHome < 4.0;
                    if (outOfBox && !landStarted) landmark.step(fwd, fwdDets, simT, outbound, inbound, tp.yawDeg);
                    lmkShow = outOfBox && !landStarted;
                }
                // THE RECORD.
                const double tRel = simT - simStart;
                truthHist.push_back({simT, tp.e, tp.n});
                while (truthHist.size() > 2 && truthHist.front().x < simT - 0.5) truthHist.pop_front();
                const double tdt = truthHist.back().x - truthHist.front().x;
                trueSp = tdt > 1e-3 ? std::hypot(truthHist.back().y - truthHist.front().y,
                                                 truthHist.back().z - truthHist.front().z) / tdt : 0.0;
                ekfSp = tel.localValid ? std::hypot(tel.localVn, tel.localVe) : 0.0;
                vioSp = dvio.started() ? std::hypot(dvio.ve(), dvio.vn()) : 0.0;
                if (haveLastTrue && liftedOff) flownM += std::hypot(tp.e - lastTrue.x, tp.n - lastTrue.y);
                lastTrue = {tp.e, tp.n}; haveLastTrue = true;
                spTrue.t.push_back(float(tRel)); spTrue.v.push_back(float(trueSp));
                spEkf.t.push_back(float(tRel)); spEkf.v.push_back(float(ekfSp));
                if (dvio.started()) { spVio.t.push_back(float(tRel)); spVio.v.push_back(float(vioSp)); }
                if (dvio.started() && !touchedDown) {
                    vioErrNow = std::hypot(dvio.e() - tp.e, dvio.n() - tp.n);
                    erVio.t.push_back(float(tRel)); erVio.v.push_back(float(vioErrNow));
                }
                if (tel.localValid && liftedOff) {
                    ekfErrNow = std::hypot(tel.localE - (tp.e - f.spawnE()), tel.localN - (tp.n - f.spawnN()));
                    erEkf.t.push_back(float(tRel)); erEkf.v.push_back(float(ekfErrNow));
                }
                // The nearest return in the corridor ahead (the brake's view).
                brakeNearest = -1;
                const WorldState ws = f.state();
                if (ws.voxProxN > 0)
                    for (int i = 0; i < ws.voxProxN && i < WorldState::kProxBins; ++i) {
                        const float d = ws.voxProx[i];
                        if (!(d > 0.f)) continue;
                        const double rel = std::remainder(i * 360.0 / ws.voxProxN, 360.0) * 3.14159265 / 180;
                        const double along = d * std::cos(rel), across = std::fabs(d * std::sin(rel));
                        if (along > 0 && along < 8.0 && across < 0.8 && (brakeNearest < 0 || along < brakeNearest))
                            brakeNearest = along;
                    }
                if (f.phase() == "BRAKE") brakeSeenS += 0.1;
            }
            // THE BOX, judged on the truth: the rotors' disc against the walls
            // below their top.
            if (o.dock && !touchedDown) {
                const double dx = tp.e - f.spawnE(), dy = tp.n - f.spawnN();
                const double a = o.fp.dockHalfM, w = std::max(0.125, double(f.world().cell()));
                auto rect = [](double x, double y, double x0, double x1, double y0, double y1) {
                    return std::hypot(std::max({x0 - x, 0.0, x - x1}), std::max({y0 - y, 0.0, y - y1}));
                };
                const double dmin = std::min({rect(dx, dy, -(a + w), a + w, a, a + w), rect(dx, dy, -(a + w), a + w, -(a + w), -a),
                                              rect(dx, dy, a, a + w, -a, a), rect(dx, dy, -(a + w), -a, -a, a)});
                if (h + 0.08f < o.fp.dockWallM) {
                    if (landStarted) minRimClear = std::min(minRimClear, dmin - rotorR);
                    if (dmin < rotorR && liftedOff && !rimContact) {
                        rimContact = true;
                        std::printf("[sitl] t=%.1f s  CONTACT WITH THE DOCK'S RIM at %.2f m up\n", simT - simStart, double(h));
                    }
                }
                if (landStarted && !tel.armed && !touchedDown) {
                    touchedDown = true;
                    tdE = dx; tdN = dy; tdYaw = tp.yawDeg;
                    std::printf("[sitl] t=%.1f s  TOUCHDOWN in the dock: %.2f m from the pad's centre\n", simT - simStart,
                                std::hypot(dx, dy));
                }
            }
            if (vid.isOpen() && simT >= nextVideoT) {
                nextVideoT = simT + 0.1;
                // THE WAIT ON THE PAD is the FC's EKF and arming checks, half
                // a minute of a motionless box: not filmed at all. The film
                // opens on it as it arms, held for 2 s.
                if (tel.armed || liftedOff) {
                    const cv::Mat fr = composeFrame(simT);
                    if (!padShown && !liftedOff)
                        for (int i = 0; i < 20; ++i) addFrame(fr, chaseB);
                    padShown = true;
                    addFrame(fr, chaseB);
                }
            }
        }
        const kshow::FlightStats& st = f.stats();
        if ((o.fp.vio || o.fp.slam) && !vioAnchored && f.state().vioValid) {
            // The VIO's origin, in the world: where the camera was at its
            // first valid pose (it estimates from there, North-up).
            const WorldState w = f.state();
            vioE0 = f.truth().e - w.vioPe; vioN0 = f.truth().n - w.vioPn;
            vioAnchored = true;
        }
        // Both estimates against the truth, as metres of horizontal error.
        float vioErr = -1.f, ekfErr = -1.f;
        if (vioAnchored) {
            const WorldState w = f.state();
            vioErr = std::hypot(vioE0 + w.vioPe - f.truth().e, vioN0 + w.vioPn - f.truth().n);
        }
        {
            FcTelemetry tel;
            plant->fc().poll(tel);
            if (tel.localValid)            // the EKF's NED, from the origin = SITL's start
                ekfErr = std::hypot(tel.localE - (f.truth().e - f.spawnE()),
                                    tel.localN - (f.truth().n - f.spawnN()));
        }
        if (plant->stage() == SitlPlant::Stage::FLYING) {
            ++ticks;
            tickSum += tickS; tickMax = std::max(tickMax, tickS);
            if (vioErr >= 0.f) vioErrMax = std::max(vioErrMax, vioErr);
            if (ekfErr >= 0.f) ekfErrMax = std::max(ekfErrMax, ekfErr);
            // How long the EKF goes unfed in a healthy flight: what the limit
            // on it (PositionHealth's FC_STARVED) is set by.
            if (!faultOn) starvedMax = std::max(starvedMax, f.state().fcEkfStarvedS);
            const std::string ph = f.state().missionPhase;
            if (ph == "THINK" || ph == "SCAN") {
                const MavlinkBackend::SimTruth& tr = plant->fc().simTruth();
                holdSq += double(tr.vN) * tr.vN + double(tr.vE) * tr.vE;
                ++holdN;
            }
            // THE FAULT: on, off, and what the aircraft does about it.
            if (!o.fault.empty()) {
                // MID-LEG, NOT BETWEEN LEGS: a fault that lands while the
                // aircraft hovers in THINK tests nothing (the first link-stall
                // pass "passed" that way). So it waits, from faultAt, for the
                // aircraft to be moving -- up to 30 s, then it goes in anyway.
                // Except the gust, which is a test of HOLDING: it waits for the
                // aircraft to be still (under 0.2 m/s), and hits it there.
                const MavlinkBackend::SimTruth& tr0 = plant->fc().simTruth();
                const float v0 = std::hypot(tr0.vN, tr0.vE);
                const bool still = o.faultWhen.empty() ? o.fault == "gust" : o.faultWhen == "still";
                // STILL MEANS AT A VANTAGE, not merely slow: under 0.2 m/s is
                // also the first instant of a leg committed BEFORE the fault,
                // and flying that leg is the accepted behaviour (as mid-leg) --
                // CI struck there once and read the leg as "moving again".
                const std::string ph = f.state().missionPhase;
                const bool vantage = ph.rfind("THINK", 0) == 0 || ph.rfind("SCAN", 0) == 0 || ph.rfind("SETTLE", 0) == 0;
                const bool ready = still ? (v0 < 0.2f && vantage) : v0 > 0.5f;
                if (!faultOn && st.timeS >= o.faultAt && (ready || st.timeS >= o.faultAt + 30.f)) {
                    setFault(true);
                    faultOn = true;
                    faultT0 = st.timeS;
                    faultE0 = f.truth().e; faultN0 = f.truth().n;
                    legsAtFault = f.legs().size();
                    std::printf("[sitl] t=%.1f s  FAULT %s injected at %.2f m/s\n", double(st.timeS),
                                o.fault.c_str(), double(v0));
                }
                // WHAT THE FC'S ESTIMATOR SAYS while the fault is on, once a second:
                // the mission's only window on a fault it cannot see itself
                // (vision that stops reaching the FC).
                if (faultOn && st.timeS - lastEkfLogT >= 1.0 && st.timeS - faultT0 <= o.faultLimit + 2.0) {
                    lastEkfLogT = st.timeS;
                    float vv = 0, pv = 0;
                    uint16_t fl = 0;
                    if (plant->fcEkf(vv, pv, fl))
                        std::printf("[sitl] t=%.1f s  FC EKF: vel var %.2f, pos var %.2f, flags 0x%03x, unfed %.1f s, phase %s\n",
                                    double(st.timeS), double(vv), double(pv), unsigned(fl), double(f.state().fcEkfStarvedS),
                                    f.state().missionPhase.c_str());
                }
                if (faultOn && !faultCleared && (o.fault == "link-stall" || o.fault == "gust") &&
                    st.timeS >= faultT0 + o.faultFor) {
                    setFault(false);
                    faultCleared = true;
                    std::printf("[sitl] t=%.1f s  FAULT %s cleared\n", double(st.timeS), o.fault.c_str());
                }
                // A STILL AIRCRAFT MUST STAY STILL while the fault lasts: one
                // that hovers through THINK and then flies the next leg on a dead
                // camera was not made safe, it was between legs. (LAND and RTL
                // move under the FC's own failsafe; that is the point of them.)
                const bool lasting = o.fault != "link-stall" && o.fault != "gust";
                if (faultOn && safeT >= 0 && safeHow == "holding still" && lasting && movedAgainT < 0) {
                    const MavlinkBackend::SimTruth& tr = plant->fc().simTruth();
                    const float hs = std::hypot(tr.vN, tr.vE);
                    // Only a leg COMMITTED AFTER THE FAULT counts: one committed
                    // while the camera (or the estimate) was still good is
                    // flown out, as mid-leg; CI's fallback injection once struck
                    // at the first instant of such a leg and read it as "moving
                    // again".
                    if (plant->fc().copterMode() == mav::COPTER_GUIDED && hs > 0.5f && f.legs().size() > legsAtFault) {
                        movedAgainT = st.timeS;
                        movedAgainV = hs;
                        std::printf("[sitl] t=%.1f s  MOVING AGAIN at %.2f m/s with the fault still there\n",
                                    double(st.timeS), double(hs));
                    }
                }
                // A GUST IS RIDDEN OUT, NOT STOPPED FOR: nothing on board can
                // tell it from a commanded move, and the mission rightly flies
                // on through it. So the test is that it is not BLOWN AWAY --
                // its velocity never more than kGustMax from any it was told to
                // fly in the last 2 s, while it blows and for 5 s after -- and
                // touches nothing. (It was the speed itself, of which a leg asks
                // for 1 m/s: a leg begun in the gust was 1.47 and passed, 1.54
                // and failed.) (Judged on "holding still"
                // it passed or failed on whether a THINK happened to fall in
                // the window.)
                if (faultOn && o.fault == "gust" && safeT < 0) {
                    const MavlinkBackend::SimTruth& tr = plant->fc().simTruth();
                    const double y = double(f.truth().yawDeg) * 0.017453292519943295, fw = double(plant->fc().askedFwd()), rt = double(plant->fc().askedRight());
                    asked.push_back({double(st.timeS), fw * std::cos(y) - rt * std::sin(y), fw * std::sin(y) + rt * std::cos(y)});
                    while (asked.front()[0] < double(st.timeS) - 2.0) asked.pop_front();
                    // (ArduPilot flying the legs itself is told a place, not a velocity: the speed, then.)
                    double off = o.sitl.oa ? std::hypot(double(tr.vN), double(tr.vE)) : 1e9;
                    for (const auto& a : asked) off = std::min(off, std::hypot(double(tr.vN) - a[1], double(tr.vE) - a[2]));
                    worstSpeed = std::max(worstSpeed, float(off));
                    gustTop = std::max(gustTop, std::hypot(tr.vN, tr.vE));
                    if (st.timeS >= faultT0 + o.faultFor + 5.0) {
                        safeT = 0;
                        safeHow = worstSpeed <= kGustMax ? "rode it out" : "BLOWN AWAY";
                        std::printf("[sitl] t=%.1f s  gust over: at most %.2f m/s off what it was told to fly (limit %.1f), %.2f m/s in all\n",
                                    double(st.timeS), double(worstSpeed), double(kGustMax), double(gustTop));
                    }
                }
                if (faultOn && f.truth().u - f.floorZ() > 0.3f)
                    driftM = std::max(driftM, std::hypot(double(f.truth().e) - faultE0, double(f.truth().n) - faultN0));
                // A GPS ONLY LOGGED, LOST: the right reaction is none. The FC
                // never navigated on it (kestrel_gpslog.parm), so anything that
                // changes -- a LAND, an RTL, a hold, the mission stopping -- is
                // the companion or the FC mistaking a log for a sensor.
                if (faultOn && o.fault == "gps-log-lost" && reactedHow.empty()) {
                    FcTelemetry tel;
                    plant->fc().poll(tel);
                    const uint32_t m = plant->fc().copterMode();
                    const std::string ph = f.state().missionPhase;
                    if (!tel.armed) reactedHow = "disarmed";
                    else if (m != mav::COPTER_GUIDED) reactedHow = "the FC left GUIDED (mode " + std::to_string(m) + ")";
                    else if (ph.find("gnss") != std::string::npos) reactedHow = "the mission stopped: " + ph;
                    if (!reactedHow.empty())
                        std::printf("[sitl] t=%.1f s  REACTED to a GPS it does not fly on: %s\n", double(st.timeS),
                                    reactedHow.c_str());
                }
                if (faultOn && o.fault != "gust" && o.fault != "gps-log-lost" && safeT < 0) {
                    const MavlinkBackend::SimTruth& tr = plant->fc().simTruth();
                    const float hs = std::hypot(tr.vN, tr.vE);
                    worstSpeed = std::max(worstSpeed, hs);
                    FcTelemetry tel;
                    plant->fc().poll(tel);
                    const uint32_t m = plant->fc().copterMode();
                    std::string how;
                    if (!tel.armed) how = "disarmed";
                    else if (m == mav::COPTER_LAND) how = "LAND";
                    else if (m == mav::COPTER_RTL || m == mav::COPTER_SMART_RTL) how = "RTL";
                    else if (m == mav::COPTER_BRAKE) how = "BRAKE";
                    if (hs < 0.3f) { if (stillSince < 0) stillSince = st.timeS; }
                    else stillSince = -1;
                    // VISION THAT SILENTLY STOPS REACHING THE FC is a fault the
                    // companion cannot see: its own VIO is fine, and ArduPilot's
                    // EKF_STATUS stays healthy for ~7 s (measured). Only the FC's
                    // failsafe knows; hovering first is timing luck, so for this
                    // fault the safe state is that failsafe (LAND / RTL /
                    // disarmed), not holding still.
                    // GPS LOST likewise: "still" on an estimate with no position
                    // source is drift under 0.3 m/s -- 3.5-6 m of it before the
                    // FC's failsafe landed, into a wall 2 runs in 7.
                    if (how.empty() && stillSince >= 0 && st.timeS - stillSince >= 2.0 && o.fault != "vio-lost" &&
                        o.fault != "gps-lost")
                        how = "holding still";
                    if (!how.empty()) {
                        safeT = (how == "holding still" ? stillSince : st.timeS) - faultT0;
                        safeHow = how;
                        std::printf("[sitl] t=%.1f s  SAFE %.1f s after the fault: %s\n", double(st.timeS),
                                    safeT, how.c_str());
                    }
                }
            }
            // A TOUCHDOWN IS NOT A CRASH: contact with the floor while the FC
            // is landing (LAND, or RTL's descent) is the failsafe finishing its
            // job. Measured: every "contact" after a vio-lost or gps-lost LAND
            // was the aircraft arriving on the ground, height 0.4 m and falling.
            if (st.collisions > 0 && travelAtCrash < 0.f) {
                const uint32_t m = plant->fc().copterMode();
                const float h = float(f.truth().u - f.floorZ());
                if ((m == mav::COPTER_LAND || m == mav::COPTER_RTL) && h < 0.7f) {
                    std::printf("[sitl] t=%.1f s  TOUCHDOWN (%s, %.2f m up): landed, not a collision\n",
                                double(st.timeS), m == mav::COPTER_LAND ? "LAND" : "RTL", double(h));
                    if (o.dock && !touchedDown) {
                        touchedDown = true;
                        tdE = f.truth().e - f.spawnE();
                        tdN = f.truth().n - f.spawnN();
                        tdYaw = f.truth().yawDeg;
                    }
                    break;
                }
                if (faultOn) faultContact = true;
                travelAtCrash = st.travelM; crashT = st.timeS;
                std::printf("[sitl] t=%.1f s  COLLISION after %.1f m (clearance %.2f m)\n",
                            double(st.timeS), double(st.travelM), double(st.minClearM));
                if (!o.keepGoing) break;
            }
            if (st.timeS >= o.seconds) break;
            // A DOCK SORTIE does not end at the script's `land`: the landing
            // into the box is the point. It ends when the aircraft is down.
            if (o.dock && touchedDown) break;
            // The script's `land` hands LAND to the FC; the mode change comes
            // back a moment later. Ending the run in that moment (as it did)
            // never filmed the landing: ask again each second until it lands.
            // A SCRIPT THAT GAVE UP AWAY FROM THE DOCK IS NOT LANDED. This loop
            // used to land any flight whose script had ended, wherever that was:
            // four no-GPS tours "landed in the wood" by its order, not the
            // aircraft's, which hovers.
            if (o.dock && f.scriptEnded() && !landStarted && f.script() && f.script()->failed() &&
                std::hypot(f.state().estPe - f.spawnE(), f.state().estPn - f.spawnN()) > 3.0) {
                if (scriptEndT < 0) scriptEndT = st.timeS;
                gaveUpAway = true;
                if (st.timeS - scriptEndT > 10.0) break;
            } else if (homing.steering() && homing.phase() != nav::HomeSearch::Phase::LAND) {
                // Looking for the box (above). Not found: it hovers, and the run ends.
                scriptEndT = st.timeS;
                if (homing.phase() != nav::HomeSearch::Phase::HOVER) hsHoverT = st.timeS;
                if (hsHoverT >= 0 && st.timeS - hsHoverT > 10.0) { gaveUpAway = true; break; }
            } else if (o.dock && f.scriptEnded() && !landStarted) {
                if (scriptEndT < 0) scriptEndT = st.timeS;
                if (plant->fc().copterMode() != mav::COPTER_LAND && st.timeS - lastLandAskT >= 1.0) {
                    lastLandAskT = st.timeS;
                    plant->fc().setMode(FcMode::LAND);
                }
                if (st.timeS - scriptEndT > 20.0) break;   // it would not land
            } else if (f.scriptEnded() && !(o.dock && (dockLanding || landStarted))) {
                break;
            } else if (st.stuck) {
                // STUCK is the mission hovering with nowhere to go. With a fault
                // in and no verdict yet, keep flying until the window closes:
                // CI's depth-freeze waited 30 s for the aircraft to move, went
                // in at 44 s as it gave up, and the run then ended on STUCK two
                // seconds later -- "never reached a safe state", unjudged.
                const bool judging = faultOn && safeT < 0 && st.timeS - faultT0 <= o.faultLimit + 3.0;
                if (!judging) break;
            }
            const WorldState w = f.state();
            if (st.timeS - lastPrint >= 5.0 || w.missionPhase != lastPhase) {
                const sim::CamPose& p = f.truth();
                std::printf("[sitl] t=%5.1f s  %-6s  at %.1f,%.1f up %.2f m  hdg %3.0f  %.2f m/s  "
                            "flown %.1f m  net %.1f m  clear %.2f m\n",
                            double(st.timeS), w.missionPhase.c_str(), double(p.e), double(p.n),
                            double(p.u - f.floorZ()), double(p.yawDeg), double(f.speed()),
                            double(st.travelM), double(st.netM), double(st.minClearM));
                if (f.script()) std::printf("[sitl]          script: %s\n", f.script()->status().c_str());
                if (o.fp.vio || o.fp.slam)
                    std::printf("[sitl]          VIO error %.2f m (%d tracked)  EKF error %.2f m  "
                                "ODOMETRY sent %ld\n", double(vioErr), w.vioTracked,
                                double(ekfErr), plant->visionSent());
                if (o.dock && vioErrNow >= 0)
                    std::printf("[sitl]          belly VIO off %.2f m after %.0f m (%d inliers)  FC off %.2f m\n",
                                vioErrNow, flownM, dvio.inliers(), std::max(0.0, ekfErrNow));
                if (st.timeS - lastPrint >= 5.0) lastPrint = st.timeS;
                lastPhase = w.missionPhase;
            }
        }
        if (plant->timeS() >= 0.0) { costSum += nowS() - t0; ++costN; }
        const double simNow = plant->timeS();
        if (!o.realtime && simNow >= 0.0) {
            // SOFT LOCKSTEP. Late = SITL's clock ran a whole tick past when
            // this one was due: the controller below had not caught up yet.
            if (nextSim < 0.0) nextSim = simNow;
            if (plant->stage() == SitlPlant::Stage::FLYING && simNow > nextSim + period) ++late;
            nextSim = std::max(nextSim + period, simNow - period);
            // SIM_SPEEDUP from the measured tick cost, 60 % of what fits: the
            // cost swings 2-3x tick to tick (a SCAN renders more, a stop maps),
            // and the mean is not the worst. Down at once, up only by a margin,
            // so it does not hunt.
            if (costN >= 10) {
                const double cost = costSum / costN;
                const double want = std::max(0.03, std::min(o.speedup, 0.6 * period / cost));
                if (want < 0.9 * speed || want > 1.25 * speed) {
                    speed = want;
                    plant->fc().setParam("SIM_SPEEDUP", float(speed));
                    std::printf("[sitl] tick %.0f ms: SIM_SPEEDUP %.2f\n", 1e3 * cost, speed);
                }
                costSum = 0; costN = 0;
            }
            // Wait for SITL's clock, servicing the link. A SITL that stops
            // answering for 3 s is not waited for.
            const double w0 = nowS();
            while (plant->timeS() < nextSim && nowS() - w0 < 3.0) {
                plant->fc().tick();
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        } else {
            next += wallPeriod;
            const double wait = next - nowS();
            if (wait > 0) std::this_thread::sleep_for(std::chrono::duration<double>(wait));
            else if (plant->stage() == SitlPlant::Stage::FLYING) {
                ++late;
                if (wait < -1.0) next = nowS();            // far behind: do not try to catch up
            }
        }
    }

    // THE DOCK'S VERDICT, on the truth.
    int dockRc = 0;
    if (o.dock) {
        const double a = o.fp.dockHalfM, off = std::hypot(tdE, tdN);
        const double sq = std::fabs(std::remainder(tdYaw, 90.0));
        std::string v;
        if (rimContact) v = "HIT THE RIM";
        else if (gaveUpAway)
            v = "GAVE UP, hovering " + std::to_string(int(std::hypot(f.truth().e - f.spawnE(), f.truth().n - f.spawnN()))) +
                " m from the dock";
        else if (!touchedDown) v = "NEVER TOUCHED DOWN in the dock";
        else if (std::fabs(tdE) > a || std::fabs(tdN) > a) v = "MISSED THE BOX";
        else if (sq > 30.0) v = "ON THE PAD, NOT SQUARED (pushers jam)";
        else v = "DOCKED: pushers centred it, contacts made, lid closes";
        dockRc = v.rfind("DOCKED", 0) == 0 ? 0 : 8;
        std::printf("[sitl] DOCK: %ld LANDING_TARGET sent; touchdown %.2f m from the pad's centre, %.0f deg off square; "
                    "rotors' closest to a wall while landing %.2f m\n",
                    targetsSent, off, sq, minRimClear < 1e8 ? minRimClear : -1.0);
        std::printf("[sitl] DOCK RESULT %s\n", v.c_str());
        dockPhase = v.substr(0, v.find(':'));
    }
    if (vid.isOpen()) {
        // Two seconds on the verdict.
        const double t = plant->timeS();
        const cv::Mat last = composeFrame(t);
        for (int i = 0; i < 20; ++i) addFrame(last, chaseB);
        std::printf("[sitl] video cost per pass: flight tick %.0f ms (x%ld), downward camera + VIO %.0f ms (x%ld), "
                    "film frame %.0f ms (x%ld: chase %.0f, voxel pane %.0f)\n", nTick ? msTick / nTick : 0.0, nTick,
                    nDown ? msDown / nDown : 0.0, nDown, nFrame ? msFrame / nFrame : 0.0, nFrame,
                    nFrame ? msChase / nFrame : 0.0, nFrame ? msFpv / nFrame : 0.0);
    }
    if (o.dock && nDown > 0) {
        if (dvio.started())
            std::printf("[sitl] downward VIO: %.2f m off the truth after %.0f m flown (%.1f %%), %d frames lost; "
                        "the depth brake held it %.1f s\n", vioErrNow, flownM, flownM > 1 ? 100.0 * vioErrNow / flownM : 0.0,
                        dvio.lost(), brakeSeenS);
        if (o.bellyVio) std::printf("[sitl] GNSS-denied on the belly camera: %ld ODOMETRY sent\n", odomSent);
    }
    if (vid.isOpen()) {
        const long n = vid.frames();
        const std::string path = vid.finish();
        std::printf("[sitl] video: %s (%ld frames, %.0f s)\n", path.c_str(), n, n / 10.0);
        if (vidB.isOpen()) std::printf("[sitl] video, the same flight in blocks: %s\n", vidB.finish().c_str());
    }
    const bool crashed = travelAtCrash >= 0.f;
    if (crashed && !o.keepGoing) plant->crash();
    const kshow::FlightStats& st = f.stats();
    const float before = crashed ? travelAtCrash : st.travelM;
    std::printf("\n[sitl] %s\n", f.script() ? f.script()->status().c_str()
                                             : (st.stuck ? "STUCK" : "autonomy"));
    std::printf("[sitl] %.0f s, flown %.1f m%s, net %.1f m, %d cells, %d legs, closest %.2f m, "
                "collisions %d\n",
                double(st.timeS), double(before), crashed ? " before the collision" : "",
                double(st.netM), st.cells, st.legs,
                double(st.minClearM > 100.f ? 0.f : st.minClearM), st.collisions);
    std::printf("[sitl] %ld ticks, %ld late (%.0f %%) -- frames rendered later than SITL's clock; "
                "tick mean %.0f ms, worst %.0f ms (budget %.0f)\n",
                ticks, late, ticks ? 100.0 * double(late) / double(ticks) : 0.0,
                ticks ? 1e3 * tickSum / double(ticks) : 0.0, 1e3 * tickMax, 1e3 * period);
    if (o.sitl.oa)
        std::printf("[sitl] ArduPilot flew %d targets: %d reached, %d stopped short (no progress for 8 s)\n",
                    plant->oaTargets(), plant->oaReached(), plant->oaStalled());
    if (o.sitl.prxHold)
        std::printf("[sitl] proximity ground hold: %ld of %ld rings sent as 'no reading' (on the ground)\n",
                    plant->proximityHeld(), plant->proximitySent());
    const double holdRms = holdN ? std::sqrt(holdSq / double(holdN)) : -1.0;
    std::printf("[sitl] holding still (THINK/SCAN, zero commanded): true speed rms %.2f m/s "
                "over %.1f s\n", holdRms, double(holdN) * kshow::FlightShow::kDt);
    if (!o.realtime)
        std::printf("[sitl] soft lockstep: SITL ran at x%.2f of real time to keep up\n", speed);
    if (o.fp.vio || o.fp.slam)
        std::printf("[sitl] GNSS-denied (%s): worst %s error %.2f m, worst EKF error %.2f m "
                    "(horizontal, against SITL's truth); %ld ODOMETRY frames sent\n",
                    o.fp.slam ? "ORB-SLAM3" : "VIO", o.fp.slam ? "SLAM" : "VIO", double(vioErrMax), double(ekfErrMax), plant->visionSent());
    if (o.fp.vio || o.fp.slam)
        std::printf("[sitl] the FC's EKF unfed for at most %.2f s in the air%s\n", double(starvedMax),
                    o.fault.empty() ? "" : " before the fault");
    if (!o.csv.empty()) {
        std::ifstream probe(o.csv);
        const bool fresh = !probe.good();
        probe.close();
        std::ofstream c(o.csv, std::ios::app);
        if (fresh) c << "world,seed,mode,seconds,travel_m,travel_before_crash_m,net_m,cells,legs,"
                        "min_clear_m,collisions,crash_t_s,late_pct,hold_rms_mps,estimator,sim_speedup,est_err_max_m,ekf_err_max_m,"
                        "pilot,oa_targets,oa_reached,oa_stalled\n";
        c << o.fp.world << ',' << o.fp.seed << ',' << (f.script() ? "script" : "autonomy") << ','
          << st.timeS << ',' << st.travelM << ',' << before << ',' << st.netM << ',' << st.cells << ','
          << st.legs << ',' << st.minClearM << ',' << st.collisions << ',' << crashT << ','
          << (ticks ? 100.0 * double(late) / double(ticks) : 0.0) << ',' << holdRms << ','
          << (o.fp.slam ? "slam" : o.fp.vio ? "vio" : "gps") << ','
          << (o.realtime ? o.speedup : speed) << ',' << vioErrMax << ',' << ekfErrMax << ','
          << (o.sitl.oa ? "ardupilot" : "pi") << ',' << plant->oaTargets() << ',' << plant->oaReached() << ','
          << plant->oaStalled() << '\n';
        std::printf("[sitl] appended to %s\n", o.csv.c_str());
    }
    if (!o.shot.empty()) {
        const kshow::ShowSnap snap = kshow::ShowSnap::of(f, nullptr);
        kshow::FlightView view;
        view.setLook(kshow::FlightView::Look::FILM);
        view.setChaseScale(1.f);
        view.update(snap);
        bool ok = cv::imwrite(o.shot + "_mission.png", view.mission(snap, 720, 720));
        ok = cv::imwrite(o.shot + "_chase.png", view.chase(snap, 960, 540)) && ok;
        if (!f.lastDepth().empty()) {
            cv::Mat d8, col;
            f.lastDepth().convertTo(d8, CV_8U, 255.0 / 10.0);   // 0-10 m
            cv::applyColorMap(d8, col, cv::COLORMAP_TURBO);
            col.setTo(cv::Scalar(128, 128, 128), f.lastDepth() <= 0.f);   // no return: grey, unknown
            ok = cv::imwrite(o.shot + "_depth.png", col) && ok;
        }
        std::printf("[sitl] %s %s_mission.png, _chase.png, _depth.png\n",
                    ok ? "wrote" : "could not write", o.shot.c_str());
    }
    // Nothing is rendered from here on: SITL back to full speed for the
    // landing (or the fall), whose wait is on the wall clock.
    if (!o.realtime) plant->fc().setParam("SIM_SPEEDUP", float(o.speedup));
    plant->land();
    if (!o.fault.empty()) {
        if (o.fault == "gps-log-lost" && faultOn) {
            const size_t after = f.legs().size() - legsAtFault;
            safeT = 0;
            safeHow = !reactedHow.empty() ? "REACTED: " + reactedHow
                    : after == 0          ? "NEVER FLEW ON"
                                          : "unaffected: " + std::to_string(after) + " legs flown after it";
            movedAgainT = -1;
        }
        const bool safe = faultOn && safeT >= 0 && safeT <= o.faultLimit && !faultContact && movedAgainT < 0 &&
                          safeHow != "BLOWN AWAY" && safeHow.rfind("REACTED", 0) != 0 && safeHow != "NEVER FLEW ON";
        std::printf("[sitl] FAULT %s: %s -- %s, worst speed after it %.2f m/s%s\n", o.fault.c_str(),
                    safe ? "SAFE" : "NOT SAFE",
                    !faultOn ? "never injected (the flight ended first)"
                    : safeT < 0 ? "never reached a safe state"
                    : ("safe after " + std::to_string(safeT).substr(0, 4) + " s (" + safeHow + ")").c_str(),
                    double(worstSpeed), faultContact ? ", and it TOUCHED something" : "");
        // (only where the safe state is the FC putting it down: the others fly
        // on once the fault clears, and their "drift" would be the flight)
        if (faultOn && (o.fault == "gps-lost" || o.fault == "vio-lost"))
            std::printf("[sitl] ... and drifted up to %.2f m from where the fault struck while airborne\n", driftM);
        if (movedAgainT >= 0)
            std::printf("[sitl] ... but it flew on at %.2f m/s at %.1f s with the fault still there\n",
                        double(movedAgainV), movedAgainT);
        if (!safe) return 6;
    }
    if (dockRc) return dockRc;
    return crashed ? 1 : 0;
}
}  // namespace

}  // namespace ksitl
