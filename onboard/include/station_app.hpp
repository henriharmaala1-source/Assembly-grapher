#pragma once
// ---------------------------------------------------------------------------
// `kestrel --station`: THE PI ON A DRONE IN A BOX, no GPS. The ground station plans the
// mission, ArduPilot flies it; this program is the aircraft's eyes and its way home
// (station_trip.hpp). It replaces the fly loop and its modes: nothing else in the
// program runs beside it, so there is one thing that can ask the FC for anything.
//
//   the downward camera   V4L2 or GStreamer, its own thread -> DownLens -> 480 x 360 grey
//   the rangefinder       the FC's (DISTANCE_SENSOR), looking down
//   the IMU               the FC's: ATTITUDE at the instant of each picture, HIGHRES_IMU
//   the forward camera    the D435i's depth, its own thread -> the ring of what is ahead
//
// DRY RUN BY DEFAULT, as everything here: without --allow-control it says what it would
// ask and sends nothing, not even the odometry.
// ---------------------------------------------------------------------------
#include <csignal>
#include <string>

#include "down_lens.hpp"
#include "station_trip.hpp"

class Config;
class MavlinkBackend;

namespace station {

struct Settings {
    std::string camera = "none";   // a V4L2 index, a device path, gst:PIPELINE, or dir:PATH (station_feed.hpp)
    int    camFps = 60;
    double camLatencyS = 0.02;     // from the middle of the exposure to the picture's arrival here
    DownLens::Params lens;
    bool   ahead = true;           // the D435i
    int    aheadW = 848, aheadH = 480, aheadFps = 15;
    double rangeMinM = 0.0;        // the rangefinder's own zero over the lens
    std::string log;               // ten lines a second (CSV); empty: none
    StationTrip::Params trip;
};
Settings settings(Config& c);

// Until `quit` is set. Returns the program's exit code.
int run(const Settings& s, MavlinkBackend& fc, bool send, const volatile std::sig_atomic_t& quit);

}  // namespace station
