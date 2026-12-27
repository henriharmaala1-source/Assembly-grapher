#pragma once
// ---------------------------------------------------------------------------
// SORTIES FLOWN BY ARDUPILOT, with kestrel on board as the companion.
//
// `kestrel sitl --gcs-mission STEPS`: THE MISSION COMES FROM THE GROUND
// STATION. A ground station (kgcs::Station, the one `kestrel gcs` runs) is
// worked by a scripted operator -- the cursor glides and clicks, through the
// same code a person's clicks go through: PLAN, waypoints on the map, height
// and speed, UPLOAD (the MAVLink mission protocol, to ArduPilot over its own
// link on tcp:5762), START (GUIDED, arm, MISSION_START). From there ArduPilot
// flies it in AUTO -- the take-off out of the dock, the waypoints, RETURN TO
// LAUNCH -- and its own precision landing puts it back in the box.
//
// kestrel is a PASSENGER (SitlParams::passenger): it never sets a mode, never
// arms and sends no setpoint. What it does is what a companion does:
//   - the GIMBAL CAMERA (45 deg down) and the aerial vehicle ATR on it; a car
//     seen on 3 frames at the same place on the ground is PHOTOGRAPHED: the
//     frame saved, and CAMERA_IMAGE_CAPTURED sent with where the car is --
//     ArduPilot passes it on to the ground station, which marks it on its map
//   - the DOWNWARD CAMERA's fix on the pad's marker, as LANDING_TARGET, while
//     ArduPilot lands (RTL's final descent)
// Where a car is comes from what the companion has: the FC's position and
// heading, its height over the take-off point, the gimbal's angle, and FLAT
// GROUND at the take-off height -- so a car on a slope is placed off by the
// slope. Every photo is then checked against the TRUE world (is there a
// vehicle where the camera was looking, and how far from the geotag), and
// that is printed and filmed as it is, false alarms included.
//
// The film: the ground station full-screen while the mission is planned,
// uploaded and started; then, from the lift, the aircraft -- the chase view,
// the gimbal camera with the ATR's boxes, the downward camera, the photos,
// the dock, height and speed -- the drone's views only.
// ---------------------------------------------------------------------------

#include <memory>
#include <string>

#include "flight_show.hpp"
#include "sitl_plant.hpp"

namespace ksitl {

// `kestrel sitl --revisit`: FIND THE SAME SPOT AGAIN BY WHAT THE CAMERA
// LEARNED THERE. GNSS-DENIED from the start (kestrel_vio.parm: no GPS at
// all): ArduPilot's only horizontal position is the downward camera's VIO,
// sent as ODOMETRY -- started on the dock's marker, then odometry, drifting.
// The aircraft takes off out of the dock to --alt (40 m), and over the dock
// the downward camera LEARNS the ground below into a place memory
// (navcore/geo_memory.hpp) at the VIO's position. Then a trip (kestrel sends
// ArduPilot position targets, which it flies on its own drifting estimate),
// and back to where the estimate says the spot is. There the camera FINDS it:
// the frame below matched against the memory says where the aircraft really
// is in the frame it learned in, and the difference is flown -- until the
// match says it is over the spot. Then down, and ArduPilot's precision
// landing into the box. The truth is used for nothing but the score and the
// pictures: how far off the spot the aircraft was when it got back on the
// VIO alone, and how far after the camera found it.
// A station trip's pack unless --battery says another: some 730 s in the air. (SITL's own 3300 lasts 400, less than the
// 1.6 km route takes in wind.) A real one this big weighs 350 g more than a 3000 one, which SITL's aircraft does not feel.
constexpr float kTripMah = 6000.f;

struct SortieArgs {
    std::string operatorSteps;     // --gcs-mission: the operator's script
    std::string video;             // --video
    bool blocks = false;           // --look blocks: the voxels themselves behind the aircraft
    std::string gcsMap;            // --gcs-map: the station's map folder
    std::string photoDir = "photos";
    float seconds = 900.f;         // SITL time, at most, from the link
    double speedup = 1.0;
    bool realtime = false;
    float gimbalPitchDeg = -45.f;
    // --revisit
    std::string trip = "0,-100;-60,-100;-60,0";   // N,E metres from the spot, in order
    float altM = 25.f;
    std::string vioDepth = "plane";   // --vio-depth: plane | fused (DownVio::FusedParams; docs/sorties.md)
    bool vioCompass = true;           // --vio-heading compass|vio (DownVio::setCompassHeading)
    bool realSensors = true;          // --sensors real|ideal: DownCam::Realism and DownVio::Sensors
    bool vioScale = true;             // --vio-scale imu|off (DownVio::ScaleParams)
    // --gcs-mission with --belly-vio: NO GPS. ArduPilot flies the station's
    // mission on the downward camera's VIO (ODOMETRY), as --revisit does.
    bool noGps = false;
    bool homeSearch = true;           // --home-search on|off (noGps): nav::HomeSearch takes over at home
    bool leanSpeed = false;           // --lean-speed on|off (noGps): the lean corrects the speed the camera reads
    bool lookAhead = true;            // --look-ahead on|off (noGps): the forward camera stops AUTO before a treetop
    // --companion auto|PATH (noGps): THE PI'S OWN PROGRAM flies the trip (onboard's `kestrel
    // --station`), a process of its own on SITL's third port, given what its sensors would see
    // (onboard/include/station_feed.hpp). Empty: the same class, compiled in.
    std::string companion;
    int gcsPort = 5762;               // the FC's second port: --connect's + 2 (SITL -I10 is 5860 / 5862)
    std::string spotsCsv;             // --spots FILE: every place it touched something, one line each
    float windMps = 0.f;              // --wind: SITL's own wind (SIM_WIND_*), with gusts
    unsigned windSeed = 1;            // which gusts
    // --fault on a station trip: "belly-stop" (the downward camera goes black)
    // or "companion-crash" (nothing more from the Pi), faultAt s after lift-off,
    // for faultFor s (0: for good).
    std::string fault;
    float faultAt = 60.f, faultFor = 0.f;
    float batteryMah = 0.f;           // --battery: the pack's real charge (0: kTripMah)
};

// After the plant is connected and the FlightShow built (its world). 0: the
// aircraft docked; 8: it did not; 3: SITL went away.
int runGcsMission(const SortieArgs& a, SitlPlant& plant, kshow::FlightShow& f, const kshow::FlightParams& fp);

// 0: it found the spot (within 1 m) and docked; 8: otherwise; 3: SITL went away.
int runRevisit(const SortieArgs& a, SitlPlant& plant, kshow::FlightShow& f, const kshow::FlightParams& fp);

}  // namespace ksitl
