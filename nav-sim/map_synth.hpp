#pragma once
// ---------------------------------------------------------------------------
// A SYNTHETIC MAP FOLDER: one of the simulator's high-definition worlds
// (genTown, genWoodland) rendered from straight above (sim::renderOrtho) into
// the same z/x/y tiles and map.txt that fetch_map.py writes, placed at a
// chosen latitude and longitude. Beyond the world's edge there is no imagery
// (alpha 0), as beyond a real fetch.
//
// Two uses: the ground station can be tried -- the map, DETECT, the OBJECTS
// layer -- with no internet and no real imagery (`kestrel gcs --synth-map`);
// and the detection engine is SCORED on it, because every pixel's true
// material is known (test/map_detect_check.cpp).
// ---------------------------------------------------------------------------

#include <string>

#include <opencv2/core.hpp>

namespace sim { class VoxelWorld; }

namespace kmapsynth {

struct Placed {
    // ArduPilot SITL's default home (CMAC, near Canberra), to the digit SITL
    // uses: rounded to 4 places it sat ~7 m from where SITL flies.
    double lat = -35.3632621, lon = 149.1652374;
    double cxM = 0, cyM = 0;                 // the world point placed there (world metres)
};

// The world to build: "town", "woodland" or "region", with `seed`. False on an unknown name.
// `spawnX/Y/Z`, if given, receive where the flights start (the dock's place).
bool buildWorld(const std::string& name, unsigned seed, sim::VoxelWorld& w, double* spawnX = nullptr,
                double* spawnY = nullptr, double* groundZ = nullptr);

// THE MAP OF A SIMULATED FLIGHT: the world `kestrel sitl` flies (name, seed,
// and its dock if `dock`), written as a map folder with the SPAWN -- where the
// aircraft takes off, and so where SITL's home is -- placed at SITL's home.
// What the ground station then draws under the aircraft is the street it is
// actually flying in. `at` gives where (SITL's home: CMAC unless the caller
// sets another) and receives the placement.
bool writeFlightMap(const std::string& name, unsigned seed, bool dock, const std::string& dir, Placed& at,
                    std::string& why);

// Writes DIR/map.txt and DIR/<layer>/z/x/y.png for zooms zmin..zmax.
bool writeMap(const sim::VoxelWorld& w, const Placed& at, const std::string& dir, int zmin, int zmax,
              const std::string& label, std::string& why);

// DIR/known/known.txt from the world itself: its roofs and carriageway, in
// the format a fetch's OpenStreetMap layer takes (map_known.hpp). writeMap
// calls it.
bool writeTruth(const sim::VoxelWorld& w, const Placed& at, const std::string& dir, std::string& why);

// World metres <-> latitude/longitude for a placement (local tangent plane).
void toLatLon(const Placed& at, double xM, double yM, double& lat, double& lon);
void toWorld(const Placed& at, double lat, double lon, double& xM, double& yM);

}  // namespace kmapsynth
