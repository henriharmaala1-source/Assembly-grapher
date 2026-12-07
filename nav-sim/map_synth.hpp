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
    double lat = -35.3632, lon = 149.1652;   // ArduPilot SITL's default home, near Canberra
    double cxM = 0, cyM = 0;                 // the world point placed there (world metres)
};

// The world to build: "town" or "woodland", with `seed`. False on an unknown name.
bool buildWorld(const std::string& name, unsigned seed, sim::VoxelWorld& w);

// Writes DIR/map.txt and DIR/<layer>/z/x/y.png for zooms zmin..zmax.
bool writeMap(const sim::VoxelWorld& w, const Placed& at, const std::string& dir, int zmin, int zmax,
              const std::string& label, std::string& why);

// World metres <-> latitude/longitude for a placement (local tangent plane).
void toLatLon(const Placed& at, double xM, double yM, double& lat, double& lon);
void toWorld(const Placed& at, double lat, double lon, double& xM, double& yM);

}  // namespace kmapsynth
