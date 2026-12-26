#pragma once
// ---------------------------------------------------------------------------
// FLY YOUR OWN PLACE: a voxel world built from a map folder
// (`kestrel gcs --fetch-map DIR`), so `kestrel sitl --place DIR` flies over the
// real village -- its terrain, its houses where OpenStreetMap has them, its
// roads, lakes, fields and forest -- and the ground station shows that
// folder's own imagery under the aircraft, at the real coordinates.
//
// What comes from where:
//   the ground        DIR/terrain (AWS Terrain Tiles: bare earth, ~10-30 m
//                     posts, read bilinearly) -- flat if the folder has none
//   buildings         DIR/known/known.txt (OSM footprints; storeys, height and
//                     a flat roof where OSM says, else guessed from the size)
//   roads             the same file: width and surface from OSM
//   land use          the same file's `area` lines (fetch_map.py fetches them
//                     since this was built; `--fetch-map DIR --osm-only` adds
//                     them to an older folder) -- forest, water, fields,
//                     meadows, gardens, bare ground
//   where OSM is      the imagery, classified per 2 m by colour and texture:
//   silent            dark textured green is forest, dark smooth is water,
//                     smooth green is meadow, brown is a field. A fallback, and
//                     reported as one: it is a colour rule, not a classifier
//                     anyone has measured.
//
// What is NOT real: every tree (genWoodland's, planted where the land use
// says forest), the detail of every house (walls, windows and a roof over the
// real footprint), and the ground's shape between the terrain's posts.
// ---------------------------------------------------------------------------

#include <memory>
#include <string>

#include "map_synth.hpp"
#include "voxel_world.hpp"

namespace kplace {

struct Built {
    sim::PlaceData data;
    kmapsynth::Placed at;          // the world's middle placed at the folder's area centre
    std::string summary;           // one line: what came from where
    int coverFromImagery = 0;      // 2 m cells classified off the imagery (no OSM land use there)
};

// The folder -> what genPlace builds. sizeM: the square's side (<= 0: 1024 m,
// or the folder's own area if smaller). False, with `why`, if it is not a map
// folder or has nothing to build from.
bool load(const std::string& dir, float sizeM, Built& out, std::string& why);

// THE SAME PLACE, BUILT ONCE PER PROCESS (as sim::regionShared): the flight,
// the GCS map and a sortie share it. nullptr, with `why`, on failure.
std::shared_ptr<sim::VoxelWorld> placeShared(const std::string& dir, sim::WorldSpawn* spawn, kmapsynth::Placed* at,
                                             std::string& why, sim::RegionLayout* layout = nullptr);
void placeSharedRelease();

}  // namespace kplace
