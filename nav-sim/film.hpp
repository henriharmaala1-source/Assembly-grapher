#pragma once
// ---------------------------------------------------------------------------
// kfilm -- THE FILM LOOK: the true world as a camera on a tripod would film it,
// for the views people watch (the chase view, the films, screenshots).
//
// The world is still 12.5 cm voxels -- that is what the aircraft's sensors,
// planner and collision test all see, and nothing here changes it. What
// changes is how a picture is made of it. sim::renderFootage draws the cubes;
// this draws what the cubes stand for:
//
//   surfaces    the smooth surface through the voxels (their occupancy,
//               interpolated, at a half) -- flat walls stay exactly where
//               they are, stair-steps become slopes, edges get a small round
//   ground      a height field smoothed over ~0.6 m: no terraces
//   foliage     every leaf voxel filled with leaves (or needles) at real
//               size, placed by a hash of the cell; the sun passes through
//   grass       blades, near the camera
//   wires       a cable's thickness along the line its voxels make
//   light       sun with a soft edge, the sky by hemisphere rays, linear
//               light, exposure and a film curve; haze towards the horizon
//   beyond      the world ends; the picture does not: fields, a tree line
//               and clouds past its edge, which are SCENERY -- no aircraft
//               can reach them and nothing measures them
//
// NEVER AN INPUT, like the footage: no sensor, detector or planner sees this.
// The vehicle detectors were trained on sim::renderFootage and keep it; the
// downward and stereo cameras have their own renderers. A surface drawn here
// can be up to a voxel from the cube the aircraft would hit.
// ---------------------------------------------------------------------------

#include <memory>

#include <opencv2/core.hpp>

#include "depth_camera.hpp"
#include "voxel_world.hpp"

namespace kfilm {

struct Params {
    int   spp = 4;                 // camera rays per pixel (anti-aliasing, soft shadows)
    int   skyRays = 2;             // hemisphere rays per camera ray
    float sunAzDeg = 215.f;        // compass bearing of the sun: SW, afternoon
    float sunElDeg = 36.f;         // as high as it stands at 60 N in August
    float maxRangeM = 900.f;
    bool  grass = true;
    // THE CUBES THEMSELVES, in the same light: for a window that has to keep up
    // with a flight. One ray to the voxel's face and one to the sun; corners
    // shaded from the cells around them, so there is no noise to smooth. spp,
    // skyRays and grass are not used.
    bool  cubes = false;
    float exposure = 0.f;          // 0: metered, eased from frame to frame
    // THE AIRCRAFT, in the scene (lit, shadowed, behind what is in front of it).
    bool  drone = false;
    sim::CamPose dronePose;
    // A DOCK'S PAD, centred here with its floor at padU: the marker the
    // downward camera lands on (fid::defaultPad) is drawn on it.
    bool  pad = false;
    float padE = 0.f, padN = 0.f, padU = 0.f;
};

// Holds what is worth keeping between frames: the smoothed ground (built tile
// by tile where it is looked at) and the exposure. One per view.
class Film {
public:
    Film();
    ~Film();
    Film(const Film&) = delete;
    Film& operator=(const Film&) = delete;
    // BGR, w x h. `world` must have materials. A different world, or reset(),
    // drops the cache; call reset() if a world was CHANGED in place.
    cv::Mat render(const sim::VoxelWorld& world, const sim::CamPose& cam, int w, int h, float hfovDeg,
                   const Params& p = Params(), cv::Mat* range = nullptr);
    // `range`, if given: CV_32F, how far each pixel's surface is (its first
    // camera ray's), 0 for sky and scenery -- to hold the picture against the
    // world the aircraft flies (film_check).
    void reset();

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

}  // namespace kfilm
