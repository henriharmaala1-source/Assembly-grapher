#pragma once
// ---------------------------------------------------------------------------
// A LANDSCAPE TO GET LOST IN -- the ground the geo-memory bench flies over
// (`kestrel geoloc`): kilometres of farmland, woods, villages, roads and a
// river, seen by a satellite before the flight and by the aircraft's belly
// camera during it, each under its own SEASON, YEAR and SUN.
//
// WHY ITS OWN WORLD. The voxel worlds are a hundred metres across and made
// for flying through; terrain-relative navigation happens at 50-120 m over
// kilometres, where what matters is the things that break it:
//   SEASON  fields are green, then golden, then stubble, then ploughed, then
//           under snow; deciduous trees lose their crowns
//   YEAR    crops rotate: last year's wheat is this year's maize
//   SUN     shadows move and flip; one side of every roof and crown is lit
//   HEIGHT  trees and houses are 2.5D: a camera at 60 m sees a 20 m tree 40 m
//           off to the side LEAN by 13 m, and sees house walls; the satellite
//           looks from straight above (or leaning a few degrees, as real
//           imagery does). Leaving this out would flatter the matcher.
//   SAMENESS  a hundred wheat fields look alike, and so does a forest.
// Rendered by casting each pixel's ray into a height field (crowns, roofs,
// hedges), with shadows marched towards the sun. Detail finer than a pixel's
// footprint is faded out, as a lens does, rather than aliased.
//
// The world is [0, size] x [0, size] metres, E and N; flat ground at 0.
// ---------------------------------------------------------------------------

#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "geo_memory.hpp"

namespace kgeo {

enum Season { SUMMER = 0, AUTUMN, WINTER, SNOW, SPRING, NSEASON };
const char* seasonName(int s);
int seasonFromName(const std::string& s);   // -1 if unknown

struct Condition {
    int season = SUMMER;
    int year = 0;                 // crop rotation
    float sunElevDeg = 45.f;
    float sunAzDeg = 150.f;       // clockwise from north
};

// What the bench flies over: the procedural Landscape, or real imagery from
// a map folder (kestrel_geoloc.cpp's MapScene). [0, size] x [0, size] metres.
class Scene {
public:
    virtual ~Scene() = default;
    virtual float sizeM() const = 0;
    // What is under (e, n): the top surface's height above the ground.
    virtual float height(double e, double n) const = 0;
    virtual cv::Mat renderSatellite(double e0, double n0, int w, int h, float gsd, const Condition& c,
                                    float leanDeg = 8.f, float leanAzDeg = 200.f) const = 0;
    virtual cv::Mat renderCamera(const geo::Pinhole& cam, const geo::CamPose& pose, const Condition& c,
                                 unsigned noiseSeed) const = 0;
    virtual void home(double& e, double& n) const = 0;
};

// Auto exposure, vignetting, shot and read noise, 8 bits: radiance -> a frame.
cv::Mat exposeFrame(const cv::Mat& radiance, const geo::Pinhole& cam, unsigned noiseSeed);

class Landscape : public Scene {
public:
    void build(unsigned seed, float sizeM);
    float sizeM() const override { return size_; }

    // Height of the top surface (crown, roof, hedge; 0 for ground), to 0.5 m.
    float height(double e, double n) const override;

    // The satellite: a north-up raster, pixel (0,0) centre at (e0, n0), `gsd`
    // metres, looking down along a direction leaning `leanDeg` from vertical
    // towards azimuth `leanAzDeg`. Grey 0..1, CV_32F; slightly blurred and
    // quantised as delivered imagery is.
    cv::Mat renderSatellite(double e0, double n0, int w, int h, float gsd, const Condition& c,
                            float leanDeg = 8.f, float leanAzDeg = 200.f) const override;
    // The belly camera: CV_8U, auto-exposed, vignetted, with shot and read noise.
    cv::Mat renderCamera(const geo::Pinhole& cam, const geo::CamPose& pose, const Condition& c,
                         unsigned noiseSeed) const override;

    // A garden in the first village: where the aircraft lives.
    void home(double& e, double& n) const override { e = homeE_; n = homeN_; }

private:
    struct Crown { float e, n, r, h; uint8_t conifer, hedge; };
    struct House { float e, n, hw, hl, ca, sa, eave, ridge, roof; };
    struct Road { bool alongE; float base, amp, wave, phase, width; bool main; };

    struct Hit {
        enum Kind { GROUND, ROOF, WALL, CROWN, BARE, HEDGE } kind = GROUND;
        const Crown* cr = nullptr;
        const House* hs = nullptr;
    };
    // Is (e, n, z) inside something? Bare winter crowns stop shadows (faintly)
    // but not the camera's rays.
    bool occupied(double e, double n, double z, const Condition& c, Hit* hit, bool forShadow) const;
    // Radiance along a ray (origin o, unit direction d) to the ground at tMax.
    float trace(const double o[3], const double d[3], double tMax, float foot, const Condition& c) const;
    float shade(double e, double n, double z, const Hit& hit, const double d[3], float foot, const Condition& c) const;
    bool shadowed(double e, double n, double z, const Condition& c, float& strength) const;
    float groundAlbedo(double e, double n, float foot, const Condition& c) const;
    float fieldAlbedo(int fid, double e, double n, float foot, const Condition& c) const;
    void fieldAt(double e, double n, int& id, int& other, float& edgeDist) const;
    float roadDist(double e, double n, int& which) const;
    float riverDist(double e, double n) const;
    float village(double e, double n) const;   // 0..1, how much of a village
    const Crown* crownAt(double e, double n, float& top) const;
    const House* houseAt(double e, double n, float& top) const;
    bool hedged(int a, int b) const;
    float noise(double x, double y, int salt) const;
    float fbm(double x, double y, double scale, int oct, float foot, int salt) const;

    unsigned seed_ = 1;
    float size_ = 1500.f;
    // fields: jittered grid of seeds
    float fieldCell_ = 110.f;
    int fnx_ = 0;
    std::vector<float> fe_, fn_;
    // crowns and houses in coarse grids
    float cCell_ = 4.5f, hCell_ = 18.f;
    int cnx_ = 0, hnx_ = 0;
    std::vector<int> cIdx_;      // per crown cell: index into crowns_ or -1
    std::vector<Crown> crowns_;
    std::vector<int> hIdx_;
    std::vector<House> houses_;
    std::vector<Road> roads_;
    std::vector<cv::Point2f> villages_;
    float riverBase_ = 0, riverAmp_ = 0, riverWave_ = 1, riverPhase_ = 0;
    double homeE_ = 0, homeN_ = 0;
};

}  // namespace kgeo
