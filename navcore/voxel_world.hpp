#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

// ---------------------------------------------------------------------------
// Dense 3D voxel WORLD — the ground truth a simulated depth camera looks at.
//
// WHY A VOXEL GRID AND NOT A TRIANGLE MESH.
//
// The obvious way to build a forest or a city is a mesh, and then raycast it
// with a BVH. That is the wrong choice here for three reasons:
//
//  1. COST IS INDEPENDENT OF SCENE COMPLEXITY. A DDA walk through a grid costs
//     O(ray length in voxels) whether the cell it enters belongs to one building
//     or to the ten-thousandth branch of a forest. A BVH costs O(log N) per ray
//     with a large constant and terrible cache behaviour on a scene of a million
//     leaves. A forest is exactly the scene that kills mesh raycasters and
//     exactly the scene we most want to test.
//
//  2. IT MAKES THE SIM-TO-REAL GAP MEASURABLE. The thing being validated is a
//     VoxelMap built from noisy stereo. If the ground truth is itself a voxel
//     grid at the same resolution, then "did the mapper get it right" is a
//     direct per-voxel comparison -- IoU, false-free rate, false-occupied rate.
//     Against a mesh you would have to invent a sampling scheme first, and the
//     scheme would become part of the answer.
//
//  3. REAL DATA IS ALREADY VOXEL-SHAPED. Airborne LiDAR (Finland's MML open
//     data is 5 pts/m^2 nationwide, CC BY 4.0) is a point cloud; the natural
//     way to consume it is to drop points into cells. OSM buildings are
//     footprint polygons plus a height, which extrude into columns of cells.
//     Both import in a few lines. A mesh pipeline would need a mesher.
//
// MEMORY: DENSE WHILE IT FITS, SPARSE BEYOND. Up to DENSE_MAX cells a world is
// the plain dense grid: one bit of occupancy and a texture byte (and a
// material byte) per cell, the fastest thing to raycast. Past that -- a ~1 km
// region is 15 billion cells at 12.5 cm -- it is SPARSE, IN 2 m BRICKS.
// The grid is cut into bricks of 16^3 cells. A
// brick that is all one thing -- all air, or all the dirt under the ground --
// is a single 4-byte entry in the brick table. Any other brick stores the
// handful of cell states it actually holds (a palette of solid / texture /
// material) and, per cell, an index into it: 0, 1, 2, 4, 8 or 16 bits as the
// palette needs. A 96 m town at 12.5 cm was 140 MB dense and a wood 153 MB;
// most of a world is air, and a ~1 km region fits in a few hundred MB.
// Nothing outside this class can tell which: solid / texAt / matAt and
// raycast() answer exactly alike -- raycast takes the same steps with the same
// arithmetic either way (sparse only skips the lookups in an empty brick),
// measured bit for bit. Sparse raycasts are ~1.8x slower per ray, which is
// why a world that fits stays dense.
//
// FRAME: ENU metres, +x = East, +y = North, +z = Up. Matches sim_world.hpp.
// ---------------------------------------------------------------------------

namespace sim {

// M_PI IS NOT STANDARD C++. glibc and libc++ expose it as a POSIX extension, so
// GCC and Clang compile happily; MSVC does not define it unless _USE_MATH_DEFINES
// is set before <cmath>, which is fragile because it depends on include order.
// This built clean on Linux and failed every Windows CI target with
// "error C2065: 'M_PI': undeclared identifier". Use this instead.
constexpr float PI_F = 3.14159265358979323846f;

// WHAT A SURFACE IS MADE OF, for the worlds built in high definition
// (genTown, genWoodland). Purely for LOOKING at -- the footage renderer
// colours by it. What a sensor gets from a surface is still the texture
// byte below (glass and water are given almost none, because stereo fails
// on them). 0 = none: every older world, which renders exactly as it did.
enum Material : uint8_t {
    M_NONE = 0,
    M_GRASS, M_DIRT, M_LITTER, M_MOSS, M_GRAVEL, M_ROCK, M_WATER,
    M_ASPHALT, M_PAINT, M_CONCRETE, M_KERB,
    M_BRICK, M_PLASTER, M_PLASTER2, M_ROOF, M_ROOF2, M_GLASS, M_FRAME, M_DOOR, M_WOOD,
    M_METAL, M_WIRE, M_CAR_RED, M_CAR_BLUE, M_CAR_WHITE, M_CAR_DARK, M_TYRE,
    M_BARK, M_BIRCH, M_LEAF, M_LEAF2, M_CONIFER, M_HEDGE, M_DEADWOOD,
    M_FENCE,
    M_COUNT
};
inline const char* materialName(uint8_t m) {
    static const char* N[M_COUNT] = {
        "none", "grass", "dirt", "litter", "moss", "gravel", "rock", "water",
        "asphalt", "paint", "concrete", "kerb",
        "brick", "plaster", "plaster", "roof", "roof", "glass", "frame", "door", "wood",
        "metal", "wire", "car", "car", "car", "car", "tyre",
        "bark", "birch", "leaves", "leaves", "conifer", "hedge", "deadwood", "fence"};
    return m < M_COUNT ? N[m] : "?";
}

class VoxelWorld {
public:
    // origin is the world coord of cell (0,0,0)'s min corner.
    void init(float cell, float ox, float oy, float oz, int nx, int ny, int nz);
    // Worlds of more cells than this are sparse (~0.5 GB dense with materials).
    static constexpr size_t DENSE_MAX = size_t(256) << 20;
    // For tests: -1 decide by size (default), 0 always dense, 1 always sparse
    // -- for the worlds init()ed after it.
    static void forceLayout(int mode);
    bool sparse() const { return sparse_; }

    float cell() const { return cell_; }
    // The world coordinate of cell (0,0,0)'s min corner. Needed by anything
    // that has to place a second grid over this one -- a loaded space does not
    // sit at the origin, and a map centred on the spawn instead of on the
    // GEOMETRY silently drops whatever falls outside it.
    // THE OLD DENSE LAYOUT, built on demand -- for a renderer that hands the
    // whole grid to a GPU (1 bit/cell occupancy, x fastest, then y, then z;
    // 1 byte/cell texture). Costs what the dense world used to: only for
    // small worlds. Everything on the CPU side goes through solid()/texAt().
    void exportDense(std::vector<uint8_t>& bits, std::vector<uint8_t>& tex) const;
    // A BOX OF CELLS SET ALIKE (inclusive cell bounds, clipped to the grid).
    // Sparse: a brick the box covers whole becomes one table entry -- how the
    // ground under a 1 km region is laid in seconds instead of minutes.
    void fillBox(int x0, int y0, int z0, int x1, int y1, int z1, bool v, float t, uint8_t m);
    // Same size, same origin and every cell's solid / texture / material equal.
    bool sameAs(const VoxelWorld& o) const;
    // Bytes the storage holds (brick table, bricks, palettes).
    size_t memoryBytes() const;
    // THE WORLD ON DISK, exactly as held (sparse or dense, materials and all):
    // a world built once is loaded in seconds the next time (the region takes
    // one and a half minutes to build). `stamp` is the caller's key -- what
    // built it and from what -- and load() refuses a file whose stamp differs,
    // so a changed generator never hands back a stale world. False on any
    // mismatch or I/O error, leaving the world untouched.
    bool save(const std::string& path, const std::string& stamp) const;
    bool load(const std::string& path, const std::string& stamp);
    // After building: bricks that ended up all one thing go back to a table
    // entry, and palettes drop the states no cell uses any more. Cells answer
    // exactly as before; only the memory changes. Generators call it.
    void compact();

    float ox() const { return ox_; }
    float oy() const { return oy_; }
    float oz() const { return oz_; }
    int   nx() const { return nx_; }
    int   ny() const { return ny_; }
    int   nz() const { return nz_; }

    bool inBounds(int x, int y, int z) const {
        return x >= 0 && y >= 0 && z >= 0 && x < nx_ && y < ny_ && z < nz_;
    }
    bool solid(int x, int y, int z) const {
        if (!inBounds(x, y, z)) return false;
        if (!sparse_) { const size_t i = idx(x, y, z); return (bits_[i >> 3] >> (i & 7)) & 1u; }
        return entry(x, y, z) & 1u;
    }
    void set(int x, int y, int z, bool v = true) {
        if (!inBounds(x, y, z)) return;
        if (!sparse_) {
            const size_t i = idx(x, y, z);
            if (v) bits_[i >> 3] |= uint8_t(1u << (i & 7));
            else   bits_[i >> 3] &= uint8_t(~(1u << (i & 7)));
            return;
        }
        const uint32_t e = entry(x, y, z);
        write(x, y, z, v ? (e | 1u) : (e & ~1u));
    }
    // A whole cell at once: what a generator's brush does (one write, not three).
    void setCell(int x, int y, int z, bool v, float t, uint8_t m) {
        if (!inBounds(x, y, z)) return;
        if (!sparse_) { set(x, y, z, v); setTex(x, y, z, t); setMat(x, y, z, m); return; }
        write(x, y, z, (v ? 1u : 0u) | (uint32_t(uint8_t(t * 255.f + 0.5f)) << 1) |
                           (uint32_t(matsOn_ ? m : 0) << 9));
    }

    // World <-> cell. worldToCell floors, so a point exactly on a boundary
    // belongs to the cell above/right of it -- consistent with the DDA below.
    void worldToCell(float wx, float wy, float wz, int& x, int& y, int& z) const {
        x = int(std::floor((wx - ox_) / cell_));
        y = int(std::floor((wy - oy_) / cell_));
        z = int(std::floor((wz - oz_) / cell_));
    }
    void cellCentre(int x, int y, int z, float& wx, float& wy, float& wz) const {
        wx = ox_ + (x + 0.5f) * cell_;
        wy = oy_ + (y + 0.5f) * cell_;
        wz = oz_ + (z + 0.5f) * cell_;
    }

    // HOW FAR (x,y,z) IS FROM THE NEAREST SOLID CELL, up to maxR: to the cell's
    // surface, 0 inside one. THE one answer to "did the airframe touch it" --
    // for scoring, never for flying (a planner sees its map, not this).
    //
    // Five tools each had their own, and the benchmarks' measured to the cell's
    // CENTRE: up to 0.87 of a cell too generous, so flights that had touched
    // something were scored clean. Every cell in reach is asked, never a set of
    // rays: 26 of them once stepped over a 0.2 m trunk. `n`: the nearest cell,
    // if there is one.
    struct Nearest { bool any = false; float x = 0, y = 0, z = 0; uint8_t mat = 0; };
    float clearance(float x, float y, float z, float maxR, Nearest* n = nullptr) const;
    // The least of it along a straight step (to 1 cm): checked only where a
    // step ended, a body could cut a corner between two of them.
    float clearanceAlong(const float a[3], const float b[3], float maxR, Nearest* n = nullptr) const;

    // Amanatides & Woo voxel traversal. Returns the metric distance to the
    // first solid cell along the ray, or maxRange if none. `hitTex` receives a
    // per-surface "texture richness" in [0,1] -- see MATERIAL below.
    float raycast(float px, float py, float pz,
                  float dx, float dy, float dz,
                  float maxRange, float* hitTex = nullptr) const;

    // MATERIAL / texture richness, 0 = featureless, 1 = richly textured.
    // Stereo matching succeeds or fails on TEXTURE, not on geometry, and a
    // simulator that hands the mapper perfect depth on a blank wall validates
    // nothing. Every solid cell carries a texture byte so the depth camera can
    // decide, per ray, whether a match would plausibly have been found.
    void setTex(int x, int y, int z, float t) {
        if (!inBounds(x, y, z)) return;
        if (!sparse_) { tex_[idx(x, y, z)] = uint8_t(t * 255.f + 0.5f); return; }
        const uint32_t e = entry(x, y, z);
        write(x, y, z, (e & ~(0xFFu << 1)) | (uint32_t(uint8_t(t * 255.f + 0.5f)) << 1));
    }
    float texAt(int x, int y, int z) const {
        if (!inBounds(x, y, z)) return 0.f;
        if (!sparse_) return tex_[idx(x, y, z)] / 255.f;
        return float((entry(x, y, z) >> 1) & 0xFFu) / 255.f;
    }

    size_t solidCount() const;

    // Materials: OFF until asked for. See Material. (Enabling clears them.)
    void enableMaterials();
    bool hasMaterials() const { return matsOn_; }
    void setMat(int x, int y, int z, uint8_t m) {
        if (!matsOn_ || !inBounds(x, y, z)) return;
        if (!sparse_) { mat_[idx(x, y, z)] = m; return; }
        const uint32_t e = entry(x, y, z);
        write(x, y, z, (e & ~(0xFFu << 9)) | (uint32_t(m) << 9));
    }
    uint8_t matAt(int x, int y, int z) const {
        if (!matsOn_ || !inBounds(x, y, z)) return 0;
        if (!sparse_) return mat_[idx(x, y, z)];
        return uint8_t((entry(x, y, z) >> 9) & 0xFFu);
    }

    // THE BRICKS. A cell's state is one ENTRY: bit 0 solid, bits 1-8 the
    // texture byte, bits 9-16 the material. Air is 0.
    static constexpr int BRICK_LOG = 4, BRICK = 1 << BRICK_LOG, BRICK_CELLS = BRICK * BRICK * BRICK;
    // A brick, whole: 0 all air, 1 all one solid / texture / material (given),
    // 2 mixed. A dense world answers 2 (it has no bricks) -- ask cells then.
    int brickState(int bx, int by, int bz, bool& v, float& t, uint8_t& m) const {
        if (!sparse_) return 2;
        const int32_t e = table_[bidx(bx, by, bz)];
        if (e == -1) return 0;
        if (e >= 0) return 2;
        const uint32_t u = uint32_t(-(e + 1));
        v = u & 1u; t = float((u >> 1) & 0xFFu) / 255.f; m = uint8_t((u >> 9) & 0xFFu);
        return 1;
    }
    // ONE BRICK FROM ANOTHER WORLD on the same grid (same cell; both sparse,
    // both with materials or neither): brick (sbx, sby, sbz) of `src` becomes
    // brick (dbx, dby, dbz) here, whole -- what a region does with a forest
    // tile's bricks instead of 4096 cell writes each. False (nothing done) if
    // the layouts do not allow it.
    bool copyBrickFrom(const VoxelWorld& src, int sbx, int sby, int sbz, int dbx, int dby, int dbz);
    // Whether the brick holding cell (x, y, z) is all air: raycast's shortcut.
    bool brickEmpty(int x, int y, int z) const {
        return sparse_ && table_[bidx(x >> BRICK_LOG, y >> BRICK_LOG, z >> BRICK_LOG)] == -1;
    }

private:
    struct Brick {
        std::vector<uint32_t> pal;     // the entries this brick holds
        std::vector<uint64_t> data;    // per cell, an index into pal: `bits` wide
        uint64_t solidPal = 0;         // bit k: pal[k] is solid (k < 64; raycast's test)
        uint8_t bits = 0;              // 0: every cell is pal[0]
        uint8_t lb = 0;                // log2(bits), when bits > 0
        void refresh() {               // solidPal and lb, after pal or bits change
            solidPal = 0;
            for (size_t k = 0; k < pal.size() && k < 64; ++k)
                if (pal[k] & 1u) solidPal |= uint64_t(1) << k;
            lb = bits <= 1 ? 0 : bits == 2 ? 1 : bits == 4 ? 2 : bits == 8 ? 3 : bits == 16 ? 4 : 5;
        }
    };
    size_t bidx(int bx, int by, int bz) const { return (size_t(bz) * nby_ + by) * nbx_ + bx; }
    static unsigned local(int x, int y, int z) {
        return (unsigned(z & (BRICK - 1)) << (2 * BRICK_LOG)) | (unsigned(y & (BRICK - 1)) << BRICK_LOG) |
               unsigned(x & (BRICK - 1));
    }
    // The table: >= 0 a brick in bricks_; < 0 a whole brick of entry -(v + 1)
    // (so -1 is all air).
    uint32_t entry(int x, int y, int z) const {
        const int32_t v = table_[bidx(x >> BRICK_LOG, y >> BRICK_LOG, z >> BRICK_LOG)];
        if (v < 0) return uint32_t(-(v + 1));
        const Brick& b = bricks_[size_t(v)];
        if (b.bits == 0) return b.pal[0];
        const unsigned pos = local(x, y, z) << b.lb;
        return b.pal[(b.data[pos >> 6] >> (pos & 63)) & ((uint64_t(1) << b.bits) - 1)];
    }
    void write(int x, int y, int z, uint32_t e);
    // The same entry in either layout (for the slow paths: equality, export).
    uint32_t anyEntry(int x, int y, int z) const {
        if (sparse_) return entry(x, y, z);
        const size_t i = idx(x, y, z);
        return ((bits_[i >> 3] >> (i & 7)) & 1u) | (uint32_t(tex_[i]) << 1) |
               (matsOn_ ? uint32_t(mat_[i]) << 9 : 0u);
    }
    size_t idx(int x, int y, int z) const { return (size_t(z) * ny_ + y) * nx_ + x; }
    // KESTREL_FAST_RAYS=1: rays cross an all-air brick in one step instead of cell
    // by cell. For long runs of many flights: the same cells are hit, but a hit's
    // distance can differ in its last bits, so a flight is not the same flight to
    // the bit. Off by default: every number in docs/ is from the exact walk.
    static bool fastRays();
    float raycastSparse(float px, float py, float pz, float dx, float dy, float dz, float maxRange,
                        float* hitTex) const;
    float cell_ = 0.5f, ox_ = 0, oy_ = 0, oz_ = 0;
    int nx_ = 0, ny_ = 0, nz_ = 0;
    int nbx_ = 0, nby_ = 0, nbz_ = 0;
    std::vector<int32_t> table_;
    std::vector<Brick> bricks_;
    bool matsOn_ = false;
    bool sparse_ = false;
    std::vector<uint8_t> bits_, tex_, mat_;     // the dense layout
};

// --- world generators ------------------------------------------------------
//
// These are PROCEDURAL but structurally real: the city uses a street grid with
// realistic block sizes and a building-height distribution, the forest uses
// published stem-density and diameter statistics for boreal forest. They are
// not a substitute for real geodata -- loadOsmBuildings() and loadLidarXyz()
// below take that -- but they run with no network and no downloads, which is
// what makes them useful as a regression fixture.

struct CityParams {
    float sizeM      = 400.f;   // square side
    float cell       = 0.5f;
    float blockM     = 60.f;    // building block pitch
    float streetM    = 14.f;    // street width (gap between blocks)
    float hMin       = 6.f;     // building height range
    float hMax       = 42.f;
    float glassFrac  = 0.25f;   // fraction of facades that are low-texture glass
    unsigned seed    = 1;
};
void genCity(VoxelWorld& w, const CityParams& p);

// INDOOR -- the regime every outdoor assumption breaks in.
//
// Three things change at once and each has bitten this project already:
//   * THERE IS A CEILING. "Up" is not sky, it is a surface 2.4 m away. Every
//     far-field openness argument that leans on the sky being unbounded is
//     inverted here, and the climb/descent penalties are being asked to hold
//     altitude in a 2.4 m slot rather than an open one.
//   * DOORWAYS ARE NARROWER THAN THE HORIZON. A 0.9 m door against a 0.6 m
//     robot radius leaves 0.15 m each side. A planner that requires a clear
//     2 s swept tube cannot fit one through a door at any speed.
//   * WALLS ARE FLAT AND OFTEN UNTEXTURED. Painted plaster is the glass-facade
//     problem again, at 2 m instead of 40.
struct IndoorParams {
    float sizeM      = 24.f;    // building footprint, square
    float cell       = 0.05f;   // 5 cm -- door frames and chair legs are the point
    float ceilM      = 2.4f;    // ceiling height
    float wallM      = 0.12f;   // internal wall thickness
    float roomM      = 5.0f;    // nominal room pitch
    float doorW      = 0.9f;    // doorway width
    float doorH      = 2.0f;
    // PAINTED PLASTER IS NOT FEATURELESS, and the first value here (0.10) was
    // pessimism rather than measurement. It sat below `texThresh` 0.25, so every
    // wall returned NOTHING and the indoor map came out empty -- which then read
    // as a planner failure. Real interior walls carry skirting, door frames,
    // sockets, switches, picture rails, scuffs, wallpaper weave, corner shadows
    // and non-uniform lighting; a genuinely blank five-metre wall is the
    // exception. 0.35 clears the threshold with margin, which is the honest
    // default. `blankFrac` keeps the hard case available deliberately rather
    // than imposing it everywhere.
    float wallTex    = 0.35f;
    float blankTex   = 0.08f;   // the genuinely featureless wall
    float blankFrac  = 0.15f;   // ...and how many walls are like that
    float clutterTex = 0.55f;
    float furnishFrac= 0.55f;   // fraction of rooms that get furniture
    unsigned seed    = 1;
};
void genIndoor(VoxelWorld& w, const IndoorParams& p);

// ROAD -- a corridor problem with thin vertical furniture and overhead wires.
//
// Chosen because it isolates the failure mode the forest hides: the obstacles
// that matter are FEW, THIN and TALL against a wide open background, which is
// the worst case for a stereo mapper (sub-pixel width at range) and the easiest
// case for an openness histogram (almost everything is open). If the two
// planners differ anywhere, they differ here.
struct RoadParams {
    float lengthM    = 200.f;
    float widthM     = 40.f;    // full corridor including verges
    float cell       = 0.10f;
    float laneM      = 7.0f;    // carriageway width
    float poleEveryM = 25.f;    // lamp post pitch
    float poleR      = 0.08f;
    float poleH      = 8.0f;
    float wireH      = 6.5f;    // catenary height -- 8 cm wire, the thin case
    float wireR      = 0.04f;
    int   nVehicles  = 12;
    int   nSigns     = 10;
    bool  wires      = true;
    unsigned seed    = 1;
};
void genRoad(VoxelWorld& w, const RoadParams& p);

struct ForestParams {
    float sizeM      = 200.f;
    float cell       = 0.25f;
    float topM       = 26.f;
    // Boreal managed forest: ~800-1600 stems/ha is typical. 1200/ha over a
    // 200x200 m plot (4 ha) is ~480 trees.
    float stemsPerHa = 1200.f;
    float dbhMinM    = 0.10f;   // trunk diameter at breast height
    float dbhMaxM    = 0.35f;
    float canopyBase = 0.45f;   // crown starts at this fraction of tree height
    float undergrowth= 0.15f;   // fraction of ground cells with low scrub
    // TRAILS. A managed boreal forest is not a uniform Poisson field of stems;
    // it is threaded with skid roads, ditch lines and footpaths, and those are
    // precisely the structures a low-flying aircraft should use. They also make
    // the harness discriminating: uniform forest rewards any planner that
    // wanders competently, whereas a trail asks whether the planner can FIND
    // and HOLD a corridor, which is a strictly harder and more useful question.
    // DENSITY BANDS. A real stand is not uniform: it has thickets, ordinary
    // forest, and open ground you can actually make progress through. A uniform
    // Poisson field rewards any planner that wanders competently; banded density
    // asks the harder question -- does it FIND the open route and commit to it,
    // and does it slow down when the stand closes in?
    //
    // bandsY divides the world along +y into equal bands and multiplies
    // stemsPerHa by bandMul[i % bandMul.size()]. Empty = uniform (old behaviour).
    std::vector<float> bandMul;
    // Band axis. false = bands run ACROSS the flight path (+y), so the aircraft
    // must fly THROUGH each density in turn -- no choice; that tests speed
    // modulation. true = bands run ALONG the flight path (+x), giving parallel
    // lanes of differing density side by side, so a goal straight ahead forces a
    // CHOICE: plough through the thicket or divert to the clear lane. The second
    // is the realistic question -- you do not want to navigate extreme clutter,
    // you want to avoid it.
    bool  bandAlongX = false;
    int   trails     = 3;
    float trailWidthM= 3.5f;    // cleared width; 0 disables trails entirely
    // TRUNK TEXTURE, and getting this wrong made every safety number in this
    // project optimistic about the one obstacle that kills you.
    //
    // The original value was 0.85 -- the highest texture in the world -- on the
    // reasoning that "bark is strongly textured, which is why forests are
    // navigable at all". That reasoning never accounted for BACKLIGHTING. Real
    // depth images from a boreal stand show the ground resolved beautifully and
    // the trunks as solid holes: bark in shadow against bright sky is a
    // low-contrast surface, and a matcher cannot correlate what it cannot see.
    //
    // The range straddles texThresh (0.25) deliberately. Some trunks are
    // marginal and drop out in patches, most in reasonable light resolve fine.
    //
    // 0.15-0.55 was tried first and was an OVER-CORRECTION from a single
    // screenshot: it put the median at 0.35, below the 0.40 cliff in the
    // tolerance curve, and made a quarter of all trunks completely invisible.
    // One image of unknown provenance does not justify assuming the worst case
    // is typical. Bark in reasonable light genuinely is textured -- the
    // original 0.85 was wrong about backlighting, not about bark.
    //
    // 0.30-0.75 puts the median at 0.525, so most trunks resolve, a minority
    // drop out in patches, and none are wholly invisible. Still a guess, and
    // still the parameter to calibrate first: photograph a backlit trunk, run
    // build/bark_contrast, and set this from the measurement rather than from
    // anyone's screenshot.
    float trunkTexMin = 0.30f;
    float trunkTexMax = 0.75f;
    unsigned seed    = 1;
};

// Trail centrelines, in the same ENU metres as the world. Optional output --
// the sim uses them to start on a trail and aim along it, which is the only way
// to test trail-following rather than trail-crossing.
using Trail = std::vector<std::array<float, 2>>;
void genForest(VoxelWorld& w, const ForestParams& p,
               std::vector<Trail>* trailsOut = nullptr);

// --- cul-de-sac: the world that tests whether a ROUTER is needed ------------
//
// Every world in this harness so far rewards a purely reactive planner, and
// the measurements say so: routing was never safer and usually slower, in
// forest and city alike. But that is an argument about THESE worlds, not about
// routers. A reactive planner with a 12 m horizon cannot see out of a dead
// end, and until the harness contains one, "the router does not earn its keep"
// is a statement about a gap in the test set.
//
// So: a three-sided pocket straddling the straight line from spawn to goal.
// The aircraft is lured in -- the goal bearing points directly through it --
// and to escape it must abandon that bearing entirely, fly back out of the
// mouth, and go around the outside. That is precisely the manoeuvre a horizon
// of 12 m cannot plan and a horizon of 25 m can.
//
// The walls are WELL TEXTURED on purpose. This is a planning test, and if the
// walls were hard to see it would silently become a perception test instead --
// the aircraft would fly into one rather than being trapped by it, and the
// result would answer a different question than the one asked.
// ---------------------------------------------------------------------------
// GALLERY -- a world built to be LOOKED AT through the first-person voxel view.
//
// THE PROBLEM IT SOLVES. The FPV is a three-rung ladder: 0.25 m voxels out to
// about 3.5 m, then 1.0 m, then 2.0 m (see VoxelEnv::renderFrame). A forest
// through that ladder is mush -- a 0.3 m trunk is one voxel on the fine rung,
// invisible on the coarse one, and lands in a different place on each because
// nothing in the scene is aligned to anything. The geometry appears to CHANGE
// as you approach it, which is exactly the impression a demo must not give,
// because it is indistinguishable from the map being broken.
//
// THE RULE. Every surface here sits on a 2.0 m lattice and every extent is a
// multiple of 2.0 m. 2.0 is the COARSEST rung's cell, and the finer rungs are
// exact divisors of it -- 2.0 / 1.0 / 0.25 -- so one wall face is one coarse
// voxel, four mid voxels, sixty-four fine ones, covering the same volume. The
// silhouette is then identical at all three resolutions: approaching a wall
// subdivides it and never moves it.
//
// THE LATTICE HAS A PHASE, and the spawn sets it. VoxelMap::init puts its
// origin at centre - nx*cell/2, and those half-extents are 30.0, 64.0 and
// 128.0 m for the three rungs -- all multiples of 2.0. So a spawn whose x and
// y are multiples of 2.0 m puts all three map lattices in phase with each
// other AND with this world. genGallery therefore returns a lattice-aligned
// start and goal rather than letting a caller pick one; getting that wrong
// undoes everything above and looks like nothing in particular.
//
// (VERTICAL IS HALF A CELL OUT and stays that way. The coarse map's z origin
// is centre - nz*cell*0.25 = 21.0 m with nz=42, which is odd, so no spawn
// height can bring the coarse rung's horizontal planes into phase with the
// other two. Changing nz to 44 would fix it and would also move every number
// in docs/ by changing what every world's observation contains, so it is not
// done here. The visible cost is that the TOPS of far-away blocks can sit a
// metre off; their sides, which is what you fly between, are exact.)
struct GalleryParams {
    float sizeM   = 160.f;
    float cell    = 0.25f;
    // THE LATTICE. Not a taste parameter -- it must equal the coarsest map
    // rung's cell or the whole argument above collapses. It is here so the
    // reason is written down next to the number, not so it can be tuned.
    float latticeM = 2.0f;
    // DENSITY IS THE POINT. A demo of an obstacle-avoiding planner in an open
    // field shows an aircraft flying straight. Every one of these exists to
    // put something in the way and keep it there:
    float pitchM  = 14.f;   // ROOM pitch: interior is this minus one wall
    float fillFrac = 0.92f; // how many plan cells get a feature at all. The
                            // first version left 12% empty and the empties
                            // joined up into open ground
    float clearM  = 4.f;    // the narrowest lane left between structures. Below
                            // about 3 m the swept-sphere test rejects
                            // everything and the aircraft simply stops, which
                            // looks like a broken policy rather than a tight
                            // world -- see the measurement in RUN_ME
    // THE FRACTION OF EDGES WITH NO DOORWAY. A room with four doorways is a
    // crossroads; with one it is a dead end that has to be backed out of. Too
    // high and the world stops being connected, which is not a hard failure --
    // the aircraft simply never leaves the first few rooms.
    float wallFrac = 0.28f;
    // TALL ENOUGH THAT OVER IS NOT A ROUTE. The aircraft flies at 4 m and can
    // climb; obstacles it can top are obstacles it does not have to avoid.
    float minHM   = 14.f, maxHM = 24.f;  // block heights, rounded to the lattice
    bool  ceiling = false;  // hall: a roof, so the map closes overhead
    float tex     = 0.62f;  // strongly textured: this shows mapping, not stereo
    unsigned seed = 1;
};
// Returns a start and goal that are ON the lattice -- see the note above.
void genGallery(VoxelWorld& w, const GalleryParams& p,
                float* startX, float* startY, float* goalX, float* goalY);

struct CulDeSacParams {
    float sizeM   = 200.f;
    float cell    = 0.5f;
    float wallH   = 25.f;   // taller than the map is deep, so climbing out is
                            // not a loophole the test accidentally allows
    float wallT   = 4.f;
    float mouthY  = 70.f;   // pocket opens toward -y, closed end at mouthY+depth
    float depthM  = 60.f;
    float widthM  = 56.f;   // internal clear width
    float tex     = 0.65f;  // easy to see: this tests planning, not perception
    float clutter = 0.4f;   // scattered pillars outside, so it is not a bare plane
    unsigned seed = 1;
};
void genCulDeSac(VoxelWorld& w, const CulDeSacParams& p);


// --- MAZE -- the cul-de-sac repeated until it is a routing problem ----------
//
// WHY A MAZE IS A DIFFERENT TEST. genCulDeSac has ONE trap and the escape is
// always behind you; a reactive layer that backs out solves it. A maze has a
// trap at every junction, and the correct move at a dead end is to commit to a
// branch you have already rejected once. That is the first world here that
// cannot be flown on local clearance alone.
//
// It also stresses two things measured elsewhere in this tree and never
// together. UNKNOWN IS NOT FREE: an unexplored corridor and a dead end look
// identical until the far wall is inside marking range, so a planner that
// scores unknown as open will prefer whichever branch it has looked at least.
// And CORRIDOR DEGENERACY: scan_match_check showed that a corridor pins almost
// nothing -- translation along it is unobservable and yaw is below the map's
// angular resolution -- so this is also the honest worst case for any odometry
// that leans on geometry.
//
// GENERATED BY RANDOMISED DEPTH-FIRST SEARCH on a cell grid, which produces a
// PERFECT maze: exactly one path between any two points, no loops. That is the
// hard version deliberately -- a maze with loops lets a wrong turn recover by
// going round, and the failure being tested here is the one where it cannot.
//
// Walls are WELL TEXTURED for the same reason genCulDeSac's are: this is a
// planning test, and walls that are hard to see would silently make it a
// perception test with a different answer.
// RANDOM-SHAPE CORRIDORS -- the maze's topology without its grid.
//
// A generated maze is rectilinear: every corridor is axis-aligned, every
// junction is a right angle, and every corridor is the same width. A policy
// can do well there by learning "follow the axis, turn 90 deg at a wall",
// which is a rule about mazes rather than about corridors. These are carved by
// walking random polylines through solid rock, so headings are arbitrary,
// widths vary along the length, and branches leave at whatever angle the walk
// happened to have. Dead ends occur naturally because a branch can wander into
// rock and stop.
struct CorridorParams {
    float sizeM     = 140.f;
    float cell      = 0.25f;
    float wallH     = 5.0f;    // open-topped, like the maze: climbing out is a
                               // legal escape and the climb cost is under test
    float widthMin  = 2.5f;    // clear width, varied along each path
    float widthMax  = 6.5f;
    int   nPaths    = 4;       // one trunk plus branches off it
    float stepM     = 7.f;     // polyline segment length
    float turnDeg   = 60.f;    // biggest heading change between segments
    float tex       = 0.6f;
    unsigned seed   = 1;
};
// Hands back the ends of the trunk path, which are the furthest-apart points
// the carving is known to connect -- picking a start and goal at random in a
// corridor world risks an unreachable pair, and an impossible episode teaches
// a policy that the task is impossible.
void genCorridor(VoxelWorld& w, const CorridorParams& p,
                 float* startE = nullptr, float* startN = nullptr,
                 float* goalE = nullptr, float* goalN = nullptr);

struct MazeParams {
    float cell     = 0.25f;
    int   cellsX   = 8, cellsY = 8;   // maze cells, not voxels
    float corridorM = 4.0f;           // clear width of a corridor
    float wallT    = 0.5f;
    float wallH    = 3.0f;            // a ceiling would make it indoor; this is
                                      // open-topped, so climbing out IS possible
                                      // and the climb penalty is under test too
    float tex      = 0.65f;
    bool  ceiling  = false;           // close the top: then it is a real maze
    unsigned seed  = 1;
};
// `startM`/`goalM` receive the world-space centres of the entry and exit cells,
// because a maze whose spawn is not in a corridor is not a maze test.
void genMaze(VoxelWorld& w, const MazeParams& p,
             float* startX = nullptr, float* startY = nullptr,
             float* goalX = nullptr, float* goalY = nullptr);


// --- the hedge, and it exists because the field disagreed with the harness ---
//
// A real bush fence, plainly visible in the depth image at eight metres,
// produced NOT ONE occupied cell. The mechanism turned out to be the rays that
// pass THROUGH its gaps carving free the very cells its own twigs had marked --
// and the harness could not reproduce it, because `genForest` contains trunks
// and nothing else. `NOTES.md` has recorded that gap as blocking for weeks:
// trunks are the easy case, and thin porous structure is what a hedge, a wire
// fence, a branch and a power line all are.
//
// So this scene is built to be hard in exactly that way and no other:
//
//   * a fence line of THIN members -- posts an eighth of a metre across, rails
//     thinner still -- with gaps far wider than a map cell, so most rays go
//     straight past and only a few terminate on it;
//   * a hedge band grown along it at a settable FILL FRACTION, which is the one
//     parameter that decides whether the carve wins or the mark does;
//   * a BACKDROP well behind it, and this is the part that is easy to leave out.
//     Without something for the passing rays to hit, they return nothing, carve
//     nothing, and the failure cannot occur at all. The field had a street
//     behind the hedge; the harness needs one too.
//
// Everything is well textured EXCEPT the hedge, which is deliberately not: a
// bush fence in shade against a bright sky is the case that failed, and making
// it easy to see would quietly turn a perception test into a geometry one.
struct HedgeParams {
    // THE WORLD IS BUILT FINER THAN THE MAP, AND IT HAS TO BE.
    //
    // Every other generator takes the MAP's cell size, so the finest thing that
    // can exist in the harness is one map cell -- a quarter of a metre. A hedge
    // made of quarter-metre twigs is not a hedge, it is a perforated wall, and
    // it passes mappers that a real hedge defeats. That is exactly why the field
    // disagreed with the simulator and why `NOTES.md` has "no thin obstacles"
    // recorded as blocking.
    //
    // So this scene carries its own resolution and its own extent, sized around
    // the spawn rather than around the map grid: 30 m of world at 0.04 m is
    // 750 x 750 x 300 cells, which is affordable precisely because it does not
    // have to be 200 m wide.
    float sizeM      = 30.f;
    float cell       = 0.04f;
    float topM       = 12.f;
    float spawnE     = 30.f;   // where the aircraft will be placed
    float spawnN     = 15.f;
    float standoffM  = 4.0f;   // hedge this far in front of the spawn
    float backdropM  = 14.0f;  // and a treeline this far, for the rays that pass
    float hedgeH     = 1.8f;
    float hedgeT     = 0.5f;   // thickness front to back
    float twigM      = 0.04f;  // twig thickness -- ONE CENTIMETRE-SCALE cell
    float fill       = 0.10f;  // fraction of twig cells actually solid
    float hedgeTex   = 0.18f;  // BARK IN SHADE. The case that failed.
    float postEveryM = 1.2f;
    float postW      = 0.12f;
    float groundTex  = 0.60f;
    unsigned seed    = 1;
};
void genHedgeRow(VoxelWorld& w, const HedgeParams& p);

// --- HIGH-DEFINITION worlds (voxel_world_hd.cpp) ----------------------------
//
// Built at 0.125 m with MATERIALS (see Material), for flying through places
// that look like places: a town and a woodland. Everything a sensor sees is
// still geometry plus the texture byte -- glass and water get almost none,
// as stereo fails on them for real -- so these worlds are as hard to MAP as
// they look. The older worlds are untouched; every number measured on them
// stands.

// Where a world wants the aircraft to start and to aim (bench's goal), and
// the ground height under each: the woodland's ground is not flat.
struct WorldSpawn {
    float sx = 0, sy = 0, sGround = 0;
    float gx = 0, gy = 0, gGround = 0;
};

// A residential grid: asphalt streets with dashed centre lines and zebra
// crossings, raised pavements and kerbs; detached houses (brick or plaster,
// one or two storeys, gable roofs in tile or slate, framed windows of glass,
// a door, a chimney) set back on lawns; driveways; picket fences and hedges;
// garden and street trees; parked cars (glass cabins); lamp posts; wooden
// utility poles carrying overhead power lines along the street and service
// drops to the houses -- the thinnest, hardest-to-see obstacles here.
struct TownParams {
    float cell = 0.125f;
    float sizeM = 96.f;
    float heightM = 14.f;
    float blockM = 40.f;        // street centre to street centre
    float roadM = 7.f;          // carriageway
    float pavementM = 2.2f;     // each side
    int   carsPerStreet = 4;
    bool  powerLines = true;
    unsigned seed = 1;
};
void genTown(VoxelWorld& w, const TownParams& p, WorldSpawn* spawn = nullptr);

// A DRONE DOCK at (x, y) on ground whose top is `floorZ`: whatever stood
// within 2.5 m is cleared (a dock is not put in a hedge), one wall cell thick
// (at least 0.12 m) round an opening 2 * halfM across, wallM high (metal),
// and under the opening one level layer, its top at floorZ, is the pad (white
// paint).
// Axis-aligned. The flights (kestrel sitl --dock) and the ground station's
// synthetic map (kestrel gcs --synth-map --dock) carve the same box.
void carveDock(VoxelWorld& w, float x, float y, float floorZ, float halfM = 0.8f, float wallM = 0.5f);

// Mixed temperate woodland on rolling ground: spruce (whorls of branches, dead
// lower twigs), broadleaf (limbs forking into gappy canopies) and birch;
// saplings, bushes, fallen logs, stumps and boulders; a winding stream with
// banks; a dirt trail; grassy clearings. The ground is litter, moss, grass,
// dirt and rock by place.
struct WoodlandParams {
    float cell = 0.125f;
    float sizeM = 80.f;
    float heightM = 22.f;
    float stemsPerHa = 650.f;   // trees taller than 4 m
    float coniferFrac = 0.45f;
    float hillM = 1.6f;         // relief amplitude
    bool  stream = true;
    unsigned seed = 1;
    // AS A TILE OF A LARGER WORLD (genRegion). Unset, the wood is what it
    // always was. x0, y0: where this tile's (0, 0) is in the larger world --
    // the floor's noise is drawn in ITS coordinates, so tiles meet. groundAt:
    // the larger world's ground height there (replaces the relief and the
    // stream). wooded: where trees and undergrowth may stand. trail: the
    // walking trail and its clearing.
    float x0 = 0.f, y0 = 0.f;
    // The world's floor: what is below it is not drawn (a tile's buried dirt
    // is laid by the region in whole bricks). 0 for a wood on its own.
    float zBase = 0.f;
    std::function<float(float, float)> groundAt;
    std::function<bool(float, float)> wooded;
    bool  trail = true;
};
void genWoodland(VoxelWorld& w, const WoodlandParams& p, WorldSpawn* spawn = nullptr);

// A REGION: about a kilometre of country at the same 12.5 cm -- rolling
// ground; a town (genTown, set into the terrain); forest everywhere else
// (genWoodland tiles on the region's own ground, planted only in their own
// cores so no crown is cut at a seam, overhanging into the next); a lake
// with a level surface, banks, reeds and a jetty; fields, ploughed or
// meadow, fenced with posts and wire; an asphalt road out of the town with
// power lines along it, and gravel tracks to the lake and into the forest; a
// meadow by the town for the dock. Sparse storage (a dense grid this size
// would be ~30 GB). Deterministic per seed; forest tiles build in parallel.
struct RegionParams {
    float cell = 0.125f;
    float sizeM = 1024.f;
    float heightM = 36.f;
    float townM = 240.f;            // the town's side
    float stemsPerHa = 600.f;
    int threads = 0;                // forest tiles at once; 0: the machine's cores (at most 8)
    bool verbose = true;            // progress on stdout
    unsigned seed = 1;
};
struct RegionLayout {
    float townX0 = 0, townY0 = 0, townS = 0, townZ = 0;        // the town's square, its ground height
    float lakeX = 0, lakeY = 0, lakeRx = 0, lakeRy = 0, lakeA = 0, lakeLevel = 0;
    struct Field { float x0, y0, x1, y1; int kind; };          // kind 0 ploughed, 1 meadow
    std::vector<Field> fields;
    struct Road { std::vector<std::array<float, 2>> pts; float halfW; bool asphalt; };
    std::vector<Road> roads;                                    // centre lines, 1 m apart
    float dockX = 0, dockY = 0, dockZ = 0;                      // the meadow the dock is on
    float jettyX = 0, jettyY = 0;                               // the lake's jetty (bench's goal)
};
void genRegion(VoxelWorld& w, const RegionParams& p, WorldSpawn* spawn = nullptr, RegionLayout* layout = nullptr);
// THE SAME REGION, BUILT ONCE PER PROCESS. A run that plans a tour, writes the
// ground station's map and then flies would otherwise build ~2 GB three
// times. Kept until regionSharedRelease() (or a different seed / size).
std::shared_ptr<VoxelWorld> regionShared(const RegionParams& p, WorldSpawn* spawn = nullptr,
                                         RegionLayout* layout = nullptr);
void regionSharedRelease();

// THE WORLD CACHE: built worlds kept on disk (VoxelWorld::save/load), so the
// next run of the same world loads in seconds instead of building for a
// minute and more. In KESTREL_WORLD_CACHE if set ("off": no cache), else
// ./kestrel_cache; the newest few kept. `stamp` says what built it -- the
// generator's own build (worldGenStamp) and its parameters -- and a file whose
// stamp differs is rebuilt, never used. `meta`: the caller's own bytes kept
// beside it (the spawn, the layout).
const char* worldGenStamp();
std::string worldCacheDir();
bool worldCacheGet(const std::string& name, const std::string& stamp, VoxelWorld& w, std::string& meta);
void worldCachePut(const std::string& name, const std::string& stamp, const VoxelWorld& w, const std::string& meta);

// A REAL PLACE: the same kilometre-class world as genRegion, but laid out from
// data instead of dice -- a map folder's terrain, OpenStreetMap's buildings,
// roads and land use, and (where the map has no land use) a land-cover raster
// read off the imagery. Everything is in LOCAL metres, (0, 0) the south-west
// corner, +x east, +y north; nav-sim/place_world.cpp makes one of these from a
// `kestrel gcs --fetch-map` folder. What the data does not say is filled in the
// region's way: the forest is genWoodland's (species, undergrowth, crowns) on
// the real ground, a field is ploughed or grass, a building with no height has
// one guessed from its size.
struct PlaceData {
    float sizeM = 1024.f;
    // The ground: elevation (metres, any datum) on a square grid, row-major,
    // sample (i, j) at (i * groundStep, j * groundStep). Empty: flat.
    float groundStep = 2.f;
    int groundN = 0;
    std::vector<float> ground;
    struct Building {
        std::vector<std::array<float, 2>> ring;
        float heightM = 0.f;            // to the eaves; 0: from levels, or guessed from the footprint
        int levels = 0;
        bool flatRoof = false;          // OSM roof:shape=flat, or a big footprint
    };
    std::vector<Building> buildings;
    enum Surface { ASPHALT = 0, GRAVEL = 1, PATH = 2 };
    struct Road { std::vector<std::array<float, 2>> line; float halfW = 3.f; int surface = ASPHALT; };
    std::vector<Road> roads;
    enum Cover { UNKNOWN = 0, FOREST = 1, WATER = 2, FIELD = 3, MEADOW = 4, GARDEN = 5, BARE = 6 };
    struct Area { std::vector<std::array<float, 2>> ring; int cover = FOREST; };
    std::vector<Area> areas;            // OSM land use; later areas win
    // Land cover off the imagery, for where no area says: Cover per cell,
    // row-major, coverN x coverN cells of coverStep.
    float coverStep = 4.f;
    int coverN = 0;
    std::vector<uint8_t> cover;
    // Where the dock goes; < 0: an open, level spot near the middle is found.
    float dockX = -1.f, dockY = -1.f;
};
struct PlaceGenParams {
    float cell = 0.125f;
    float headroomM = 36.f;             // air above the highest ground
    float stemsPerHa = 600.f;           // forest
    float gardenStemsPerHa = 70.f;      // gardens and parks: a tree here and there
    int threads = 0;
    bool verbose = true;
    unsigned seed = 1;                  // what the data leaves to chance
};
// The world's ground is laid with its lowest point ~2 m above z = 0.
// layout: the dock (dockX/Y/Z), and the roads; the town/lake fields are 0.
void genPlace(VoxelWorld& w, const PlaceData& d, const PlaceGenParams& p, WorldSpawn* spawn = nullptr,
              RegionLayout* layout = nullptr);

// --- real-data importers ---------------------------------------------------
//
// Both are deliberately dumb text formats so you can produce them with a few
// lines of Python from whatever source you have, rather than linking a GIS
// stack into a flight-adjacent repo.

// Buildings as extruded footprints. One building per line:
//     height_m  x0 y0  x1 y1  x2 y2 ...        (metres, ENU, polygon closed
//                                               implicitly, any vertex count)
// Produce with Overpass + pyproj:
//     [out:json];way["building"](bbox);out geom;
// then project lat/lon to a local ENU metre frame and write this format.
bool loadOsmBuildings(VoxelWorld& w, const std::string& path,
                      float cell, float pad = 20.f);

// LiDAR / photogrammetry point cloud, one "x y z" per line in ENU metres.
// Every point marks its cell solid. Works directly on national open LiDAR
// (e.g. Finland's MML 5 pts/m^2) after a coordinate shift.
// `groundZ` fills everything below the lowest return in each column so the
// ground is solid rather than a one-voxel shell -- otherwise rays pass under it.
bool loadLidarXyz(VoxelWorld& w, const std::string& path,
                  float cell, bool fillGround = true);

}  // namespace sim
