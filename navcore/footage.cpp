#include "footage.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include <opencv2/core/utility.hpp>

namespace sim {

namespace {

// A stable per-cell value in [0,1), so each voxel keeps its own shade from
// frame to frame. Hashing PIXELS instead would make the footage shimmer as
// the aircraft moves -- noise that looks like a sensor artefact.
float cellHash(int x, int y, int z) {
    uint32_t h = uint32_t(x) * 73856093u ^ uint32_t(y) * 19349663u ^
                 uint32_t(z) * 83492791u;
    h ^= h >> 13; h *= 0x5bd1e995u; h ^= h >> 15;
    return float(h & 0xffffu) / 65536.f;
}

cv::Vec3f mix(const cv::Vec3f& a, const cv::Vec3f& b, float t) {
    return a * (1.f - t) + b * t;
}

// --- the high-definition look (VoxelWorld materials) -----------------------
cv::Vec3f rgb(float r, float g, float b) { return cv::Vec3f(b, g, r); }

// Base colour and how much each voxel may vary from it.
struct MatLook { cv::Vec3f c; float vary; };
const MatLook& look(uint8_t m) {
    static const MatLook L[M_COUNT] = {
        {rgb(0.5f, 0.5f, 0.5f), 0.f},        // M_NONE (unused)
        {rgb(0.30f, 0.50f, 0.19f), 0.22f},   // GRASS
        {rgb(0.45f, 0.35f, 0.24f), 0.18f},   // DIRT
        {rgb(0.42f, 0.31f, 0.19f), 0.28f},   // LITTER
        {rgb(0.29f, 0.41f, 0.17f), 0.22f},   // MOSS
        {rgb(0.58f, 0.55f, 0.50f), 0.20f},   // GRAVEL
        {rgb(0.52f, 0.51f, 0.49f), 0.18f},   // ROCK
        {rgb(0.16f, 0.27f, 0.33f), 0.06f},   // WATER
        {rgb(0.22f, 0.22f, 0.23f), 0.07f},   // ASPHALT
        {rgb(0.92f, 0.91f, 0.86f), 0.04f},   // PAINT
        {rgb(0.66f, 0.65f, 0.62f), 0.08f},   // CONCRETE
        {rgb(0.76f, 0.75f, 0.72f), 0.05f},   // KERB
        {rgb(0.60f, 0.28f, 0.20f), 0.14f},   // BRICK
        {rgb(0.89f, 0.85f, 0.75f), 0.05f},   // PLASTER
        {rgb(0.78f, 0.84f, 0.86f), 0.05f},   // PLASTER2
        {rgb(0.57f, 0.21f, 0.15f), 0.12f},   // ROOF (terracotta)
        {rgb(0.26f, 0.28f, 0.31f), 0.10f},   // ROOF2 (slate)
        {rgb(0.10f, 0.13f, 0.16f), 0.02f},   // GLASS
        {rgb(0.93f, 0.93f, 0.91f), 0.03f},   // FRAME
        {rgb(0.36f, 0.20f, 0.12f), 0.06f},   // DOOR
        {rgb(0.56f, 0.41f, 0.27f), 0.14f},   // WOOD
        {rgb(0.46f, 0.48f, 0.51f), 0.06f},   // METAL
        {rgb(0.09f, 0.09f, 0.10f), 0.02f},   // WIRE
        {rgb(0.68f, 0.09f, 0.09f), 0.03f},   // CAR_RED
        {rgb(0.12f, 0.24f, 0.58f), 0.03f},   // CAR_BLUE
        {rgb(0.90f, 0.90f, 0.90f), 0.02f},   // CAR_WHITE
        {rgb(0.15f, 0.16f, 0.18f), 0.03f},   // CAR_DARK
        {rgb(0.06f, 0.06f, 0.06f), 0.02f},   // TYRE
        {rgb(0.33f, 0.25f, 0.18f), 0.20f},   // BARK
        {rgb(0.86f, 0.85f, 0.80f), 0.06f},   // BIRCH
        {rgb(0.23f, 0.44f, 0.14f), 0.30f},   // LEAF
        {rgb(0.40f, 0.56f, 0.17f), 0.28f},   // LEAF2
        {rgb(0.11f, 0.28f, 0.13f), 0.26f},   // CONIFER
        {rgb(0.17f, 0.37f, 0.13f), 0.22f},   // HEDGE
        {rgb(0.47f, 0.42f, 0.35f), 0.15f},   // DEADWOOD
        {rgb(0.91f, 0.91f, 0.88f), 0.05f},   // FENCE (white-painted slats)
    };
    return L[m < M_COUNT ? m : 0];
}

// Sub-voxel detail: a stable hash at `per` cells per metre, so a surface
// shows grain finer than the voxel -- tied to the world, never shimmering.
float grain(float x, float y, float z, float per) {
    return cellHash(int(std::floor(x * per)) + 101, int(std::floor(y * per)) + 211,
                    int(std::floor(z * per)) + 307);
}

}  // namespace

namespace {
// One material surface: colour, its pattern at real scale, light (sun,
// sky, cast shadow), contact shading. Glass and water reflect the sky.
cv::Vec3f shadeMaterial(const VoxelWorld& world, uint8_t mat, float hx, float hy, float hz,
                        int cx, int cy, int cz, float nx, float ny, float nz,
                        float dx, float dy, float dz, float t, float sx, float sy, float sz,
                        const cv::Vec3f& skyHor, const cv::Vec3f& skyTop, const FootageStyle& style) {
    const MatLook& L = look(mat);
    // Detail fades with range: past ~20 m a 5 cm pattern is finer than a pixel
    // and would alias into noise.
    const float near = std::max(0.f, 1.f - t / 22.f);
    const float k = cellHash(cx, cy, cz) - 0.5f;
    const float g = grain(hx, hy, hz, 20.f) - 0.5f;
    cv::Vec3f base = L.c * (1.f + L.vary * (0.7f * k + 0.5f * near * g));

    // Along-the-face coordinate for patterns on walls.
    const float along = std::fabs(nx) > 0.5f ? hy : hx;
    if (mat == M_BRICK) {
        // 65 mm courses, 215 mm bricks, half-bond, light mortar.
        const float course = hz / 0.075f;
        const int row = int(std::floor(course));
        const float bu = (along + (row & 1) * 0.11f) / 0.225f;
        const bool mortar = (course - row) < 0.14f || (bu - std::floor(bu)) < 0.05f;
        if (mortar && std::fabs(nz) < 0.5f) base = mix(base, rgb(0.80f, 0.78f, 0.74f), 0.75f * near);
        base *= 1.f + 0.10f * near * (cellHash(row, int(std::floor(bu)), 5) - 0.5f);
    } else if (mat == M_ROOF || mat == M_ROOF2) {
        // Tile courses every 0.21 m up the slope; a shadowed lip on each.
        const float c = (hz + 0.5f * along) / 0.21f;
        if (c - std::floor(c) < 0.18f) base *= 1.f - 0.28f * std::max(0.25f, near);
    } else if (mat == M_BIRCH) {
        if (grain(hx, hy, hz * 0.4f, 9.f) > 0.82f) base = rgb(0.12f, 0.11f, 0.10f);
    } else if (mat == M_PLASTER || mat == M_PLASTER2) {
        base *= 1.f + 0.04f * (grain(hx, hy, hz, 7.f) - 0.5f);
    } else if (mat == M_WOOD || mat == M_DOOR) {
        const float pl = along / 0.15f;
        if (pl - std::floor(pl) < 0.07f) base *= 1.f - 0.25f * near;
    }

    // Glass and water: mostly the sky, reflected; more so at grazing angles.
    if (mat == M_GLASS || mat == M_WATER) {
        const float cosi = std::fabs(dx * nx + dy * ny + dz * nz);
        const float fres = 0.18f + 0.62f * std::pow(1.f - cosi, 3.f);
        const float rz = dz - 2.f * (dx * nx + dy * ny + dz * nz) * nz;   // reflected z
        const cv::Vec3f refl = mix(skyHor, skyTop, std::max(0.f, std::min(1.f, rz * 2.5f)));
        float wob = 0.f;
        if (mat == M_WATER) wob = 0.12f * (grain(hx, hy, 0.f, 3.f) - 0.5f) * near;
        return mix(base, refl, std::min(0.95f, fres + wob));
    }

    // Light: sun with cast shadow, plus sky.
    float lam = std::max(0.f, nx * sx + ny * sy + nz * sz);
    if (style.shadows && lam > 0.f &&
        world.raycast(hx + nx * 0.02f, hy + ny * 0.02f, hz + nz * 0.02f, sx, sy, sz, 40.f) < 40.f)
        lam = 0.f;
    // Contact shading: solid neighbours around the cell in front of the face
    // darken corners and the insides of canopies.
    const int fx = cx + int(std::lround(nx)), fy = cy + int(std::lround(ny)), fz = cz + int(std::lround(nz));
    int occ = 0;
    for (int a = -1; a <= 1; ++a)
        for (int b = -1; b <= 1; ++b) {
            if (!a && !b) continue;
            if (std::fabs(nz) > 0.5f) occ += world.solid(fx + a, fy + b, fz);
            else if (std::fabs(nx) > 0.5f) occ += world.solid(fx, fy + a, fz + b);
            else occ += world.solid(fx + a, fy, fz + b);
        }
    const float ao = 1.f - 0.07f * float(occ);
    const float skyLight = 0.34f + 0.10f * std::max(0.f, nz);
    return base * (skyLight + 0.66f * lam) * ao;
}
}  // namespace

FootageStyle materialStyle() {
    FootageStyle s;
    s.skyTop = cv::Vec3f(0.88f, 0.60f, 0.33f);
    s.skyHor = cv::Vec3f(0.97f, 0.90f, 0.82f);
    s.hazeK = 0.55f;
    s.shadows = true;
    return s;
}

cv::Mat renderFootage(const VoxelWorld& world, const CamPose& pose,
                      int w, int h, float hfovDeg, float maxRangeM,
                      float groundZ, const FootageStyle& style) {
    CamParams cp;
    cp.width = std::max(16, w);
    cp.height = std::max(12, h);
    cp.hfovDeg = hfovDeg;
    cp.maxRangeM = maxRangeM;
    const DepthCamera cam(cp);

    // BGR, in 0..1. Sky pale at the horizon and deeper overhead; the haze
    // colour is the horizon, so distant things fade INTO the sky rather than
    // into grey -- which is what makes depth readable in a still frame.
    const cv::Vec3f skyTop = style.skyTop, skyHor = style.skyHor;
    // Low contrast between A and B on purpose: a strong per-voxel shade makes
    // every surface a checkerboard and the scene reads as blocks, not as a
    // place. The variation is there so a flat wall still shows its extent.
    const cv::Vec3f grassA = style.groundA, grassB = style.groundB;
    const cv::Vec3f warmA = style.warmA, warmB = style.warmB;
    const cv::Vec3f wallA = style.wallA, wallB = style.wallB;
    // Sun from the north-west, high. Unit length.
    const float sl = std::sqrt(0.35f * 0.35f + 0.5f * 0.5f + 0.8f * 0.8f);
    const float sx = -0.35f / sl, sy = 0.5f / sl, sz = 0.8f / sl;

    const float c = world.cell();
    cv::Mat out(cp.height, cp.width, CV_8UC3);
    // Rows are independent and every call below is const, so they split
    // across cores. Single-threaded this was 55-66 ms at 480x360 -- as much as
    // the step and the belief render together, halving the demo pane's rate.
    const CamRot rot(pose);
    cv::parallel_for_(cv::Range(0, cp.height), [&](const cv::Range& rows) {
    for (int v = rows.start; v < rows.end; ++v) {
        cv::Vec3b* row = out.ptr<cv::Vec3b>(v);
        for (int u = 0; u < cp.width; ++u) {
            float dx, dy, dz;
            cam.rayFor(rot, u, v, dx, dy, dz);
            float tex = 0.f;
            const float t = world.raycast(pose.e, pose.n, pose.u, dx, dy, dz,
                                          maxRangeM, &tex);
            const float up = std::max(0.f, std::min(1.f, dz * 2.5f));
            const cv::Vec3f sky = mix(skyHor, skyTop, up);
            cv::Vec3f col;
            if (t >= maxRangeM) {
                col = sky;
            } else {
                const float hx = pose.e + dx * t, hy = pose.n + dy * t,
                            hz = pose.u + dz * t;
                // The cell the ray ENTERED: a hair past the hit point.
                int cx, cy, cz;
                world.worldToCell(hx + dx * 1e-3f, hy + dy * 1e-3f,
                                  hz + dz * 1e-3f, cx, cy, cz);
                // Which face: the axis on which the hit point sits closest to
                // a cell boundary. The normal faces back along the ray.
                const float fx = (hx - world.ox()) / c - float(cx);
                const float fy = (hy - world.oy()) / c - float(cy);
                const float fz = (hz - world.oz()) / c - float(cz);
                const float ex = std::min(fx, 1.f - fx), ey = std::min(fy, 1.f - fy),
                            ez = std::min(fz, 1.f - fz);
                float nx = 0, ny = 0, nz = 0;
                if (ez <= ex && ez <= ey)      nz = dz > 0 ? -1.f : 1.f;
                else if (ex <= ey)             nx = dx > 0 ? -1.f : 1.f;
                else                           ny = dy > 0 ? -1.f : 1.f;

                // Fine per-voxel shade plus a gentle large-scale one, so broad
                // surfaces vary across metres rather than cell by cell.
                const float k = 0.6f * cellHash(cx, cy, cz) +
                                0.4f * cellHash(cx >> 3, cy >> 3, cz >> 3);
                // GROUND is an upward face well below the aircraft, or at the
                // stated terrain height. Worlds put their floor at different
                // heights, so a fixed Z alone painted most floors as walls.
                const bool ground = nz > 0.5f &&
                                    (hz <= groundZ + c || hz < pose.u - 0.7f);
                const uint8_t mat = world.hasMaterials() ? world.matAt(cx, cy, cz) : 0;
                if (mat != M_NONE) {
                    // THE FACE FROM GEOMETRY. The nearest-boundary guess above
                    // fails near a voxel's edges and picks a face that points
                    // into the solid -- black specks, and whole black lines
                    // across a terraced floor. A ray can only have entered
                    // through a face whose neighbour on its own side is empty:
                    // take the nearest of those.
                    {
                        const int sxs = dx > 0 ? -1 : 1, sys = dy > 0 ? -1 : 1, szs = dz > 0 ? -1 : 1;
                        const bool ox = std::fabs(dx) > 1e-6f && !world.solid(cx + sxs, cy, cz);
                        const bool oy = std::fabs(dy) > 1e-6f && !world.solid(cx, cy + sys, cz);
                        const bool oz = std::fabs(dz) > 1e-6f && !world.solid(cx, cy, cz + szs);
                        float best = 9.f;
                        int axis = -1;
                        if (ox && ex < best) { best = ex; axis = 0; }
                        if (oy && ey < best) { best = ey; axis = 1; }
                        if (oz && ez < best) { best = ez; axis = 2; }
                        if (axis >= 0) {
                            nx = axis == 0 ? float(sxs) : 0.f;
                            ny = axis == 1 ? float(sys) : 0.f;
                            nz = axis == 2 ? float(szs) : 0.f;
                        }
                    }
                    col = shadeMaterial(world, mat, hx, hy, hz, cx, cy, cz, nx, ny, nz,
                                        dx, dy, dz, t, sx, sy, sz, skyHor, skyTop, style);
                    const float fog = std::min(1.f, style.hazeK * std::pow(t / maxRangeM, 1.3f));
                    col = mix(col, sky, fog);
                    row[u] = cv::Vec3b(cv::saturate_cast<uint8_t>(col[0] * 255.f),
                                       cv::saturate_cast<uint8_t>(col[1] * 255.f),
                                       cv::saturate_cast<uint8_t>(col[2] * 255.f));
                    continue;
                }
                cv::Vec3f base;
                if (ground)            base = mix(grassA, grassB, k);
                else if (tex >= 0.45f) base = mix(warmA, warmB, k);   // bark, brick
                else                   base = mix(wallA, wallB, k);   // plaster, glass
                // Height tint so tall structure reads as tall.
                if (!ground) base *= 0.85f + 0.15f * std::min(1.f, hz / 6.f);
                if (ground && style.gridM > 0.f) {
                    // Lines on the lattice, a couple of cm wide.
                    const float gx = std::fabs(std::remainder(hx, style.gridM));
                    const float gy = std::fabs(std::remainder(hy, style.gridM));
                    if (std::min(gx, gy) < 0.03f + 0.002f * t) base *= 1.f - style.gridDark;
                }
                if (!ground && style.panelM > 0.f) {
                    // One tint per wall panel, from the panel's own cell, so
                    // it is fixed to the wall and does not shimmer.
                    const float pk = cellHash(int(std::floor(hx / style.panelM)) + 7,
                                              int(std::floor(hy / style.panelM)) + 11,
                                              int(std::floor(hz / style.panelM)));
                    base *= 1.f - style.panelTint * pk;
                }
                if (!ground && style.contactM > 0.f) {
                    const float above = hz - groundZ;
                    if (above < style.contactM)
                        base *= 0.6f + 0.4f * std::max(0.f, above / style.contactM);
                }

                float lam = std::max(0.f, nx * sx + ny * sy + nz * sz);
                if (style.shadows && lam > 0.f &&
                    world.raycast(hx + nx * 0.02f, hy + ny * 0.02f, hz + nz * 0.02f,
                                  sx, sy, sz, 40.f) < 40.f)
                    lam = 0.f;
                col = base * (0.45f + 0.55f * lam);
                // Haze: nothing at 0, full sky at the far end of the range.
                const float fog = std::min(1.f, style.hazeK * std::pow(t / maxRangeM, 1.3f));
                col = mix(col, sky, fog);
            }
            row[u] = cv::Vec3b(cv::saturate_cast<uint8_t>(col[0] * 255.f),
                               cv::saturate_cast<uint8_t>(col[1] * 255.f),
                               cv::saturate_cast<uint8_t>(col[2] * 255.f));
        }
    }
    });
    return out;
}

cv::Mat renderOrtho(const VoxelWorld& world, float westE, float northN, int w, int h, float mpp,
                    const FootageStyle& style, cv::Mat* truth) {
    cv::Mat out(h, w, CV_8UC3);
    if (truth) truth->create(h, w, CV_8U);
    const float sl = std::sqrt(0.35f * 0.35f + 0.5f * 0.5f + 0.8f * 0.8f);
    const float sx = -0.35f / sl, sy = 0.5f / sl, sz = 0.8f / sl;   // the footage's sun
    const float c = world.cell();
    const float top = world.oz() + float(world.nz()) * c + 0.5f;
    const float range = float(world.nz()) * c + 1.f;
    cv::parallel_for_(cv::Range(0, h), [&](const cv::Range& rows) {
    for (int v = rows.start; v < rows.end; ++v) {
        cv::Vec3b* row = out.ptr<cv::Vec3b>(v);
        uint8_t* trow = truth ? truth->ptr<uint8_t>(v) : nullptr;
        for (int u = 0; u < w; ++u) {
            const float e = westE + (float(u) + 0.5f) * mpp, n = northN - (float(v) + 0.5f) * mpp;
            const float t = world.raycast(e, n, top, 0.f, 0.f, -1.f, range, nullptr);
            cv::Vec3f col = style.groundA;
            uint8_t mat = M_NONE;
            if (t < range) {
                const float hz = top - t;
                int cx, cy, cz;
                world.worldToCell(e, n, hz - 1e-3f, cx, cy, cz);
                mat = world.hasMaterials() ? world.matAt(cx, cy, cz) : M_NONE;
                if (mat != M_NONE)
                    col = shadeMaterial(world, mat, e, n, hz, cx, cy, cz, 0.f, 0.f, 1.f, 0.f, 0.f, -1.f, t,
                                        sx, sy, sz, style.skyHor, style.skyTop, style);
            }
            if (trow) trow[u] = mat;
            row[u] = cv::Vec3b(cv::saturate_cast<uint8_t>(col[0] * 255.f), cv::saturate_cast<uint8_t>(col[1] * 255.f),
                               cv::saturate_cast<uint8_t>(col[2] * 255.f));
        }
    }
    });
    return out;
}

}  // namespace sim
