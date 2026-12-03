// The walls of an n x n arena and the distances asked of them: rays, echoes and clearance.
#pragma once

#include <initializer_list>
#include <math.h>
#include <stdint.h>

#include "spec/fixed/Rules.h"
#include "spec/measurements/Arena.h"

namespace world
{

constexpr int MAX_TILES = SECTION_B_SIZE_TILES;
constexpr float PITCH = TILE_PITCH_MM;
constexpr float WALL_T = WALL_THICKNESS_MM;
constexpr float FAR_MM = 1.0e9f; // no wall

// A point of the arena, mm.
struct Xy {
    float x;
    float y;
};

struct Rect {
    float x0, x1, y0, y1;
};

// How wide the tiles are. A hand-built maze is not on a grid: each column and row has its own
// width, drawn from [lo, hi] by `seed`. lo == hi is a regular grid.
struct Layout {
    float lo = PITCH;
    float hi = PITCH;
    uint32_t seed = 1u;
};

// Tile (i, j): column i from the west, row j from the south; the centre of (0, 0) is the origin.
// A side is 0 east, 1 north, 2 west, 3 south. Wall centrelines: lx[i] is the west side of column
// i, ly[j] the south side of row j.
struct Arena {
    int n = SECTION_A_SIZE_TILES;              // at most MAX_TILES
    bool vw[(MAX_TILES + 1) * MAX_TILES] = {}; // vw[i * n + j]: a wall on the west side of column i
    bool hw[MAX_TILES * (MAX_TILES + 1)] = {}; // hw[j * n + i]: a wall on the south side of row j
    Rect rect[2 * (MAX_TILES + 1) * MAX_TILES];
    int rects = 0;
    Layout layout; // set before reset(), which draws the widths from it
    float lx[MAX_TILES + 1] = {};
    float ly[MAX_TILES + 1] = {};

    Arena()
    {
        drawLines();
    }

    // Clear the walls; the tile widths are drawn again from `layout`.
    void reset(int size)
    {
        for (bool &w : vw) {
            w = false;
        }
        for (bool &w : hw) {
            w = false;
        }
        rects = 0;
        n = size;
        drawLines();
    }

    // A tile's centre.
    float cx(int i) const
    {
        return i >= 0 && i < n ? (lx[i] + lx[i + 1]) / 2 : PITCH * static_cast<float>(i);
    }
    float cy(int j) const
    {
        return j >= 0 && j < n ? (ly[j] + ly[j + 1]) / 2 : PITCH * static_cast<float>(j);
    }

    // The column or row a point is in; outside the maze, by the nominal pitch.
    int colOf(float x) const
    {
        return lineIndex(lx, x);
    }
    int rowOf(float y) const
    {
        return lineIndex(ly, y);
    }

    bool &side(int i, int j, int dir)
    {
        switch (dir) {
            case 0:
                return vw[(i + 1) * n + j];
            case 1:
                return hw[(j + 1) * n + i];
            case 2:
                return vw[i * n + j];
            default:
                return hw[j * n + i];
        }
    }

    const bool &side(int i, int j, int dir) const
    {
        return const_cast<Arena *>(this)->side(i, j, dir);
    }

    void closeOuterWalls()
    {
        for (int k = 0; k < n; ++k) {
            side(0, k, 2) = true;
            side(n - 1, k, 0) = true;
            side(k, 0, 3) = true;
            side(k, n - 1, 1) = true;
        }
    }

    // The wall flags as rectangles; call after the last change.
    void build()
    {
        rects = 0;
        for (int i = 0; i <= n; ++i) {
            for (int j = 0; j < n; ++j) {
                if (vw[i * n + j]) {
                    const float bx = lx[i];
                    rect[rects++] = {bx - WALL_T / 2, bx + WALL_T / 2, ly[j] - WALL_T / 2,
                                     ly[j + 1] + WALL_T / 2};
                }
            }
        }
        for (int j = 0; j <= n; ++j) {
            for (int i = 0; i < n; ++i) {
                if (hw[j * n + i]) {
                    const float by = ly[j];
                    rect[rects++] = {lx[i] - WALL_T / 2, lx[i + 1] + WALL_T / 2, by - WALL_T / 2,
                                     by + WALL_T / 2};
                }
            }
        }
    }

    // Distance along a ray (unit direction) to the nearest wall face; FAR_MM if none.
    float ray(float ox, float oy, float dx, float dy) const
    {
        int axis = 0;
        return hit(ox, oy, dx, dy, axis);
    }

    // The nearest face along a ray that sends an echo back: one the ray meets within
    // `maxIncidenceDeg` of square on (a face met at a glancing angle reflects the sound away).
    // FAR_MM if none.
    float echo(float ox, float oy, float dx, float dy, float maxIncidenceDeg) const
    {
        const float minCos = cosf(maxIncidenceDeg * 3.14159265f / 180.0f);
        float best = FAR_MM;
        for (int k = 0; k < rects; ++k) {
            int axis = 0;
            const float t = slab(k, ox, oy, dx, dy, axis);
            if (t < best && fabsf(axis == 0 ? dx : dy) >= minCos) {
                best = t;
            }
        }
        return best;
    }

    // Distance from a point to the nearest wall face; FAR_MM if none.
    float clearance(float px, float py) const
    {
        float best = FAR_MM * FAR_MM;
        for (int k = 0; k < rects; ++k) {
            const float gx = fmaxf(fmaxf(rect[k].x0 - px, px - rect[k].x1), 0.0f);
            const float gy = fmaxf(fmaxf(rect[k].y0 - py, py - rect[k].y1), 0.0f);
            const float d2 = gx * gx + gy * gy;
            best = d2 < best ? d2 : best;
        }
        return sqrtf(best);
    }

    // Whether a point lies inside a wall.
    bool insideWall(float px, float py, const int *only, int count) const
    {
        for (int c = 0; c < count; ++c) {
            const Rect &r = rect[only[c]];
            if (px > r.x0 && px < r.x1 && py > r.y0 && py < r.y1) {
                return true;
            }
        }
        return false;
    }

    // The walls within `reach` of a point, into `out` (at most `cap`); how many.
    int near(float px, float py, float reach, int *out, int cap) const
    {
        int count = 0;
        for (int k = 0; k < rects && count < cap; ++k) {
            const float gx = fmaxf(fmaxf(rect[k].x0 - px, px - rect[k].x1), 0.0f);
            const float gy = fmaxf(fmaxf(rect[k].y0 - py, py - rect[k].y1), 0.0f);
            if (gx * gx + gy * gy <= reach * reach) {
                out[count++] = k;
            }
        }
        return count;
    }

  private:
    void drawLines()
    {
        uint32_t s = layout.seed * 2654435761u + 12345u;
        const auto width = [&]() {
            s = s * 1664525u + 1013904223u;
            const float u = static_cast<float>(s >> 8) / 16777216.0f;
            return layout.lo + (layout.hi - layout.lo) * u;
        };
        for (float *l : {lx, ly}) {
            const float w0 = width();
            l[0] = -w0 / 2;
            l[1] = w0 / 2;
            for (int k = 1; k < MAX_TILES; ++k) {
                l[k + 1] = l[k] + width();
            }
        }
    }

    static int lineIndexOf(const float *l, int n, float v)
    {
        if (v < l[0]) {
            return -1 - static_cast<int>((l[0] - v) / PITCH);
        }
        if (v >= l[n]) {
            return n + static_cast<int>((v - l[n]) / PITCH);
        }
        int k = 0;
        while (k < n - 1 && v >= l[k + 1]) {
            ++k;
        }
        return k;
    }
    int lineIndex(const float *l, float v) const
    {
        return lineIndexOf(l, n, v);
    }

    // Entry distance of a ray into rectangle k, and the axis of the face it enters by; FAR_MM if it
    // misses or starts inside.
    float slab(int k, float ox, float oy, float dx, float dy, int &axis) const
    {
        float t0 = 0.0f;
        float t1 = FAR_MM;
        axis = 0;
        const float o[2] = {ox, oy};
        const float d[2] = {dx, dy};
        const float lo[2] = {rect[k].x0, rect[k].y0};
        const float hi[2] = {rect[k].x1, rect[k].y1};
        for (int a = 0; a < 2; ++a) {
            if (fabsf(d[a]) < 1.0e-9f) {
                if (o[a] < lo[a] || o[a] > hi[a]) {
                    return FAR_MM;
                }
                continue;
            }
            float ta = (lo[a] - o[a]) / d[a];
            float tb = (hi[a] - o[a]) / d[a];
            if (ta > tb) {
                const float t = ta;
                ta = tb;
                tb = t;
            }
            if (ta > t0) {
                t0 = ta;
                axis = a;
            }
            t1 = tb < t1 ? tb : t1;
            if (t0 > t1) {
                return FAR_MM;
            }
        }
        return t0 > 0.0f ? t0 : FAR_MM;
    }

    float hit(float ox, float oy, float dx, float dy, int &axis) const
    {
        float best = FAR_MM;
        for (int k = 0; k < rects; ++k) {
            int a = 0;
            const float t = slab(k, ox, oy, dx, dy, a);
            if (t < best) {
                best = t;
                axis = a;
            }
        }
        return best;
    }
};

// The clearance of a point, kept while the point stays well inside it: no ray from there is
// shorter. Forget it when the walls change.
struct ClearanceCache {
    float x = 0.0f;
    float y = 0.0f;
    float mm = -1.0f; // < 0: nothing kept

    // True only if no wall is within `reach` of the point; false means look.
    bool noWallWithin(const Arena &arena, float px, float py, float reach)
    {
        constexpr float MARGIN_MM = 0.05f;
        if (mm >= 0.0f && mm - hypotf(px - x, py - y) > reach + MARGIN_MM) {
            return true;
        }
        x = px;
        y = py;
        mm = arena.clearance(px, py);
        return mm > reach + MARGIN_MM;
    }

    void forget()
    {
        mm = -1.0f;
    }
};

} // namespace world
