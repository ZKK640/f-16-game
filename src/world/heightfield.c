/* Procedural terrain.
 *
 * The hash is written entirely in uint32_t arithmetic and never touches
 * floating point until the final scale to [0,1).  This is not stylistic: a
 * hash written as a float multiply (x * 374761393.0) overflows 2^53 and
 * silently loses the low bits, which does not produce visible noise artefacts
 * -- it produces a distribution whose median drifts away from 0.5.  Terrain
 * built on it degenerates toward a flat plane and looks merely "boring"
 * rather than broken.  flight_test pins the median and the spread.
 */
#include "world/heightfield.h"
#include "world/mountain_patch.h"
#include <stdint.h>
#include <math.h>

static uint32_t hash2(int seed, int32_t x, int32_t y)
{
    uint32_t h = (uint32_t)seed * 668265263u;
    h ^= (uint32_t)x * 374761393u;
    h = (h << 13) | (h >> 19);
    h ^= (uint32_t)y * 3266489917u;
    h *= 2246822519u;
    h ^= h >> 15;
    h *= 3266489917u;
    h ^= h >> 13;
    h *= 668265263u;
    h ^= h >> 16;
    return h;
}

static float hash_unit(int seed, int32_t x, int32_t y)
{
    return (float)(hash2(seed, x, y) >> 8) * (1.0f / 16777216.0f);   /* [0,1) */
}

/* Quintic ease.  The clamp on the way out is not belt and braces: evaluated in
 * single precision, t*t*t*(t*(6t-15)+10) returns 1.0000007 for a t a hair
 * under one.  Everything downstream treats the result as a probability -- the
 * airfield flattening blend, the mountain feather, the forest density -- and a
 * value a few ULP over unity comes back as a NEGATIVE blend weight one
 * subtraction later, which extrapolates instead of interpolating. */
static float smoothstep5(float t)
{
    float v = t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f);
    return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

float hf_noise2(int seed, float x, float y)
{
    float fx = floorf(x), fy = floorf(y);
    int32_t ix = (int32_t)fx, iy = (int32_t)fy;
    float tx = smoothstep5(x - fx), ty = smoothstep5(y - fy);

    float a = hash_unit(seed, ix,     iy);
    float b = hash_unit(seed, ix + 1, iy);
    float c = hash_unit(seed, ix,     iy + 1);
    float d = hash_unit(seed, ix + 1, iy + 1);

    float ab = a + (b - a) * tx;
    float cd = c + (d - c) * tx;
    return ab + (cd - ab) * ty;
}

static float fbm(int seed, float x, float y, int octaves)
{
    float sum = 0.0f, amp = 1.0f, norm = 0.0f;
    for (int o = 0; o < octaves; ++o) {
        sum  += amp * (hf_noise2(seed + o * 131, x, y) * 2.0f - 1.0f);
        norm += amp;
        amp  *= 0.5f;
        x *= 2.0f; y *= 2.0f;
    }
    return sum / norm;      /* [-1, 1] */
}

/* Ridged multifractal: sharp crests, rounded valleys. */
static float ridged(int seed, float x, float y, int octaves)
{
    float sum = 0.0f, amp = 1.0f, norm = 0.0f;
    for (int o = 0; o < octaves; ++o) {
        float n = hf_noise2(seed + o * 977, x, y) * 2.0f - 1.0f;
        sum  += amp * (1.0f - fabsf(n));
        norm += amp;
        amp  *= 0.5f;
        x *= 2.0f; y *= 2.0f;
    }
    return sum / norm;      /* [0, 1] */
}

/* ------------------------------------------------ placed mountain ranges */

/* Each entry drops the baked mountain patch onto the terrain at a chosen
 * place, size and height.  Positions are in NED metres: x north, y east.
 *
 * THE LAYOUT IS THE FLYABLE PART OF THE DESIGN.  The runway lies along the
 * north axis at the origin, so both approaches run north-south through
 * y = 0.  Every range is pushed far enough off that axis to leave a valley
 * roughly 11 km wide open along the whole map -- a straight-in approach to
 * either runway end stays clear of rock from twenty kilometres out.  The
 * mountains are what you turn between, not what you fly into on final.
 */
typedef struct {
    float n, e;        /* centre, metres            */
    float size;        /* footprint edge, metres    */
    float height;      /* peak above the local base */
    float rot;         /* radians, to break up the repetition */
} MountainPlace;

static const MountainPlace MOUNTAINS[] = {
    {  1000.0f, -14500.0f, 17000.0f, 1900.0f, 0.10f },   /* west wall   */
    {  2500.0f,  15500.0f, 18000.0f, 2150.0f, 2.30f },   /* east wall   */
    { 17500.0f, -13500.0f, 15000.0f, 1650.0f, 1.05f },   /* north-west  */
    { 19000.0f,  14000.0f, 15000.0f, 1950.0f, 4.10f },   /* north-east  */
    {-18000.0f, -13000.0f, 15000.0f, 1750.0f, 5.40f },   /* south-west  */
    {-17000.0f,  13500.0f, 14000.0f, 1550.0f, 3.15f },   /* south-east  */
};
#define N_MOUNTAINS ((int)(sizeof MOUNTAINS / sizeof MOUNTAINS[0]))

static float patch_sample(float u, float v)
{
    const int N = MOUNTAIN_PATCH_N;
    float fx = u * (N - 1), fy = v * (N - 1);
    int ix = (int)fx, iy = (int)fy;
    if (ix < 0) ix = 0; if (ix > N - 2) ix = N - 2;
    if (iy < 0) iy = 0; if (iy > N - 2) iy = N - 2;
    float tx = fx - ix, ty = fy - iy;
    const unsigned char *P = MOUNTAIN_PATCH;
    float a = P[iy * N + ix],       b = P[iy * N + ix + 1];
    float c = P[(iy + 1) * N + ix], d = P[(iy + 1) * N + ix + 1];
    float ab = a + (b - a) * tx, cd = c + (d - c) * tx;
    return (ab + (cd - ab) * ty) * (1.0f / 255.0f);
}

/* Contribution of the placed ranges.  Overlapping ranges take the maximum
 * rather than the sum: adding them stacks into an implausible super-peak
 * wherever two footprints cross. */
static float placed_mountains(float x, float y)
{
    float best = 0.0f;
    for (int i = 0; i < N_MOUNTAINS; ++i) {
        const MountainPlace *m = &MOUNTAINS[i];
        float dx = x - m->n, dy = y - m->e;
        float half = m->size * 0.5f;
        /* Cheap reject before the trigonometry -- this function runs a
         * million times while the elevation texture is baked. */
        if (dx < -m->size || dx > m->size || dy < -m->size || dy > m->size)
            continue;
        float c = cosf(m->rot), s = sinf(m->rot);
        float u = ( dx * c + dy * s) / m->size + 0.5f;
        float v = (-dx * s + dy * c) / m->size + 0.5f;
        if (u < 0.0f || u > 1.0f || v < 0.0f || v > 1.0f) continue;
        (void)half;

        /* Feather the border so the patch settles into the surrounding
         * terrain instead of ending on a vertical wall. */
        float eu = fminf(u, 1.0f - u), ev = fminf(v, 1.0f - v);
        float e = fminf(eu, ev) / 0.14f;
        if (e >= 1.0f) e = 1.0f;
        e = smoothstep5(e);

        float h = patch_sample(u, v) * m->height * e;
        if (h > best) best = h;
    }
    return best;
}

/* The approach corridor.  Returns 1 on the runway axis and falls to 0 by the
 * time the terrain is allowed its full relief.  Everything mountainous is
 * scaled down by this, which carves a valley the aircraft can actually be
 * flown down. */
static float corridor(float x, float y)
{
    (void)x;
    const float w0 = 4200.0f, w1 = 8500.0f;
    float ay = fabsf(y);
    if (ay >= w1) return 0.0f;
    if (ay <= w0) return 1.0f;
    return 1.0f - smoothstep5((ay - w0) / (w1 - w0));
}

/* Flat apron around the airfield, feathered so the runway does not sit on a
 * plateau with a cliff edge. */
static float airfield_blend(float x, float y)
{
    float ax = fabsf(x) / 2600.0f;
    float ay = fabsf(y) /  900.0f;
    float d = sqrtf(ax * ax + ay * ay);
    if (d <= 1.0f) return 1.0f;
    if (d >= 2.6f) return 0.0f;
    float t = (d - 1.0f) / 1.6f;
    return 1.0f - smoothstep5(t);
}

float hf_height(float x, float y)
{
    const float S = 1.0f / 7000.0f;

    /* Where mountains are allowed at all. */
    float mask = hf_noise2(7, x * S * 0.35f, y * S * 0.35f);
    mask = smoothstep5(fminf(1.0f, fmaxf(0.0f, (mask - 0.42f) / 0.38f)));

    float rolling = fbm(1, x * S * 2.0f, y * S * 2.0f, 5) * 85.0f;
    float relief  = ridged(2, x * S, y * S, 6);
    relief = relief * relief * relief;                 /* sharpen the crests */
    float procedural = relief * 1250.0f * mask;

    /* The modelled ranges take over wherever they are, rather than piling on
     * top of the procedural relief. */
    float mountains = fmaxf(procedural, placed_mountains(x, y));

    /* Then the corridor cuts a valley through all of it. */
    mountains *= 1.0f - 0.94f * corridor(x, y);

    /* A little high-frequency roughness so low passes are not glassy. */
    float detail = fbm(3, x / 420.0f, y / 420.0f, 3) * 9.0f;

    float h = rolling + mountains + detail + 40.0f;

    float b = airfield_blend(x, y);
    if (b > 0.0f) h = h * (1.0f - b) + RUNWAY_ELEVATION * b;
    return h;
}

void hf_normal(float x, float y, float n[3])
{
    const float e = 4.0f;
    float hx = hf_height(x + e, y) - hf_height(x - e, y);
    float hy = hf_height(x, y + e) - hf_height(x, y - e);
    /* Gradient of a height field: normal = normalize(-dh/dx, -dh/dy, 1). */
    float nx = -hx / (2.0f * e), ny = -hy / (2.0f * e), nz = 1.0f;
    float inv = 1.0f / sqrtf(nx * nx + ny * ny + 1.0f);
    n[0] = nx * inv; n[1] = ny * inv; n[2] = nz * inv;
}

int hf_on_runway(float x, float y)
{
    return fabsf(x) <= RUNWAY_HALF_LENGTH && fabsf(y) <= RUNWAY_HALF_WIDTH;
}

/* ------------------------------------------------------------- landcover */

/* Two octaves: a 2.4 km scale that decides which part of the valley is wooded
 * at all, and a 760 m scale that gives the edges a shape instead of a circle.
 * The constants are chosen so roughly a third of the low ground ends up as
 * forest -- enough for the woods to be a landmark, not so much that the whole
 * map is one texture. */
#define FOREST_LO  0.44f
#define FOREST_HI  0.62f

float hf_forest(float x, float y)
{
    return hf_noise2(151, x * (1.0f / 2400.0f), y * (1.0f / 2400.0f)) * 0.68f
         + hf_noise2(152, x * (1.0f /  760.0f), y * (1.0f /  760.0f)) * 0.32f;
}

float hf_airfield(float x, float y)
{
    return airfield_blend(x, y);
}

float hf_forest_density(float x, float y)
{
    float m = hf_forest(x, y);
    float c = (m - FOREST_LO) / (FOREST_HI - FOREST_LO);
    c = smoothstep5(fminf(1.0f, fmaxf(0.0f, c)));
    /* The aerodrome is cleared, and so is a generous margin around it: trees
     * on short final are a hazard on a real airfield and an obstruction to the
     * view on a simulated one. */
    return c * (1.0f - airfield_blend(x, y));
}
