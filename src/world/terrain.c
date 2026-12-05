/* Terrain and runway rendering.
 *
 * Elevation is baked once into a floating point texture and sampled in the
 * vertex shader.  Evaluating the fractal on the CPU every frame is out of the
 * question on a 1.2 GHz dual core -- one full grid refresh would cost more
 * than the entire frame budget.
 *
 * The drawn mesh is a grid warped cubically outward from the camera, so cells
 * are a few metres across underneath the aircraft and hundreds of metres at
 * the horizon.  51 200 triangles total, which HD Graphics 615 renders
 * comfortably at 720p.
 */
#include "world/terrain.h"
#include "world/heightfield.h"
#include "render/shader.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#if AB_GLES
static int gl_has_extension(const char *name)
{
    GLint n = 0;
    glGetIntegerv(GL_NUM_EXTENSIONS, &n);
    for (GLint i = 0; i < n; ++i) {
        const char *e = (const char *)glGetStringi(GL_EXTENSIONS, (GLuint)i);
        if (e && !strcmp(e, name)) return 1;
    }
    return 0;
}
#endif
#include <string.h>

#define GRID_N     160
/* 2048 across 65 km is 32 m per texel.  At 1024 the map could not resolve a
 * ridge line: every crest arrived pre-rounded by the bilinear filter, so the
 * mountains read as smooth heaps and there was no such thing as a sharp
 * skyline.  The cost is one extra second of start-up and 16 MB of texture,
 * both of which this machine can spare; the fragment shader is where the
 * frame budget actually goes. */
#define MAP_SIZE   2048
#define MAP_HALF   32768.0f     /* 65 km across, 32 m per texel */
#define MAP_TEXEL  (2.0f * MAP_HALF / MAP_SIZE)
#define GRID_HALF  30000.0f
/* Landcover map: 128 m per texel over the same footprint as the heightmap. */
#define COVER_SIZE 512
/* Detail noise.  The shader hardcodes 256 in its wavelength-to-uv scale. */
#define NOISE_SIZE 256

static const char *TERRAIN_VS =
"layout(location=0) in vec2 a_grid;\n"
"uniform mat4 u_viewproj;\n"
"uniform vec2 u_center;\n"
"uniform float u_grid_half;\n"
"uniform float u_map_half;\n"
"uniform float u_texel;\n"
"uniform sampler2D u_height;\n"
"out vec3 v_pos;\n"
"out vec3 v_normal;\n"
"out float v_height;\n"
"float sample_h(vec2 ne){\n"
"    vec2 uv = ne / (2.0*u_map_half) + 0.5;\n"
"    return texture(u_height, clamp(uv, 0.001, 0.999)).r;\n"
"}\n"
"void main(){\n"
"    /* Cubic warp -- dense near the camera, coarse at the horizon -- PLUS a\n"
"       small linear term, and the linear term is not cosmetic.\n"
"\n"
"       Pure cubic puts the innermost ring of cells about half a metre across.\n"
"       Sixteen rings of them land inside a thirty metre circle under the\n"
"       aircraft, every one of them smaller than a pixel, and a sub-pixel\n"
"       triangle still shades a full 2x2 quad: several hundred thousand\n"
"       fragments a frame of pure waste, thrown away by the depth test or\n"
"       simply averaged into one pixel.  That was affordable when the ground\n"
"       shader was a dozen instructions and stopped being affordable the moment\n"
"       it was not.  Mixing in two per cent of a linear ramp lifts the smallest\n"
"       cell to about seven metres -- finer than the 32 m heightmap can\n"
"       resolve, so nothing is lost -- and leaves the mid and far field within\n"
"       a few per cent of where the pure cubic put them. */\n"
"    vec2 a = abs(a_grid);\n"
"    vec2 w = sign(a_grid) * (a*a*a*0.98 + a*0.02) * u_grid_half;\n"
"    vec2 ne = u_center + w;\n"
"    float h = sample_h(ne);\n"
"    /* One texel is the finest gradient the map can actually express.  Asking\n"
"       for a shorter baseline than that just differences the bilinear filter\n"
"       with itself and returns the same slope with more noise on it; asking\n"
"       for a longer one throws away the resolution that was paid for. */\n"
"    float e = max(u_texel, length(w) * 0.02);\n"
"    float hx = sample_h(ne + vec2(e,0.0)) - sample_h(ne - vec2(e,0.0));\n"
"    float hy = sample_h(ne + vec2(0.0,e)) - sample_h(ne - vec2(0.0,e));\n"
"    /* The surface is z = -h(n,e) in NED, so grad(z + h) = (dh/dn, dh/de, 1)\n"
"       is the DOWNWARD normal.  The upward one is its negative.  Handing the\n"
"       lighting the z-up gradient instead -- which is the form every terrain\n"
"       tutorial prints -- flips the sun dot product negative everywhere, and\n"
"       the landscape renders in ambient only: dark, flat, and not obviously\n"
"       wrong until you notice nothing ever casts a highlight. */\n"
"    v_normal = normalize(vec3(-hx/(2.0*e), -hy/(2.0*e), -1.0));\n"
"    v_height = h;\n"
"    v_pos = vec3(ne.x, ne.y, -h);\n"
"    gl_Position = u_viewproj * vec4(v_pos, 1.0);\n"
"}\n";

/* ---------------------------------------------------------------------------
 * GROUND SHADING
 *
 * The complaint this shader exists to answer is that the ground was neither
 * clear nor distinct.  It was not: the old version had exactly one detail
 * band, faded out between 400 m and 4 km, and above about four thousand feet
 * every fragment on screen fell back to the same constant green.  A landscape
 * with no structure gives the pilot nothing to judge height, speed or drift
 * against, which is most of what looking out of the window is for.
 *
 * Four things put the structure back, in order of how much they matter:
 *
 *  1. DETAIL IN BANDS, FADED ON SCREEN-SPACE FOOTPRINT.  A 900 m feature is
 *     still resolvable at 20 km; a 3 m one is gone by 200.  Each band is
 *     retired when a pixel grows to about a third of its wavelength, which is
 *     the only correct criterion -- fading on distance instead leaves the fine
 *     bands at full strength on ground that is near but seen edge-on, and the
 *     middle distance smears into streaks.
 *
 *  2. FIELD PARCELS.  Cultivated ground is the strongest scale reference a
 *     low-level landscape has: the edges are straight, hard and a known size,
 *     so the eye reads height and speed off them at a glance.  Noise alone
 *     never does this, however many octaves it has, because it has no edges.
 *
 *  3. FORESTS THAT AGREE WITH THE TREES.  The mask is not recomputed here --
 *     it is sampled from a texture baked from hf_forest_density(), the same
 *     function scatter.c plants billboard trees from.  Agreement is by
 *     construction rather than by two implementations being kept in step.
 *
 *  4. RELIEF SHADING FROM THE DETAIL.  The heightmap normal is nearly constant
 *     over the valley floor; constant normal times constant colour is a solid
 *     fill.  Tilting the normal by the gradient of the detail bands is what
 *     gives every fold of the ground its own light and dark face.
 *
 * ---------------------------------------------------------------------------
 * WHY THE NOISE IS A TEXTURE FETCH AND NOT ARITHMETIC
 *
 * The first version of this shader computed everything from the same
 * integer-hashed value noise the heightfield uses.  It was correct, it looked
 * right, and it cost 17 ms a frame on HD Graphics 615 -- the terrain alone
 * took the sim from 82 fps to 34.  The reason is specific and worth writing
 * down: Gen9 integer units have no full-rate 32-bit multiply, so every
 * `h *= 2246822519u` in that hash expands into several instructions, and there
 * were roughly a hundred of them per fragment.
 *
 * A 256x256 texture of white noise, sampled with GL_LINEAR and GL_REPEAT, IS
 * bilinear value noise -- the filter does the interpolation the arithmetic was
 * doing, in the sampler, for free.  Four channels carry four decorrelated
 * fields, so the bands do not rhyme with each other.  Each band tiles every
 * 256 wavelengths, which is far beyond the range at which that band has
 * already been faded out: the 3 m turf repeats at 800 m and is invisible past
 * 200, the 17 m band repeats at 4.3 km and is invisible past 2.
 * ------------------------------------------------------------------------ */
static const char *TERRAIN_FS =
"in vec3 v_pos;\n"
"in vec3 v_normal;\n"
"in float v_height;\n"
"uniform vec3 u_sun;\n"
"uniform vec3 u_cam;\n"
"uniform vec3 u_sky;\n"
"uniform vec3 u_haze;\n"
"uniform float u_fog_start;\n"
"uniform float u_fog_end;\n"
"uniform float u_map_half;\n"
"uniform sampler2D u_noise;\n"
"uniform sampler2D u_cover;\n"
"out vec4 frag;\n"
/* One texel of the noise texture per WAVELENGTH metres of ground. */
"vec4 nz(vec2 p, float wavelength, float px){\n"
"    /* Explicit level of detail, and it has to be explicit for two separate\n"
"       reasons.  These fetches sit inside branches that neighbouring fragments\n"
"       need not agree on, and an implicit-LOD sample in divergent control flow\n"
"       is undefined.  And the LOD is computable exactly: one texel of this\n"
"       texture is one wavelength of ground, so a pixel covering `px` metres\n"
"       spans px/wavelength texels, and log2 of that is the mip level.\n"
"\n"
"       Sampling level zero regardless -- which is what this did first -- leaves\n"
"       the fine bands beating against the pixel grid wherever the ground is\n"
"       seen edge-on, and the grass beside the runway comes out as a field of\n"
"       stipple.  A fade alone cannot fix that: a half-strength signal past\n"
"       Nyquist is still past Nyquist. */\n"
"    float lod = max(0.0, log2(px / wavelength));\n"
"    return textureLod(u_noise, p / (256.0 * wavelength), lod);\n"
"}\n"
/* Cheap hash for the parcel grid.  fract(sin(x)) is safe HERE and nowhere
 * else in this file: the argument is a cell index, at most a couple of
 * hundred, so the sine never gets near the magnitudes at which it loses its
 * low bits and starts producing bands instead of noise. */
"float chash(vec2 c){ return fract(sin(dot(c, vec2(127.1,311.7))) * 43758.545); }\n"
"void main(){\n"
"    /* v_normal is the upward normal in NED, so its vertical component is\n"
"       -n.z: flat ground reads up = 1. */\n"
"    vec3 n = normalize(v_normal);\n"
"    float d = length(v_pos - u_cam);\n"
"    vec2 p = v_pos.xy;\n"
"    float h = v_height;\n"
"\n"
"    /* ---- detail bands.  fwidth(p) is how many metres of ground one pixel\n"
"       covers here, which is the only thing that decides whether a feature is\n"
"       resolvable.  A band is kept while a pixel spans less than about a third\n"
"       of its wavelength and is gone by one and a half. */\n"
"    float px = max(fwidth(p.x), fwidth(p.y)) + 1e-4;\n"
"    float f_macro = 1.0 - smoothstep(820.0*0.8, 820.0*4.0, px);\n"
"    float f_mid   = 1.0 - smoothstep(115.0*0.8, 115.0*4.0, px);\n"
"    float f_fine  = 1.0 - smoothstep( 17.0*0.8,  17.0*4.0, px);\n"
"    float f_turf  = 1.0 - smoothstep(  3.2*0.8,   3.2*4.0, px);\n"
"    /* Skipping a faded band saves its fetch outright.  Most of the screen at\n"
"       altitude is ground far enough away that only the macro band survives. */\n"
"    float macro = 0.5, mid = 0.5, fine = 0.5;\n"
"    if (f_macro > 0.004) macro = mix(0.5, nz(p, 820.0, px).x, f_macro);\n"
"    if (f_mid   > 0.004) mid   = mix(0.5, nz(p, 115.0, px).y, f_mid);\n"
"    if (f_fine  > 0.004) fine  = mix(0.5, nz(p,  17.0, px).z, f_fine);\n"
"    /* Metre-scale turf.  Only alive within roughly a hundred metres, which is\n"
"       a small patch of screen -- but it is the patch that goes past at 70 m/s\n"
"       during the takeoff roll and the flare, and with nothing finer than a\n"
"       17 m feature there is no visible motion at all down there. */\n"
"    float turf = 0.5;\n"
"    if (f_turf > 0.004) turf = mix(0.5, nz(p, 3.2, px).w, f_turf);\n"
"    /* Albedo grain uses every band.  RELIEF SHADING USES ONLY THE COARSE\n"
"       ONES, and that split matters: the noise is bilinear (a texture filter,\n"
"       not a quintic), so it is only C0 -- its derivative is piecewise\n"
"       constant, with a step at every texel boundary.  Feeding the fine bands\n"
"       into a gradient turns those steps into hard-edged facets, and the grass\n"
"       beside the runway comes out as a three-metre chequerboard.  In albedo\n"
"       the same discontinuity is invisible. */\n"
"    float grain  = (macro-0.5)*0.50 + (mid-0.5)*0.27\n"
"                 + (fine-0.5)*0.14  + (turf-0.5)*0.07 + 0.5;\n"
"    float relief = (macro-0.5)*0.50 + (mid-0.5)*0.27;\n"
"\n"
"    float up = clamp(-n.z, 0.0, 1.0);\n"
"    float slope = 1.0 - up;\n"
"\n"
"    /* ---- landcover, baked from the same functions scatter.c plants trees\n"
"       from.  r is forest density, g is how close the aerodrome is. */\n"
"    vec2 cuv = p / (2.0*u_map_half) + 0.5;\n"
"    vec2 cov = texture(u_cover, clamp(cuv, 0.001, 0.999)).rg;\n"
"    float wood = cov.r\n"
"               * (1.0 - smoothstep(0.42, 0.66, slope))\n"
"               * (1.0 - smoothstep(700.0, 1250.0, h))\n"
"               * smoothstep(3.0, 25.0, h);\n"
"\n"
"    /* Cultivation happens on low, gentle ground that is neither wooded nor\n"
"       part of the aerodrome -- and stops being drawn at all once a parcel is\n"
"       smaller than a couple of pixels. */\n"
"    float arable = (1.0 - smoothstep(0.10, 0.28, slope))\n"
"                 * (1.0 - smoothstep(240.0, 480.0, h))\n"
"                 * smoothstep(0.30, 0.52, macro)\n"
"                 * (1.0 - smoothstep(113.0*0.5, 113.0*2.0, px))\n"
"                 * (1.0 - wood) * (1.0 - cov.g);\n"
"    float bare = smoothstep(0.30, 0.58, slope);\n"
"    float high = smoothstep(780.0, 1150.0, h);\n"
"\n"
"    /* ---- palette.\n"
"\n"
"       EVERY LAYER IS BEHIND A TEST.  Written as an unconditional stack of\n"
"       mixes -- which is how it reads best and how it was written first -- the\n"
"       seven materials cost the same on a mountainside as on a runway apron,\n"
"       and this GPU has about a hundred fragment ALU operations per pixel to\n"
"       spend on the whole terrain.  In practice a fragment is farmland OR\n"
"       forest OR rock, and the branches are coherent over large areas of\n"
"       screen, which is exactly the case where branching pays. */\n"
"    vec3 c = mix(vec3(0.215,0.290,0.140), vec3(0.325,0.390,0.185), grain);\n"
"    if (arable > 0.01) {\n"
"        /* Parcels: rotated off the compass so they do not line up with the\n"
"           runway, and split two ways so the field sizes vary.  The hedgerow\n"
"           widens with the pixel footprint to stay at least a pixel across --\n"
"           a hard edge thinner than a pixel is what aliasing is. */\n"
"        const float CA = 0.8988, SA = 0.4384;   /* 26 degrees */\n"
"        vec2 pr = vec2(p.x*CA - p.y*SA, p.x*SA + p.y*CA);\n"
"        vec2 big = floor(pr * (1.0/340.0));\n"
"        float par  = chash(big);\n"
"        /* Offset the subdivision per block.  Without the jitter every field\n"
"           boundary in the map lands on one global lattice and the ground\n"
"           reads as graph paper rather than as farmland. */\n"
"        vec2 jit = vec2(chash(big + 13.0), chash(big + 29.0)) * 113.0;\n"
"        float par2 = chash(floor((pr + jit) * (1.0/113.0)) + 71.0);\n"
"        float parcel = mix(par, par2, step(0.55, par));\n"
"        vec3 field;\n"
"        if      (parcel < 0.34) field = mix(vec3(0.370,0.375,0.190), vec3(0.480,0.450,0.255), grain);\n"
"        else if (parcel < 0.62) field = mix(vec3(0.275,0.220,0.160), vec3(0.375,0.305,0.220), grain);\n"
"        else                    field = c;\n"
"        c = mix(c, field, arable * 0.72);\n"
"        vec2 fr = abs(fract(pr * (1.0/340.0)) - 0.5);\n"
"        float ew = clamp(px / 340.0, 0.006, 0.09);\n"
"        float edge = 1.0 - smoothstep(0.5-ew*2.0, 0.5-ew, max(fr.x, fr.y));\n"
"        c = mix(c, c*0.80, edge * arable);\n"
"    }\n"
"    if (wood > 0.01)\n"
"        c = mix(c, mix(vec3(0.085,0.145,0.078), vec3(0.135,0.200,0.100), mid), wood);\n"
"    if (bare > 0.01)\n"
"        c = mix(c, mix(vec3(0.295,0.280,0.260), vec3(0.450,0.425,0.390), grain), bare);\n"
"    if (high > 0.01) {\n"
"        c = mix(c, mix(vec3(0.360,0.330,0.300), vec3(0.245,0.230,0.215), mid),\n"
"                high * (1.0 - smoothstep(0.55, 0.8, slope)));\n"
"        float sn = smoothstep(1250.0, 1620.0, h) * (1.0 - smoothstep(0.50, 0.78, slope));\n"
"        if (sn > 0.01)\n"
"            c = mix(c, mix(vec3(0.870,0.900,0.940), vec3(0.985,0.990,1.000), grain), sn);\n"
"    }\n"
"    /* No shoreline sand: the flattened airfield apron sits at exactly zero\n"
"       elevation, so any low-altitude sand band paints the whole aerodrome\n"
"       as desert. */\n"
"\n"
"    /* ---- relief shading.\n"
"\n"
"       The gradient is taken from two extra texture taps at a fixed distance\n"
"       in METRES, not from dFdx of the band value.  The screen-space route is\n"
"       nearly free and was the first thing tried, and it is wrong in a way\n"
"       that took a while to see: recovering a world gradient from screen\n"
"       derivatives means inverting the 2x2 of d(world)/d(pixel), and that\n"
"       matrix becomes singular exactly when the ground is seen edge-on -- its\n"
"       two columns line up.  Near the singularity the inverse explodes, the\n"
"       clamp pins the normal at full tilt, and since derivatives are computed\n"
"       per 2x2 quad the result is a field of two-pixel dark dashes across\n"
"       every shallow-angle surface on screen.\n"
"\n"
"       Two taps of the 115 m band, treated as about fourteen metres of relief\n"
"       over its wavelength.  Only worth doing where a pixel is small enough\n"
"       for the band to mean anything. */\n"
"    if (f_mid > 0.02 && px < 45.0) {\n"
"        float e = max(11.0, px * 2.0);\n"
"        float gx = nz(p + vec2(e,0.0), 115.0, px).y - nz(p - vec2(e,0.0), 115.0, px).y;\n"
"        float gy = nz(p + vec2(0.0,e), 115.0, px).y - nz(p - vec2(0.0,e), 115.0, px).y;\n"
"        float amp = 14.0 * f_mid * (1.0 - smoothstep(22.0, 45.0, px));\n"
"        vec2 g = clamp(vec2(gx, gy) * (amp / (2.0*e)), -0.35, 0.35);\n"
"        n = normalize(n + vec3(g, 0.0));\n"
"    }\n"
"\n"
"    vec3 L = normalize(u_sun);\n"
"    float lam = max(dot(n, L), 0.0);\n"
"    /* Real terrain is never black on the shadow side; it is lit by the sky.\n"
"       Keeping the sun term steep and the fill separate is what gives a ridge\n"
"       a readable light face and dark face. */\n"
"    float sky_vis = 0.45 + 0.55*clamp(-n.z, 0.0, 1.0);\n"
"    vec3 amb = mix(vec3(0.16,0.17,0.18), u_sky*0.42, sky_vis);\n"
"    vec3 lit = c * (amb + vec3(1.06,1.00,0.90) * (1.05 * lam));\n"
"\n"
"    /* ---- aerial perspective.  Haze, not sky: fogging the ground to the\n"
"       colour of the zenith paints distant hills brighter than the sky just\n"
"       above them, which is why the far field used to look like a hole.\n"
"\n"
"       Haze is also a LAYER, so climbing out of it pushes the onset further\n"
"       away -- it does not thin the far field.  Scaling the fog amount instead\n"
"       would leave the grid's outer rim less than opaque at altitude, and the\n"
"       edge of the world would show as a hard line with sky underneath. */\n"
"    float above = clamp((-u_cam.z - 900.0) / 3500.0, 0.0, 1.0);\n"
"    float start = min(u_fog_start * (1.0 + 1.7*above), u_fog_end*0.82);\n"
"    float fog = clamp((d - start) / (u_fog_end - start), 0.0, 1.0);\n"
"    fog = fog*fog*(3.0 - 2.0*fog);\n"
"    frag = vec4(mix(lit, u_haze, fog), 1.0);\n"
"}\n";

/* ---- runway ---- */

static const char *RW_VS =
"layout(location=0) in vec2 a_xy;\n"
"uniform mat4 u_viewproj;\n"
"out vec2 v_local;\n"
"out vec3 v_pos;\n"
"void main(){\n"
"    v_local = a_xy;\n"
"    v_pos = vec3(a_xy.x, a_xy.y, 0.0);\n"
"    gl_Position = u_viewproj * vec4(v_pos, 1.0);\n"
"}\n";

/* ---------------------------------------------------------------------------
 * RUNWAY
 *
 * Everything here is a real marking with a real size, because the markings ARE
 * the instrument: on a visual approach the aiming point is what the flight
 * path marker is flown onto, and the touchdown zone bars are how the flare is
 * judged.  A grey strip with a dashed line down it gives the pilot nothing to
 * aim at and no sense of how far along it they are.
 *
 * Dimensions follow ICAO Annex 14 for a 3 000 m by 46 m runway:
 *   threshold bars   16 stripes, 1.8 m wide on 3.6 m centres, 30 m long,
 *                    starting 6 m in from the paved end
 *   designator       20 m numerals, 6 m from the threshold bars
 *   aiming point     two 45 m by 6 m bars, 400 m from the threshold
 *   touchdown zone   groups of 22.5 m bars at 150 m intervals
 *   centreline       30 m painted, 20 m gap
 *   edge lines       0.9 m wide, just inboard of the edge
 *
 * The numerals are seven-segment, which is not the ICAO stencil font but is
 * unambiguously 36 and 18 from a mile out, which is the whole job.
 * ------------------------------------------------------------------------ */
static const char *RW_FS =
"in vec2 v_local;\n"
"in vec3 v_pos;\n"
"uniform vec3 u_cam;\n"
"uniform vec3 u_sky;\n"
"uniform vec3 u_haze;\n"
"uniform vec3 u_sun;\n"
"uniform float u_fog_start;\n"
"uniform float u_fog_end;\n"
"uniform float u_half_len;\n"
"uniform float u_half_wid;\n"
"uniform sampler2D u_noise;\n"
"out vec4 frag;\n"
/* Same noise texture the terrain uses, for the same reason: computing this
 * from an integer hash cost more than every marking on the runway put
 * together on Gen9 integer units.  See the note above TERRAIN_FS. */
"float nz1(vec2 p, float wavelength, float px, int ch){\n"
"    float lod = max(0.0, log2(px / wavelength));\n"
"    vec4 t = textureLod(u_noise, p / (256.0 * wavelength), lod);\n"
"    return (ch == 0) ? t.x : t.y;\n"
"}\n"
"float chash(vec2 c){ return fract(sin(dot(c, vec2(127.1,311.7))) * 43758.545); }\n"
/* axis-aligned bar: 1 inside, 0 outside.  q, centre and half-size in metres. */
"float bar(vec2 q, vec2 c, vec2 hs){\n"
"    vec2 e = abs(q-c) - hs;\n"
"    return (max(e.x, e.y) < 0.0) ? 1.0 : 0.0;\n"
"}\n"
/* Seven-segment digit.  a is 'up' as the approaching pilot reads it, b is
 * their right; both in metres from the centre of the digit. */
"float digit(vec2 ab, int d, float H, float W, float t){\n"
"    float h2 = H*0.5, w2 = W*0.5, t2 = t*0.5, q = H*0.25;\n"
"    bool top=false, mid=false, bot=false, ul=false, ur=false, ll=false, lr=false;\n"
"    if (d==1){ ur=true; lr=true; }\n"
"    else if (d==3){ top=true; mid=true; bot=true; ur=true; lr=true; }\n"
"    else if (d==6){ top=true; mid=true; bot=true; ul=true; ll=true; lr=true; }\n"
"    else { top=true; mid=true; bot=true; ul=true; ur=true; ll=true; lr=true; }\n"
"    float s = 0.0;\n"
"    if (top) s = max(s, bar(ab, vec2( h2-t2, 0.0), vec2(t2, w2)));\n"
"    if (mid) s = max(s, bar(ab, vec2(   0.0, 0.0), vec2(t2, w2)));\n"
"    if (bot) s = max(s, bar(ab, vec2(-h2+t2, 0.0), vec2(t2, w2)));\n"
"    if (ul)  s = max(s, bar(ab, vec2( q, -w2+t2), vec2(q, t2)));\n"
"    if (ur)  s = max(s, bar(ab, vec2( q,  w2-t2), vec2(q, t2)));\n"
"    if (ll)  s = max(s, bar(ab, vec2(-q, -w2+t2), vec2(q, t2)));\n"
"    if (lr)  s = max(s, bar(ab, vec2(-q,  w2-t2), vec2(q, t2)));\n"
"    return s;\n"
"}\n"
/* All the paint at one end of the runway.  u is distance from that threshold
 * along the runway, r is the approaching pilot's right. */
"float end_markings(float u, float r, int d0, int d1, float len){\n"
"    float m = 0.0;\n"
"    /* threshold bars */\n"
"    if (u > 6.0 && u < 36.0 && abs(r) < 21.6) {\n"
"        float lane = floor((r + 21.6) / 3.6);\n"
"        if (fract(lane*0.5) < 0.25 && fract((r + 21.6)/3.6) < 0.5) m = 1.0;\n"
"    }\n"
"    /* designator, centred 62 m in.  Bounded first: the seven-segment test is\n"
"       fourteen box tests and it is worth one compare to skip them. */\n"
"    if (abs(u - 62.0) < 11.0 && abs(r) < 12.0) {\n"
"        m = max(m, digit(vec2(u - 62.0, r + 6.5), d0, 20.0, 9.0, 2.6));\n"
"        m = max(m, digit(vec2(u - 62.0, r - 6.5), d1, 20.0, 9.0, 2.6));\n"
"    }\n"
"    /* aiming point: two broad bars at 400 m */\n"
"    m = max(m, bar(vec2(u, abs(r)), vec2(422.5, 12.0), vec2(22.5, 3.0)));\n"
"    /* touchdown zone groups: 3, 2, 2, 1, 1 bars at 150 m intervals */\n"
"    float dist[5] = float[5](150.0, 300.0, 550.0, 700.0, 850.0);\n"
"    int    cnt[5] = int[5](3, 2, 2, 1, 1);\n"
"    for (int i = 0; i < 5; ++i) {\n"
"        if (dist[i] + 11.0 > len - 80.0) continue;\n"
"        for (int k = 0; k < cnt[i]; ++k)\n"
"            m = max(m, bar(vec2(u, abs(r)),\n"
"                           vec2(dist[i] + 11.25, 9.5 + float(k)*3.3),\n"
"                           vec2(11.25, 0.9)));\n"
"    }\n"
"    return m;\n"
"}\n"
"void main(){\n"
"    float x = v_local.x;\n"       /* along the runway, north positive */
"    float y = v_local.y;\n"       /* across, east positive */
"    float ax = abs(x), ay = abs(y);\n"
"    float d = length(v_pos - u_cam);\n"
"\n"
"    /* ---- shoulder and blast pad.  A runway that ends in a clean line\n"
"       against grass reads as a decal; the paved margin is what makes it read\n"
"       as a place. */\n"
"    bool on_strip = (ax <= u_half_len && ay <= u_half_wid);\n"
"    /* Surface grain, faded on footprint like everything else so the far end\n"
"       of a three kilometre runway does not shimmer. */\n"
"    float px = max(fwidth(v_local.x), fwidth(v_local.y)) + 1e-4;\n"
"    float f_g = 1.0 - smoothstep(0.9*0.3, 0.9*1.5, px);\n"
"    float grain = mix(0.5, nz1(v_local, 5.5, px, 0), 1.0 - smoothstep(1.6, 8.0, px)) * 0.6\n"
"                + mix(0.5, nz1(v_local, 0.9, px, 1), f_g) * 0.4;\n"
"    vec3 c;\n"
"    if (!on_strip) {\n"
"        /* Gravel shoulder: lighter and much rougher than the asphalt. */\n"
"        c = mix(vec3(0.245,0.240,0.225), vec3(0.325,0.315,0.290), grain);\n"
"        /* chevrons on the overrun at each end */\n"
"        if (ax > u_half_len && abs(mod(ay*1.6 + (ax-u_half_len), 24.0) - 12.0) < 1.6)\n"
"            c = mix(c, vec3(0.72,0.70,0.62), 0.75);\n"
"    } else {\n"
"        /* ---- asphalt.  Paving lanes run the length of the runway and are\n"
"           laid about 4 m wide; the seams between them are the single\n"
"           strongest texture cue a real runway has when the aircraft is on\n"
"           it, and the only thing that makes the roll feel like motion. */\n"
"        float lane = floor(y / 3.9);\n"
"        float lane_tone = chash(vec2(lane, 3.0)) * 0.028;\n"
"        float seam = 1.0 - smoothstep(0.0, 0.13, abs(fract(y/3.9) - 0.5) );\n"
"        c = vec3(0.170,0.172,0.180) + grain*0.055 + lane_tone;\n"
"        c = mix(c, c*0.72, seam*0.55);\n"
"        /* transverse construction joints every 20 m */\n"
"        c = mix(c, c*0.82, 1.0 - smoothstep(0.0, 0.35, abs(fract(x/20.0)-0.5)*20.0));\n"
"\n"
"        /* ---- rubber deposits.  Both thresholds get them, strongest around\n"
"           the aiming point where the wheels actually arrive. */\n"
"        float u_s = x + u_half_len, u_n = u_half_len - x;\n"
"        float rs = clamp(1.0 - abs(u_s-430.0)/420.0, 0.0, 1.0);\n"
"        float rn = clamp(1.0 - abs(u_n-430.0)/420.0, 0.0, 1.0);\n"
"        float rub = max(rs*rs, rn*rn);\n"
"        rub *= (1.0 - smoothstep(6.0, 20.0, ay)) * (0.55 + 0.45*grain);\n"
"        c = mix(c, vec3(0.105,0.104,0.108), rub*0.8);\n"
"\n"
"        /* ---- paint */\n"
"        float paint = 0.0;\n"
"        /* centreline: 30 m painted, 20 m gap, stopping short of each end */\n"
"        if (ay < 0.45 && ax < u_half_len - 90.0)\n"
"            paint = step(mod(ax, 50.0), 30.0);\n"
"        /* edge lines */\n"
"        if (ay > u_half_wid - 1.5 && ay < u_half_wid - 0.6) paint = 1.0;\n"
"        /* Runway 36 is entered from the south, 18 from the north, so each\n"
"           set of numerals sits at the far end from the pilot reading it and\n"
"           is mirrored about both axes relative to the other. */\n"
"        /* Nothing between the two marked zones needs any of that arithmetic,\n"
"           and the middle of a three kilometre runway is most of what fills\n"
"           the screen during the roll. */\n"
"        float u_south = x + u_half_len, u_north = u_half_len - x;\n"
"        if (u_south < 900.0)\n"
"            paint = max(paint, end_markings(u_south,  y, 3, 6, 2.0*u_half_len));\n"
"        if (u_north < 900.0)\n"
"            paint = max(paint, end_markings(u_north, -y, 1, 8, 2.0*u_half_len));\n"
"        /* Weathered paint, not fresh: worn thin over the rubber. */\n"
"        float wear = 0.80 + 0.20*grain - rub*0.35;\n"
"        c = mix(c, vec3(0.86,0.87,0.85) * wear, paint);\n"
"    }\n"
"\n"
"    /* Concrete is close to lambertian and almost flat, so it takes the sun\n"
"       at a fixed angle -- but it still has to be lit by the SAME sun as the\n"
"       grass beside it or the aerodrome looks pasted on. */\n"
"    float lam = max(-normalize(u_sun).z, 0.0);\n"
"    c *= 0.34 + 0.92 * lam;\n"
"\n"
"    float above = clamp((-u_cam.z - 900.0) / 3500.0, 0.0, 1.0);\n"
"    float start = min(u_fog_start * (1.0 + 1.7*above), u_fog_end*0.82);\n"
"    float fog = clamp((d - start) / (u_fog_end - start), 0.0, 1.0);\n"
"    fog = fog*fog*(3.0 - 2.0*fog);\n"
"    frag = vec4(mix(c, u_haze, fog), 1.0);\n"
"}\n";

/* ---------------------------------------------------------------------------
 * PAPI -- precision approach path indicator
 *
 * Four lights in a row beside the touchdown zone, each aimed a little higher
 * than the last.  A light reads white if the aircraft is above the angle it is
 * set to and red if below, so the whole array reads:
 *
 *     W W W W   far too high        W W R R   on the glide path
 *     W W W R   slightly high       W R R R   slightly low
 *                                   R R R R   far too low
 *
 * Every runway an F-16 lands on has one, and it is the reason a visual
 * approach is a flyable task rather than an estimate.  Judging a three degree
 * path by eye from a simulated cockpit -- no peripheral vision, no depth
 * perception, a fixed 60 degree window -- is far harder than it is in the real
 * aircraft, so leaving the PAPI out does not preserve the real difficulty, it
 * invents a new one.
 *
 * Drawn as camera-facing quads with a floor on their screen size, because a
 * light that is geometrically a third of a pixel across at four miles is
 * exactly the range at which it has to be readable.
 */
#define PAPI_ANGLE_LO   2.5f    /* deg, the lowest unit  */
#define PAPI_ANGLE_STEP 0.333f  /* spacing, so the pair boundary sits at 3.0 */
#define PAPI_FROM_THR   300.0f  /* m past the threshold, alongside the aiming point */
#define PAPI_OFFSET      75.0f  /* m left of the centreline */
#define PAPI_SPACING      9.0f  /* m between units */

static const char *PAPI_VS =
"layout(location=0) in vec2 a_corner;\n"      /* unit quad, -0.5..0.5 */
"layout(location=1) in vec3 i_pos;\n"         /* NED position of the light */
"layout(location=2) in vec3 i_col;\n"
"uniform mat4 u_viewproj;\n"
"uniform vec3 u_cam;\n"
"uniform vec2 u_pixel;\n"                     /* NDC per pixel */
"out vec3 v_col;\n"
"out vec2 v_local;\n"
"void main(){\n"
"    v_col = i_col;\n"
"    v_local = a_corner * 2.0;\n"
"    vec4 clip = u_viewproj * vec4(i_pos, 1.0);\n"
"    /* Expand in CLIP space, not world space, so a minimum screen size can be\n"
"       enforced: the physical light is 30 cm across and would be sub-pixel from\n"
"       the very distance at which a pilot needs to read it. */\n"
"    float d = max(length(i_pos - u_cam), 1.0);\n"
"    float world = 0.55;\n"
"    vec2 half_ndc = vec2(world / d) * vec2(1.0, 1.0);\n"
"    vec2 floor_ndc = u_pixel * 3.0;\n"
"    half_ndc = max(half_ndc, floor_ndc);\n"
"    clip.xy += a_corner * 2.0 * half_ndc * clip.w;\n"
"    gl_Position = clip;\n"
"}\n";

static const char *PAPI_FS =
"in vec3 v_col;\n"
"in vec2 v_local;\n"
"out vec4 frag;\n"
"void main(){\n"
"    float r = length(v_local);\n"
"    if (r > 1.0) discard;\n"
"    /* A bright core with a soft halo: an approach light seen at four miles is\n"
"       a glare, not a disc. */\n"
"    float core = 1.0 - smoothstep(0.0, 0.55, r);\n"
"    frag = vec4(v_col * (0.55 + 1.25 * core), 1.0);\n"
"}\n";

/* Where the four units of one runway end sit, and what colour each shows from
 * the camera's position.  `end` is +1 for the north threshold (runway 18's
 * touchdown zone) and -1 for the south (runway 36's).  Returns 0 if the array
 * is not visible from here at all. */
static int papi_lights(float end, const float cam[3], float out[4][6])
{
    /* The threshold this array serves, and the direction an aircraft using it
     * is flying. */
    float thr_x = end * RUNWAY_HALF_LENGTH;
    float dir   = -end;                   /* +1 means landing northbound */
    float bar_x = thr_x + dir * PAPI_FROM_THR;

    /* Real PAPIs are aimed down the approach and are not visible from behind
     * or from far off to the side.  Without that the array on the far end of
     * the runway shows through and the pilot reads two contradictory sets. */
    /* How far the camera still has to travel, measured ALONG the landing
     * direction.  Positive means it is on the approach side and has not
     * reached the bar yet.  Getting this sign wrong inverts the whole test:
     * the array at the far end of the runway is shown -- from behind, where a
     * real one is invisible -- and the one being flown to is hidden.  Which
     * looks like a working PAPI stuck on four reds. */
    float ahead = (bar_x - cam[0]) * dir;
    if (ahead < 300.0f) return 0;
    float lateral = fabsf(cam[1]);
    if (lateral > ahead * 0.45f + 400.0f) return 0;   /* outside about 24 deg */

    float ground_dist = sqrtf(ahead * ahead + cam[1] * cam[1]);
    float height = -cam[2];                       /* NED z is down */
    float angle = atan2f(height, ground_dist) * 57.2957795f;

    for (int i = 0; i < 4; ++i) {
        /* Unit 0 is the one nearest the runway edge and is set to the LOWEST
         * angle, so an aircraft coming down the path sees the outer lights turn
         * red first.  Getting this order backwards inverts the whole
         * indication while still looking like a PAPI. */
        float set = PAPI_ANGLE_LO + PAPI_ANGLE_STEP * (float)i;
        /* A narrow pink transition, as the real optics produce. */
        float t = (angle - set) / 0.06f;
        if (t < -1.0f) t = -1.0f;
        if (t >  1.0f) t =  1.0f;
        float w = 0.5f * (t + 1.0f);

        out[i][0] = bar_x;
        out[i][1] = -dir * (PAPI_OFFSET + PAPI_SPACING * (float)i);
        out[i][2] = -3.0f;                       /* 3 m above the ground */
        out[i][3] = 1.00f;                                   /* red channel */
        out[i][4] = 0.10f + 0.85f * w;
        out[i][5] = 0.08f + 0.80f * w;
    }
    return 1;
}

int terrain_init(Terrain *t)
{
    memset(t, 0, sizeof *t);
    t->map_half = MAP_HALF;
    t->map_size = MAP_SIZE;
    t->grid_half = GRID_HALF;

    t->prog = shader_build("terrain", TERRAIN_VS, TERRAIN_FS);
    if (!t->prog) return 0;
    t->rw_prog = shader_build("runway", RW_VS, RW_FS);
    if (!t->rw_prog) return 0;

    /* ---- bake the elevation texture */
    float *h = malloc((size_t)MAP_SIZE * MAP_SIZE * sizeof(float));
    if (!h) return 0;
    for (int j = 0; j < MAP_SIZE; ++j) {
        float e = ((j + 0.5f) / MAP_SIZE - 0.5f) * 2.0f * MAP_HALF;
        for (int i = 0; i < MAP_SIZE; ++i) {
            float n = ((i + 0.5f) / MAP_SIZE - 0.5f) * 2.0f * MAP_HALF;
            /* Texture s axis is north, t axis is east, matching the shader's
             * uv = ne / (2*half) + 0.5. */
            h[(size_t)j * MAP_SIZE + i] = hf_height(n, e);
        }
    }
    glGenTextures(1, &t->heightmap);
    glBindTexture(GL_TEXTURE_2D, t->heightmap);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, MAP_SIZE, MAP_SIZE, 0,
                 GL_RED, GL_FLOAT, h);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
#if AB_GLES
    /* Filtering a 32-bit float texture is core on the desktop but an extension
     * on ES.  Every Apple GPU since the A7 has it, so this should never fire;
     * it is here because if it ever does, the symptom is a heightmap sampled
     * point-wise -- 32 m terraces across the whole map, no error, no warning.
     * Better a line on stderr than another silent one. */
    if (!gl_has_extension("GL_OES_texture_float_linear")) {
        fprintf(stderr, "no GL_OES_texture_float_linear: the terrain will be "
                        "stepped at the heightmap's texel size\n");
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    }
#endif
    free(h);

    /* ---- landcover.  hf_forest_density() baked into a texture rather than
     * reimplemented in GLSL: this is the mask scatter.c plants trees from, and
     * the two agreeing is the whole point of it.  Two implementations of the
     * same hash kept in step by hand is the kind of thing that stays right
     * until someone tunes one of them.
     *
     * 128 m per texel.  The mask's finest octave is 760 m across, so anything
     * finer would be storing the bilinear filter's own output. */
    unsigned char *cov = malloc((size_t)COVER_SIZE * COVER_SIZE * 2);
    if (!cov) return 0;
    for (int j = 0; j < COVER_SIZE; ++j) {
        float e = ((j + 0.5f) / COVER_SIZE - 0.5f) * 2.0f * MAP_HALF;
        for (int i = 0; i < COVER_SIZE; ++i) {
            float nn = ((i + 0.5f) / COVER_SIZE - 0.5f) * 2.0f * MAP_HALF;
            size_t o = ((size_t)j * COVER_SIZE + i) * 2;
            cov[o + 0] = (unsigned char)(hf_forest_density(nn, e) * 255.0f + 0.5f);
            cov[o + 1] = (unsigned char)(hf_airfield(nn, e) * 255.0f + 0.5f);
        }
    }
    glGenTextures(1, &t->covermap);
    glBindTexture(GL_TEXTURE_2D, t->covermap);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RG8, COVER_SIZE, COVER_SIZE, 0,
                 GL_RG, GL_UNSIGNED_BYTE, cov);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    free(cov);

    /* ---- the detail noise.  Four channels of independent white noise; the
     * LINEAR filter turns each into bilinear value noise when it is sampled,
     * which is exactly what the arithmetic version was computing by hand at
     * about thirty times the cost.  See the note above TERRAIN_FS. */
    unsigned char *nse = malloc((size_t)NOISE_SIZE * NOISE_SIZE * 4);
    if (!nse) return 0;
    for (int j = 0; j < NOISE_SIZE; ++j)
        for (int i = 0; i < NOISE_SIZE; ++i)
            for (int ch = 0; ch < 4; ++ch)
                nse[((size_t)j * NOISE_SIZE + i) * 4 + ch] =
                    (unsigned char)(hf_noise2(900 + ch * 37, (float)i, (float)j) * 255.0f);
    glGenTextures(1, &t->noise);
    glBindTexture(GL_TEXTURE_2D, t->noise);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, NOISE_SIZE, NOISE_SIZE, 0,
                 GL_RGBA, GL_UNSIGNED_BYTE, nse);
    /* Mipmapped, and the shader computes the level itself.  The chain is what
     * makes a band average smoothly toward its mean as it stops being
     * resolvable; without it the fine bands beat against the pixel grid at
     * grazing angles and the ground stipples. */
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    free(nse);

    /* ---- warped grid */
    int n = GRID_N;
    int nv = (n + 1) * (n + 1);
    float *verts = malloc((size_t)nv * 2 * sizeof(float));
    for (int j = 0; j <= n; ++j)
        for (int i = 0; i <= n; ++i) {
            verts[((size_t)j * (n + 1) + i) * 2 + 0] = (float)i / n * 2.0f - 1.0f;
            verts[((size_t)j * (n + 1) + i) * 2 + 1] = (float)j / n * 2.0f - 1.0f;
        }
    int ntri = n * n * 2;
    unsigned *idx = malloc((size_t)ntri * 3 * sizeof(unsigned));
    size_t k = 0;
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            unsigned a = (unsigned)(j * (n + 1) + i);
            unsigned b = a + 1, c = a + (unsigned)(n + 1), d = c + 1;
            idx[k++] = a; idx[k++] = c; idx[k++] = b;
            idx[k++] = b; idx[k++] = c; idx[k++] = d;
        }
    t->index_count = (GLsizei)k;

    glGenVertexArrays(1, &t->vao);
    glBindVertexArray(t->vao);
    glGenBuffers(1, &t->vbo);
    glBindBuffer(GL_ARRAY_BUFFER, t->vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(nv * 2 * sizeof(float)), verts, GL_STATIC_DRAW);
    glGenBuffers(1, &t->ebo);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, t->ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)(k * sizeof(unsigned)), idx, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), (void*)0);
    glBindVertexArray(0);
    free(verts); free(idx);

    /* ---- PAPI: one unit quad, four instances per runway end */
    t->papi_prog = shader_build("papi", PAPI_VS, PAPI_FS);
    if (!t->papi_prog) return 0;
    {
        const float q[] = { -0.5f,-0.5f,  0.5f,-0.5f,  0.5f,0.5f,
                            -0.5f,-0.5f,  0.5f, 0.5f, -0.5f,0.5f };
        glGenVertexArrays(1, &t->papi_vao);
        glBindVertexArray(t->papi_vao);
        glGenBuffers(1, &t->papi_vbo);
        glBindBuffer(GL_ARRAY_BUFFER, t->papi_vbo);
        glBufferData(GL_ARRAY_BUFFER, sizeof q, q, GL_STATIC_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2*sizeof(float), (void*)0);
        glGenBuffers(1, &t->papi_inst);
        glBindBuffer(GL_ARRAY_BUFFER, t->papi_inst);
        glBufferData(GL_ARRAY_BUFFER, 4 * 6 * sizeof(float), NULL, GL_DYNAMIC_DRAW);
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6*sizeof(float), (void*)0);
        glVertexAttribDivisor(1, 1);
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, 6*sizeof(float),
                              (void*)(3*sizeof(float)));
        glVertexAttribDivisor(2, 1);
        glBindVertexArray(0);
    }

    /* ---- runway quad.  Oversized by the shoulder and the overrun: the
     * fragment shader paints the strip inside RUNWAY_HALF_* and gravel
     * outside, so the paved area has a margin instead of a cut edge.  The
     * physical runway the gear model and the takeoff regression use is still
     * exactly RUNWAY_HALF_LENGTH by RUNWAY_HALF_WIDTH. */
    float L = RUNWAY_HALF_LENGTH + 120.0f, W = RUNWAY_HALF_WIDTH + 16.0f;
    /* Winding matters and is counter-intuitive here.  NED has z pointing
     * DOWN, so a triangle wound counter-clockwise in the (north, east) plane
     * faces downward -- away from an aircraft above it -- and gets culled.
     * The terrain grid already winds the other way; the runway has to match
     * or it silently disappears while the terrain underneath still draws. */
    float rq[12] = { -L,-W,  L, W,  L,-W,   -L,-W,  -L, W,  L, W };
    glGenVertexArrays(1, &t->rw_vao);
    glBindVertexArray(t->rw_vao);
    glGenBuffers(1, &t->rw_vbo);
    glBindBuffer(GL_ARRAY_BUFFER, t->rw_vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof rq, rq, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), (void*)0);
    glBindVertexArray(0);

    printf("terrain: %dx%d heightmap (%.0f m/texel) over %.0f km, "
           "%dx%d landcover, %d triangles\n",
           MAP_SIZE, MAP_SIZE, MAP_TEXEL, 2.0f * MAP_HALF / 1000.0f,
           COVER_SIZE, COVER_SIZE, (int)(t->index_count / 3));
    return 1;
}

void terrain_free(Terrain *t)
{
    glDeleteProgram(t->prog);
    glDeleteProgram(t->rw_prog);
    glDeleteTextures(1, &t->heightmap);
    glDeleteTextures(1, &t->covermap);
    glDeleteTextures(1, &t->noise);
    glDeleteVertexArrays(1, &t->vao);
    glDeleteBuffers(1, &t->vbo);
    glDeleteBuffers(1, &t->ebo);
    glDeleteVertexArrays(1, &t->rw_vao);
    glDeleteBuffers(1, &t->rw_vbo);
    glDeleteProgram(t->papi_prog);
    glDeleteVertexArrays(1, &t->papi_vao);
    glDeleteBuffers(1, &t->papi_vbo);
    glDeleteBuffers(1, &t->papi_inst);
    memset(t, 0, sizeof *t);
}

void terrain_draw(const Terrain *t, const Mat4 *vp, const float cam[3],
                  const float sun[3], const float sky[3], const float haze[3],
                  float fog_start, float fog_end, int vp_w, int vp_h)
{
    /* Snap the grid centre to a coarse step.  Letting it follow the camera
     * continuously makes every vertex slide through the height field, which
     * reads as the whole landscape gently breathing. */
    float cx = floorf(cam[0] / 64.0f) * 64.0f;
    float cy = floorf(cam[1] / 64.0f) * 64.0f;

    glUseProgram(t->prog);
    shader_set_mat4(t->prog, "u_viewproj", vp->m);
    glUniform2f(glGetUniformLocation(t->prog, "u_center"), cx, cy);
    shader_set_float(t->prog, "u_grid_half", t->grid_half);
    shader_set_float(t->prog, "u_map_half", t->map_half);
    shader_set_vec3(t->prog, "u_sun", sun[0], sun[1], sun[2]);
    shader_set_vec3(t->prog, "u_cam", cam[0], cam[1], cam[2]);
    shader_set_vec3(t->prog, "u_sky", sky[0], sky[1], sky[2]);
    shader_set_vec3(t->prog, "u_haze", haze[0], haze[1], haze[2]);
    shader_set_float(t->prog, "u_texel", MAP_TEXEL);
    shader_set_float(t->prog, "u_fog_start", fog_start);
    shader_set_float(t->prog, "u_fog_end", fog_end);
    shader_set_int(t->prog, "u_height", 0);
    shader_set_int(t->prog, "u_noise", 1);
    shader_set_int(t->prog, "u_cover", 2);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, t->heightmap);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, t->noise);
    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_2D, t->covermap);
    glActiveTexture(GL_TEXTURE0);
    glBindVertexArray(t->vao);
    glDrawElements(GL_TRIANGLES, t->index_count, GL_UNSIGNED_INT, 0);

    /* The runway sits at exactly the same elevation as the flattened apron,
     * so it needs a depth nudge to win the tie. */
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(-2.0f, -4.0f);
    glUseProgram(t->rw_prog);
    shader_set_mat4(t->rw_prog, "u_viewproj", vp->m);
    shader_set_vec3(t->rw_prog, "u_cam", cam[0], cam[1], cam[2]);
    shader_set_vec3(t->rw_prog, "u_sky", sky[0], sky[1], sky[2]);
    shader_set_vec3(t->rw_prog, "u_haze", haze[0], haze[1], haze[2]);
    shader_set_vec3(t->rw_prog, "u_sun", sun[0], sun[1], sun[2]);
    shader_set_float(t->rw_prog, "u_fog_start", fog_start);
    shader_set_float(t->rw_prog, "u_fog_end", fog_end);
    shader_set_float(t->rw_prog, "u_half_len", RUNWAY_HALF_LENGTH);
    shader_set_float(t->rw_prog, "u_half_wid", RUNWAY_HALF_WIDTH);
    shader_set_int(t->rw_prog, "u_noise", 1);   /* still bound from above */
    glBindVertexArray(t->rw_vao);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glDisable(GL_POLYGON_OFFSET_FILL);

    /* ---- approach lighting.  After the runway so it depth-tests against it,
     * and with depth writes off: these are lights, and a light must not punch a
     * hole in anything drawn later. */
    {
        float lights[4][6];
        glUseProgram(t->papi_prog);
        shader_set_mat4(t->papi_prog, "u_viewproj", vp->m);
        shader_set_vec3(t->papi_prog, "u_cam", cam[0], cam[1], cam[2]);
        glUniform2f(glGetUniformLocation(t->papi_prog, "u_pixel"),
                    (vp_w > 0) ? 1.0f / (float)vp_w : 0.001f,
                    (vp_h > 0) ? 1.0f / (float)vp_h : 0.001f);
        glBindVertexArray(t->papi_vao);
        glDepthMask(GL_FALSE);
        for (int e = 0; e < 2; ++e) {
            float end = (e == 0) ? 1.0f : -1.0f;
            if (!papi_lights(end, cam, lights)) continue;
            glBindBuffer(GL_ARRAY_BUFFER, t->papi_inst);
            glBufferSubData(GL_ARRAY_BUFFER, 0, sizeof lights, lights);
            glDrawArraysInstanced(GL_TRIANGLES, 0, 6, 4);
        }
        glDepthMask(GL_TRUE);
    }

    glBindVertexArray(0);
}
