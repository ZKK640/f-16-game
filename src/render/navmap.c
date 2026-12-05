/* The chart half of the moving map: bake the world once, scroll it under the
 * aircraft.
 *
 * Hypsometric tinting -- colour by elevation -- plus a hillshade taken from the
 * elevation gradient.  Tint alone gives a map you can read heights off and
 * cannot see shape in; hillshade alone gives shape with no idea how high
 * anything is.  Together they are what every topographic chart has looked like
 * for a century, and the combination is what makes a ridge line legible at a
 * glance on a panel three centimetres across.
 */
#include "render/navmap.h"
#include "render/shader.h"
#include "world/heightfield.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* 128 m per texel over the full 65 km world.  The chart is read at a few
 * centimetres across; anything finer is storing detail the panel cannot show. */
#define MAP_TEX 512
#define MAP_HALF_M 32768.0f

const float NAVMAP_RANGE_M[NAVMAP_RANGES] = { 0.0f, 8000.0f, 20000.0f, 50000.0f };

static const char *VS =
"layout(location=0) in vec2 a_pos;\n"     /* HUD units */
"layout(location=1) in vec2 a_uv;\n"
"uniform float u_aspect;\n"
"out vec2 v_uv;\n"
"void main(){\n"
"    v_uv = a_uv;\n"
"    gl_Position = vec4(a_pos.x / u_aspect, a_pos.y, 0.0, 1.0);\n"
"}\n";

static const char *FS =
"in vec2 v_uv;\n"
"uniform sampler2D u_tex;\n"
"out vec4 frag;\n"
"void main(){\n"
"    /* Outside the baked world the chart is empty, not wrapped: a map that\n"
"       tiles would show a second aerodrome that is not there. */\n"
"    vec3 c = (v_uv.x < 0.0 || v_uv.x > 1.0 || v_uv.y < 0.0 || v_uv.y > 1.0)\n"
"           ? vec3(0.06, 0.09, 0.08)\n"
"           : texture(u_tex, v_uv).rgb;\n"
"    /* Dimmed and slightly green: this sits under green symbology and has to\n"
"       stay behind it, not compete with it. */\n"
"    frag = vec4(c * 0.86, 0.92);\n"
"}\n";

/* Hypsometric ramp.  Deliberately the conventional one -- green low ground,
 * tan through brown as it rises, grey rock, white above the snow line -- so it
 * reads as a chart to anyone who has seen a chart. */
static void tint(float h, float out[3])
{
    static const float stop_h[] = {   0.0f, 120.0f, 400.0f,  800.0f, 1250.0f, 1900.0f };
    static const float stop_c[][3] = {
        {0.29f, 0.42f, 0.26f},   /* low ground   */
        {0.42f, 0.50f, 0.28f},   /* rolling      */
        {0.62f, 0.58f, 0.34f},   /* upland       */
        {0.60f, 0.45f, 0.30f},   /* brown        */
        {0.55f, 0.50f, 0.47f},   /* rock         */
        {0.95f, 0.96f, 0.98f},   /* snow         */
    };
    const int n = (int)(sizeof stop_h / sizeof stop_h[0]);
    if (h <= stop_h[0]) { memcpy(out, stop_c[0], sizeof stop_c[0]); return; }
    for (int i = 1; i < n; ++i) {
        if (h <= stop_h[i]) {
            float t = (h - stop_h[i-1]) / (stop_h[i] - stop_h[i-1]);
            for (int k = 0; k < 3; ++k)
                out[k] = stop_c[i-1][k] + (stop_c[i][k] - stop_c[i-1][k]) * t;
            return;
        }
    }
    memcpy(out, stop_c[n-1], sizeof stop_c[n-1]);
}

int navmap_init(NavMap *m)
{
    memset(m, 0, sizeof *m);
    m->half = MAP_HALF_M;
    m->size = MAP_TEX;
    m->prog = shader_build("navmap", VS, FS);
    if (!m->prog) return 0;

    unsigned char *px = malloc((size_t)MAP_TEX * MAP_TEX * 3);
    if (!px) return 0;

    /* ROW IS NORTH, COLUMN IS EAST.  A texture's first index is its s axis and
     * s is what the panel maps to x, so baking it the other way round -- which
     * is how the terrain heightmap is stored, and what this was copied from --
     * transposes the chart.  A transposed map is not obviously wrong at a
     * glance: it still looks like terrain, the aircraft is still in the middle,
     * and every heading you fly is reflected about the north-east diagonal. */
    const float step = 2.0f * MAP_HALF_M / MAP_TEX;
    for (int j = 0; j < MAP_TEX; ++j) {
        float n = ((j + 0.5f) / MAP_TEX - 0.5f) * 2.0f * MAP_HALF_M;
        for (int i = 0; i < MAP_TEX; ++i) {
            float e = ((i + 0.5f) / MAP_TEX - 0.5f) * 2.0f * MAP_HALF_M;
            float h = hf_height(n, e);

            float c[3];
            tint(h, c);

            /* Forest darkens and greens the tint, the same landcover the world
             * itself is painted from -- so a wood on the chart is a wood out of
             * the window. */
            float wood = hf_forest_density(n, e);
            if (h > 3.0f && h < 1250.0f && wood > 0.0f) {
                c[0] = c[0] * (1.0f - 0.55f * wood) + 0.10f * wood;
                c[1] = c[1] * (1.0f - 0.30f * wood) + 0.16f * wood;
                c[2] = c[2] * (1.0f - 0.55f * wood) + 0.08f * wood;
            }

            /* Hillshade from the north-west, which is the cartographic
             * convention: lit from the other side and the eye reads every
             * valley as a ridge and every ridge as a valley. */
            float hn = hf_height(n + step, e), hs = hf_height(n - step, e);
            float he = hf_height(n, e + step), hw = hf_height(n, e - step);
            float dn = (hn - hs) / (2.0f * step), de = (he - hw) / (2.0f * step);
            float shade = 1.0f + (-dn * 0.7f - de * 0.7f) * 6.0f;
            if (shade < 0.55f) shade = 0.55f;
            if (shade > 1.45f) shade = 1.45f;

            unsigned char *o = px + ((size_t)j * MAP_TEX + i) * 3;
            for (int k = 0; k < 3; ++k) {
                float v = c[k] * shade;
                o[k] = (unsigned char)((v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v)) * 255.0f);
            }
        }
    }

    glGenTextures(1, &m->tex);
    glBindTexture(GL_TEXTURE_2D, m->tex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB8, MAP_TEX, MAP_TEX, 0,
                 GL_RGB, GL_UNSIGNED_BYTE, px);
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    /* Clamp, and the shader paints outside the world separately: wrapping
     * would put a copy of the aerodrome beyond the map edge. */
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    free(px);

    glGenVertexArrays(1, &m->vao);
    glBindVertexArray(m->vao);
    glGenBuffers(1, &m->vbo);
    glBindBuffer(GL_ARRAY_BUFFER, m->vbo);
    glBufferData(GL_ARRAY_BUFFER, 6 * 4 * sizeof(float), NULL, GL_DYNAMIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float),
                          (void*)(2 * sizeof(float)));
    glBindVertexArray(0);

    printf("navmap: %dx%d chart over %.0f km\n",
           MAP_TEX, MAP_TEX, 2.0f * MAP_HALF_M / 1000.0f);
    return 1;
}

void navmap_free(NavMap *m)
{
    glDeleteProgram(m->prog);
    glDeleteTextures(1, &m->tex);
    glDeleteVertexArrays(1, &m->vao);
    glDeleteBuffers(1, &m->vbo);
    memset(m, 0, sizeof *m);
}

void navmap_draw(const NavMap *m, float aspect,
                 float ac_n, float ac_e, float range_m)
{
    if (range_m <= 0.0f) return;

    /* The chart is baked with s running east and t running north, so s maps
     * straight to the panel's x and t to its y. */
    float u0 = (ac_e - range_m) / (2.0f * m->half) + 0.5f;
    float u1 = (ac_e + range_m) / (2.0f * m->half) + 0.5f;
    float v0 = (ac_n - range_m) / (2.0f * m->half) + 0.5f;
    float v1 = (ac_n + range_m) / (2.0f * m->half) + 0.5f;

    const float x0 = NAVMAP_CX - NAVMAP_HALF, x1 = NAVMAP_CX + NAVMAP_HALF;
    const float y0 = NAVMAP_CY - NAVMAP_HALF, y1 = NAVMAP_CY + NAVMAP_HALF;

    const float q[] = {
        x0, y0, u0, v0,   x1, y0, u1, v0,   x1, y1, u1, v1,
        x0, y0, u0, v0,   x1, y1, u1, v1,   x0, y1, u0, v1,
    };

    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glUseProgram(m->prog);
    shader_set_float(m->prog, "u_aspect", aspect);
    shader_set_int(m->prog, "u_tex", 0);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, m->tex);
    glBindVertexArray(m->vao);
    glBindBuffer(GL_ARRAY_BUFFER, m->vbo);
    glBufferSubData(GL_ARRAY_BUFFER, 0, sizeof q, q);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);
    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
}
