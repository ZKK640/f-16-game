#include "world/scatter.h"
#include "world/heightfield.h"
#include "render/shader.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>

#define INST_FLOATS 6    /* x, y, z(NED), size, tint, kind */
#define TILES_PER_FRAME 2
#define SKIP_ABOVE_AGL 3500.0f

/* Same integer-only hashing discipline as the heightfield: a tile has to
 * generate identical contents every time it is rebuilt, or trees crawl
 * around whenever the aircraft crosses a boundary and comes back. */
static uint32_t hash3(int32_t x, int32_t y, uint32_t n)
{
    uint32_t h = (uint32_t)x * 0x9E3779B1u;
    h ^= (uint32_t)y * 0x85EBCA6Bu;
    h = (h << 13) | (h >> 19);
    h ^= n * 0xC2B2AE35u;
    h *= 0x27D4EB2Fu;
    h ^= h >> 15;
    h *= 0x165667B1u;
    h ^= h >> 13;
    return h;
}
static float hf01(int32_t x, int32_t y, uint32_t n)
{ return (float)(hash3(x, y, n) >> 8) * (1.0f / 16777216.0f); }

static const char *VS =
"layout(location=0) in vec3 a_pos;\n"     /* unit billboard, y up, origin at base */
"layout(location=1) in vec2 a_uv;\n"
"layout(location=2) in vec3 i_pos;\n"     /* NED position of the base */
"layout(location=3) in vec3 i_par;\n"     /* size, tint, kind */
"uniform mat4 u_viewproj;\n"
"uniform vec3 u_cam;\n"
"out vec2 v_uv;\n"
"out vec3 v_world;\n"
"out float v_tint;\n"
"void main(){\n"
"    float size = i_par.x;\n"
"    /* Unused slots carry size zero; the quad collapses to a point and\n"
"       the rasteriser discards it before any fragment work. */\n"
"    /* Billboard about the vertical only: trees must stay upright, and a\n"
"       fully camera-facing quad visibly tips over when flying low. */\n"
"    vec2 to = u_cam.xy - i_pos.xy;\n"
"    float l = max(length(to), 1e-4);\n"
"    vec2 rt = vec2(-to.y, to.x) / l;\n"
"    vec3 p = i_pos;\n"
"    p.xy += rt * (a_pos.x * size);\n"
"    p.z  -= a_pos.y * size;\n"           /* NED: up is -z */
"    v_world = p;\n"
"    v_uv = a_uv;\n"
"    v_tint = i_par.y;\n"
"    gl_Position = u_viewproj * vec4(p, 1.0);\n"
"}\n";

static const char *FS =
"in vec2 v_uv; in vec3 v_world; in float v_tint;\n"
"uniform sampler2D u_tex;\n"
"uniform vec3 u_sun, u_cam, u_sky;\n"
"uniform float u_fog_start, u_fog_end;\n"
"out vec4 frag;\n"
"void main(){\n"
"    vec4 t = texture(u_tex, v_uv);\n"
"    /* Alpha test rather than blending: thousands of overlapping blended\n"
"       quads would need sorting and would murder the fill rate. */\n"
"    if (t.a < 0.45) discard;\n"
"    vec3 c = t.rgb * mix(0.75, 1.25, v_tint);\n"
"    /* No real normals on a billboard; a fixed sun term plus a little\n"
"       vertical gradient reads as foliage well enough at these sizes. */\n"
"    c *= 0.68 + 0.42 * clamp(u_sun.z * -1.0, 0.0, 1.0);\n"
"    float d = length(v_world - u_cam);\n"
"    float fog = clamp((d - u_fog_start) / (u_fog_end - u_fog_start), 0.0, 1.0);\n"
"    /* Fade the last stretch to nothing so tiles do not pop at the rim. */\n"
"    float a = 1.0 - smoothstep(u_fog_end * 0.55, u_fog_end * 0.85, d);\n"
"    if (a < 0.03) discard;\n"
"    frag = vec4(mix(c, u_sky, fog * fog), a);\n"
"}\n";

/* A small procedural atlas: conifer on the left half, broadleaf on the right.
 * Drawing it here avoids shipping an image and keeps the whole world
 * self-contained. */
static GLuint build_texture(void)
{
    const int S = 128;
    unsigned char *px = calloc((size_t)S * S * 4, 1);
    for (int y = 0; y < S; ++y) {
        for (int x = 0; x < S; ++x) {
            unsigned char *p = px + ((size_t)y * S + x) * 4;
            float u = (x + 0.5f) / S, v = 1.0f - (y + 0.5f) / S;  /* v: 0 base */
            int right = u > 0.5f;
            float lu = right ? (u - 0.5f) * 2.0f : u * 2.0f;      /* 0..1 */
            float dx = lu - 0.5f;

            /* trunk */
            if (v < 0.34f && fabsf(dx) < 0.045f) {
                p[0] = 74; p[1] = 56; p[2] = 38; p[3] = 255;
                continue;
            }
            float half;
            if (!right) {
                /* conifer: a cone that tapers to the top */
                half = 0.40f * (1.0f - (v - 0.18f) / 0.82f);
                if (v < 0.18f) half = -1.0f;
            } else {
                /* broadleaf: a rounded crown sitting on the trunk */
                float cy = 0.62f, rr = 0.36f;
                float t = (v - cy) / rr;
                half = (fabsf(t) < 1.0f) ? 0.40f * sqrtf(1.0f - t * t) : -1.0f;
            }
            if (half > 0.0f && fabsf(dx) < half) {
                /* Deterministic mottling so the canopy is not a flat blob. */
                float n = hf01(x, y, right ? 7 : 3);
                float k = 0.72f + 0.28f * n;
                float shade = 0.65f + 0.35f * (1.0f - fabsf(dx) / half);
                p[0] = (unsigned char)(58 * k * shade);
                p[1] = (unsigned char)(112 * k * shade);
                p[2] = (unsigned char)(52 * k * shade);
                p[3] = 255;
            }
        }
    }
    GLuint t;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    /* Plain RGBA, NOT sRGB.  The terrain shader works directly in display
     * space and does no gamma encode, so an sRGB texture here would be
     * decoded to linear and then written out untouched -- which is why the
     * first version of these trees came out as near-black blobs. */
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, S, S, 0, GL_RGBA,
                 GL_UNSIGNED_BYTE, px);
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    free(px);
    return t;
}

int scatter_init(Scatter *s)
{
    memset(s, 0, sizeof *s);
    s->prog = shader_build("scatter", VS, FS);
    if (!s->prog) return 0;
    s->tex = build_texture();
    s->scratch = malloc((size_t)SCATTER_PER_TILE * INST_FLOATS * sizeof(float));
    s->first_build = 1;

    /* Two crossed quads would need a second draw or a doubled vertex set; a
     * single vertical quad that yaws toward the camera looks the same from
     * the air and costs half. */
    const float verts[] = {
        /* x     y     z    u    v */
        -0.5f, 0.0f, 0.0f, 0.0f, 1.0f,
         0.5f, 0.0f, 0.0f, 0.5f, 1.0f,
         0.5f, 1.0f, 0.0f, 0.5f, 0.0f,
        -0.5f, 1.0f, 0.0f, 0.0f, 0.0f,
    };
    const unsigned idx[] = {0,1,2, 0,2,3};
    s->index_count = 6;

    glGenVertexArrays(1, &s->vao);
    glBindVertexArray(s->vao);
    glGenBuffers(1, &s->vbo);
    glBindBuffer(GL_ARRAY_BUFFER, s->vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof verts, verts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 5*sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 5*sizeof(float), (void*)(3*sizeof(float)));

    glGenBuffers(1, &s->ebo);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, s->ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof idx, idx, GL_STATIC_DRAW);

    glGenBuffers(1, &s->inst_vbo);
    glBindBuffer(GL_ARRAY_BUFFER, s->inst_vbo);
    glBufferData(GL_ARRAY_BUFFER,
                 (GLsizeiptr)SCATTER_MAX * INST_FLOATS * sizeof(float),
                 NULL, GL_DYNAMIC_DRAW);
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, INST_FLOATS*sizeof(float), (void*)0);
    glVertexAttribDivisor(2, 1);
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 3, GL_FLOAT, GL_FALSE, INST_FLOATS*sizeof(float),
                          (void*)(3*sizeof(float)));
    glVertexAttribDivisor(3, 1);
    glBindVertexArray(0);

    printf("scatter: %d tiles of %d, %.1f km coverage\n",
           SCATTER_SPAN * SCATTER_SPAN, SCATTER_PER_TILE,
           SCATTER_SPAN * SCATTER_TILE / 1000.0f);
    return 1;
}

void scatter_free(Scatter *s)
{
    glDeleteProgram(s->prog);
    glDeleteTextures(1, &s->tex);
    glDeleteVertexArrays(1, &s->vao);
    glDeleteBuffers(1, &s->vbo);
    glDeleteBuffers(1, &s->ebo);
    glDeleteBuffers(1, &s->inst_vbo);
    free(s->scratch);
    memset(s, 0, sizeof *s);
}

/* Fill one tile's slot.  Returns how many instances were actually placed --
 * candidates land in water, on cliffs, above the treeline or on the airfield
 * and are simply dropped, which is what makes the distribution look like
 * terrain rather than a grid. */
static int build_tile(Scatter *s, int ti, int tj)
{
    float *o = s->scratch;
    /* Zero the whole slot first.  Slots are a fixed size so each tile always
     * lands at the same offset, and the unused tail is drawn as instances of
     * size zero -- degenerate quads the rasteriser throws away.  That buys a
     * SINGLE instanced draw for the entire world: OpenGL 3.3 has no
     * baseInstance, so drawing per tile would replay the same instances every
     * time. */
    memset(o, 0, (size_t)SCATTER_PER_TILE * INST_FLOATS * sizeof(float));
    int n = 0;
    for (int c = 0; c < SCATTER_PER_TILE; ++c) {
        float fx = hf01(ti * 7919 + c, tj * 104729, 11);
        float fy = hf01(ti * 7919 + c, tj * 104729, 23);
        float wx = (ti + fx) * SCATTER_TILE;
        float wy = (tj + fy) * SCATTER_TILE;

        /* Keep the aerodrome and its approaches clear. */
        if (fabsf(wx) < 2900.0f && fabsf(wy) < 1000.0f) continue;

        /* Trees only where the landcover mask says there is forest, with the
         * per-candidate hash turning the coverage into a density.  This is the
         * SAME mask the terrain fragment shader paints dark green with, so the
         * woods and the trees are one and the same wood.  Scattering trees
         * uniformly instead -- which is what this did before -- gives an even
         * stubble over the whole map: no clearings, no wood edges, and nothing
         * on the ground that reads as a landmark from the air.
         *
         * It goes FIRST because it is two noise lookups, and it rejects most
         * candidates before they cost a height and a normal (five evaluations
         * of the full fractal each).  The tile budget is spent in this loop. */
        float cover = hf_forest_density(wx, wy);
        if (cover <= 0.02f) continue;
        if (hf01(ti * 31 + c, tj * 17, 5) > cover) continue;

        float h = hf_height(wx, wy);
        if (h < 3.0f || h > 1250.0f) continue;      /* shoreline and treeline */

        float nrm[3];
        hf_normal(wx, wy, nrm);
        if (nrm[2] < 0.80f) continue;               /* too steep for forest */

        /* Thin out with altitude so the treeline fades rather than stopping
         * at a hard contour. */
        float thin = 1.0f - (h - 700.0f) / 550.0f;
        if (thin < 1.0f && hf01(ti * 71 + c, tj * 19, 9) > thin) continue;

        float kind = hf01(ti + c, tj, 41) > 0.45f ? 1.0f : 0.0f;
        float size = 7.0f + 9.0f * hf01(ti * 13 + c, tj * 29, 61);
        if (kind > 0.5f) size *= 0.85f;

        o[n * INST_FLOATS + 0] = wx;
        o[n * INST_FLOATS + 1] = wy;
        o[n * INST_FLOATS + 2] = -h;                /* NED z */
        o[n * INST_FLOATS + 3] = size;
        o[n * INST_FLOATS + 4] = hf01(ti * 3 + c, tj * 5, 97);
        o[n * INST_FLOATS + 5] = kind;
        n++;
    }
    return n;
}

void scatter_update(Scatter *s, const float cam[3], float agl)
{
    if (agl > SKIP_ABOVE_AGL) return;

    int ci = (int)floorf(cam[0] / SCATTER_TILE);
    int cj = (int)floorf(cam[1] / SCATTER_TILE);

    int budget = s->first_build ? SCATTER_SPAN * SCATTER_SPAN : TILES_PER_FRAME;
    glBindBuffer(GL_ARRAY_BUFFER, s->inst_vbo);

    for (int di = -SCATTER_RADIUS; di <= SCATTER_RADIUS && budget > 0; ++di) {
        for (int dj = -SCATTER_RADIUS; dj <= SCATTER_RADIUS && budget > 0; ++dj) {
            int ti = ci + di, tj = cj + dj;
            int a = ((ti % SCATTER_SPAN) + SCATTER_SPAN) % SCATTER_SPAN;
            int b = ((tj % SCATTER_SPAN) + SCATTER_SPAN) % SCATTER_SPAN;
            if (s->valid[a][b] && s->tile_i[a][b] == ti && s->tile_j[a][b] == tj)
                continue;

            int n = build_tile(s, ti, tj);
            size_t slot = ((size_t)a * SCATTER_SPAN + b) * SCATTER_PER_TILE;
            glBufferSubData(GL_ARRAY_BUFFER,
                            (GLintptr)(slot * INST_FLOATS * sizeof(float)),
                            (GLsizeiptr)SCATTER_PER_TILE * INST_FLOATS * sizeof(float),
                            s->scratch);
            s->tile_i[a][b] = ti;
            s->tile_j[a][b] = tj;
            s->valid[a][b] = 1;
            s->live[a][b] = n;
            budget--;
        }
    }
    s->first_build = 0;
}

void scatter_draw(const Scatter *s, const Mat4 *vp, const float cam[3],
                  const float sun[3], const float haze[3],
                  float fog_start, float fog_end)
{
    glUseProgram(s->prog);
    shader_set_mat4(s->prog, "u_viewproj", vp->m);
    shader_set_vec3(s->prog, "u_cam", cam[0], cam[1], cam[2]);
    shader_set_vec3(s->prog, "u_sun", sun[0], sun[1], sun[2]);
    shader_set_vec3(s->prog, "u_sky", haze[0], haze[1], haze[2]);
    shader_set_float(s->prog, "u_fog_start", fog_start);
    shader_set_float(s->prog, "u_fog_end", fog_end);
    shader_set_int(s->prog, "u_tex", 0);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, s->tex);

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDisable(GL_CULL_FACE);
    glBindVertexArray(s->vao);

    glDrawElementsInstanced(GL_TRIANGLES, s->index_count, GL_UNSIGNED_INT, 0,
                            SCATTER_MAX);
    glBindVertexArray(0);
    glDisable(GL_BLEND);
}
