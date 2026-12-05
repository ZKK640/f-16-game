#include "render/effects.h"
#include "render/shader.h"
#include "core/config.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* ------------------------------------------------------------------ shadow */

static const char *SHADOW_VS =
"layout(location=0) in vec3 a_pos;\n"
"layout(location=1) in vec2 a_uv;\n"
"uniform mat4 u_viewproj;\n"
"out vec2 v_uv;\n"
"void main(){ v_uv = a_uv; gl_Position = u_viewproj * vec4(a_pos, 1.0); }\n";

static const char *SHADOW_FS =
"in vec2 v_uv;\n"
"uniform sampler2D u_tex;\n"
"uniform float u_alpha;\n"
"out vec4 frag;\n"
"void main(){\n"
"    float a = texture(u_tex, v_uv).r * u_alpha;\n"
"    if (a < 0.004) discard;\n"
"    frag = vec4(0.0, 0.0, 0.0, a);\n"
"}\n";

/* The planform, drawn once into an alpha map: fuselage, cranked delta wing,
 * tailplanes and fin.  Cheaper and far more convincing than an ellipse, which
 * reads as a puddle rather than as an aeroplane.  The soft edge is a stand-in
 * for the penumbra -- the sun is half a degree wide, so a real shadow's edge
 * is never sharp, and a hard-edged one looks pasted on. */
#define SHADOW_TEX 128

static GLuint build_shadow_tex(void)
{
    unsigned char *px = calloc(SHADOW_TEX * SHADOW_TEX, 1);
    for (int j = 0; j < SHADOW_TEX; ++j) {
        /* v runs nose (0) to tail (1); u is across, 0.5 on the centreline. */
        float v = (j + 0.5f) / SHADOW_TEX;
        for (int i = 0; i < SHADOW_TEX; ++i) {
            float u = (i + 0.5f) / SHADOW_TEX;
            float d = fabsf(u - 0.5f);          /* half-width from the axis */
            float half = 0.0f;

            /* fuselage: a slim body the whole length, tapering at the nose */
            if (v < 0.16f)      half = 0.018f + 0.030f * (v / 0.16f);
            else if (v < 0.88f) half = 0.048f;
            else                half = 0.048f * (1.0f - (v - 0.88f) / 0.12f) + 0.010f;

            /* wing: leading edge sweeps back from 0.42, trailing edge at 0.74 */
            if (v > 0.42f && v < 0.74f) {
                float t = (v - 0.42f) / 0.32f;
                float span = 0.30f * (t < 0.55f ? (t / 0.55f) : 1.0f);
                if (span > half) half = span;
            }
            /* tailplanes */
            if (v > 0.80f && v < 0.94f) {
                float t = (v - 0.80f) / 0.14f;
                float span = 0.16f * (t < 0.5f ? (t / 0.5f) : (1.0f - (t - 0.5f)));
                if (span + 0.048f > half) half = span + 0.048f;
            }

            float a = 1.0f - (d - half) / 0.020f;      /* soft edge */
            if (a > 1.0f) a = 1.0f;
            if (a < 0.0f) a = 0.0f;
            px[j * SHADOW_TEX + i] = (unsigned char)(a * 255.0f);
        }
    }
    GLuint t;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, SHADOW_TEX, SHADOW_TEX, 0,
                 GL_RED, GL_UNSIGNED_BYTE, px);
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    free(px);
    return t;
}

/* ------------------------------------------------------------------- plume */

static const char *PLUME_VS =
"layout(location=0) in vec3 a_pos;\n"
"layout(location=1) in vec2 a_uv;\n"
"uniform mat4 u_viewproj;\n"
"out vec2 v_uv;\n"
"void main(){ v_uv = a_uv; gl_Position = u_viewproj * vec4(a_pos, 1.0); }\n";

static const char *PLUME_FS =
"in vec2 v_uv;\n"
"uniform float u_ab;\n"       /* 0..1, how far into augmentation */
"out vec4 frag;\n"
"void main(){\n"
"    /* u across the plume, v from nozzle (0) to tip (1). */\n"
"    float d = abs(v_uv.x - 0.5) * 2.0;\n"
"    /* The jet necks down and then spreads: widest just aft of the nozzle. */\n"
"    float w = 0.35 + 0.65 * exp(-v_uv.y * 2.6);\n"
"    float core = 1.0 - smoothstep(0.0, w, d);\n"
"    float len  = 1.0 - smoothstep(0.25, 1.0, v_uv.y);\n"
"    float f = core * len;\n"
"    if (f < 0.02) discard;\n"
"    /* Shock diamonds: standing waves in an underexpanded exhaust, and the\n"
"       single detail that makes an afterburner read as an afterburner rather\n"
"       than as an orange smear. */\n"
"    float diamond = 0.60 + 0.40 * cos(v_uv.y * 34.0);\n"
"    f *= mix(1.0, diamond, smoothstep(0.05, 0.35, v_uv.y));\n"
"    vec3 hot  = vec3(0.75, 0.85, 1.00);\n"
"    vec3 warm = vec3(1.00, 0.55, 0.18);\n"
"    vec3 c = mix(warm, hot, pow(core, 2.5) * (1.0 - v_uv.y * 0.7));\n"
"    frag = vec4(c * f * (0.28 + 0.62 * u_ab), 1.0);\n"
"}\n";

/* ------------------------------------------------------------------ trail */

static const char *TRAIL_VS =
"layout(location=0) in vec3 a_pos;\n"
"layout(location=1) in vec2 a_uv;\n"     /* x across, y = age 0..1 */
"uniform mat4 u_viewproj;\n"
"out vec2 v_uv;\n"
"void main(){ v_uv = a_uv; gl_Position = u_viewproj * vec4(a_pos, 1.0); }\n";

static const char *TRAIL_FS =
"in vec2 v_uv;\n"
"out vec4 frag;\n"
"void main(){\n"
"    float across = 1.0 - abs(v_uv.x - 0.5) * 2.0;\n"
"    /* Dense and white at the nozzle, thinning to nothing as it is left\n"
"       behind.  Smoke does not fade uniformly -- it spreads AND thins, which\n"
"       is why the ribbon widens as the alpha falls. */\n"
"    float a = across * (1.0 - v_uv.y) * 0.62;\n"
"    if (a < 0.01) discard;\n"
"    frag = vec4(mix(vec3(0.92,0.92,0.94), vec3(0.62,0.62,0.66), v_uv.y), a);\n"
"}\n";

static const char *BOOM_FS =
"in vec2 v_uv;\n"
"uniform float u_age;\n"
"out vec4 frag;\n"
"void main(){\n"
"    float d = length(v_uv - 0.5) * 2.0;\n"
"    if (d > 1.0) discard;\n"
"    /* A hot flash that collapses into a smoke ball. */\n"
"    float flash = exp(-u_age * 9.0);\n"
"    float core = 1.0 - smoothstep(0.0, 0.55 + u_age, d);\n"
"    float smoke = (1.0 - smoothstep(0.35, 1.0, d)) * exp(-u_age * 1.6);\n"
"    vec3 c = mix(vec3(0.32,0.30,0.30), vec3(1.0,0.85,0.45), flash);\n"
"    float a = clamp(core * (0.35 + flash) + smoke * 0.55, 0.0, 1.0);\n"
"    if (a < 0.01) discard;\n"
"    frag = vec4(c, a);\n"
"}\n";

static const char *FLARE_FS =
"in vec2 v_uv;\n"
"uniform float u_age;\n"
"out vec4 frag;\n"
"void main(){\n"
"    float d = length(v_uv - 0.5) * 2.0;\n"
"    if (d > 1.0) discard;\n"
"    /* A hard core with a wide halo, guttering as the composition burns\n"
"       out.  The flicker matters: a steady dot reads as a light on a mast. */\n"
"    float flick = 0.78 + 0.22 * sin(u_age * 47.0) * sin(u_age * 31.0);\n"
"    float fade = 1.0 - smoothstep(0.55, 1.0, u_age / 4.5);\n"
"    float core = 1.0 - smoothstep(0.0, 0.30, d);\n"
"    float halo = 1.0 - smoothstep(0.15, 1.0, d);\n"
"    float a = (core + halo * 0.42) * flick * fade;\n"
"    if (a < 0.01) discard;\n"
"    frag = vec4(vec3(1.0, 0.86, 0.55) * a, 1.0);\n"
"}\n";

int effects_init(Effects *e)
{
    memset(e, 0, sizeof *e);
    e->shadow_prog = shader_build("shadow", SHADOW_VS, SHADOW_FS);
    if (!e->shadow_prog) return 0;
    e->plume_prog = shader_build("plume", PLUME_VS, PLUME_FS);
    if (!e->plume_prog) return 0;
    e->shadow_tex = build_shadow_tex();

    GLuint *vao[2] = {&e->shadow_vao, &e->plume_vao};
    GLuint *vbo[2] = {&e->shadow_vbo, &e->plume_vbo};
    for (int k = 0; k < 2; ++k) {
        glGenVertexArrays(1, vao[k]);
        glBindVertexArray(*vao[k]);
        glGenBuffers(1, vbo[k]);
        glBindBuffer(GL_ARRAY_BUFFER, *vbo[k]);
        glBufferData(GL_ARRAY_BUFFER, 6 * 5 * sizeof(float), NULL, GL_DYNAMIC_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 5*sizeof(float), (void*)0);
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 5*sizeof(float),
                              (void*)(3*sizeof(float)));
    }
    glBindVertexArray(0);

    e->trail_prog = shader_build("trail", TRAIL_VS, TRAIL_FS);
    if (!e->trail_prog) return 0;
    glGenVertexArrays(1, &e->trail_vao);
    glBindVertexArray(e->trail_vao);
    glGenBuffers(1, &e->trail_vbo);
    glBindBuffer(GL_ARRAY_BUFFER, e->trail_vbo);
    glBufferData(GL_ARRAY_BUFFER, TRAIL_MAX_VERT * 5 * sizeof(float), NULL,
                 GL_DYNAMIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 5*sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 5*sizeof(float),
                          (void*)(3*sizeof(float)));

    e->boom_prog = shader_build("boom", TRAIL_VS, BOOM_FS);
    if (!e->boom_prog) return 0;
    e->flare_prog = shader_build("flare", TRAIL_VS, FLARE_FS);
    if (!e->flare_prog) return 0;
    glGenVertexArrays(1, &e->boom_vao);
    glBindVertexArray(e->boom_vao);
    glGenBuffers(1, &e->boom_vbo);
    glBindBuffer(GL_ARRAY_BUFFER, e->boom_vbo);
    glBufferData(GL_ARRAY_BUFFER, 6 * 5 * sizeof(float), NULL, GL_DYNAMIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 5*sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 5*sizeof(float),
                          (void*)(3*sizeof(float)));
    glBindVertexArray(0);
    return 1;
}

void effects_free(Effects *e)
{
    glDeleteProgram(e->shadow_prog);
    glDeleteProgram(e->plume_prog);
    glDeleteTextures(1, &e->shadow_tex);
    glDeleteVertexArrays(1, &e->shadow_vao);
    glDeleteVertexArrays(1, &e->plume_vao);
    glDeleteBuffers(1, &e->shadow_vbo);
    glDeleteBuffers(1, &e->plume_vbo);
    glDeleteProgram(e->trail_prog);
    glDeleteVertexArrays(1, &e->trail_vao);
    glDeleteBuffers(1, &e->trail_vbo);
    glDeleteProgram(e->boom_prog);
    glDeleteProgram(e->flare_prog);
    glDeleteVertexArrays(1, &e->boom_vao);
    glDeleteBuffers(1, &e->boom_vbo);
    memset(e, 0, sizeof *e);
}

static void quad(GLuint vbo, const float c[4][3], const float uv[4][2])
{
    const int order[6] = {0, 1, 2, 0, 2, 3};
    float v[6 * 5];
    for (int i = 0; i < 6; ++i) {
        int k = order[i];
        v[i*5+0] = c[k][0]; v[i*5+1] = c[k][1]; v[i*5+2] = c[k][2];
        v[i*5+3] = uv[k][0]; v[i*5+4] = uv[k][1];
    }
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferSubData(GL_ARRAY_BUFFER, 0, sizeof v, v);
}

void effects_draw_shadow(const Effects *e, const Aircraft *ac,
                         const Mat4 *vp, const float sun[3])
{
    /* Above this there is no useful height cue left and the shadow is far
     * enough away to be somebody else's. */
    const double FADE_M = 260.0;
    double agl = ac->agl;
    if (agl < -2.0 || agl > FADE_M) return;
    if (agl < 0.0) agl = 0.0;

    /* Where the sun ray from the aircraft meets the ground.  sun points TOWARD
     * the sun in NED, so its z is negative when the sun is up; travelling away
     * from the sun for h/sin(elevation) lands on the ground. */
    double sin_el = -sun[2];
    if (sin_el < 0.10) return;                 /* sun on the horizon: no shadow */
    double t = agl / sin_el;
    double ox = -sun[0] * t, oy = -sun[1] * t;

    double roll, pitch, yaw;
    quat_to_euler(ac->s.att, &roll, &pitch, &yaw);
    /* A banked aircraft casts a narrower shadow.  Not exact -- the exact
     * answer needs the real geometry -- but it is the difference between a
     * shadow that rolls with the aircraft and one that ignores it. */
    double span = 9.91 * fmax(0.18, fabs(cos(roll)));
    double len  = 15.92;
    /* Grow slightly with height, standing in for the penumbra. */
    double grow = 1.0 + agl / FADE_M * 0.35;
    span *= grow; len *= grow;

    double cx = ac->s.pos.x + ox, cy = ac->s.pos.y + oy;
    double cz = -(-ac->ground_z) - 0.25;        /* just above the terrain */
    double c = cos(yaw), s = sin(yaw);

    /* Corners in a heading-aligned frame: v = 0 at the nose. */
    const double bx[4] = { len*0.55, len*0.55, -len*0.45, -len*0.45};
    const double by[4] = {-span*0.5, span*0.5,  span*0.5, -span*0.5};
    const float  uvs[4][2] = {{0,0},{1,0},{1,1},{0,1}};
    float corner[4][3];
    for (int i = 0; i < 4; ++i) {
        corner[i][0] = (float)(cx + bx[i]*c - by[i]*s);
        corner[i][1] = (float)(cy + bx[i]*s + by[i]*c);
        corner[i][2] = (float)cz;
    }

    float alpha = (float)(0.55 * (1.0 - agl / FADE_M));
    if (alpha <= 0.0f) return;

    quad(e->shadow_vbo, corner, uvs);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glUseProgram(e->shadow_prog);
    shader_set_mat4(e->shadow_prog, "u_viewproj", vp->m);
    shader_set_float(e->shadow_prog, "u_alpha", alpha);
    shader_set_int(e->shadow_prog, "u_tex", 0);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, e->shadow_tex);
    glBindVertexArray(e->shadow_vao);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

void effects_draw_plume(const Effects *e, const Aircraft *ac,
                        const Mat4 *vp, const float cam[3])
{
    /* The F100 lights the burner past about 78 per cent power. */
    double ab = (ac->s.power - 78.0) / 22.0;
    if (ab <= 0.01) return;
    if (ab > 1.0) ab = 1.0;

    /* Nozzle, in body axes, measured off the same mesh the hard points were. */
    V3 nozzle_b = v3(-6.35, 0.0, 0.10);
    V3 aft_b    = v3(-1.0, 0.0, 0.0);          /* plume direction, body */
    V3 n = quat_rot_body2ref(ac->s.att, nozzle_b);
    V3 d = quat_rot_body2ref(ac->s.att, aft_b);
    V3 base = v3add(ac->s.pos, n);

    /* Sized for DAYLIGHT.  A full-augmentation F-16 plume at night is
     * spectacular and metres long; in sunlight the visible flame is a couple
     * of metres of core with a shimmer behind it, and rendering the night
     * version in daylight is the single most common way this effect goes
     * wrong. */
    double len = 2.2 + 4.2 * ab;
    double wid = 0.55 + 0.22 * ab;

    /* Billboard about the exhaust axis: the plume is a body of revolution, so
     * the quad only has to face the camera around that one axis. */
    V3 to_cam = v3(cam[0] - base.x, cam[1] - base.y, cam[2] - base.z);
    V3 side = v3cross(d, to_cam);
    double sl = v3len(side);
    if (sl < 1e-4) return;
    side = v3scl(side, wid / sl);

    V3 tip = v3add(base, v3scl(d, len));
    float corner[4][3] = {
        {(float)(base.x - side.x), (float)(base.y - side.y), (float)(base.z - side.z)},
        {(float)(base.x + side.x), (float)(base.y + side.y), (float)(base.z + side.z)},
        {(float)(tip.x  + side.x), (float)(tip.y  + side.y), (float)(tip.z  + side.z)},
        {(float)(tip.x  - side.x), (float)(tip.y  - side.y), (float)(tip.z  - side.z)},
    };
    const float uvs[4][2] = {{0,0},{1,0},{1,1},{0,1}};

    quad(e->plume_vbo, corner, uvs);
    glEnable(GL_BLEND);
    /* Additive: flame adds light, it does not cover what is behind it. */
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    glDepthMask(GL_FALSE);
    glUseProgram(e->plume_prog);
    shader_set_mat4(e->plume_prog, "u_viewproj", vp->m);
    shader_set_float(e->plume_prog, "u_ab", (float)ab);
    glBindVertexArray(e->plume_vao);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
}

void effects_draw_trail(const Effects *e, const Mat4 *vp, const float cam[3],
                        const V3 *pts, int n)
{
    if (n < 2) return;
    static float v[TRAIL_MAX_VERT * 5];
    int nv = 0;

    for (int i = 0; i < n - 1 && nv + 6 <= TRAIL_MAX_VERT; ++i) {
        /* Age runs 0 at the newest end to 1 at the oldest. */
        float a0 = (float)(n - 1 - i) / (float)(n - 1);
        float a1 = (float)(n - 2 - i) / (float)(n - 1);
        V3 p0 = pts[i], p1 = pts[i + 1];
        V3 d = v3sub(p1, p0);
        V3 to_cam = v3(cam[0] - p0.x, cam[1] - p0.y, cam[2] - p0.z);
        V3 side = v3cross(d, to_cam);
        double sl = v3len(side);
        if (sl < 1e-6) continue;
        /* Widens as it is left behind, which is what smoke does. */
        double w0 = 1.6 + 12.0 * a0, w1 = 1.6 + 12.0 * a1;
        V3 s0 = v3scl(side, w0 / sl), s1 = v3scl(side, w1 / sl);

        float q[4][3] = {
            {(float)(p0.x - s0.x), (float)(p0.y - s0.y), (float)(p0.z - s0.z)},
            {(float)(p0.x + s0.x), (float)(p0.y + s0.y), (float)(p0.z + s0.z)},
            {(float)(p1.x + s1.x), (float)(p1.y + s1.y), (float)(p1.z + s1.z)},
            {(float)(p1.x - s1.x), (float)(p1.y - s1.y), (float)(p1.z - s1.z)},
        };
        float uv[4][2] = {{0.0f, a0}, {1.0f, a0}, {1.0f, a1}, {0.0f, a1}};
        const int order[6] = {0, 1, 2, 0, 2, 3};
        for (int k = 0; k < 6; ++k) {
            int o = order[k];
            v[nv*5+0] = q[o][0]; v[nv*5+1] = q[o][1]; v[nv*5+2] = q[o][2];
            v[nv*5+3] = uv[o][0]; v[nv*5+4] = uv[o][1];
            nv++;
        }
    }
    if (nv < 3) return;

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glUseProgram(e->trail_prog);
    shader_set_mat4(e->trail_prog, "u_viewproj", vp->m);
    glBindVertexArray(e->trail_vao);
    glBindBuffer(GL_ARRAY_BUFFER, e->trail_vbo);
    glBufferSubData(GL_ARRAY_BUFFER, 0, (GLsizeiptr)nv * 5 * sizeof(float), v);
    glDrawArrays(GL_TRIANGLES, 0, nv);
    glBindVertexArray(0);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

/* Camera-facing quad of a given world size, written into the boom buffer. */
static int billboard(const Effects *e, const float cam[3], V3 pos, double size)
{
    V3 to_cam = v3(cam[0] - pos.x, cam[1] - pos.y, cam[2] - pos.z);
    double l = v3len(to_cam);
    if (l < 1e-6) return 0;
    V3 f = v3scl(to_cam, 1.0 / l);
    V3 up = v3(0, 0, -1);
    V3 r = v3cross(up, f);
    double rl = v3len(r);
    if (rl < 1e-6) { r = v3(1, 0, 0); rl = 1.0; }
    r = v3scl(r, size / rl);
    V3 u = v3scl(v3cross(f, v3scl(r, 1.0 / size)), size);
    float c[4][3] = {
        {(float)(pos.x - r.x - u.x), (float)(pos.y - r.y - u.y), (float)(pos.z - r.z - u.z)},
        {(float)(pos.x + r.x - u.x), (float)(pos.y + r.y - u.y), (float)(pos.z + r.z - u.z)},
        {(float)(pos.x + r.x + u.x), (float)(pos.y + r.y + u.y), (float)(pos.z + r.z + u.z)},
        {(float)(pos.x - r.x + u.x), (float)(pos.y - r.y + u.y), (float)(pos.z - r.z + u.z)},
    };
    const float uv[4][2] = {{0,0},{1,0},{1,1},{0,1}};
    quad(e->boom_vbo, c, uv);
    return 1;
}

void effects_draw_flare(const Effects *e, const Mat4 *vp, const float cam[3],
                        V3 pos, double age)
{
    /* A minimum apparent size: the burning composition is a couple of metres
     * across and would be sub-pixel from the range a flare has to be visible
     * at, which is exactly the range the fight happens at. */
    double d = sqrt((cam[0]-pos.x)*(cam[0]-pos.x) + (cam[1]-pos.y)*(cam[1]-pos.y)
                  + (cam[2]-pos.z)*(cam[2]-pos.z));
    double size = 2.4 + d * 0.004;
    if (!billboard(e, cam, pos, size)) return;

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);          /* fire adds light */
    glDepthMask(GL_FALSE);
    glUseProgram(e->flare_prog);
    shader_set_mat4(e->flare_prog, "u_viewproj", vp->m);
    shader_set_float(e->flare_prog, "u_age", (float)age);
    glBindVertexArray(e->boom_vao);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
}

void effects_draw_boom(const Effects *e, const Mat4 *vp, const float cam[3],
                       V3 pos, double age)
{
    if (age > 1.6) return;
    double size = 14.0 + 34.0 * (1.0 - exp(-age * 3.0));

    if (!billboard(e, cam, pos, size)) return;

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glUseProgram(e->boom_prog);
    shader_set_mat4(e->boom_prog, "u_viewproj", vp->m);
    shader_set_float(e->boom_prog, "u_age", (float)age);
    glBindVertexArray(e->boom_vao);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}
