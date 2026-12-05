#include "render/sky.h"
#include "render/shader.h"
#include <string.h>
#include <math.h>

static const char *VS =
"out vec2 v_ndc;\n"
"void main(){\n"
"    /* one oversized triangle covering the screen, no vertex buffer */\n"
"    vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);\n"
"    v_ndc = p * 2.0 - 1.0;\n"
"    gl_Position = vec4(v_ndc, 1.0, 1.0);\n"
"}\n";

static const char *FS =
"in vec2 v_ndc;\n"
"uniform vec3 u_fwd, u_right, u_up, u_sun;\n"
"uniform float u_aspect, u_tanhalf, u_alt;\n"
"out vec4 frag;\n"
"void main(){\n"
"    vec3 dir = normalize(u_fwd\n"
"             + u_right * (v_ndc.x * u_aspect * u_tanhalf)\n"
"             + u_up    * (v_ndc.y * u_tanhalf));\n"
"    /* NED: z is down, so the vertical component of a direction is -z. */\n"
"    float h = -dir.z;\n"
"    float cosT = dot(dir, normalize(u_sun));\n"
"\n"
"    /* Thinning atmosphere: by the stratosphere the zenith is nearly black\n"
"       and the bright horizon band has narrowed to a strip.  Without this a\n"
"       climb to 15 km looks exactly like sitting on the runway. */\n"
"    float thin = clamp(u_alt / 24000.0, 0.0, 1.0);\n"
"    vec3 top = mix(vec3(0.169,0.431,0.796), vec3(0.010,0.022,0.075), thin);\n"
"    vec3 hz  = mix(vec3(0.737,0.831,0.918), vec3(0.100,0.190,0.380), thin*0.88);\n"
"\n"
"    /* Exponent 0.35 squashes the gradient toward the horizon, which is what\n"
"       integrating optical depth along the line of sight actually looks\n"
"       like.  A linear ramp reads as plastic. */\n"
"    vec3 col = mix(hz, top, pow(clamp(h, 0.0, 1.0), 0.35));\n"
"\n"
"    /* Rayleigh is angle dependent: the sky away from the sun is deeper. */\n"
"    float rayleigh = 0.75 + 0.25 * cosT * cosT;\n"
"    col *= mix(1.0, rayleigh, 0.55 * (1.0 - thin));\n"
"\n"
"    /* Mie: the broad white haze around the sun, strongest near the horizon\n"
"       where the path through the aerosol layer is longest. */\n"
"    float mie = pow(max(cosT, 0.0), 8.0);\n"
"    float lowSun = 1.0 - clamp(abs(h) * 1.6, 0.0, 1.0);\n"
"    col += vec3(1.0,0.88,0.70) * mie * (0.10 + 0.16*lowSun) * (1.0 - thin*0.65);\n"
"\n"
"    /* Horizon haze band, matched to the terrain fog colour so the far edge\n"
"       of the ground dissolves into the sky instead of ending at a rim. */\n"
"    float band = exp(-abs(h) * (14.0 + thin*22.0));\n"
"    col = mix(col, hz * (1.0 - thin*0.55), band * 0.62);\n"
"\n"
"    if (h < 0.0) col = mix(col, vec3(0.353,0.392,0.439), smoothstep(0.0, 0.75, -h));\n"
"\n"
"    float sd = max(cosT, 0.0);\n"
"    col += vec3(1.0, 0.94, 0.80) * pow(sd, 320.0) * 7.0;\n"
"    frag = vec4(col, 1.0);\n"
"    gl_FragDepth = 1.0;\n"
"}\n";

void sky_horizon_color(float alt_m, float out[3])
{
    float thin = alt_m / 24000.0f;
    if (thin < 0.0f) thin = 0.0f;
    if (thin > 1.0f) thin = 1.0f;
    /* Must stay in step with the `hz` term in the fragment shader above. */
    const float lo[3] = {0.737f, 0.831f, 0.918f};
    const float hi[3] = {0.100f, 0.190f, 0.380f};
    for (int i = 0; i < 3; ++i)
        out[i] = lo[i] + (hi[i] - lo[i]) * thin * 0.88f;
}

void sky_haze_color(float alt_m, float out[3])
{
    float hz[3];
    sky_horizon_color(alt_m, hz);
    /* Slightly darker, and pulled a touch toward warm grey.  0.88 was picked
     * by looking at where distant ridges stop reading as ridges: any brighter
     * and the far hills glow, any darker and they turn into a grey wall well
     * before the fog is supposed to have closed. */
    out[0] = hz[0] * 0.900f;
    out[1] = hz[1] * 0.880f;
    out[2] = hz[2] * 0.855f;
}

int sky_init(Sky *s)
{
    memset(s, 0, sizeof *s);
    s->prog = shader_build("sky", VS, FS);
    if (!s->prog) return 0;
    glGenVertexArrays(1, &s->vao);      /* GL core needs a bound VAO even for
                                         * an attributeless draw */
    return 1;
}

void sky_free(Sky *s)
{
    glDeleteProgram(s->prog);
    glDeleteVertexArrays(1, &s->vao);
    memset(s, 0, sizeof *s);
}

void sky_draw(const Sky *s, const float fwd[3], const float right[3],
              const float up[3], const float sun[3], float aspect,
              float tan_half, float alt_m)
{
    glDepthMask(GL_FALSE);
    glDisable(GL_DEPTH_TEST);
    glUseProgram(s->prog);
    shader_set_vec3(s->prog, "u_fwd",   fwd[0], fwd[1], fwd[2]);
    shader_set_vec3(s->prog, "u_right", right[0], right[1], right[2]);
    shader_set_vec3(s->prog, "u_up",    up[0], up[1], up[2]);
    shader_set_vec3(s->prog, "u_sun",   sun[0], sun[1], sun[2]);
    shader_set_float(s->prog, "u_aspect", aspect);
    shader_set_float(s->prog, "u_tanhalf", tan_half);
    shader_set_float(s->prog, "u_alt", alt_m);
    glBindVertexArray(s->vao);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glBindVertexArray(0);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
}
