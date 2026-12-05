/* Frame assembly.
 *
 * Draw order is sky (depth write off), terrain, opaque airframe, then the
 * blended canopy, then the HUD.  Nothing here is fancy: no shadow maps, no
 * post processing, no deferred pass.  HD Graphics 615 has roughly the fill
 * rate of a phone from the same year, and every one of those would cost more
 * than it returns at 1280x720.
 */
#include "render/renderer.h"
#include "render/shader.h"
#include "core/config.h"
#include "core/util.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

#define NEAR_PLANE   0.35f
#define FAR_PLANE   45000.0f
#define FOV_Y       (60.0f * 3.14159265f / 180.0f)
/* Fog must be fully opaque BEFORE the terrain grid runs out at 30 km, or the
 * mesh's outer edge shows up as a hard rim with sky underneath it.  The
 * shaders push FOG_START further out with altitude -- haze is a layer near the
 * ground -- but never touch FOG_END, precisely so that guarantee survives. */
#define FOG_START   11000.0f
#define FOG_END     29500.0f

static const char *MODEL_VS =
"layout(location=0) in vec3 a_pos;\n"
"layout(location=1) in vec3 a_nrm;\n"
"layout(location=2) in vec4 a_tan;\n"
"layout(location=3) in vec2 a_uv;\n"
"uniform mat4 u_model;\n"
"uniform mat4 u_viewproj;\n"
"out vec3 v_world;\n"
"out vec3 v_nrm;\n"
"out vec4 v_tan;\n"
"out vec2 v_uv;\n"
"void main(){\n"
"    vec4 wp = u_model * vec4(a_pos, 1.0);\n"
"    v_world = wp.xyz;\n"
"    mat3 R = mat3(u_model);\n"
"    v_nrm = R * a_nrm;\n"
"    v_tan = vec4(R * a_tan.xyz, a_tan.w);\n"
"    v_uv = a_uv;\n"
"    gl_Position = u_viewproj * wp;\n"
"}\n";

static const char *MODEL_FS =
"in vec3 v_world; in vec3 v_nrm; in vec4 v_tan; in vec2 v_uv;\n"
"uniform sampler2D u_tex_base;\n"
"uniform sampler2D u_tex_mr;\n"
"uniform sampler2D u_tex_nrm;\n"
"uniform int u_has_base, u_has_mr, u_has_normal;\n"
"uniform vec4 u_base_factor;\n"
"uniform float u_metallic, u_roughness;\n"
"uniform vec3 u_emissive;\n"
"uniform vec3 u_tint;\n"
"uniform vec3 u_sun, u_cam, u_sky;\n"
"uniform float u_fog_start, u_fog_end;\n"
"out vec4 frag;\n"
"const float PI = 3.14159265;\n"
"float D_GGX(float NoH, float a){ float a2=a*a; float d=NoH*NoH*(a2-1.0)+1.0; return a2/(PI*d*d); }\n"
"float V_Smith(float NoV, float NoL, float a){\n"
"    float k = a*0.5;\n"
"    return (1.0/max(NoV*(1.0-k)+k,1e-4)) * (1.0/max(NoL*(1.0-k)+k,1e-4)) * 0.25;\n"
"}\n"
"vec3 F_Schlick(vec3 f0, float u){ return f0 + (1.0-f0)*pow(1.0-u,5.0); }\n"
"void main(){\n"
"    vec4 base = u_base_factor;\n"
"    if (u_has_base == 1) base *= texture(u_tex_base, v_uv);\n"
"    float metal = u_metallic, rough = u_roughness;\n"
"    if (u_has_mr == 1) { vec3 mr = texture(u_tex_mr, v_uv).rgb; rough *= mr.g; metal *= mr.b; }\n"
"    rough = clamp(rough, 0.06, 1.0);\n"
"    vec3 N = normalize(v_nrm);\n"
"    if (u_has_normal == 1) {\n"
"        vec3 T = normalize(v_tan.xyz - N * dot(N, v_tan.xyz));\n"
"        vec3 B = cross(N, T) * v_tan.w;\n"
"        vec3 t = texture(u_tex_nrm, v_uv).xyz * 2.0 - 1.0;\n"
"        N = normalize(mat3(T, B, N) * t);\n"
"    }\n"
"    vec3 V = normalize(u_cam - v_world);\n"
"    vec3 L = normalize(u_sun);\n"
"    vec3 H = normalize(V + L);\n"
"    float NoV = max(dot(N,V), 1e-4), NoL = max(dot(N,L), 0.0);\n"
"    float NoH = max(dot(N,H), 0.0), VoH = max(dot(V,H), 0.0);\n"
"    vec3 f0 = mix(vec3(0.04), base.rgb, metal);\n"
"    vec3 spec = F_Schlick(f0, VoH) * D_GGX(NoH, rough*rough) * V_Smith(NoV, NoL, rough*rough);\n"
"    vec3 diff = base.rgb * (1.0 - metal) / PI;\n"
"    vec3 sun_col = vec3(1.05, 1.00, 0.92) * 3.1;\n"
"    vec3 col = (diff + spec) * sun_col * NoL;\n"
"    /* Cheap two-tone ambient: sky from above, ground bounce from below.\n"
"       In NED an upward normal has a NEGATIVE z. */\n"
"    float up = clamp(-N.z * 0.5 + 0.5, 0.0, 1.0);\n"
"    vec3 amb = mix(vec3(0.18,0.17,0.15), u_sky * 0.55, up);\n"
"    col += base.rgb * amb;\n"
"    col += u_emissive;\n"
"    /* Squadron colours, so the bandit is not a mirror of you. */\n"
"    col *= u_tint;\n"
"    float d = length(v_world - u_cam);\n"
"    float fog = clamp((d - u_fog_start)/(u_fog_end - u_fog_start), 0.0, 1.0);\n"
"    col = mix(col, u_sky, fog*fog);\n"
"    /* approximate sRGB encode; the framebuffer is not sRGB on this path */\n"
"    col = pow(max(col, 0.0), vec3(1.0/2.2));\n"
"    frag = vec4(col, base.a);\n"
"}\n";

/* Upscale pass: one fullscreen triangle, one texture read, no state. */
static const char *BLIT_VS =
"out vec2 v_uv;\n"
"void main(){\n"
"    vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);\n"
"    v_uv = p;\n"
"    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);\n"
"}\n";

static const char *BLIT_FS =
"in vec2 v_uv;\n"
"uniform sampler2D u_tex;\n"
"out vec4 frag;\n"
"void main(){ frag = texture(u_tex, v_uv); }\n";

/* (Re)build the off-screen target.  Called whenever the window size or the
 * render scale changes, which on a resizable window is not rare. */
static int scene_target(Renderer *r, int w, int h)
{
    if (w == r->scene_w && h == r->scene_h && r->scene_fbo) return 1;

    if (r->scene_fbo) {
        glDeleteFramebuffers(1, &r->scene_fbo);
        glDeleteTextures(1, &r->scene_tex);
        glDeleteRenderbuffers(1, &r->scene_depth);
    }
    glGenFramebuffers(1, &r->scene_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, r->scene_fbo);

    glGenTextures(1, &r->scene_tex);
    glBindTexture(GL_TEXTURE_2D, r->scene_tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB8, w, h, 0, GL_RGB, GL_UNSIGNED_BYTE, NULL);
    /* LINEAR on the way back up: this IS the upscale filter, and NEAREST here
     * would hand back exactly the blocky edges the scale was meant to hide. */
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                           GL_TEXTURE_2D, r->scene_tex, 0);

    glGenRenderbuffers(1, &r->scene_depth);
    glBindRenderbuffer(GL_RENDERBUFFER, r->scene_depth);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT,
                              GL_RENDERBUFFER, r->scene_depth);

    GLenum st = glCheckFramebufferStatus(GL_FRAMEBUFFER);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (st != GL_FRAMEBUFFER_COMPLETE) {
        fprintf(stderr, "scene framebuffer incomplete (0x%x); "
                        "drawing to the window directly\n", st);
        glDeleteFramebuffers(1, &r->scene_fbo);
        r->scene_fbo = 0;
        return 0;
    }
    r->scene_w = w; r->scene_h = h;
    return 1;
}

int renderer_init(Renderer *r, const char *model_path, float scale)
{
    memset(r, 0, sizeof *r);
    r->scale = (scale < 0.4f) ? 0.4f : (scale > 1.0f ? 1.0f : scale);

    /* Sun: 42 deg elevation, from the south-east.  Toward-the-sun vector in
     * NED, where z points down, so a positive elevation is a negative z. */
    float el = 42.0f * 3.14159265f / 180.0f;
    float az = 145.0f * 3.14159265f / 180.0f;
    r->sun[0] = cosf(el) * cosf(az);
    r->sun[1] = cosf(el) * sinf(az);
    r->sun[2] = -sinf(el);

    r->model_prog = shader_build("model", MODEL_VS, MODEL_FS);
    if (!r->model_prog) return 0;
    r->blit_prog = shader_build("blit", BLIT_VS, BLIT_FS);
    if (!r->blit_prog) return 0;
    glGenVertexArrays(1, &r->blit_vao);   /* core profile: attributeless draws
                                           * still need a bound VAO */
    if (!sky_init(&r->sky)) return 0;
    if (!terrain_init(&r->terrain)) return 0;
    if (!scatter_init(&r->scatter)) return 0;
    if (!hud_init(&r->hud)) return 0;
    if (!navmap_init(&r->navmap)) return 0;
    if (!effects_init(&r->fx)) return 0;

    r->have_model = model_load(&r->model, model_path);
    if (!r->have_model)
        fprintf(stderr, "continuing without an airframe model\n");

    /* The terminal complex, placed alongside the runway rather than replacing
     * it.  Scale is set from the control tower -- 3.17 model units tall, which
     * at 14.2 m per unit makes it a 45 m tower, and everything else falls into
     * proportion behind that.  Scaling instead so the model's own runway
     * matched a real 3 km one would have made the tower 260 m tall.
     *
     * The runway the aircraft actually uses stays the procedural one: it is
     * 3 km long, flat to the millimetre, and the landing gear model and the
     * takeoff regression are both built against it. */
    SceneryPlace ap;
    memset(&ap, 0, sizeof ap);
    ap.scale = 14.2f;
    ap.origin_up = 1.98f;      /* the model's own apron surface */
    ap.pos_n = -1080.0f;   /* alongside the runway's southern half, where
                            * the aircraft starts -- you begin at the ramp */
    ap.pos_e = 260.0f;         /* east of the centreline, clear of the strip */
    ap.ground_z = 0.0f;
    ap.yaw = 0.0f;
    ap.skip = "light";         /* approach and edge lighting: 134k of 195k
                                * triangles, and invisible in daylight */
    /* The missile.  Its mesh runs along +Z after the file's own node
     * transforms, with the nose at the high end, so body x is mesh +Z and the
     * remaining two axes are taken in cyclic order to keep the determinant
     * positive.  The scale is fitted to the real weapon's length, and the
     * bbox the loader prints back is the check that it landed right. */
    {
        ObjectPlace mo;
        mo.scale = (float)(MSL_LENGTH / 140.944);
        /* The file's root node applies (x, y, z) -> (x, z, -y), so the mesh's
         * long axis (accessor Y) lands on world -Z.
         *
         * WHICH END IS THE NOSE is not a guess: the radius profile along the
         * long axis is a slim body tapering to 2.9 units at accessor y = -42
         * and a fin assembly ballooning to 11.8 at y = +99.  The taper is the
         * nose.  Getting this backwards produces a missile that flies tail
         * first, which from any distance looks exactly like a missile. */
        mo.centre[0] = 200.403f; mo.centre[1] = 3.937f; mo.centre[2] = -28.747f;
        mo.map[0] = 3; mo.map[1] = 1; mo.map[2] = 2;
        r->have_missile = model_load_object(&r->missile,
                                            asset_path("models/missile/scene.gltf"), &mo);
        if (!r->have_missile)
            fprintf(stderr, "continuing without a missile model\n");
    }

    r->have_airport = model_load_scenery(&r->airport,
                                         asset_path("models/airport/scene.gltf"), &ap);
    if (!r->have_airport)
        fprintf(stderr, "continuing without airport scenery\n");
    return 1;
}

void renderer_free(Renderer *r)
{
    if (r->have_model) model_free(&r->model);
    if (r->have_airport) model_free(&r->airport);
    if (r->have_missile) model_free(&r->missile);
    if (r->scene_fbo) {
        glDeleteFramebuffers(1, &r->scene_fbo);
        glDeleteTextures(1, &r->scene_tex);
        glDeleteRenderbuffers(1, &r->scene_depth);
    }
    glDeleteVertexArrays(1, &r->blit_vao);
    glDeleteProgram(r->blit_prog);
    glDeleteProgram(r->model_prog);
    sky_free(&r->sky);
    terrain_free(&r->terrain);
    scatter_free(&r->scatter);
    hud_free(&r->hud);
    navmap_free(&r->navmap);
    effects_free(&r->fx);
    memset(r, 0, sizeof *r);
}

static void v3f(float o[3], double x, double y, double z)
{ o[0]=(float)x; o[1]=(float)y; o[2]=(float)z; }

/* Model matrix for something whose attitude is simply "pointing along its
 * velocity" -- which is what a missile does to within a couple of degrees.
 * Columns are the NED images of the body axes, matching mat4_body_to_ned. */
static Mat4 mat4_from_dir(V3 fwd, V3 pos)
{
    Mat4 M = mat4_identity();
    double l = v3len(fwd);
    if (l < 1e-9) fwd = v3(1, 0, 0); else fwd = v3scl(fwd, 1.0 / l);
    V3 down = v3(0, 0, 1);
    V3 right = v3cross(down, fwd);
    double rl = v3len(right);
    if (rl < 1e-6) { right = v3(0, 1, 0); rl = 1.0; }
    right = v3scl(right, 1.0 / rl);
    V3 bdown = v3cross(fwd, right);
    M.m[0]=(float)fwd.x;   M.m[1]=(float)fwd.y;   M.m[2]=(float)fwd.z;
    M.m[4]=(float)right.x; M.m[5]=(float)right.y; M.m[6]=(float)right.z;
    M.m[8]=(float)bdown.x; M.m[9]=(float)bdown.y; M.m[10]=(float)bdown.z;
    M.m[12]=(float)pos.x;  M.m[13]=(float)pos.y;  M.m[14]=(float)pos.z;
    return M;
}

/* World point to HUD units (x in -aspect..aspect, y in -1..1).  Returns 0 when
 * the point is behind the camera, which must be checked: the perspective
 * divide happily maps points behind you to a mirrored position in front. */
static int project_hud(const Mat4 *vp, V3 p, float aspect, float *hx, float *hy)
{
    float x = (float)p.x, y = (float)p.y, z = (float)p.z;
    float cx = vp->m[0]*x + vp->m[4]*y + vp->m[8]*z  + vp->m[12];
    float cy = vp->m[1]*x + vp->m[5]*y + vp->m[9]*z  + vp->m[13];
    float cw = vp->m[3]*x + vp->m[7]*y + vp->m[11]*z + vp->m[15];
    if (cw <= 1e-4f) return 0;
    *hx = (cx / cw) * aspect;
    *hy = (cy / cw);
    return 1;
}

static void set_model_common(GLuint prog, const Mat4 *vp, const float eye[3],
                             const float sun[3], const float sky[3],
                             float fog_start, float fog_end)
{
    shader_set_mat4(prog, "u_viewproj", vp->m);
    shader_set_vec3(prog, "u_sun", sun[0], sun[1], sun[2]);
    shader_set_vec3(prog, "u_cam", eye[0], eye[1], eye[2]);
    shader_set_vec3(prog, "u_sky", sky[0], sky[1], sky[2]);
    shader_set_float(prog, "u_fog_start", fog_start);
    shader_set_float(prog, "u_fog_end", fog_end);
    shader_set_int(prog, "u_tex_base", 0);
    shader_set_int(prog, "u_tex_mr", 1);
    shader_set_int(prog, "u_tex_nrm", 2);
}

void renderer_draw(Renderer *r, const Aircraft *ac, const CameraCtl *cam,
                   int width, int height, const HudInfo *hud, const Combat *cbt)
{
    /* Aspect comes from the WINDOW, not from the off-screen buffer: rounding
     * the scaled size to whole pixels perturbs its ratio by a fraction of a
     * per cent, and driving the projection from that would make the horizon
     * shear very slightly as the window is resized. */
    float aspect = (height > 0) ? (float)width / (float)height : 1.0f;

    int rw = (int)(width  * r->scale + 0.5f), rh = (int)(height * r->scale + 0.5f);
    if (rw < 16) rw = 16;
    if (rh < 16) rh = 16;
    int offscreen = scene_target(r, rw, rh);
    if (offscreen) {
        glBindFramebuffer(GL_FRAMEBUFFER, r->scene_fbo);
        glViewport(0, 0, rw, rh);
    } else {
        glViewport(0, 0, width, height);
    }

    float acpos[3];
    v3f(acpos, ac->s.pos.x, ac->s.pos.y, ac->s.pos.z);

    /* ---- camera placement, all in NED */
    float eye[3], target[3], up[3] = {0.0f, 0.0f, -1.0f};
    if (cam->mode == VIEW_COCKPIT) {
        /* Design eye point, body axes, metres from the CG.  Measured off the
         * model rather than guessed: the mesh's own HUD combiner sits at
         * x = 5.45, z = -1.12, and the canopy arch spans z = -0.81 to -1.47,
         * so the pilot's eyes belong just aft of and below the combiner.
         * Two metres further aft -- which is where a plausible-looking guess
         * put it -- is behind the ejection seat, inside the fuselage. */
        /* Plus whatever the pilot has wound the seat up to.  The F-16 seat
         * adjusts vertically and this one has to, because the modelled
         * cockpit blocks more of the forward view than the real aircraft's
         * does: the integrated control panel in this mesh rises almost to the
         * windscreen base, so on final -- eight degrees nose up at eleven
         * degrees of alpha -- the runway sits behind it.  Moving the design
         * eye point instead is not available: fifteen centimetres higher and
         * the camera is looking over the canopy sill from outside. */
        V3 off = v3(4.55, 0.0, -1.05 - (double)cam->seat_up);
        V3 w = quat_rot_body2ref(ac->s.att, off);
        v3f(eye, ac->s.pos.x + w.x, ac->s.pos.y + w.y, ac->s.pos.z + w.z);
        V3 fwd = quat_rot_body2ref(ac->s.att, v3(1, 0, 0));
        V3 upb = quat_rot_body2ref(ac->s.att, v3(0, 0, -1));
        target[0] = eye[0] + (float)fwd.x;
        target[1] = eye[1] + (float)fwd.y;
        target[2] = eye[2] + (float)fwd.z;
        up[0] = (float)upb.x; up[1] = (float)upb.y; up[2] = (float)upb.z;
    } else if (cam->mode == VIEW_CHASE) {
        /* Behind and above, aligned with the aircraft's heading but not its
         * roll -- a rolling chase camera is unreadable. */
        double yaw = atan2(2.0*(ac->s.att.x*ac->s.att.y + ac->s.att.w*ac->s.att.z),
                           1.0 - 2.0*(ac->s.att.y*ac->s.att.y + ac->s.att.z*ac->s.att.z));
        float d = cam->dist;
        eye[0] = acpos[0] - (float)cos(yaw) * d;
        eye[1] = acpos[1] - (float)sin(yaw) * d;
        eye[2] = acpos[2] - d * 0.28f;
        target[0] = acpos[0]; target[1] = acpos[1]; target[2] = acpos[2] - 1.0f;
    } else {
        float cp = cosf(cam->pitch), sp = sinf(cam->pitch);
        eye[0] = acpos[0] + cam->dist * cp * cosf(cam->yaw);
        eye[1] = acpos[1] + cam->dist * cp * sinf(cam->yaw);
        eye[2] = acpos[2] - cam->dist * sp;
        target[0] = acpos[0]; target[1] = acpos[1]; target[2] = acpos[2];
    }

    /* Never let the camera sink below the ground. */
    {
        extern float hf_height(float, float);
        float g = hf_height(eye[0], eye[1]);
        if (eye[2] > -g - 1.5f) eye[2] = -g - 1.5f;
    }

    Mat4 proj = mat4_perspective(FOV_Y, aspect, NEAR_PLANE, FAR_PLANE);
    Mat4 view = mat4_lookat_ned(eye, target, up);
    Mat4 vp   = mat4_mul(proj, view);

    float sky_col[3], haze_col[3];
    sky_horizon_color((float)ac->alt, sky_col);
    sky_haze_color((float)ac->alt, haze_col);

    glClearColor(sky_col[0], sky_col[1], sky_col[2], 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);

    /* ---- sky.  Rebuild the camera basis from the view matrix rows so it
     * cannot drift out of step with the projection. */
    {
        float right[3] = {view.m[0], view.m[4], view.m[8]};
        float uu[3]    = {view.m[1], view.m[5], view.m[9]};
        float fwd[3]   = {-view.m[2], -view.m[6], -view.m[10]};
        sky_draw(&r->sky, fwd, right, uu, r->sun, aspect,
                 tanf(FOV_Y * 0.5f), (float)ac->alt);
    }

    /* ---- terrain */
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    terrain_draw(&r->terrain, &vp, eye, r->sun, sky_col, haze_col,
                 FOG_START, FOG_END, offscreen ? rw : width, offscreen ? rh : height);

    /* Ground clutter after the terrain: it is alpha tested, so it needs the
     * depth buffer already populated to reject what is behind a ridge.  It
     * fades to the haze colour, not the sky: trees have to disappear into the
     * same distance the ground under them does. */
    scatter_update(&r->scatter, eye, (float)ac->agl);
    scatter_draw(&r->scatter, &vp, eye, r->sun, haze_col, FOG_START, FOG_END);

    /* ---- the aircraft's shadow, on the ground with the rest of the ground. */
    effects_draw_shadow(&r->fx, ac, &vp, r->sun);

    /* ---- airport scenery.  Baked into world coordinates at load time, so
     * the model matrix is the identity and it never moves. */
    if (r->have_airport) {
        Mat4 ident = mat4_identity();
        glUseProgram(r->model_prog);
        shader_set_mat4(r->model_prog, "u_model", ident.m);
        shader_set_mat4(r->model_prog, "u_viewproj", vp.m);
        shader_set_vec3(r->model_prog, "u_sun", r->sun[0], r->sun[1], r->sun[2]);
        shader_set_vec3(r->model_prog, "u_cam", eye[0], eye[1], eye[2]);
        shader_set_vec3(r->model_prog, "u_sky", sky_col[0], sky_col[1], sky_col[2]);
        shader_set_float(r->model_prog, "u_fog_start", FOG_START);
        shader_set_float(r->model_prog, "u_fog_end", FOG_END);
        shader_set_int(r->model_prog, "u_tex_base", 0);
        shader_set_int(r->model_prog, "u_tex_mr", 1);
        shader_set_int(r->model_prog, "u_tex_nrm", 2);
        shader_set_vec3(r->model_prog, "u_tint", 1.0f, 1.0f, 1.0f);
        glDisable(GL_CULL_FACE);   /* low-poly scenery: winding is not reliable */
        model_draw(&r->airport, r->model_prog, 1.0f, 0);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        model_draw(&r->airport, r->model_prog, 1.0f, 1);
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
    }

    /* ---- airframe */
    /* Drawn in the cockpit view too: the model carries its own cockpit tub,
     * instrument panel and canopy, and the design eye point sits inside them. */
    if (r->have_model) {
        Mat4 model = mat4_body_to_ned(ac->s.att.w, ac->s.att.x,
                                      ac->s.att.y, ac->s.att.z, acpos);
        glUseProgram(r->model_prog);
        shader_set_mat4(r->model_prog, "u_model", model.m);
        shader_set_mat4(r->model_prog, "u_viewproj", vp.m);
        shader_set_vec3(r->model_prog, "u_sun", r->sun[0], r->sun[1], r->sun[2]);
        shader_set_vec3(r->model_prog, "u_cam", eye[0], eye[1], eye[2]);
        shader_set_vec3(r->model_prog, "u_sky", sky_col[0], sky_col[1], sky_col[2]);
        shader_set_float(r->model_prog, "u_fog_start", FOG_START);
        shader_set_float(r->model_prog, "u_fog_end", FOG_END);
        shader_set_int(r->model_prog, "u_tex_base", 0);
        shader_set_int(r->model_prog, "u_tex_mr", 1);
        shader_set_int(r->model_prog, "u_tex_nrm", 2);
        shader_set_vec3(r->model_prog, "u_tint", 1.0f, 1.0f, 1.0f);

        /* The airframe is authored double sided; culling it drops half the
         * thin surfaces (rails, fins) out of existence. */
        glDisable(GL_CULL_FACE);
        model_draw(&r->model, r->model_prog, (float)ac->s.gear, 0);

        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        model_draw(&r->model, r->model_prog, (float)ac->s.gear, 1);
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
    }
    /* ---- the opposition, and everything anybody has fired. */
    if (cbt && cbt->active) {
        float acp[3];
        glUseProgram(r->model_prog);
        set_model_common(r->model_prog, &vp, eye, r->sun, sky_col,
                         FOG_START, FOG_END);
        glDisable(GL_CULL_FACE);

        if (r->have_model) {
            /* Desert tan rather than grey: at three miles the only thing that
               distinguishes two identical F-16s is their colour, and needing
               to check the HUD to find out which one is you is not a fight. */
            shader_set_vec3(r->model_prog, "u_tint", 1.05f, 0.86f, 0.60f);
            for (int i = 0; i < cbt->nbandit; ++i) {
                if (!cbt->bandit[i].alive) continue;
                const Aircraft *b = &cbt->bandit[i].ac;
                v3f(acp, b->s.pos.x, b->s.pos.y, b->s.pos.z);
                Mat4 bm = mat4_body_to_ned(b->s.att.w, b->s.att.x,
                                           b->s.att.y, b->s.att.z, acp);
                shader_set_mat4(r->model_prog, "u_model", bm.m);
                model_draw(&r->model, r->model_prog, (float)b->s.gear, 0);
            }
        }
        if (r->have_missile) {
            shader_set_vec3(r->model_prog, "u_tint", 1.0f, 1.0f, 1.0f);
            for (int i = 0; i < MAX_MISSILES; ++i) {
                const Missile *m = &cbt->missile[i];
                if (!m->live) continue;
                Mat4 mm = mat4_from_dir(m->vel, m->pos);
                shader_set_mat4(r->model_prog, "u_model", mm.m);
                model_draw(&r->missile, r->model_prog, 0.0f, 0);
            }
        }
        shader_set_vec3(r->model_prog, "u_tint", 1.0f, 1.0f, 1.0f);

        /* Bandit exhaust: the same plume the player gets. */
        for (int i = 0; i < cbt->nbandit; ++i)
            if (cbt->bandit[i].alive)
                effects_draw_plume(&r->fx, &cbt->bandit[i].ac, &vp, eye);

        /* Motor smoke.  The trail buffer is a ring, so it has to be unrolled
         * oldest-first before it can be drawn as a ribbon. */
        for (int i = 0; i < MAX_MISSILES; ++i) {
            const Missile *m = &cbt->missile[i];
            if (!m->live || m->trail_n < 2) continue;
            V3 pts[MSL_TRAIL];
            for (int k = 0; k < m->trail_n; ++k) {
                int idx = (m->trail_head - (m->trail_n - 1 - k) + MSL_TRAIL * 2) % MSL_TRAIL;
                pts[k] = m->trail[idx];
            }
            effects_draw_trail(&r->fx, &vp, eye, pts, m->trail_n);
        }
        for (int i = 0; i < MAX_FLARES; ++i)
            if (cbt->flare[i].live)
                effects_draw_flare(&r->fx, &vp, eye, cbt->flare[i].pos,
                                   cbt->flare[i].t);
        for (int i = 0; i < MAX_EXPLOSIONS; ++i)
            if (cbt->boom[i].live)
                effects_draw_boom(&r->fx, &vp, eye, cbt->boom[i].pos, cbt->boom[i].t);
    }

    glDisable(GL_CULL_FACE);

    /* ---- exhaust, after the airframe so it is occluded by it from ahead. */
    effects_draw_plume(&r->fx, ac, &vp, eye);

    /* ---- back to the window, and stretch the world across it. */
    if (offscreen) {
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glViewport(0, 0, width, height);
        glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        glUseProgram(r->blit_prog);
        shader_set_int(r->blit_prog, "u_tex", 0);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, r->scene_tex);
        glBindVertexArray(r->blit_vao);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        glBindVertexArray(0);
        glDepthMask(GL_TRUE);
        glEnable(GL_DEPTH_TEST);
    }

    /* ---- HUD, at the window's own resolution.  Drawn here rather than into
     * the scaled buffer on purpose: the symbology is single-pixel strokes with
     * a one-pixel drop shadow, and putting it through the upscale would blur
     * exactly the thing that has to stay legible. */
    HudInfo hi = *hud;
    hi.aspect = aspect;
    hi.fov_y = FOV_Y;

    /* Project the target and the gun lead point into HUD units here, where the
     * view matrix lives.  The HUD has no camera of its own and should not grow
     * one: a second projection built somewhere else is a second thing that can
     * disagree with what is on the screen. */
    if (cbt && cbt->active && cbt->target >= 0 && combat_bandit_alive(cbt, cbt->target)) {
        const Aircraft *b = &cbt->bandit[cbt->target].ac;
        hi.tgt_on_screen = project_hud(&vp, b->s.pos, aspect, &hi.tgt_x, &hi.tgt_y);

        /* Gun lead: where the target will be when a round fired now arrives.
         * The pipper goes THERE, and putting it on the target is the whole
         * technique -- a fixed cross on the nose is an aiming reticle for a
         * weapon that travels instantly, which this one does not. */
        V3 bvel = quat_rot_body2ref(b->s.att, b->s.vel);
        V3 pvel = quat_rot_body2ref(ac->s.att, ac->s.vel);
        double r = cbt->tgt_range;
        /* Two passes: guess the time of flight from the present range, then
         * correct it against where that lead point actually is. */
        double tof = 0.0;
        for (int k = 0; k < 2; ++k) {
            V3 aim = v3add(b->s.pos, v3scl(v3sub(bvel, pvel), tof));
            r = v3len(v3sub(aim, ac->s.pos));
            /* Average round speed over the flight, which is well below the
             * muzzle figure -- 20 mm loses a third of it in the first
             * kilometre. */
            tof = r / (GUN_MUZZLE_MS * 0.80 + v3len(pvel));
        }
        if (r < 2500.0) {
            V3 aim = v3add(b->s.pos, v3scl(v3sub(bvel, pvel), tof));
            aim.z += 0.5 * 9.80665 * tof * tof;   /* the drop, in NED */
            hi.pip_on_screen = project_hud(&vp, aim, aspect, &hi.pip_x, &hi.pip_y);
        }
    }
    /* Chart first, symbology over it -- the map is a picture the HUD is drawn
     * on top of, not a thing the HUD contains. */
    navmap_draw(&r->navmap, aspect, (float)ac->s.pos.x, (float)ac->s.pos.y,
                hi.map_range);
    hud_draw(&r->hud, ac, &hi);
}
