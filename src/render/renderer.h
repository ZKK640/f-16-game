#ifndef AB_RENDERER_H
#define AB_RENDERER_H

#include "render/gl.h"
#include "render/camera.h"
#include "render/sky.h"
#include "render/hud.h"
#include "render/navmap.h"
#include "render/effects.h"
#include "combat/combat.h"
#include "model/model_gltf.h"
#include "world/terrain.h"
#include "world/scatter.h"
#include "physics/flightmodel.h"

typedef enum { VIEW_CHASE = 0, VIEW_COCKPIT, VIEW_ORBIT, VIEW_COUNT } ViewMode;

typedef struct {
    GLuint    model_prog;
    Model     model;
    Model     airport;
    Model     missile;
    int       have_missile;
    Terrain   terrain;
    Scatter   scatter;
    Sky       sky;
    Hud       hud;
    NavMap    navmap;
    Effects   fx;
    float     sun[3];      /* unit vector toward the sun, NED */
    int       have_model;
    int       have_airport;

    /* ---- off-screen buffer the world is drawn into ----------------------
     * The HUD is NOT drawn into it.  Those are two completely different
     * rendering problems sharing a screen: the world is broad continuous
     * surfaces that survive being scaled, and the HUD is one-pixel green lines
     * that do not.  Drawing them into the same buffer means whatever is right
     * for one is wrong for the other -- which is why the world is rendered at
     * `scale` and no multisampling, upscaled, and the symbology is then laid
     * over it at native resolution with the window's own 2x MSAA. */
    GLuint    scene_fbo, scene_tex, scene_depth;
    GLuint    blit_prog, blit_vao;
    int       scene_w, scene_h;
    float     scale;       /* world resolution as a fraction of the window */
} Renderer;

typedef struct {
    ViewMode mode;
    float    yaw, pitch;   /* orbit angles, radians */
    float    dist;         /* metres */
    /* Seat height above the design eye point, metres.  Zero is the calibrated
     * position; the clamp is what keeps the camera inside the canopy. */
    float    seat_up;
} CameraCtl;

#define SEAT_UP_MAX   0.10f
#define SEAT_UP_STEP  0.05f

/* How much of the window's pixel count the WORLD is rendered at, 0.4 to 1.0.
 *
 * This is the one knob that actually decides whether the simulator holds its
 * frame rate, and it exists because the machine this is built for has a
 * Retina panel and an integrated GPU from the same year: the drawable is
 * 2560x1376, which is three and a half million fragments of terrain shader,
 * and HD Graphics 615 cannot pay for that sixty times a second.  At 0.75 it
 * costs 56 per cent as much and the difference is not visible on continuous
 * ground -- the HUD, which is where softness WOULD be obvious, never goes
 * through it. */
#define RENDER_SCALE_DEFAULT 0.75f

int  renderer_init(Renderer *r, const char *model_path, float scale);
void renderer_free(Renderer *r);
/* `cbt` may be NULL when no engagement is running. */
void renderer_draw(Renderer *r, const Aircraft *ac, const CameraCtl *cam,
                   int width, int height, const HudInfo *hud, const Combat *cbt);

#endif
