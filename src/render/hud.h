#ifndef AB_HUD_H
#define AB_HUD_H

#include "render/gl.h"
#include "physics/flightmodel.h"
#include "core/stick.h"
#include "core/touch.h"
#include "render/navmap.h"
#include "combat/combat.h"

typedef struct {
    GLuint prog, vao, vbo;
    float *verts;              /* x, y pairs */
    int    nvert, cap;
    float  aspect;
    float  scale;              /* HUD units per radian, 1:1 with the world */

    /* Active clip rectangle in HUD units.  Symbology that scrolls -- the
     * pitch ladder and the three tapes -- is confined to its own box, which
     * is the difference between a head-up display and a screen with numbers
     * scattered over it. */
    int    clip_on;
    float  cx0, cy0, cx1, cy1;
} Hud;

typedef struct {
    float  aspect, fov_y;
    int    paused, declutter;
    double sim_time;
    double stick_pitch, stick_roll, stick_yaw, stick_trim;
    StickSource stick_source;
    int    turb_level;
    float  map_range;      /* metres to the panel edge; 0 hides the map */
    const Combat *combat;  /* NULL when nothing is being fought            */
    /* The target's position projected into HUD units, filled in by the
     * renderer -- the HUD has no view matrix of its own and no business
     * building one. */
    int    tgt_on_screen;
    float  tgt_x, tgt_y;
    int    pip_on_screen;  /* gun lead pipper */
    float  pip_x, pip_y;
    /* On-screen controls, drawn from the same rectangles the hit test uses.
     * NULL on a machine with a keyboard, where they would be clutter. */
    const Touch *touch;
} HudInfo;

int  hud_init(Hud *h);
void hud_free(Hud *h);
void hud_draw(Hud *h, const Aircraft *ac, const HudInfo *info);

#endif
