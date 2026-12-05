#ifndef AB_EFFECTS_H
#define AB_EFFECTS_H

#include "render/gl.h"
#include "render/camera.h"
#include "physics/flightmodel.h"

/* Two things the airframe needs in order to look like it is in the world
 * rather than in front of it.
 *
 * THE SHADOW is not decoration.  Without one there is no cue at all for height
 * above the ground in the last few metres, which is exactly where a landing is
 * won or lost: the flare is judged on how fast the ground is coming up, and a
 * shadow closing on the aircraft is the strongest signal for that a pilot
 * gets.  It is a flat cut-out of the planform, translated -- not stretched --
 * because the shadow of a FLAT shape on flat ground is exactly a translation
 * along the sun ray, and the stretching one expects comes from the aircraft's
 * own depth, which is second order at these sizes.
 *
 * THE PLUME is decoration, and earns its place anyway: this is a simulator
 * named after the thing.
 */
#define TRAIL_MAX_VERT 512

typedef struct {
    GLuint shadow_prog, shadow_vao, shadow_vbo, shadow_tex;
    GLuint plume_prog, plume_vao, plume_vbo;
    GLuint trail_prog, trail_vao, trail_vbo;
    GLuint boom_prog, boom_vao, boom_vbo;
    GLuint flare_prog;
} Effects;

int  effects_init(Effects *e);
void effects_free(Effects *e);

/* Both are drawn after the terrain and after the airframe, with depth testing
 * on and depth writes off. */
void effects_draw_shadow(const Effects *e, const Aircraft *ac,
                         const Mat4 *viewproj, const float sun[3]);
void effects_draw_plume(const Effects *e, const Aircraft *ac,
                        const Mat4 *viewproj, const float cam[3]);

/* Motor smoke.  `pts` runs oldest to newest; the ribbon is built camera-facing
 * so a trail seen end-on does not vanish. */
void effects_draw_trail(const Effects *e, const Mat4 *viewproj, const float cam[3],
                        const V3 *pts, int n);

/* One decoy, `age` seconds old.  Bright, small and flickering -- a flare is a
 * point source, and drawn as a soft ball it reads as a second explosion. */
void effects_draw_flare(const Effects *e, const Mat4 *viewproj, const float cam[3],
                        V3 pos, double age);

/* One detonation, `age` seconds old. */
void effects_draw_boom(const Effects *e, const Mat4 *viewproj, const float cam[3],
                       V3 pos, double age);

#endif
