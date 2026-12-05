#ifndef AB_NAVMAP_H
#define AB_NAVMAP_H

#include "render/gl.h"

/* Moving map.
 *
 * A window into a hypsometric chart of the whole world, baked once at start-up
 * and scrolled under the aircraft.  North-up, because a track-up map that
 * rotates under you is unreadable at the exact moment it matters -- when you
 * are turning.
 *
 * The terrain image is a texture and the symbology is line work drawn by the
 * HUD, so the two halves live in different files: this one owns the picture,
 * hud.c owns the aircraft, the runway, the rings and the numbers.  The panel
 * rectangle is shared here so they cannot disagree about where it is.
 */

/* Panel position and size in HUD units (x runs -aspect..aspect, y -1..1).
 * Tucked under the altitude tape on the right, clear of the pitch ladder, the
 * stick box and both data columns. */
#define NAVMAP_CX      1.03f
#define NAVMAP_CY     (-0.585f)
#define NAVMAP_HALF    0.32f

/* Selectable ranges, in metres from the centre to the edge.  Index 0 is off. */
#define NAVMAP_RANGES  4
extern const float NAVMAP_RANGE_M[NAVMAP_RANGES];

typedef struct {
    GLuint prog, vao, vbo, tex;
    float  half;       /* metres of world the baked chart covers, +/- */
    int    size;
} NavMap;

int  navmap_init(NavMap *m);
void navmap_free(NavMap *m);

/* `range_m` is the half-width of the visible window in metres.  `ac_n`/`ac_e`
 * are the aircraft's north and east position. */
void navmap_draw(const NavMap *m, float aspect,
                 float ac_n, float ac_e, float range_m);

#endif
