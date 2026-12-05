#ifndef AB_SCATTER_H
#define AB_SCATTER_H

#include "render/gl.h"
#include "render/camera.h"

/* Ground clutter -- trees and rocks scattered over the terrain.
 *
 * This is not decoration.  Speed over the ground is perceived almost entirely
 * from the relative motion of nearby objects: over a bare heightfield, however
 * well shaded, 200 m/s and 60 m/s look identical, and the whole feel of a low
 * pass, a rotation or a flare goes with it.
 *
 * One instanced draw for the lot.  The world is diced into tiles that follow
 * the aircraft; crossing a tile boundary rebuilds only the handful of tiles
 * that just came into range, and only a couple per frame, so there is no
 * periodic hitch.  Each tile's contents are generated from its own
 * coordinates, so flying away and back finds the same trees in the same
 * places.
 */

#define SCATTER_TILE     640.0f   /* metres per tile edge          */
#define SCATTER_RADIUS   3        /* tiles either side -> 7x7      */
#define SCATTER_SPAN     (2 * SCATTER_RADIUS + 1)
/* Slots per tile.  Raised when tree placement started following the forest
 * mask: two thirds of the candidates now fall on open ground and are
 * rejected, so the same number of slots produced a third of the trees and the
 * woods came out as scrub.  Every slot is drawn every frame whether or not it
 * holds a tree -- empty ones collapse to a degenerate quad -- so this is a
 * vertex cost, not a fill cost. */
#define SCATTER_PER_TILE 380      /* instance slots per tile       */
#define SCATTER_MAX      (SCATTER_SPAN * SCATTER_SPAN * SCATTER_PER_TILE)

typedef struct {
    GLuint prog, vao, vbo, ebo, inst_vbo, tex;
    GLsizei index_count;

    /* Which world tile currently occupies each slot, and whether it is valid.
     * Slots are addressed toroidally, so a tile always lands in the same slot
     * and only the ones that changed need rebuilding. */
    int  tile_i[SCATTER_SPAN][SCATTER_SPAN];
    int  tile_j[SCATTER_SPAN][SCATTER_SPAN];
    int  valid [SCATTER_SPAN][SCATTER_SPAN];
    int  live  [SCATTER_SPAN][SCATTER_SPAN];   /* instances actually placed */
    float *scratch;
    int   first_build;
} Scatter;

int  scatter_init(Scatter *s);
void scatter_free(Scatter *s);

/* Rebuild whatever tiles the aircraft has moved onto.  Call once per frame. */
void scatter_update(Scatter *s, const float cam_ned[3], float agl);

/* `haze` is the colour distance fades to -- see sky_haze_color().  It is not
 * the sky colour: trees have to vanish into the same haze the ground under
 * them does, or a wood stays visible after the hillside it stands on has
 * gone. */
void scatter_draw(const Scatter *s, const Mat4 *viewproj, const float cam_ned[3],
                  const float sun[3], const float haze[3],
                  float fog_start, float fog_end);

#endif
