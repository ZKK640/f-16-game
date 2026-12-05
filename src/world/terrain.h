#ifndef AB_TERRAIN_H
#define AB_TERRAIN_H

#include "render/gl.h"
#include "render/camera.h"

typedef struct {
    GLuint prog, vao, vbo, ebo, heightmap;
    GLuint covermap;     /* forest density, baked from hf_forest_density() */
    GLuint noise;        /* four channels of white noise for the detail bands */
    GLuint rw_prog, rw_vao, rw_vbo;
    GLuint papi_prog, papi_vao, papi_vbo, papi_inst;
    GLsizei index_count;
    float map_half;      /* heightmap covers +/- this many metres */
    int   map_size;
    float grid_half;     /* the drawn grid reaches this far from the camera */
} Terrain;

int  terrain_init(Terrain *t);
void terrain_free(Terrain *t);
/* `sky_col` is the colour of the sky at the horizon; `haze_col` is what
 * distance actually fades the ground towards, which is NOT the same thing --
 * see the note in the terrain fragment shader. */
void terrain_draw(const Terrain *t, const Mat4 *viewproj,
                  const float cam_ned[3], const float sun_ned[3],
                  const float sky_col[3], const float haze_col[3],
                  float fog_start, float fog_end, int vp_w, int vp_h);

#endif
