#ifndef AB_SKY_H
#define AB_SKY_H

#include "render/gl.h"

typedef struct { GLuint prog, vao; } Sky;

int  sky_init(Sky *s);
void sky_free(Sky *s);

/* Draws a full-screen background.  The view ray is rebuilt in the shader from
 * the camera basis rather than an inverse matrix -- three vec3 uniforms
 * instead of a matrix inverse per frame, and no chance of the inverse being
 * subtly wrong. */
void sky_draw(const Sky *s, const float fwd[3], const float right[3],
              const float up[3], const float sun[3], float aspect,
              float tan_half_fov, float alt_m);

/* Horizon colour at a given altitude, so terrain fog, the clear colour and
 * the sky all agree.  They must be computed the same way or the terrain's far
 * edge shows up as a seam against the sky. */
void sky_horizon_color(float alt_m, float out[3]);

/* What DISTANCE fades the ground towards.  Not the same as the horizon sky:
 * fogging terrain to the sky's own colour makes a far hillside brighter than
 * the sky directly above it, and the far field reads as a hole rather than as
 * distance.  Real haze seen against the ground is a little darker and a lot
 * less blue than the same haze seen against space. */
void sky_haze_color(float alt_m, float out[3]);

#endif
