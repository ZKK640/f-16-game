#ifndef AB_HEIGHTFIELD_H
#define AB_HEIGHTFIELD_H

/* Procedural terrain elevation.  No OpenGL in here on purpose: the flight
 * model needs ground height for the gear model, the renderer needs it to build
 * meshes, and the regression suite needs to be able to call it directly. */

/* Integer hash based value noise.  The hash stays in uint32 arithmetic the
 * whole way; see the note in heightfield.c about why that matters. */
float hf_noise2(int seed, float x, float y);

/* Fractal elevation in metres above sea level, for a world position in
 * metres.  x is north, y is east (matching the NED convention used by the
 * flight model). */
float hf_height(float x, float y);

/* Surface normal, unit length, in world ENU-ish terms (x north, y east,
 * z up). */
void hf_normal(float x, float y, float n[3]);

/* Landcover: how wooded this point wants to be, 0..1 before any slope or
 * altitude test.  ONE definition, used by two consumers that must agree --
 * scatter.c places the actual billboard trees from it, and the terrain
 * fragment shader carries a line-for-line port of it to decide where to paint
 * forest.  If they drift apart the result is dark green fields with no trees
 * on them next to woods growing out of bright pasture, which is worse than
 * having no forests at all.
 *
 * It is deliberately built from hf_noise2, whose hash is pure uint32
 * arithmetic and therefore reproducible exactly in GLSL. */
float hf_forest(float x, float y);

/* The same mask shaped into a canopy density, 0 (open ground) to 1 (closed
 * wood), before the slope and treeline tests that each caller applies for
 * itself.  Deliberately cheap -- two noise lookups and no elevation -- so
 * scatter.c can use it to reject most tree candidates before it pays for a
 * height and a normal. */
float hf_forest_density(float x, float y);

/* How far from the aerodrome this point is, 1 on the apron falling to 0 out in
 * open country.  The terrain shader uses it to keep ploughed fields off the
 * airfield: an aerodrome is mown grass to its fence, and farmland running up
 * to the runway edge lights is the sort of detail that looks wrong without
 * anyone being able to say why. */
float hf_airfield(float x, float y);

/* Runway: a flat strip centred at the origin running north-south.  Returns
 * 1 if the point is on the paved surface. */
int  hf_on_runway(float x, float y);

#define RUNWAY_HALF_LENGTH 1500.0f   /* m, 3 km runway   */
#define RUNWAY_HALF_WIDTH    23.0f   /* m, 46 m wide     */
#define RUNWAY_ELEVATION      0.0f   /* m above sea level */

#endif
