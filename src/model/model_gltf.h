#ifndef AB_MODEL_GLTF_H
#define AB_MODEL_GLTF_H

#include "render/gl.h"

typedef enum {
    PART_BODY = 0,
    PART_GEAR_DOWN,     /* extended gear, drawn only when the gear is out */
    PART_GEAR_UP,       /* closed doors, drawn only when the gear is in   */
    PART_GEAR_LIGHT,    /* emissive landing light, follows the gear       */
} PartKind;

typedef struct {
    GLuint base_color, mr, normal;   /* 0 when the material has no such map */
    float  base_factor[4];
    float  metallic, roughness;
    float  emissive[3];
    int    blend;
} Material;

typedef struct {
    GLuint   vao, vbo, ebo;
    GLsizei  index_count;
    int      material;
    PartKind part;
} Primitive;

typedef struct {
    Primitive *prims;  int nprim;
    Material  *mats;   int nmat;
    GLuint    *textures; int ntex;

    /* Measured off the loaded vertices, in body axes, metres. */
    float span_m, length_m, height_m;
    float bbox_min[3], bbox_max[3];
    int   triangles;
} Model;

/* How to bring an arbitrary glTF into the simulator's NED world.
 *
 * glTF is right-handed and Y-up; NED is right-handed and Z-DOWN.  The mapping
 * used here is  n = +Z,  e = -X,  d = -Y,  which has a POSITIVE determinant.
 * The obvious-looking (n,e,d) = (Z, X, -Y) does not: it mirrors the model,
 * and a mirrored building looks completely normal until you notice the signs
 * read backwards. */
typedef struct {
    float scale;        /* metres per model unit                            */
    float origin_up;    /* model-space Y treated as the ground plane        */
    float pos_n, pos_e; /* where to put it, NED metres                      */
    float ground_z;     /* NED z of the ground there (negative above sea)   */
    float yaw;          /* rotation about the vertical, radians             */
    const char *skip;   /* drop parts whose name contains this substring    */
} SceneryPlace;

/* Load, transform into body axes (x forward, y right, z down, origin at the
 * CG) and validate against the real aircraft's dimensions.  Returns 0 and
 * explains why on failure -- including when the geometry comes out the wrong
 * size, which is the failure mode that otherwise goes unnoticed. */
int  model_load(Model *m, const char *gltf_path);

/* A FLYING object -- something with its own attitude, brought into body axes
 * (x forward, y right, z down) with its origin at the centre of its own
 * bounding box.
 *
 * `map` says which mesh axis becomes each body axis, as a signed 1-based
 * index: {3, 1, 2} means "body x is mesh +Z, body y is mesh +X, body z is mesh
 * +Y".  The mesh axes here are the ones AFTER the file's own node transforms,
 * which is what the loader works in and what its bbox print reports.  The
 * permutation must have a positive determinant; a negative one mirrors the
 * object, and a mirrored missile looks completely normal.
 *
 * `centre` is the mesh-space point that becomes the origin.  It is passed in
 * rather than computed because the loader is single-pass; the bbox it prints
 * afterwards is the read-back that confirms it was right. */
typedef struct {
    float scale;        /* metres per model unit  */
    float centre[3];    /* mesh-space origin      */
    int   map[3];       /* signed 1-based axis map */
} ObjectPlace;

int  model_load_object(Model *m, const char *gltf_path, const ObjectPlace *o);

/* Load a static prop straight into world coordinates.  No dimensional
 * validation: scenery has no published span to check against, so the size is
 * whatever the caller asks for. */
int  model_load_scenery(Model *m, const char *gltf_path, const SceneryPlace *p);
void model_free(Model *m);

/* Draw one pass.  `gear` is the extension fraction from the flight model;
 * `transparent` selects the blended materials (canopy glass) so the caller
 * can draw them after everything else. */
void model_draw(const Model *m, GLuint prog, float gear, int transparent);

#endif
