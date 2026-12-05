/* glTF loader for the F-16 airframe.
 *
 * Everything is baked into body axes at load time -- x forward, y right,
 * z down, origin exactly at the centre of gravity the flight model uses.
 * That way the renderer's model matrix is the attitude quaternion and
 * nothing else, and there is no per-frame fixup to get subtly wrong.
 *
 * The mesh arrives in its own frame (+X nose, +Y up, +Z right) once the
 * file's node transforms are applied, so the axis swap is
 *      body = (mesh.x, mesh.z, -mesh.y)
 * applied after scaling and after moving the origin to the CG.
 *
 * READ-BACK VALIDATION, at the bottom of model_load, IS NOT OPTIONAL.
 * Two separate silent rescales got through in an earlier version of this
 * project: a bounding box computed before a transform, and a leftover 0.684
 * scale on a leaf node.  Neither threw, neither logged, and both looked like
 * nothing worse than "the aircraft seems a bit small".  Measuring the loaded
 * vertices and comparing against the real F-16's span and length is the only
 * thing that catches that class of bug.
 */
#include "model/model_gltf.h"
#include "core/config.h"
#include "cgltf.h"
#include "stb_image.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define FLOATS_PER_VERTEX 12   /* pos3 nrm3 tan4 uv2 */

/* Real aircraft dimensions the loaded geometry must land near.  Tolerances
 * are wide enough for modelling licence and tight enough that a factor like
 * 0.684 or a metres/centimetres mix-up cannot pass. */
#define EXPECT_SPAN_M    9.91f
#define EXPECT_LENGTH_M 15.92f
#define DIM_TOLERANCE    0.08f   /* +/- 8 % */

static PartKind classify(const char *name)
{
    if (!name) return PART_BODY;
    if (strstr(name, "landingOnLight")) return PART_GEAR_LIGHT;
    if (strstr(name, "landingOn"))      return PART_GEAR_DOWN;
    if (strstr(name, "landingOff"))     return PART_GEAR_UP;
    return PART_BODY;
}

/* mesh frame -> body axes, positions in metres relative to the CG */
static void to_body_pos(const float in[3], float out[3])
{
    float x = in[0] * MODEL_SCALE - MODEL_CG_X;
    float y = in[1] * MODEL_SCALE - MODEL_CG_Y;
    float z = in[2] * MODEL_SCALE - MODEL_CG_Z;
    out[0] =  x;
    out[1] =  z;
    out[2] = -y;
}

/* directions carry the axis swap but neither the scale nor the offset */
static void to_body_dir(const float in[3], float out[3])
{
    out[0] =  in[0];
    out[1] =  in[2];
    out[2] = -in[1];
}

static GLuint upload_texture(const char *dir, const char *uri, int srgb)
{
    char path[1024];
    snprintf(path, sizeof path, "%s/%s", dir, uri);
    int w, h, n;
    stbi_set_flip_vertically_on_load(0);
    unsigned char *px = stbi_load(path, &w, &h, &n, 4);
    if (!px) { fprintf(stderr, "texture load failed: %s\n", path); return 0; }

    GLuint t = 0;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glTexImage2D(GL_TEXTURE_2D, 0, srgb ? GL_SRGB8_ALPHA8 : GL_RGBA8,
                 w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    /* HD 615 supports EXT_texture_filter_anisotropic; a modest 4x costs
     * little and the airframe is nearly always seen at a grazing angle. */
    GLfloat aniso = 0.0f;
    glGetFloatv(0x84FF /* MAX_TEXTURE_MAX_ANISOTROPY_EXT */, &aniso);
    if (aniso > 1.0f)
        glTexParameterf(GL_TEXTURE_2D, 0x84FE /* TEXTURE_MAX_ANISOTROPY_EXT */,
                        aniso < 4.0f ? aniso : 4.0f);
    stbi_image_free(px);
    return t;
}

static void dirname_of(const char *path, char *out, size_t n)
{
    snprintf(out, n, "%s", path);
    char *slash = strrchr(out, '/');
    if (slash) *slash = '\0';
    else snprintf(out, n, ".");
}

/* NULL for the F-16 (body axes, CG origin, dimensional validation); non-NULL
 * places the model as scenery in world coordinates. */
/* Signed 1-based axis pick, used by the object path. */
static void object_xform(const ObjectPlace *o, const float in[3], float out[3],
                         int is_direction)
{
    for (int i = 0; i < 3; ++i) {
        int mi = o->map[i];
        int ax = (mi > 0 ? mi : -mi) - 1;
        float v = in[ax];
        if (!is_direction) v = (v - o->centre[ax]) * o->scale;
        out[i] = (mi > 0) ? v : -v;
    }
}

static int load_impl(Model *m, const char *gltf_path, const SceneryPlace *place,
                     const ObjectPlace *obj)
{
    memset(m, 0, sizeof *m);

    cgltf_options opt;
    memset(&opt, 0, sizeof opt);
    cgltf_data *data = NULL;
    if (cgltf_parse_file(&opt, gltf_path, &data) != cgltf_result_success) {
        fprintf(stderr, "glTF parse failed: %s\n", gltf_path);
        return 0;
    }
    if (cgltf_load_buffers(&opt, data, gltf_path) != cgltf_result_success) {
        fprintf(stderr, "glTF buffer load failed: %s\n", gltf_path);
        cgltf_free(data);
        return 0;
    }
    if (cgltf_validate(data) != cgltf_result_success) {
        fprintf(stderr, "glTF validation failed: %s\n", gltf_path);
        cgltf_free(data);
        return 0;
    }

    char dir[1024];
    dirname_of(gltf_path, dir, sizeof dir);

    /* ---- textures, one upload per image even when materials share them */
    m->ntex = (int)data->images_count;
    m->textures = calloc((size_t)m->ntex ? (size_t)m->ntex : 1, sizeof(GLuint));
    for (int i = 0; i < m->ntex; ++i) {
        const cgltf_image *img = &data->images[i];
        if (!img->uri) continue;
        /* Base colour is authored in sRGB; normal and metallic-roughness are
         * data and must stay linear or the lighting goes subtly wrong. */
        int srgb = 0;
        for (cgltf_size k = 0; k < data->materials_count; ++k) {
            const cgltf_material *mat = &data->materials[k];
            if (mat->has_pbr_metallic_roughness &&
                mat->pbr_metallic_roughness.base_color_texture.texture &&
                mat->pbr_metallic_roughness.base_color_texture.texture->image == img)
                srgb = 1;
        }
        m->textures[i] = upload_texture(dir, img->uri, srgb);
    }

    /* ---- materials */
    m->nmat = (int)data->materials_count;
    m->mats = calloc((size_t)m->nmat ? (size_t)m->nmat : 1, sizeof(Material));
    for (int i = 0; i < m->nmat; ++i) {
        const cgltf_material *src = &data->materials[i];
        Material *d = &m->mats[i];
        d->base_factor[0] = d->base_factor[1] = d->base_factor[2] = d->base_factor[3] = 1.0f;
        d->metallic = 1.0f; d->roughness = 1.0f;
        if (src->has_pbr_metallic_roughness) {
            const cgltf_pbr_metallic_roughness *p = &src->pbr_metallic_roughness;
            memcpy(d->base_factor, p->base_color_factor, sizeof d->base_factor);
            d->metallic  = p->metallic_factor;
            d->roughness = p->roughness_factor;
            if (p->base_color_texture.texture && p->base_color_texture.texture->image)
                d->base_color = m->textures[p->base_color_texture.texture->image - data->images];
            if (p->metallic_roughness_texture.texture && p->metallic_roughness_texture.texture->image)
                d->mr = m->textures[p->metallic_roughness_texture.texture->image - data->images];
        }
        if (src->normal_texture.texture && src->normal_texture.texture->image)
            d->normal = m->textures[src->normal_texture.texture->image - data->images];
        memcpy(d->emissive, src->emissive_factor, sizeof d->emissive);
        d->blend = (src->alpha_mode == cgltf_alpha_mode_blend);

        /* The author left the HUD combiner as an OPAQUE bright green panel.
         * It reads fine in a product render seen from outside and completely
         * blanks the forward view from the design eye point, so treat it as
         * the piece of tinted glass it represents. */
        if (src->name && strstr(src->name, "hud")) {
            d->blend = 1;
            d->base_factor[3] = 0.16f;
            d->emissive[0] = 0.00f; d->emissive[1] = 0.05f; d->emissive[2] = 0.01f;
        }
    }

    /* ---- count primitives across the whole scene */
    int total = 0;
    for (cgltf_size n = 0; n < data->nodes_count; ++n)
        if (data->nodes[n].mesh) total += (int)data->nodes[n].mesh->primitives_count;
    m->prims = calloc((size_t)total ? (size_t)total : 1, sizeof(Primitive));

    float bmin[3] = { 1e30f,  1e30f,  1e30f};
    float bmax[3] = {-1e30f, -1e30f, -1e30f};

    float *vbuf = NULL; size_t vcap = 0;
    unsigned *ibuf = NULL; size_t icap = 0;

    for (cgltf_size n = 0; n < data->nodes_count; ++n) {
        cgltf_node *node = &data->nodes[n];
        if (!node->mesh) continue;

        cgltf_float world[16];
        cgltf_node_transform_world(node, world);

        const char *pname = node->parent ? node->parent->name : node->name;
        if (!pname) pname = node->name;
        /* Approach and edge lighting is well over half the triangles in a
         * typical airport model and contributes nothing in daylight. */
        if (place && place->skip && pname && strstr(pname, place->skip)) continue;
        PartKind part = classify(pname ? pname : node->name);

        for (cgltf_size p = 0; p < node->mesh->primitives_count; ++p) {
            cgltf_primitive *prim = &node->mesh->primitives[p];
            if (prim->type != cgltf_primitive_type_triangles) continue;

            const cgltf_accessor *apos = NULL, *anrm = NULL, *atan = NULL, *auv = NULL;
            for (cgltf_size a = 0; a < prim->attributes_count; ++a) {
                cgltf_attribute *at = &prim->attributes[a];
                if (at->type == cgltf_attribute_type_position) apos = at->data;
                else if (at->type == cgltf_attribute_type_normal) anrm = at->data;
                else if (at->type == cgltf_attribute_type_tangent) atan = at->data;
                else if (at->type == cgltf_attribute_type_texcoord && at->index == 0) auv = at->data;
            }
            if (!apos || !prim->indices) continue;

            size_t nv = apos->count;
            size_t ni = prim->indices->count;
            if (nv * FLOATS_PER_VERTEX > vcap) {
                vcap = nv * FLOATS_PER_VERTEX;
                vbuf = realloc(vbuf, vcap * sizeof(float));
            }
            if (ni > icap) { icap = ni; ibuf = realloc(ibuf, icap * sizeof(unsigned)); }

            for (size_t v = 0; v < nv; ++v) {
                float pos[3] = {0,0,0}, nrm[3] = {0,1,0}, tan4[4] = {1,0,0,1}, uv[2] = {0,0};
                cgltf_accessor_read_float(apos, v, pos, 3);
                if (anrm) cgltf_accessor_read_float(anrm, v, nrm, 3);
                if (atan) cgltf_accessor_read_float(atan, v, tan4, 4);
                if (auv)  cgltf_accessor_read_float(auv,  v, uv, 2);

                /* Apply the node's own world transform first: the file nests
                 * two mutually cancelling +/-90 deg rotations plus a real one,
                 * and skipping them lands the aircraft on its side. */
                float wp[3], wn[3], wt[3];
                for (int r = 0; r < 3; ++r) {
                    wp[r] = world[r] * pos[0] + world[4+r] * pos[1] + world[8+r] * pos[2] + world[12+r];
                    wn[r] = world[r] * nrm[0] + world[4+r] * nrm[1] + world[8+r] * nrm[2];
                    wt[r] = world[r] * tan4[0] + world[4+r] * tan4[1] + world[8+r] * tan4[2];
                }

                float bp[3], bn[3], bt[3];
                if (obj) {
                    object_xform(obj, wp, bp, 0);
                    object_xform(obj, wn, bn, 1);
                    object_xform(obj, wt, bt, 1);
                } else if (!place) {
                    to_body_pos(wp, bp);
                    to_body_dir(wn, bn);
                    to_body_dir(wt, bt);
                } else {
                    /* glTF Y-up -> NED, then yaw and place.  See the note on
                     * the mapping's handedness in the header. */
                    float sx = wp[0] * place->scale;
                    float sy = (wp[1] - place->origin_up) * place->scale;
                    float sz = wp[2] * place->scale;
                    float c = cosf(place->yaw), s_ = sinf(place->yaw);
                    float n =  sz, e = -sx;
                    bp[0] = n * c - e * s_ + place->pos_n;
                    bp[1] = n * s_ + e * c + place->pos_e;
                    bp[2] = -sy + place->ground_z;
                    float nn =  wn[2], ne = -wn[0];
                    bn[0] = nn * c - ne * s_;
                    bn[1] = nn * s_ + ne * c;
                    bn[2] = -wn[1];
                    float tn =  wt[2], te = -wt[0];
                    bt[0] = tn * c - te * s_;
                    bt[1] = tn * s_ + te * c;
                    bt[2] = -wt[1];
                }

                float ln = sqrtf(bn[0]*bn[0] + bn[1]*bn[1] + bn[2]*bn[2]);
                if (ln > 1e-8f) { bn[0]/=ln; bn[1]/=ln; bn[2]/=ln; }
                float lt = sqrtf(bt[0]*bt[0] + bt[1]*bt[1] + bt[2]*bt[2]);
                if (lt > 1e-8f) { bt[0]/=lt; bt[1]/=lt; bt[2]/=lt; }

                for (int r = 0; r < 3; ++r) {
                    if (bp[r] < bmin[r]) bmin[r] = bp[r];
                    if (bp[r] > bmax[r]) bmax[r] = bp[r];
                }

                float *o = &vbuf[v * FLOATS_PER_VERTEX];
                o[0]=bp[0]; o[1]=bp[1]; o[2]=bp[2];
                o[3]=bn[0]; o[4]=bn[1]; o[5]=bn[2];
                /* The axis swap has negative determinant, so the handedness
                 * stored in tangent.w flips with it. */
                o[6]=bt[0]; o[7]=bt[1]; o[8]=bt[2]; o[9] = -tan4[3];
                o[10]=uv[0]; o[11]=uv[1];
            }

            for (size_t k = 0; k < ni; ++k)
                ibuf[k] = (unsigned)cgltf_accessor_read_index(prim->indices, k);

            Primitive *dst = &m->prims[m->nprim++];
            dst->index_count = (GLsizei)ni;
            dst->material = prim->material ? (int)(prim->material - data->materials) : -1;
            dst->part = part;
            m->triangles += (int)(ni / 3);

            glGenVertexArrays(1, &dst->vao);
            glBindVertexArray(dst->vao);
            glGenBuffers(1, &dst->vbo);
            glBindBuffer(GL_ARRAY_BUFFER, dst->vbo);
            glBufferData(GL_ARRAY_BUFFER,
                         (GLsizeiptr)(nv * FLOATS_PER_VERTEX * sizeof(float)),
                         vbuf, GL_STATIC_DRAW);
            glGenBuffers(1, &dst->ebo);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, dst->ebo);
            glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                         (GLsizeiptr)(ni * sizeof(unsigned)), ibuf, GL_STATIC_DRAW);

            GLsizei stride = FLOATS_PER_VERTEX * sizeof(float);
            glEnableVertexAttribArray(0);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, (void*)0);
            glEnableVertexAttribArray(1);
            glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, (void*)(3*sizeof(float)));
            glEnableVertexAttribArray(2);
            glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, stride, (void*)(6*sizeof(float)));
            glEnableVertexAttribArray(3);
            glVertexAttribPointer(3, 2, GL_FLOAT, GL_FALSE, stride, (void*)(10*sizeof(float)));
            glBindVertexArray(0);
        }
    }

    free(vbuf); free(ibuf);
    cgltf_free(data);

    memcpy(m->bbox_min, bmin, sizeof bmin);
    memcpy(m->bbox_max, bmax, sizeof bmax);
    m->length_m = bmax[0] - bmin[0];   /* body x, nose to tail */
    m->span_m   = bmax[1] - bmin[1];   /* body y, tip to tip   */
    m->height_m = bmax[2] - bmin[2];   /* body z, down positive */

    /* ------------------------------------------------ read-back validation */
    if (obj) {
        printf("object %s: %d primitives, %d triangles, "
               "%.2f x %.2f x %.2f m, bbox x[%.2f %.2f] y[%.2f %.2f] z[%.2f %.2f]\n",
               strrchr(gltf_path, '/') ? strrchr(gltf_path, '/') + 1 : gltf_path,
               m->nprim, m->triangles,
               bmax[0]-bmin[0], bmax[1]-bmin[1], bmax[2]-bmin[2],
               bmin[0], bmax[0], bmin[1], bmax[1], bmin[2], bmax[2]);
        /* No cgltf_free here: `data` was released above, on the path every
         * caller shares.  Freeing it again is a double free, and the symptom
         * is not a crash here -- it is a jump to address zero inside whatever
         * allocates next, which in this case was the airport model. */
        return 1;
    }
    if (place) {
        printf("scenery %s: %d primitives, %d triangles, %.0f x %.0f x %.0f m\n",
               gltf_path, m->nprim, m->triangles,
               bmax[0]-bmin[0], bmax[1]-bmin[1], bmax[2]-bmin[2]);
        printf("  spans north [%.0f %.0f] east [%.0f %.0f] top %.0f m\n",
               bmin[0], bmax[0], bmin[1], bmax[1], -bmin[2]);
        return 1;
    }
    printf("model: %d primitives, %d triangles\n", m->nprim, m->triangles);
    printf("model: span %.3f m, length %.3f m, height %.3f m\n",
           m->span_m, m->length_m, m->height_m);
    printf("model: bbox body x[%.2f %.2f] y[%.2f %.2f] z[%.2f %.2f]\n",
           bmin[0], bmax[0], bmin[1], bmax[1], bmin[2], bmax[2]);

    int bad = 0;
    if (fabsf(m->span_m / EXPECT_SPAN_M - 1.0f) > DIM_TOLERANCE) {
        fprintf(stderr, "MODEL SCALE WRONG: span %.3f m, expected %.3f +- %.0f%%\n",
                m->span_m, EXPECT_SPAN_M, DIM_TOLERANCE * 100.0f);
        bad = 1;
    }
    if (fabsf(m->length_m / EXPECT_LENGTH_M - 1.0f) > DIM_TOLERANCE) {
        fprintf(stderr, "MODEL SCALE WRONG: length %.3f m, expected %.3f +- %.0f%%\n",
                m->length_m, EXPECT_LENGTH_M, DIM_TOLERANCE * 100.0f);
        bad = 1;
    }
    /* The CG must sit inside the airframe, not out in front of the radome. */
    if (bmin[0] > 0.0f || bmax[0] < 0.0f || bmin[1] > 0.0f || bmax[1] < 0.0f) {
        fprintf(stderr, "MODEL ORIGIN WRONG: CG is outside the bounding box\n");
        bad = 1;
    }
    /* Wheels should end up close to where the gear model expects them. */
    float wheel_z = bmax[2];
    if (fabsf(wheel_z - (float)GEAR_CONTACT_Z) > 0.35f) {
        fprintf(stderr, "MODEL GEOMETRY SUSPECT: lowest point %.3f m below CG, "
                        "gear model expects %.3f m\n", wheel_z, (float)GEAR_CONTACT_Z);
        bad = 1;
    }
    if (bad) {
        fprintf(stderr, "refusing to run with mis-scaled geometry; "
                        "check MODEL_SCALE and MODEL_CG_* in src/core/config.h\n");
        model_free(m);
        return 0;
    }
    return 1;
}

int model_load(Model *m, const char *gltf_path)
{ return load_impl(m, gltf_path, NULL, NULL); }

int model_load_scenery(Model *m, const char *gltf_path, const SceneryPlace *p)
{ return load_impl(m, gltf_path, p, NULL); }

int model_load_object(Model *m, const char *gltf_path, const ObjectPlace *o)
{
    return load_impl(m, gltf_path, NULL, o);
}

void model_free(Model *m)
{
    for (int i = 0; i < m->nprim; ++i) {
        glDeleteVertexArrays(1, &m->prims[i].vao);
        glDeleteBuffers(1, &m->prims[i].vbo);
        glDeleteBuffers(1, &m->prims[i].ebo);
    }
    for (int i = 0; i < m->ntex; ++i)
        if (m->textures[i]) glDeleteTextures(1, &m->textures[i]);
    free(m->prims); free(m->mats); free(m->textures);
    memset(m, 0, sizeof *m);
}

void model_draw(const Model *m, GLuint prog, float gear, int transparent)
{
    for (int i = 0; i < m->nprim; ++i) {
        const Primitive *p = &m->prims[i];
        if (p->part == PART_GEAR_DOWN  && gear < 0.02f) continue;
        if (p->part == PART_GEAR_LIGHT && gear < 0.02f) continue;
        if (p->part == PART_GEAR_UP    && gear > 0.98f) continue;

        const Material *mat = (p->material >= 0 && p->material < m->nmat)
                            ? &m->mats[p->material] : NULL;
        int is_blend = mat ? mat->blend : 0;
        if (is_blend != transparent) continue;

        if (mat) {
            glUniform4fv(glGetUniformLocation(prog, "u_base_factor"), 1, mat->base_factor);
            glUniform1f(glGetUniformLocation(prog, "u_metallic"), mat->metallic);
            glUniform1f(glGetUniformLocation(prog, "u_roughness"), mat->roughness);
            glUniform3fv(glGetUniformLocation(prog, "u_emissive"), 1, mat->emissive);
            glUniform1i(glGetUniformLocation(prog, "u_has_base"), mat->base_color != 0);
            glUniform1i(glGetUniformLocation(prog, "u_has_mr"), mat->mr != 0);
            glUniform1i(glGetUniformLocation(prog, "u_has_normal"), mat->normal != 0);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, mat->base_color);
            glActiveTexture(GL_TEXTURE1);
            glBindTexture(GL_TEXTURE_2D, mat->mr);
            glActiveTexture(GL_TEXTURE2);
            glBindTexture(GL_TEXTURE_2D, mat->normal);
        }
        glBindVertexArray(p->vao);
        glDrawElements(GL_TRIANGLES, p->index_count, GL_UNSIGNED_INT, 0);
    }
    glBindVertexArray(0);
}
