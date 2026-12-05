#ifndef AB_SHADER_H
#define AB_SHADER_H

#include "render/gl.h"

/* Compile and link a program from inline GLSL source.  On failure the
 * compiler log is printed with `tag` and 0 is returned. */
GLuint shader_build(const char *tag, const char *vs_src, const char *fs_src);

void shader_set_mat4(GLuint p, const char *n, const float *m);
void shader_set_vec3(GLuint p, const char *n, float x, float y, float z);
void shader_set_vec4(GLuint p, const char *n, float x, float y, float z, float w);
void shader_set_float(GLuint p, const char *n, float v);
void shader_set_int(GLuint p, const char *n, int v);

#endif
