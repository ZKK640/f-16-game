#include "render/shader.h"
#include <stdio.h>
#include <stdlib.h>

/* Every shader in the tree is written to the common subset of GLSL 3.30 and
 * GLSL ES 3.00 and starts at its first declaration; the version line and, on
 * ES, the precision qualifiers are prepended here.  Twenty-six shaders is far
 * too many to keep two dialects of by hand, and the two dialects differ by
 * exactly this header -- everything past it (layout(location=), flat, fwidth,
 * textureLod, gl_FragDepth, the `in`/`out`/`texture()` spelling) is common.
 *
 * highp everywhere, deliberately, and in the vertex stage too:
 *   - float has NO default precision in an ES fragment shader, so declaring it
 *     is not optional;
 *   - sampler2D defaults to *lowp* in both stages.  The terrain vertex shader
 *     samples an R32F heightmap; at lowp that read comes back with about two
 *     decimal digits and the mountains turn into terraces.  This is a silent
 *     failure -- it compiles, it draws, it is just wrong -- which is the kind
 *     this project has been bitten by before;
 *   - int defaults to mediump in an ES fragment shader.
 * A tiler could go faster with mediump in places, but an M-series iPad has
 * headroom this renderer was never built to need, and guessing which of these
 * uniforms tolerate fp16 is not a guess worth making blind. */
#if AB_GLES
#  define GLSL_HEADER \
    "#version 300 es\n" \
    "precision highp float;\n" \
    "precision highp int;\n" \
    "precision highp sampler2D;\n"
#else
#  define GLSL_HEADER "#version 330 core\n"
#endif

/* #line 1 makes the driver's error line numbers refer to the shader source as
 * written in the .c file instead of being offset by the header above. */
static const char *HEADER = GLSL_HEADER "#line 1\n";

static GLuint compile(const char *tag, GLenum type, const char *src)
{
    const char *parts[2] = { HEADER, src };
    GLuint s = glCreateShader(type);
    glShaderSource(s, 2, parts, NULL);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[4096];
        glGetShaderInfoLog(s, sizeof log, NULL, log);
        fprintf(stderr, "[%s] %s shader failed:\n%s\n", tag,
                type == GL_VERTEX_SHADER ? "vertex" : "fragment", log);
        glDeleteShader(s);
        return 0;
    }
    return s;
}

GLuint shader_build(const char *tag, const char *vs_src, const char *fs_src)
{
    GLuint vs = compile(tag, GL_VERTEX_SHADER, vs_src);
    if (!vs) return 0;
    GLuint fs = compile(tag, GL_FRAGMENT_SHADER, fs_src);
    if (!fs) { glDeleteShader(vs); return 0; }

    GLuint p = glCreateProgram();
    glAttachShader(p, vs);
    glAttachShader(p, fs);
    glLinkProgram(p);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[4096];
        glGetProgramInfoLog(p, sizeof log, NULL, log);
        fprintf(stderr, "[%s] link failed:\n%s\n", tag, log);
        glDeleteProgram(p);
        p = 0;
    }
    glDeleteShader(vs);
    glDeleteShader(fs);
    return p;
}

void shader_set_mat4(GLuint p, const char *n, const float *m)
{ glUniformMatrix4fv(glGetUniformLocation(p, n), 1, GL_FALSE, m); }

void shader_set_vec3(GLuint p, const char *n, float x, float y, float z)
{ glUniform3f(glGetUniformLocation(p, n), x, y, z); }

void shader_set_vec4(GLuint p, const char *n, float x, float y, float z, float w)
{ glUniform4f(glGetUniformLocation(p, n), x, y, z, w); }

void shader_set_float(GLuint p, const char *n, float v)
{ glUniform1f(glGetUniformLocation(p, n), v); }

void shader_set_int(GLuint p, const char *n, int v)
{ glUniform1i(glGetUniformLocation(p, n), v); }
