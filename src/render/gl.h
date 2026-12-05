#ifndef AB_GL_H
#define AB_GL_H

#ifdef __APPLE__
#  include <TargetConditionals.h>
#endif

#ifndef GL_SILENCE_DEPRECATION
#  define GL_SILENCE_DEPRECATION
#endif
#ifndef GLES_SILENCE_DEPRECATION
#  define GLES_SILENCE_DEPRECATION
#endif

#if defined(TARGET_OS_IPHONE) && TARGET_OS_IPHONE

/* iOS: OpenGL ES 3.0.  Every GL entry point this renderer calls is core in
 * ES 3.0 -- vertex array objects, instanced draws with glVertexAttribDivisor,
 * the sized R8/RG8/RGBA8/SRGB8_ALPHA8/R32F formats, DEPTH_COMPONENT24
 * renderbuffers, glGenerateMipmap, derivatives in the fragment shader.  So the
 * only two differences from the desktop build are this header and the GLSL
 * version line, which shader.c prepends.
 *
 * ES has been deprecated on iOS since 12 and is still shipped and functional;
 * the day it is actually removed this becomes a Metal port, and nothing else
 * in the tree changes because nothing else touches GL directly. */
#  define AB_GLES 1
#  include <OpenGLES/ES3/gl.h>
#  include <OpenGLES/ES3/glext.h>

#else

/* macOS ships OpenGL up to 4.1 in the framework itself, so there is no loader
 * to initialise -- gl3.h declares everything and the linker resolves it.
 * HD Graphics 615 supports 4.1; we target 3.3 core for headroom. */
#  define AB_GLES 0
#  include <OpenGL/gl3.h>

#endif

#endif
