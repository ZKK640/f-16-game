/* Single translation unit for the vendored header-only libraries. */
#define CGLTF_IMPLEMENTATION
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#define STBI_ONLY_JPEG
/* Do NOT define STBI_NO_STDIO here.  It is tested with #ifdef, so defining it
 * to 0 still removes stbi_load() and the failure surfaces as a link error. */

#if defined(__clang__)
#  pragma clang diagnostic ignored "-Wunused-but-set-variable"
#  pragma clang diagnostic ignored "-Wunused-parameter"
#  pragma clang diagnostic ignored "-Wsign-compare"
#endif

#define STB_IMAGE_WRITE_IMPLEMENTATION

#include "cgltf.h"
#include "stb_image.h"
#include "stb_image_write.h"
