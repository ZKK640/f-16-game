#ifndef AB_UTIL_H
#define AB_UTIL_H

#include <stddef.h>

/* Read a whole file into a NUL-terminated heap buffer.  Returns NULL and
 * prints the reason on failure.  Caller frees. */
char *read_text_file(const char *path, size_t *len_out);

/* Join the asset root with a relative path into a static buffer.  The root is
 * the compile-time ASSET_ROOT unless assets_set_root() has changed it. */
const char *asset_path(const char *rel);

/* Point the asset root somewhere else, for builds where the assets travel
 * inside an application bundle rather than sitting in the source tree.  Call
 * before anything loads a model.  A trailing separator is ignored. */
void assets_set_root(const char *root);

double now_seconds(void);

#endif
