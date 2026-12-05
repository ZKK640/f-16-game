#include "core/util.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

char *read_text_file(const char *path, size_t *len_out)
{
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "cannot open %s\n", path); return NULL; }
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (n < 0) { fclose(f); return NULL; }
    char *buf = malloc((size_t)n + 1);
    if (!buf) { fclose(f); return NULL; }
    size_t got = fread(buf, 1, (size_t)n, f);
    fclose(f);
    buf[got] = '\0';
    if (len_out) *len_out = got;
    return buf;
}

#ifndef ASSET_ROOT
#  define ASSET_ROOT "assets"
#endif

/* A desktop build reads straight out of the source tree, so the compile-time
 * path is the right default and stays the default.  A bundled build (iOS) has
 * to be told at startup where the bundle put its resources. */
static char g_root[1024] = ASSET_ROOT;

void assets_set_root(const char *root)
{
    if (!root || !*root) return;
    size_t n = strlen(root);
    /* SDL_GetBasePath() returns a path with a trailing separator and
     * asset_path() supplies its own, which would otherwise give "//". */
    while (n > 1 && root[n - 1] == '/') --n;
    if (n >= sizeof g_root) n = sizeof g_root - 1;
    memcpy(g_root, root, n);
    g_root[n] = '\0';
}

const char *asset_path(const char *rel)
{
    static char buf[1024];
    snprintf(buf, sizeof buf, "%s/%s", g_root, rel);
    return buf;
}

double now_seconds(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}
