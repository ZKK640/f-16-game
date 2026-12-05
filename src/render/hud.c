/* F-16 style head-up display.
 *
 * Everything is line work in a stroke font, drawn in a coordinate space where
 * y runs -1..1 and x runs -aspect..aspect.  The pitch ladder and the flight
 * path marker are CONFORMAL: one radian of real-world angle maps to
 * 1/tan(fov/2) HUD units, so the horizon line sits exactly on the terrain
 * horizon and the flight path marker sits exactly where the aircraft is
 * actually going.  Get that scale wrong and the HUD still looks plausible
 * while lying about the flight path -- which is the one thing it exists to
 * tell the truth about.
 */
#include "render/hud.h"
#include "render/shader.h"
#include "core/config.h"
#include "world/heightfield.h"
#include "render/navmap.h"
#include "combat/weapon.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

static const char *VS =
"layout(location=0) in vec2 a_pos;\n"
"uniform float u_aspect;\n"
"uniform vec2 u_offset;\n"
"void main(){ vec2 p = a_pos + u_offset;\n"
"             gl_Position = vec4(p.x / u_aspect, p.y, 0.0, 1.0); }\n";

static const char *FS =
"uniform vec4 u_color;\n"
"out vec4 frag;\n"
"void main(){ frag = u_color; }\n";

/* ------------------------------------------------------------ stroke font */
/* Glyphs live on a 4 wide by 6 tall grid.  Each segment is four digits:
 * x0 y0 x1 y1.  Unlisted characters draw nothing. */
static const char *glyph_of(char c)
{
    switch (c) {
    case '0': return "1030" "3041" "4145" "4536" "3616" "1605" "0501" "0110";
    case '1': return "1526" "2620" "0040";
    case '2': return "0516" "1636" "3645" "4544" "4400" "0040";
    case '3': return "0646" "4623" "2342" "4241" "4130" "3010" "1001";
    case '4': return "3036" "3602" "0242";
    case '5': return "4606" "0603" "0333" "3342" "4241" "4130" "3010" "1001";
    case '6': return "4536" "3616" "1605" "0501" "0110" "1030" "3041" "4142"
                     "4233" "3303";
    case '7': return "0646" "4620";
    case '8': return "1304" "0405" "0516" "1636" "3645" "4544" "4433" "3313"
                     "1302" "0201" "0110" "1030" "3041" "4142" "4233";
    case '9': return "0110" "1030" "3041" "4145" "4536" "3616" "1605" "0504"
                     "0413" "1343";
    case 'A': return "0026" "2640" "1232";
    case 'B': return "0006" "0636" "3645" "4544" "4433" "3303" "3342" "4241"
                     "4130" "3000";
    case 'C': return "4536" "3616" "1605" "0501" "0110" "1030" "3041";
    case 'D': return "0006" "0636" "3645" "4541" "4130" "3000";
    case 'E': return "4606" "0600" "0040" "0333";
    case 'F': return "4606" "0600" "0333";
    case 'G': return "4536" "3616" "1605" "0501" "0110" "1030" "3041" "4143"
                     "4323";
    case 'H': return "0006" "4046" "0343";
    case 'I': return "1030" "2026" "1636";
    case 'J': return "4641" "4130" "3010" "1001";
    case 'K': return "0006" "4603" "0340";
    case 'L': return "0600" "0040";
    case 'M': return "0006" "0623" "2346" "4640";
    case 'N': return "0006" "0640" "4046";
    case 'O': return "1030" "3041" "4145" "4536" "3616" "1605" "0501" "0110";
    case 'P': return "0006" "0636" "3645" "4544" "4433" "3303";
    case 'Q': return "1030" "3041" "4145" "4536" "3616" "1605" "0501" "0110"
                     "2240";
    case 'R': return "0006" "0636" "3645" "4544" "4433" "3303" "2340";
    case 'S': return "4536" "3616" "1605" "0504" "0413" "1333" "3342" "4241"
                     "4130" "3010" "1001";
    case 'T': return "0646" "2620";
    case 'U': return "0601" "0110" "1030" "3041" "4146";
    case 'V': return "0620" "2046";
    case 'W': return "0610" "1023" "2330" "3046";
    case 'X': return "0046" "0640";
    case 'Y': return "0623" "4623" "2320";
    case 'Z': return "0646" "4600" "0040";
    case '-': return "0343";
    case '+': return "2125" "0343";
    case '.': return "1020";
    case '/': return "0046";
    case ':': return "2122" "2425";
    case '>': return "1533" "3311";
    case '<': return "3513" "1331";
    default:  return "";
    }
}

/* ------------------------------------------------------------- primitives */

static void push(Hud *h, float x, float y)
{
    if (h->nvert + 1 > h->cap) {
        h->cap = h->cap ? h->cap * 2 : 4096;
        h->verts = realloc(h->verts, (size_t)h->cap * 2 * sizeof(float));
    }
    h->verts[h->nvert * 2 + 0] = x;
    h->verts[h->nvert * 2 + 1] = y;
    h->nvert++;
}

static void clip_set(Hud *h, float x0, float y0, float x1, float y1)
{ h->clip_on = 1; h->cx0 = x0; h->cy0 = y0; h->cx1 = x1; h->cy1 = y1; }
static void clip_off(Hud *h) { h->clip_on = 0; }

/* Liang-Barsky.  Clipping happens down here, on every primitive, rather than
 * being left to each symbol to police its own extent -- which is how the
 * pitch ladder ended up drawn from the top of the screen to the bottom,
 * straight across the tapes and the instrument panel. */
static int clip_line(const Hud *h, float *x0, float *y0, float *x1, float *y1)
{
    if (!h->clip_on) return 1;
    double dx = *x1 - *x0, dy = *y1 - *y0;
    double t0 = 0.0, t1 = 1.0;
    double p[4] = {-dx, dx, -dy, dy};
    double q[4] = {*x0 - h->cx0, h->cx1 - *x0, *y0 - h->cy0, h->cy1 - *y0};
    for (int i = 0; i < 4; ++i) {
        if (p[i] == 0.0) { if (q[i] < 0.0) return 0; continue; }
        double r = q[i] / p[i];
        if (p[i] < 0.0) { if (r > t1) return 0; if (r > t0) t0 = r; }
        else            { if (r < t0) return 0; if (r < t1) t1 = r; }
    }
    float ax = (float)(*x0 + t0 * dx), ay = (float)(*y0 + t0 * dy);
    float bx = (float)(*x0 + t1 * dx), by = (float)(*y0 + t1 * dy);
    *x0 = ax; *y0 = ay; *x1 = bx; *y1 = by;
    return 1;
}

static void line(Hud *h, float x0, float y0, float x1, float y1)
{
    if (!clip_line(h, &x0, &y0, &x1, &y1)) return;
    push(h, x0, y0);
    push(h, x1, y1);
}

static void line_rot(Hud *h, float cx, float cy, float rot,
                     float x0, float y0, float x1, float y1)
{
    float c = cosf(rot), s = sinf(rot);
    line(h, cx + x0*c - y0*s, cy + x0*s + y0*c,
            cx + x1*c - y1*s, cy + x1*s + y1*c);
}

#define GLYPH_W 5.0f    /* advance, in grid units */

static float text_width(const char *s, float size)
{
    return (float)strlen(s) * GLYPH_W * size / 6.0f;
}

/* size is the cap height in HUD units.  align: -1 left, 0 centre, +1 right. */
static void text(Hud *h, float x, float y, float size, int align, const char *s)
{
    float u = size / 6.0f;
    float w = text_width(s, size);
    float px = x - (align == 0 ? w * 0.5f : (align > 0 ? w : 0.0f));
    for (const char *p = s; *p; ++p) {
        const char *g = glyph_of((char)toupper((unsigned char)*p));
        for (size_t i = 0; g[i] && g[i+1] && g[i+2] && g[i+3]; i += 4) {
            float x0 = (g[i+0] - '0') * u, y0 = (g[i+1] - '0') * u;
            float x1 = (g[i+2] - '0') * u, y1 = (g[i+3] - '0') * u;
            line(h, px + x0, y + y0, px + x1, y + y1);
        }
        px += GLYPH_W * u;
    }
}

static void box(Hud *h, float cx, float cy, float hw, float hh)
{
    line(h, cx-hw, cy-hh, cx+hw, cy-hh);
    line(h, cx+hw, cy-hh, cx+hw, cy+hh);
    line(h, cx+hw, cy+hh, cx-hw, cy+hh);
    line(h, cx-hw, cy+hh, cx-hw, cy-hh);
}

static void circle(Hud *h, float cx, float cy, float r, int seg)
{
    for (int i = 0; i < seg; ++i) {
        float a0 = 6.2831853f * i / seg, a1 = 6.2831853f * (i+1) / seg;
        line(h, cx + r*cosf(a0), cy + r*sinf(a0), cx + r*cosf(a1), cy + r*sinf(a1));
    }
}

/* A labelled value, laid out as two aligned columns.  Free-floating readouts
 * placed by eye is what made the old display unreadable: they drifted into
 * the pitch ladder and each other. */
static void row(Hud *h, float x, float y, float size, int align,
                const char *label, const char *value)
{
    if (align >= 0) {
        text(h, x, y, size, 1, value);
        text(h, x - text_width(value, size) - size * 0.9f, y, size, 1, label);
    } else {
        /* Gap measured from the label's actual width, not from a fixed column
         * offset: a fixed offset works until a four-character label turns up,
         * and then "RALT" and its value are printed on top of each other --
         * which only happens below 1500 ft, so only on an approach, which is
         * the one time nobody has attention to spare for deciphering it. */
        text(h, x, y, size, -1, label);
        text(h, x + text_width(label, size) + size * 0.7f, y, size, -1, value);
    }
}

/* -------------------------------------------------------- on-screen controls
 *
 * Drawn from the Touch struct's own rectangles, so the thing under the finger
 * and the thing on the screen cannot drift apart: there is one layout, in
 * touch.c, and this only renders it.
 *
 * Everything here is geometry, never colour -- a pressed button grows a second
 * inset outline rather than lighting up -- because the whole overlay goes down
 * in a single draw with one uniform, and because a fill would put a bright
 * rectangle over the sky exactly where the aeroplane is.
 */
static void touch_button(Hud *h, const TouchRect *r, int down)
{
    box(h, r->cx, r->cy, r->hw, r->hh);
    if (down) box(h, r->cx, r->cy, r->hw - 0.014f, r->hh - 0.014f);
    /* Label at a bit over half the box height.  Filling the box with the word
     * makes a row of them read as a wall of text rather than as controls. */
    float size = r->hh * 0.62f;
    text(h, r->cx, r->cy - size * 0.5f, size, 0, r->label);
}

static void touch_overlay(Hud *h, const Touch *t)
{
    clip_off(h);

    for (int b = 0; b < TB_COUNT; ++b)
        touch_button(h, &t->btn[b], (t->held >> b) & 1u);

    /* ---- throttle.  The military stop at 77 per cent is where the
     * afterburner lights, and it is the one position on the lever worth being
     * able to find without reading a number, so it gets a full-height tick and
     * the burner range beyond it gets hatched. */
    {
        const TouchRect *r = &t->throttle;
        float x0 = r->cx - r->hw, x1 = r->cx + r->hw;
        box(h, r->cx, r->cy, r->hw, r->hh);

        float xmil = x0 + (x1 - x0) * 0.77f;
        line(h, xmil, r->cy - r->hh, xmil, r->cy + r->hh);
        for (int i = 0; i < 5; ++i) {
            float xx = xmil + (x1 - xmil) * (i + 0.5f) / 5.0f;
            line(h, xx, r->cy - r->hh, xx - 0.030f, r->cy + r->hh);
        }
        for (int i = 1; i < 4; ++i) {
            float xx = x0 + (xmil - x0) * i / 4.0f;
            line(h, xx, r->cy - r->hh, xx, r->cy - r->hh * 0.35f);
        }

        float xk = x0 + (x1 - x0) * t->throttle_val;
        line(h, xk, r->cy - r->hh * 1.7f, xk, r->cy + r->hh * 1.7f);
        line(h, xk, r->cy + r->hh * 1.7f, xk - 0.028f, r->cy + r->hh * 0.8f);
        line(h, xk, r->cy + r->hh * 1.7f, xk + 0.028f, r->cy + r->hh * 0.8f);
        line(h, xk, r->cy - r->hh * 1.7f, xk - 0.028f, r->cy - r->hh * 0.8f);
        line(h, xk, r->cy - r->hh * 1.7f, xk + 0.028f, r->cy - r->hh * 0.8f);

        /* Label outboard of the bar, level with it, matching RUD below -- and
         * NOT above it, where the HUD's left column ends up on an approach. */
        char buf[24];
        snprintf(buf, sizeof buf, "THR %d",
                 (int)(t->throttle_val * 100.0f + 0.5f));
        text(h, x1 + 0.028f, r->cy - 0.016f, 0.032f, -1, buf);
    }

    /* ---- rudder */
    {
        const TouchRect *r = &t->rudder;
        box(h, r->cx, r->cy, r->hw, r->hh);
        line(h, r->cx, r->cy - r->hh, r->cx, r->cy + r->hh);
        float xk = r->cx + t->rudder_val * r->hw;
        line(h, xk, r->cy - r->hh, xk, r->cy + r->hh);
        line(h, xk, r->cy + r->hh, xk - 0.026f, r->cy + r->hh - 0.038f);
        line(h, xk, r->cy + r->hh, xk + 0.026f, r->cy + r->hh - 0.038f);
        text(h, r->cx + r->hw + 0.028f, r->cy - 0.016f, 0.032f, -1, "RUD");
    }

    /* ---- the stick itself.  When nothing is touching it, a faint ring sits
     * at the home position purely to say "put your thumb here"; the moment a
     * thumb lands the ring moves to wherever that was, because the anchor is
     * where the finger is, not where the drawing used to be. */
    {
        float cx = t->stick_active ? t->stick_ax : t->stick_home_x;
        float cy = t->stick_active ? t->stick_ay : t->stick_home_y;
        float rr = TOUCH_STICK_TRAVEL;

        if (t->stick_active) {
            circle(h, cx, cy, rr, 28);
            line(h, cx - 0.032f, cy, cx + 0.032f, cy);
            line(h, cx, cy - 0.032f, cx, cy + 0.032f);
            /* The sign appears here as well as in touch.c, and that is not a
             * double application: touch.c turns finger travel into a pitch
             * COMMAND, this turns the command back into a position, and the
             * knob has to stay under the thumb whichever way round the
             * convention is set. */
            float kx = cx + t->stick_x * rr;
            float ky = cy + t->stick_y * rr * TOUCH_PITCH_SIGN;
            circle(h, kx, ky, 0.042f, 12);
            line(h, cx, cy, kx, ky);
        } else {
            /* Dashed, so the resting ring reads as a hint rather than as a
             * control that is doing something. */
            for (int i = 0; i < 28; i += 2) {
                float a0 = 6.2831853f * i / 28.0f, a1 = 6.2831853f * (i + 1) / 28.0f;
                line(h, cx + rr*cosf(a0), cy + rr*sinf(a0),
                        cx + rr*cosf(a1), cy + rr*sinf(a1));
            }
            text(h, cx, cy - 0.019f, 0.038f, 0, "STICK");
        }
    }
}

/* ------------------------------------------------------------------ setup */

int hud_init(Hud *h)
{
    memset(h, 0, sizeof *h);
    h->prog = shader_build("hud", VS, FS);
    if (!h->prog) return 0;
    glGenVertexArrays(1, &h->vao);
    glBindVertexArray(h->vao);
    glGenBuffers(1, &h->vbo);
    glBindBuffer(GL_ARRAY_BUFFER, h->vbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2*sizeof(float), (void*)0);
    glBindVertexArray(0);
    return 1;
}

void hud_free(Hud *h)
{
    glDeleteProgram(h->prog);
    glDeleteVertexArrays(1, &h->vao);
    glDeleteBuffers(1, &h->vbo);
    free(h->verts);
    memset(h, 0, sizeof *h);
}

/* --------------------------------------------------------------- assembly */

/* Layout, in HUD units: y runs -1..1 and x runs -aspect..aspect.
 *
 * Everything that scrolls lives inside a clip box, and everything that does
 * not is pinned to a column at the screen edge.  Nothing is placed by eye. */
#define LADDER_CX0  (-0.46f)
#define LADDER_CX1  ( 0.46f)
#define LADDER_CY0  (-0.58f)
#define LADDER_CY1  ( 0.62f)
#define TAPE_HALF    0.30f     /* vertical half-height of the moving tapes */

void hud_draw(Hud *h, const Aircraft *ac, const HudInfo *hi)
{
    h->nvert = 0;
    h->aspect = hi->aspect;
    h->scale = 1.0f / tanf(hi->fov_y * 0.5f);
    const float S = h->scale;
    const float A = hi->aspect;
    const float TAPE_X = A * 0.60f;      /* speed and altitude tapes  */
    const float COL_X  = A * 0.94f;      /* fixed data columns        */
    clip_off(h);

    double roll, pitch, yaw;
    quat_to_euler(ac->s.att, &roll, &pitch, &yaw);
    float bank = (float)roll;
    char buf[64];

    /* ---------------- flight path marker, inside the ladder box */
    float fpm_x = 0.0f, fpm_y = 0.0f;
    {
        float a = (float)(ac->alpha_deg * DEG_TO_RAD);
        float b = (float)(ac->beta_deg * DEG_TO_RAD);
        fpm_x = tanf(b) * S;
        fpm_y = -tanf(a) * S;
        if (fpm_x >  0.38f) fpm_x =  0.38f;
        if (fpm_x < -0.38f) fpm_x = -0.38f;
        if (fpm_y >  0.50f) fpm_y =  0.50f;
        if (fpm_y < -0.50f) fpm_y = -0.50f;

        float r = 0.026f;
        circle(h, fpm_x, fpm_y, r, 14);
        line(h, fpm_x - r, fpm_y, fpm_x - r*2.2f, fpm_y);
        line(h, fpm_x + r, fpm_y, fpm_x + r*2.2f, fpm_y);
        line(h, fpm_x, fpm_y + r, fpm_x, fpm_y + r*1.8f);
    }

    /* ---------------- pitch ladder */
    clip_set(h, LADDER_CX0, LADDER_CY0, LADDER_CX1, LADDER_CY1);
    for (int deg = -90; deg <= 90; deg += 5) {
        int major = (deg % 10 == 0);
        /* Beyond thirty degrees only the tens are drawn.  Every five all the
         * way to the vertical turns the middle of the display into a grid. */
        if (!major && abs(deg) > 30) continue;

        float dtheta = (float)(deg * DEG_TO_RAD) - (float)pitch;
        float y = -dtheta * S;
        if (fabsf(y) > 1.2f) continue;

        float gap = 0.055f;
        float len = (deg == 0) ? 0.40f : (major ? 0.19f : 0.11f);
        float rot = -bank;

        if (deg == 0) {
            line_rot(h, fpm_x, fpm_y, rot, -len, y, -gap, y);
            line_rot(h, fpm_x, fpm_y, rot,  gap, y,  len, y);
            /* Horizon gets end caps so it reads as the horizon and not as
             * just another rung. */
            line_rot(h, fpm_x, fpm_y, rot, -len, y, -len, y - 0.022f);
            line_rot(h, fpm_x, fpm_y, rot,  len, y,  len, y - 0.022f);
            continue;
        }

        float tick = deg < 0 ? 0.028f : -0.028f;
        if (deg > 0) {
            line_rot(h, fpm_x, fpm_y, rot, -len, y, -gap, y);
            line_rot(h, fpm_x, fpm_y, rot,  gap, y,  len, y);
        } else {
            /* Dashed below the horizon: the one glance that tells you which
             * way is up when the ladder is the only thing visible. */
            for (int k = 0; k < 3; ++k) {
                float a0 = gap + (len-gap) * k / 3.0f;
                float a1 = gap + (len-gap) * (k + 0.60f) / 3.0f;
                line_rot(h, fpm_x, fpm_y, rot, -a1, y, -a0, y);
                line_rot(h, fpm_x, fpm_y, rot,  a0, y,  a1, y);
            }
        }
        line_rot(h, fpm_x, fpm_y, rot, -len, y, -len, y - tick);
        line_rot(h, fpm_x, fpm_y, rot,  len, y,  len, y - tick);

        if (major && !hi->declutter) {
            snprintf(buf, sizeof buf, "%d", abs(deg));
            float tw = text_width(buf, 0.036f);
            float c = cosf(rot), s = sinf(rot);
            float lx = -len - 0.018f - tw, ly = y - 0.018f;
            text(h, fpm_x + lx*c - ly*s, fpm_y + lx*s + ly*c, 0.036f, -1, buf);
        }
    }
    clip_off(h);

    /* ---------------- boresight, fixed to the airframe */
    line(h, -0.040f, 0.0f, -0.014f, 0.0f);
    line(h,  0.014f, 0.0f,  0.040f, 0.0f);
    line(h,  0.0f, -0.014f,  0.0f, -0.034f);

    /* ---------------- bank scale */
    if (!hi->declutter) {
        float r = 0.72f;
        const int marks[] = {-60,-45,-30,-20,-10,0,10,20,30,45,60};
        for (unsigned i = 0; i < sizeof marks/sizeof marks[0]; ++i) {
            float a = 1.5707963f + (float)(marks[i] * DEG_TO_RAD);
            float l = (marks[i] % 30 == 0) ? 0.040f : 0.024f;
            line(h, r*cosf(a), r*sinf(a), (r+l)*cosf(a), (r+l)*sinf(a));
        }
        float a = 1.5707963f - bank;
        float px = r*cosf(a), py = r*sinf(a);
        float d = 0.028f;
        line(h, px, py, px - d*cosf(a - 0.45f), py - d*sinf(a - 0.45f));
        line(h, px, py, px - d*cosf(a + 0.45f), py - d*sinf(a + 0.45f));
    }

    /* ---------------- airspeed tape, left */
    {
        float bx = -TAPE_X;
        int kcas = (int)lrint(ac->cas / KT_TO_MS);
        if (!hi->declutter) {
            clip_set(h, bx - 0.30f, -TAPE_HALF, bx - 0.055f, TAPE_HALF);
            for (int v = ((kcas - 60) / 10) * 10; v <= kcas + 60; v += 10) {
                if (v < 0) continue;
                float y = (float)(v - kcas) * 0.0048f;
                float len = (v % 50 == 0) ? 0.040f : 0.022f;
                line(h, bx - 0.062f - len, y, bx - 0.062f, y);
                if (v % 50 == 0) {
                    snprintf(buf, sizeof buf, "%d", v);
                    text(h, bx - 0.112f, y - 0.017f, 0.034f, 1, buf);
                }
            }
            clip_off(h);
        }
        snprintf(buf, sizeof buf, "%d", kcas);
        box(h, bx + 0.075f, 0.0f, 0.115f, 0.043f);
        text(h, bx + 0.175f, -0.026f, 0.052f, 1, buf);
        text(h, bx + 0.075f, TAPE_HALF + 0.03f, 0.032f, 0, "KCAS");
    }

    /* ---------------- altitude tape, right */
    {
        float bx = TAPE_X;
        int ft = (int)lrint(ac->alt * M_TO_FT);
        if (!hi->declutter) {
            clip_set(h, bx + 0.055f, -TAPE_HALF, bx + 0.32f, TAPE_HALF);
            for (int a = ((ft - 2500) / 500) * 500; a <= ft + 2500; a += 500) {
                if (a < 0) continue;
                float y = (float)(a - ft) * 0.00011f;
                float len = (a % 1000 == 0) ? 0.040f : 0.022f;
                line(h, bx + 0.062f, y, bx + 0.062f + len, y);
                if (a % 1000 == 0) {
                    snprintf(buf, sizeof buf, "%dK", a / 1000);
                    text(h, bx + 0.112f, y - 0.017f, 0.034f, -1, buf);
                }
            }
            clip_off(h);
        }
        snprintf(buf, sizeof buf, "%d", ft);
        box(h, bx - 0.085f, 0.0f, 0.130f, 0.043f);
        text(h, bx + 0.035f, -0.026f, 0.052f, 1, buf);
        text(h, bx - 0.085f, TAPE_HALF + 0.03f, 0.032f, 0, "ALT FT");

        /* Vertical speed as a bar beside the box: a number you have to read
         * is useless in the flare, a bar you can see the length of is not. */
        V3 vned = quat_rot_body2ref(ac->s.att, ac->s.vel);
        double fpm = -vned.z * M_TO_FT * 60.0;
        float bar = (float)(fpm / 6000.0);
        if (bar >  1.0f) bar =  1.0f;
        if (bar < -1.0f) bar = -1.0f;
        float vx = bx + 0.075f;
        line(h, vx, -0.22f, vx, 0.22f);
        line(h, vx - 0.020f, bar * 0.22f, vx + 0.020f, bar * 0.22f);
    }

    /* ---------------- heading tape */
    {
        float ty = 0.86f;
        float hdg = (float)(yaw * RAD_TO_DEG);
        while (hdg < 0.0f) hdg += 360.0f;
        while (hdg >= 360.0f) hdg -= 360.0f;
        if (!hi->declutter) {
            clip_set(h, -0.46f, ty - 0.10f, 0.46f, ty + 0.02f);
            for (int d = -60; d <= 60; d += 5) {
                int mark = ((int)lrintf(hdg / 5.0f) * 5 + d + 720) % 360;
                float x = (float)(d - (hdg - lrintf(hdg / 5.0f) * 5.0f)) * 0.0100f;
                float len = (mark % 10 == 0) ? 0.030f : 0.017f;
                line(h, x, ty, x, ty - len);
                if (mark % 10 == 0) {
                    if      (mark == 0)   snprintf(buf, sizeof buf, "N");
                    else if (mark == 90)  snprintf(buf, sizeof buf, "E");
                    else if (mark == 180) snprintf(buf, sizeof buf, "S");
                    else if (mark == 270) snprintf(buf, sizeof buf, "W");
                    else snprintf(buf, sizeof buf, "%02d", mark / 10);
                    text(h, x, ty - 0.072f, 0.032f, 0, buf);
                }
            }
            clip_off(h);
        }
        snprintf(buf, sizeof buf, "%03d", (int)lrintf(hdg));
        box(h, 0.0f, ty + 0.055f, 0.070f, 0.034f);
        text(h, 0.0f, ty + 0.039f, 0.042f, 0, buf);
    }

    /* ---------------- left column: what the aircraft is doing */
    {
        float x = -COL_X, y = -0.30f;
        const float dy = 0.072f, sz = 0.040f;
        snprintf(buf, sizeof buf, "%.2f", ac->mach);  row(h, x, y, sz, -1, "M",   buf); y -= dy;
        snprintf(buf, sizeof buf, "%.1f", ac->nz);    row(h, x, y, sz, -1, "G",   buf); y -= dy;
        /* Angle of attack is meaningless below taxi speed -- the relative
         * wind is just whatever the gust happens to be doing -- and a wildly
         * swinging number sitting on the panel reads as a fault. */
        if (ac->vtrue > 25.0) snprintf(buf, sizeof buf, "%.1f", ac->alpha_deg);
        else                  snprintf(buf, sizeof buf, "---");
        row(h, x, y, sz, -1, "AOA", buf); y -= dy;
        snprintf(buf, sizeof buf, "%.0f", ac->vtrue / KT_TO_MS); row(h, x, y, sz, -1, "TAS", buf); y -= dy;
        if (ac->agl < 1500.0 && !ac->wow) {
            snprintf(buf, sizeof buf, "%.0f", ac->agl * M_TO_FT);
            row(h, x, y, sz, -1, "RALT", buf);
        }

        /* g strip, so load factor is legible without reading a number */
        float gx = -COL_X, gw = 0.26f, gy = -0.22f;
        line(h, gx, gy, gx + gw, gy);
        line(h, gx, gy - 0.014f, gx, gy + 0.014f);
        line(h, gx + gw, gy - 0.014f, gx + gw, gy + 0.014f);
        float gn = (float)((ac->nz + 3.0) / 12.0);
        if (gn < 0.0f) gn = 0.0f;
        if (gn > 1.0f) gn = 1.0f;
        line(h, gx + gn * gw, gy - 0.022f, gx + gn * gw, gy + 0.022f);
        float one_g = (float)(4.0 / 12.0);
        line(h, gx + one_g * gw, gy - 0.010f, gx + one_g * gw, gy + 0.010f);
    }

    /* ---------------- right column: configuration */
    {
        float x = COL_X, y = -0.30f;
        const float dy = 0.072f, sz = 0.040f;
        snprintf(buf, sizeof buf, "%.0f", ac->s.power);
        row(h, x, y, sz, 1, "THR", buf); y -= dy;
        snprintf(buf, sizeof buf, "%.0f", ac->s.fuel / 0.45359237);
        row(h, x, y, sz, 1, "FUEL", buf); y -= dy;
        if (ac->s.power > 78.0)      { text(h, x, y, sz, 1, "AFTERBURNER"); y -= dy; }
        /* Speed brake as a filled bar, not a word: what matters on approach is
         * how much of it is out, and whether the blowdown limit has taken part
         * of it back. */
        if (ac->s.sb > 0.01) {
            float bw = 0.20f, by = y + 0.014f;
            box(h, x - bw * 0.5f, by, bw * 0.5f, 0.020f);
            for (int i = 0; i < 6; ++i) {
                float f = (i + 0.5f) / 6.0f;
                if (f <= ac->s.sb)
                    line(h, x - bw + f * bw, by - 0.016f, x - bw + f * bw, by + 0.016f);
            }
            text(h, x - bw - 0.030f, y, sz, 1, "SB");
            y -= dy;
        }
        if (ac->s.gear > 0.98f)      { text(h, x, y, sz, 1, "GEAR DOWN"); y -= dy; }
        else if (ac->s.gear > 0.02f) { text(h, x, y, sz, 1, "GEAR IN TRANSIT"); y -= dy; }
        if (ac->wow)                 { text(h, x, y, sz, 1, "ON GROUND"); y -= dy; }
        if (hi->turb_level > 0) {
            static const char *tn[] = {"", "TURB LIGHT", "TURB MOD", "TURB SEVERE"};
            text(h, x, y, sz, 1, tn[hi->turb_level & 3]); y -= dy;
        }
    }

    /* ---------------- stick position
     *
     * Flying a g-command aeroplane without seeing the stick is guesswork:
     * full deflection is nine g and there is otherwise nothing on screen that
     * says how much of it is being asked for.  The box costs eight lines and
     * turns the whole input problem from blind to readable.
     *
     * Dropped when the on-screen controls are up: they show deflection, rudder
     * and trim at the point the thumb is actually touching, which is strictly
     * better, and this box sits exactly where the touch throttle has to go.
     * There is only one bottom-left corner. */
    if (!hi->touch) {
        float cx = -COL_X + 0.13f, cy = -0.72f, r = 0.115f;
        box(h, cx, cy, r, r);
        line(h, cx - 0.022f, cy, cx + 0.022f, cy);
        line(h, cx, cy - 0.022f, cx, cy + 0.022f);
        float px = cx + (float)hi->stick_roll * (r - 0.012f);
        float py = cy + (float)hi->stick_pitch * (r - 0.012f);
        circle(h, px, py, 0.016f, 8);
        /* rudder, as a slider under the box */
        line(h, cx - r, cy - r - 0.045f, cx + r, cy - r - 0.045f);
        float rx = cx + (float)hi->stick_yaw * (r - 0.008f);
        line(h, rx, cy - r - 0.062f, rx, cy - r - 0.028f);
        /* trim, as a tick on the left edge */
        if (fabs(hi->stick_trim) > 1e-4) {
            float ty = cy + (float)hi->stick_trim * (r - 0.012f);
            line(h, cx - r - 0.030f, ty, cx - r - 0.006f, ty);
        }
        /* Beside the box, not above it: the left data column grows downward as
         * more of it becomes relevant, and RALT -- which only appears below
         * 1500 ft, so only on an approach -- landed exactly on top of this. */
        static const char *sn[] = {"KEYS", "MOUSE", "PAD"};
        text(h, cx + r + 0.022f, cy + r - 0.030f, 0.030f, -1, sn[hi->stick_source % 3]);
    }

    /* ---------------- landing aids, gear down
     *
     * Landing an F-16 off a bare horizon and an airspeed tape is guesswork,
     * and it is guesswork the real aeroplane does not ask of anybody: it has
     * an angle-of-attack bracket, an instrument approach, and an airfield with
     * approach lighting.  None of that is an assist -- it is the equipment
     * the aircraft is landed with, and leaving it out does not make the
     * simulator harder in an interesting way, it just withholds the
     * instruments.
     *
     * Two things are drawn here.  The AOA bracket, because the F-16 is flown
     * on AOA on final and not on speed -- 11 degrees regardless of weight,
     * since AOA has the weight already folded into it.  And an ILS-style
     * deviation pair, because the hard part of a visual circuit in a simulator
     * is not the flare, it is knowing where the runway is and whether the
     * descent will arrive at it.
     */
    if (ac->s.gear > 0.5 && !ac->wow && ac->crashed == CRASH_NONE) {
        /* ---- AOA bracket, immediately left of the flight path marker.
         * The bracket marks the on-speed band; the caret is where the
         * aircraft actually is.  Caret inside the bracket is on speed. */
        float bx = fpm_x - 0.115f, scale = 0.020f;   /* HUD units per degree */
        float lo = (float)(F16_AOA_ONSPEED - F16_AOA_BAND);
        float hi = (float)(F16_AOA_ONSPEED + F16_AOA_BAND);
        /* AOA grows DOWNWARD on the bracket, which agrees with the flight path
         * marker: more alpha at a given attitude is a lower flight path. */
        float y_lo = fpm_y - (lo - (float)F16_AOA_ONSPEED) * scale;
        float y_hi = fpm_y - (hi - (float)F16_AOA_ONSPEED) * scale;
        float spine = bx - 0.034f, arm = bx - 0.012f;
        line(h, spine, y_lo, arm, y_lo);
        line(h, spine, y_hi, arm, y_hi);
        line(h, spine, y_lo, spine, y_hi);

        float a = (float)ac->alpha_deg;
        float y_a = fpm_y - (a - (float)F16_AOA_ONSPEED) * scale;
        /* Park the index at the end of its travel rather than letting it wander
         * off into the airspeed tape. */
        if (y_a > fpm_y + 0.20f) y_a = fpm_y + 0.20f;
        if (y_a < fpm_y - 0.20f) y_a = fpm_y - 0.20f;

        /* The index sits OUTSIDE the bracket and slides past it.  Drawing it
         * inside means the two overlap when it matters most -- on speed -- and
         * the pair reads as one meaningless glyph rather than as a pointer
         * against a scale. */
        float ix = bx + 0.004f;
        line(h, ix, y_a, ix + 0.021f, y_a + 0.014f);
        line(h, ix, y_a, ix + 0.021f, y_a - 0.014f);
        line(h, ix + 0.021f, y_a + 0.014f, ix + 0.021f, y_a - 0.014f);
        if (fabs(ac->alpha_deg - F16_AOA_ONSPEED) <= F16_AOA_BAND) {
            /* Closing the gap to the bracket is the on-speed cue: it is
             * visible without having to compare three marks by eye. */
            line(h, arm, y_a, ix, y_a);
        }

        /* ---- instrument approach.  The runway runs north-south through the
         * origin, so the end being flown to is simply the near one. */
        double sgn   = (ac->s.pos.x < 0.0) ? 1.0 : -1.0;
        double thr_x = -sgn * RUNWAY_HALF_LENGTH;
        double along = (thr_x - ac->s.pos.x) * sgn;   /* m short of the threshold */
        double lateral = ac->s.pos.y * sgn;           /* m right of the centreline */

        if (along > 150.0 && along < 30000.0) {
            /* Deviations as angles, which is what an ILS actually presents and
             * what makes the needle tighten up as the runway gets closer. */
            double want = (along + APPROACH_AIM_M)
                        * tan(APPROACH_GLIDE_DEG * DEG_TO_RAD);
            double gs_dev = atan2(ac->alt - want, along) * RAD_TO_DEG;
            double loc_dev = atan2(lateral, along) * RAD_TO_DEG;

            /* Full scale: 0.7 deg vertical and 2.5 deg lateral, the ICAO
             * numbers.  They are deliberately different -- being a degree off
             * the glide path matters far more than a degree off the
             * centreline, and equal scales would hide that. */
            float gs = (float)(gs_dev / 0.7);
            float lc = (float)(loc_dev / 2.5);
            if (gs >  1.0f) gs =  1.0f;
            if (gs < -1.0f) gs = -1.0f;
            if (lc >  1.0f) lc =  1.0f;
            if (lc < -1.0f) lc = -1.0f;

            /* Glide path scale, just inboard of the altitude tape. */
            float gx = TAPE_X - 0.30f;
            for (int i = -2; i <= 2; ++i) {
                float y = i * 0.075f;
                if (i == 0) line(h, gx - 0.030f, y, gx + 0.030f, y);
                else circle(h, gx, y, 0.008f, 6);
            }
            float dy = -gs * 0.15f;      /* high on the path -> pointer low */
            line(h, gx - 0.026f, dy, gx, dy + 0.020f);
            line(h, gx, dy + 0.020f, gx + 0.026f, dy);
            line(h, gx + 0.026f, dy, gx, dy - 0.020f);
            line(h, gx, dy - 0.020f, gx - 0.026f, dy);

            /* Centreline scale, under the ladder. */
            float ly = -0.66f;
            for (int i = -2; i <= 2; ++i) {
                float x = i * 0.075f;
                if (i == 0) line(h, x, ly - 0.030f, x, ly + 0.030f);
                else circle(h, x, ly, 0.008f, 6);
            }
            float dx = lc * 0.15f;
            line(h, dx - 0.020f, ly, dx, ly + 0.026f);
            line(h, dx, ly + 0.026f, dx + 0.020f, ly);
            line(h, dx + 0.020f, ly, dx, ly - 0.026f);
            line(h, dx, ly - 0.026f, dx - 0.020f, ly);

            /* Distance to run, in nautical miles like everything else here. */
            snprintf(buf, sizeof buf, "%.1f", along / 1852.0);
            row(h, COL_X, -0.66f, 0.040f, 1, "DME", buf);
        }
    }

    /* ---------------- moving map symbology
     *
     * The chart underneath is drawn by navmap.c; everything here is the part
     * that has to know where things are.  North-up: a track-up map rotates
     * under you exactly when you are turning, which is the one moment you need
     * to read it.
     *
     * Positions go through map_xy(): north is up the panel, east is right. */
    if (hi->map_range > 0.0f) {
        const float mcx = NAVMAP_CX, mcy = NAVMAP_CY, mh = NAVMAP_HALF;
        const float sc = mh / hi->map_range;     /* HUD units per metre */
        double an = ac->s.pos.x, ae = ac->s.pos.y;

        /* Everything inside the panel, clipped hard: a runway drawn from ten
         * kilometres off the edge would otherwise be a line across the HUD. */
        clip_set(h, mcx - mh, mcy - mh, mcx + mh, mcy + mh);

        #define MAPX(e) (mcx + (float)(((e) - ae) * sc))
        #define MAPY(n) (mcy + (float)(((n) - an) * sc))

        /* Runway, at its true size and place. */
        {
            /* True position, but NOT true size.  A 46 m runway at the 27 nm
             * range is a third of a pixel wide, and drawn honestly it vanishes
             * into the dashes of its own extended centreline -- so the symbol
             * has a floor, the way an aerodrome symbol on a paper chart does.
             * The floor is on the width and on the length independently, so
             * the thing stays recognisably a runway rather than becoming a
             * square blob at long range. */
            float cx0 = MAPX(0.0);
            float half_w = (float)(RUNWAY_HALF_WIDTH * sc);
            float half_l = (float)(RUNWAY_HALF_LENGTH * sc);
            if (half_w < 0.007f) half_w = 0.007f;
            if (half_l < 0.022f) half_l = 0.022f;
            float ry0 = MAPY(0.0) - half_l, ry1 = MAPY(0.0) + half_l;
            float rx0 = cx0 - half_w, rx1 = cx0 + half_w;
            line(h, rx0, ry0, rx1, ry0);
            line(h, rx1, ry0, rx1, ry1);
            line(h, rx1, ry1, rx0, ry1);
            line(h, rx0, ry1, rx0, ry0);
            /* A tick across each threshold so which end is which is readable
             * even when the rectangle is at its minimum size. */
            line(h, rx0 - 0.010f, ry0, rx1 + 0.010f, ry0);
            line(h, rx0 - 0.010f, ry1, rx1 + 0.010f, ry1);
            /* Extended centrelines, dashed, ten kilometres off each end --
             * this is the line you are trying to get onto. */
            for (int k = 0; k < 10; ++k) {
                double a0 = RUNWAY_HALF_LENGTH + k * 1000.0 + 150.0;
                double a1 = a0 + 550.0;
                line(h, MAPX(0.0), MAPY( a0), MAPX(0.0), MAPY( a1));
                line(h, MAPX(0.0), MAPY(-a0), MAPX(0.0), MAPY(-a1));
            }
        }

        /* Range rings at a half and the full range, and a scale label. */
        circle(h, mcx, mcy, mh * 0.5f, 24);
        clip_off(h);
        box(h, mcx, mcy, mh, mh);
        snprintf(buf, sizeof buf, "%.0f", hi->map_range / 1852.0);
        text(h, mcx + mh - 0.010f, mcy - mh + 0.012f, 0.030f, 1, buf);
        text(h, mcx - mh + 0.010f, mcy + mh - 0.040f, 0.030f, -1, "N");
        line(h, mcx - mh + 0.030f, mcy + mh - 0.014f,
                mcx - mh + 0.030f, mcy + mh - 0.052f);
        line(h, mcx - mh + 0.030f, mcy + mh - 0.014f,
                mcx - mh + 0.022f, mcy + mh - 0.030f);
        line(h, mcx - mh + 0.030f, mcy + mh - 0.014f,
                mcx - mh + 0.038f, mcy + mh - 0.030f);

        /* Bandits, so the map is a tactical picture and not just terrain. */
        if (hi->combat && hi->combat->active) {
            for (int i = 0; i < hi->combat->nbandit; ++i) {
                if (!hi->combat->bandit[i].alive) continue;
                V3 bp = hi->combat->bandit[i].ac.s.pos;
                float bx = MAPX(bp.y), by = MAPY(bp.x);
                line(h, bx - 0.016f, by, bx, by + 0.016f);
                line(h, bx, by + 0.016f, bx + 0.016f, by);
                line(h, bx + 0.016f, by, bx, by - 0.016f);
                line(h, bx, by - 0.016f, bx - 0.016f, by);
            }
            for (int i = 0; i < MAX_MISSILES; ++i) {
                const Missile *m = &hi->combat->missile[i];
                if (!m->live) continue;
                float mx = MAPX(m->pos.y), my = MAPY(m->pos.x);
                line(h, mx - 0.008f, my - 0.008f, mx + 0.008f, my + 0.008f);
                line(h, mx - 0.008f, my + 0.008f, mx + 0.008f, my - 0.008f);
            }
        }

        /* The aircraft, at the centre, pointing where it is pointing. */
        {
            float t = (float)yaw;    /* heading, clockwise from north */
            float c = cosf(t), s = sinf(t);
            /* Body-frame outline in HUD units: nose, wings, tail. */
            const float pts[][4] = {
                { 0.000f,  0.026f,  0.000f, -0.020f},   /* fuselage */
                {-0.018f, -0.008f,  0.000f,  0.010f},   /* left wing */
                { 0.018f, -0.008f,  0.000f,  0.010f},   /* right wing */
                {-0.010f, -0.020f,  0.010f, -0.020f},   /* tailplane */
            };
            for (unsigned i = 0; i < sizeof pts / sizeof pts[0]; ++i) {
                /* Rotating by the heading: north is +y, east is +x, and a
                 * heading of zero must point up the panel. */
                float ax = pts[i][0] * c + pts[i][1] * s;
                float ay = -pts[i][0] * s + pts[i][1] * c;
                float bx = pts[i][2] * c + pts[i][3] * s;
                float by = -pts[i][2] * s + pts[i][3] * c;
                line(h, mcx + ax, mcy + ay, mcx + bx, mcy + by);
            }
        }

        /* Bearing and distance to the field, under the panel. */
        {
            double dn = -an, de = -ae;
            double dist = sqrt(dn*dn + de*de);
            double brg = atan2(de, dn) * RAD_TO_DEG;
            if (brg < 0.0) brg += 360.0;
            snprintf(buf, sizeof buf, "%03d/%.1f", (int)lrint(brg), dist / 1852.0);
            /* Inside the panel, like the legend on an MFD.  Below it would sit
             * on the bottom edge of the screen and get clipped. */
            text(h, mcx - mh + 0.010f, mcy - mh + 0.012f, 0.030f, -1, buf);
        }
        #undef MAPX
        #undef MAPY
    }

    /* ---------------- combat symbology */
    if (hi->combat && hi->combat->active) {
        const Combat *cb = hi->combat;
        int blink = fmod(hi->sim_time, 0.62) < 0.40;

        /* Target designator.  A box on the bandit, sized by range so it shrinks
         * as the fight opens out -- the size is the range cue that a fixed box
         * throws away. */
        if (hi->tgt_on_screen && cb->target >= 0) {
            float k = (float)(1200.0 / fmax(cb->tgt_range, 200.0));
            float hw = 0.020f + 0.055f * (k > 1.0f ? 1.0f : k);
            /* Corner ticks rather than a closed box: it has to frame the
             * aircraft without hiding it.  SHORT ticks while the seeker is
             * still settling, LONG ones once it has locked -- the difference
             * between "I can see something there" and "the missile will go
             * where I point it" has to be readable without reading. */
            float c = hw * (cb->locked ? 0.85f : 0.32f);
            float x = hi->tgt_x, y = hi->tgt_y;
            line(h, x-hw, y-hw, x-hw+c, y-hw);  line(h, x-hw, y-hw, x-hw, y-hw+c);
            line(h, x+hw, y-hw, x+hw-c, y-hw);  line(h, x+hw, y-hw, x+hw, y-hw+c);
            line(h, x+hw, y+hw, x+hw-c, y+hw);  line(h, x+hw, y+hw, x+hw, y+hw-c);
            line(h, x-hw, y+hw, x-hw+c, y+hw);  line(h, x-hw, y+hw, x-hw, y+hw-c);
            /* A designated target keeps its box when it is not the nearest, so
             * it needs to say so. */
            if (cb->designated >= 0)
                text(h, x - hw, y + hw + 0.026f, 0.028f, -1, "TGT");

            /* Range and closure alongside the box, where the eye already is. */
            snprintf(buf, sizeof buf, "%.1f", cb->tgt_range / 1852.0);
            text(h, x + hw + 0.014f, y + 0.006f, 0.032f, -1, buf);
            snprintf(buf, sizeof buf, "%+.0f", cb->tgt_closure);
            text(h, x + hw + 0.014f, y - 0.036f, 0.030f, -1, buf);
        }

        /* Gun pipper.  Only inside gun range: a lead point four miles away is
         * a lie about a weapon that cannot reach. */
        if (hi->pip_on_screen && cb->tgt_range < 2500.0) {
            circle(h, hi->pip_x, hi->pip_y, 0.020f, 12);
            line(h, hi->pip_x - 0.030f, hi->pip_y, hi->pip_x - 0.020f, hi->pip_y);
            line(h, hi->pip_x + 0.020f, hi->pip_y, hi->pip_x + 0.030f, hi->pip_y);
            line(h, hi->pip_x, hi->pip_y - 0.030f, hi->pip_x, hi->pip_y - 0.020f);
        }

        /* ---- the dynamic launch zone.
         *
         * A vertical scale with the whole envelope on it and a caret at the
         * present range: Rmax at the top, the no-escape range as a filled
         * band below it, Rmin at the bottom.  This is the instrument the shot
         * is actually aimed with -- a SHOOT light tells you a shot is legal,
         * and this tells you whether it is a good one. */
        if (cb->target >= 0 && cb->dlz.rmax > cb->dlz.rmin) {
            float bx = -TAPE_X + 0.30f;
            float y0 = -0.26f, y1 = 0.26f;
            double top = cb->dlz.rmax * 1.12;
            /* Range to panel height.  Zero at the bottom, `top` at the top. */
            #define DLZY(rr) (y0 + (float)((rr) / top) * (y1 - y0))
            line(h, bx, y0, bx, y1);
            line(h, bx - 0.020f, y1, bx + 0.020f, y1);
            line(h, bx - 0.020f, y0, bx + 0.020f, y0);

            float ymax = DLZY(cb->dlz.rmax);
            float ymin = DLZY(cb->dlz.rmin);
            float yne  = DLZY(cb->dlz.rne);
            line(h, bx - 0.026f, ymax, bx + 0.026f, ymax);
            line(h, bx - 0.026f, ymin, bx + 0.026f, ymin);
            /* The no-escape band, hatched so it reads as a region rather than
             * as one more tick. */
            for (int k = 0; k < 6; ++k) {
                float yy = ymin + (yne - ymin) * ((k + 0.5f) / 6.0f);
                line(h, bx + 0.008f, yy, bx + 0.024f, yy);
            }
            text(h, bx - 0.032f, ymax - 0.014f, 0.028f, 1, "MAX");
            text(h, bx - 0.032f, yne - 0.014f, 0.028f, 1, "NE");

            /* The caret: where the target is on that scale. */
            double rr = cb->dlz.range;
            float yc = DLZY(rr < top ? rr : top);
            line(h, bx + 0.006f, yc, bx + 0.034f, yc + 0.018f);
            line(h, bx + 0.006f, yc, bx + 0.034f, yc - 0.018f);
            line(h, bx + 0.034f, yc + 0.018f, bx + 0.034f, yc - 0.018f);

            /* Time of flight, which is how long you have to keep supporting
             * the shot before it is somebody else's problem. */
            if (cb->dlz.in_zone && cb->dlz.tof > 0.0) {
                snprintf(buf, sizeof buf, "%.0f", cb->dlz.tof);
                text(h, bx, y1 + 0.030f, 0.032f, 0, buf);
            }
            text(h, bx, y0 - 0.048f, 0.028f, 0,
                 cb->locked ? (cb->dlz.no_escape ? "NO ESCAPE" : "LOCK") : "SEEK");
            #undef DLZY
        }

        /* Stores, top left.  Under the data column is where they went first
         * and that is where the stick box already is -- the left column grows
         * downward as more of it becomes relevant, so anything parked below it
         * is parked on top of something else eventually. */
        {
            float x = -COL_X, y = 0.76f;
            snprintf(buf, sizeof buf, "%d", cb->player_missiles);
            row(h, x, y, 0.040f, -1, "AIM9", buf); y -= 0.068f;
            snprintf(buf, sizeof buf, "%d", cb->player_rounds);
            row(h, x, y, 0.040f, -1, "GUN", buf); y -= 0.068f;
            snprintf(buf, sizeof buf, "%d", cb->player_flares);
            row(h, x, y, 0.040f, -1, "FLARE", buf);
        }
        if (cb->shot_valid && blink)
            text(h, 0.0f, 0.40f, 0.058f, 0, "SHOOT");

        /* The one warning that changes what you do next. */
        if (cb->threat_range < 9000.0 && blink) {
            text(h, 0.0f, -0.40f, 0.062f, 0, "MISSILE");
            /* SECONDS, not range.  A range tells you a missile exists; the
             * time to impact is the number a break and a flare are timed off,
             * and without it the only workable tactic is to panic early. */
            if (cb->threat_tti < 30.0)
                snprintf(buf, sizeof buf, "%.1f SEC", cb->threat_tti);
            else
                snprintf(buf, sizeof buf, "%.1f NM", cb->threat_range / 1852.0);
            text(h, 0.0f, -0.47f, 0.042f, 0, buf);
        }

        if (cb->kills > 0) {
            snprintf(buf, sizeof buf, "%d", cb->kills);
            row(h, COL_X, -0.80f, 0.038f, 1, "KILLS", buf);
        }
    }

    /* ---------------- warnings, centred and below the ladder */
    {
        float y = -0.50f;
        int blink = fmod(hi->sim_time, 0.62) < 0.40;
        if (ac->crashed != CRASH_NONE) {
            box(h, 0.0f, 0.0f, 0.46f, 0.115f);
            text(h, 0.0f, 0.030f, 0.070f, 0, crash_text(ac->crashed));
            if (ac->crashed == CRASH_HARD_LANDING) {
                snprintf(buf, sizeof buf, "SINK %.1f M/S", ac->touchdown_sink);
                text(h, 0.0f, -0.062f, 0.042f, 0, buf);
            } else {
                text(h, 0.0f, -0.062f, 0.042f, 0, "PRESS R TO RESTART");
            }
        } else {
            /* Below taxi speed the relative wind is whatever the gust is
             * doing, so alpha -- and therefore the limiter -- is meaningless.
             * A stationary aeroplane flashing AOA LIMIT reads as a fault. */
            if (ac->fcs_out.limiter_active && blink && ac->vtrue > 25.0) {
                text(h, 0.0f, y, 0.052f, 0, "AOA LIMIT"); y -= 0.075f;
            }
            if (ac->nz > 8.5 && blink) {
                text(h, 0.0f, y, 0.052f, 0, "OVER G"); y -= 0.075f;
            }
            if (ac->s.fuel < 300.0 && blink) {
                text(h, 0.0f, y, 0.052f, 0, "BINGO FUEL"); y -= 0.075f;
            }
            if (!ac->wow && ac->agl < 300.0 && ac->sink_rate > 15.0 && blink) {
                text(h, 0.0f, y, 0.060f, 0, "PULL UP"); y -= 0.075f;
            }
            if (!ac->wow && ac->agl < 150.0 && ac->s.gear < 0.9
                && ac->sink_rate > 1.0 && blink) {
                text(h, 0.0f, y, 0.052f, 0, "GEAR"); y -= 0.075f;
            }
        }
        if (hi->paused) text(h, 0.0f, 0.70f, 0.055f, 0, "PAUSED");
    }

    /* The controls are not symbology and must not read as it -- they go in
     * after everything else so the vertex range past this mark can be drawn
     * in its own, quieter colour. */
    int n_sym = h->nvert;
    if (hi->touch) touch_overlay(h, hi->touch);

    /* ------------------------------------------------------------- draw it */
    if (h->nvert == 0) return;
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glUseProgram(h->prog);
    shader_set_float(h->prog, "u_aspect", hi->aspect);
    glBindVertexArray(h->vao);
    glBindBuffer(GL_ARRAY_BUFFER, h->vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(h->nvert * 2 * sizeof(float)),
                 h->verts, GL_DYNAMIC_DRAW);

    /* Two passes: a dark outline offset by about a pixel, then the symbology
     * itself.  Green-on-bright-concrete is unreadable otherwise, and the core
     * profile caps glLineWidth at 1.0 on this driver so there is no thicker
     * stroke to fall back on.  Costs one extra draw of a few thousand
     * vertices. */
    GLint uoff = glGetUniformLocation(h->prog, "u_offset");
    GLint ucol = glGetUniformLocation(h->prog, "u_color");
    float px = 2.6f / (float)(h->nvert ? 720 : 720);
    glUniform2f(uoff, px * 0.6f, -px);
    glUniform4f(ucol, 0.0f, 0.06f, 0.02f, 0.72f);
    glDrawArrays(GL_LINES, 0, h->nvert);

    glUniform2f(uoff, 0.0f, 0.0f);
    glUniform4f(ucol, 0.45f, 1.0f, 0.58f, 0.97f);
    glDrawArrays(GL_LINES, 0, n_sym);

    /* The on-screen controls in a dimmer grey-white: they sit in the middle
     * of the field of view for the whole flight and there is nothing to read
     * on them, so anything as bright as the symbology would just be something
     * to look past. */
    if (h->nvert > n_sym) {
        glUniform4f(ucol, 0.78f, 0.84f, 0.86f, 0.55f);
        glDrawArrays(GL_LINES, n_sym, h->nvert - n_sym);
    }
    glBindVertexArray(0);
    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
}
