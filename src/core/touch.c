#include "core/touch.h"
#include <string.h>

enum { ROLE_NONE = 0, ROLE_BUTTON, ROLE_THROTTLE, ROLE_RUDDER, ROLE_STICK };

/* The rudder bar is a proportional strip, not a pair of buttons: taxiing and
 * a crosswind landing both need small steady amounts of rudder, and a button
 * can only ask for all of it. */
#define RUDDER_DEADZONE 0.10f

static void set(TouchRect *r, float cx, float cy, float hw, float hh,
                const char *label)
{
    r->cx = cx; r->cy = cy; r->hw = hw; r->hh = hh; r->label = label;
}

static int inside(const TouchRect *r, float x, float y)
{
    float dx = x - r->cx, dy = y - r->cy;
    if (dx < 0) dx = -dx;
    if (dy < 0) dy = -dy;
    return dx <= r->hw && dy <= r->hh;
}

static float clampf(float v, float lo, float hi)
{ return v < lo ? lo : (v > hi ? hi : v); }

void touch_set_aspect(Touch *t, float aspect)
{
    if (aspect < 0.5f) aspect = 0.5f;
    if (t->aspect == aspect) return;
    t->aspect = aspect;

    const float A = aspect;

    /* Two hands holding a tablet put the thumbs in the bottom corners and
     * leave the index fingers over the top edge, so that is where the controls
     * go: flying in the bottom corners, shooting along the top like shoulder
     * triggers, and the things you set once up the right side.
     *
     * The constraint that actually decides this layout is the HUD, not the
     * hands.  Its two data columns already sit at 94 per cent of the way out
     * on both sides and its tapes are just inboard of those, so the side
     * margins are spoken for and there is nowhere to put a full height
     * throttle lever.  What IS free, once the HUD's own stick box comes out --
     * and it comes out, because the on-screen stick shows the same three
     * things better -- is the bottom of the screen and the top corners either
     * side of the heading tape.  Everything below is anchored to an edge, so
     * that an 11 inch panel and a 13 inch one get the same layout rather than
     * one tuned for whichever was measured. */

    /* Four to a side, outboard of the heading tape.  The pitch is set by the
     * NARROWEST panel, not the widest: the tape is a fixed ±0.6 either side of
     * the boresight while the screen edge moves with the aspect, so a 13 inch
     * iPad -- 4:3, the least room -- is the case that has to fit, and a
     * spacing eyeballed on an 11 inch one slides the outermost button under
     * the tape there without looking any different here. */
    const float top = 0.90f, toph = 0.058f, topw = 0.072f, pitch = 0.180f;

    set(&t->btn[TB_PAUSE], -A + 0.095f + 0.0f * pitch, top, topw, toph, "II");
    set(&t->btn[TB_VIEW],  -A + 0.095f + 1.0f * pitch, top, topw, toph, "VIEW");
    set(&t->btn[TB_MAP],   -A + 0.095f + 2.0f * pitch, top, topw, toph, "MAP");
    set(&t->btn[TB_RESET], -A + 0.095f + 3.0f * pitch, top, topw, toph, "RST");

    /* Gun outermost: reaching for the trigger should be the one motion you
     * never have to look for. */
    set(&t->btn[TB_GUN],     A - 0.095f - 0.0f * pitch, top, topw, toph, "GUN");
    set(&t->btn[TB_MISSILE], A - 0.095f - 1.0f * pitch, top, topw, toph, "MSL");
    set(&t->btn[TB_FLARE],   A - 0.095f - 2.0f * pitch, top, topw, toph, "FLR");
    set(&t->btn[TB_TARGET],  A - 0.095f - 3.0f * pitch, top, topw, toph, "TGT");

    /* Right side, in the upper half: the HUD's configuration column and the
     * DME and KILLS readouts own the lower half of that edge. */
    const float col = A - 0.10f, colw = 0.080f, colh = 0.055f;
    set(&t->btn[TB_GEAR],     col, 0.72f, colw, colh, "GEAR");
    set(&t->btn[TB_BRAKE],    col, 0.60f, colw, colh, "BRK");
    set(&t->btn[TB_SB_OPEN],  col, 0.48f, colw, colh, "SB>");
    set(&t->btn[TB_SB_CLOSE], col, 0.36f, colw, colh, "SB<");
    set(&t->btn[TB_FIGHT],    col, 0.24f, colw, colh, "FGT");

    /* Throttle and rudder stack along the bottom left, both horizontal.  A
     * vertical lever would be the familiar shape, but it needs the left margin
     * and the left margin is the HUD's; laid on its side it fits the band the
     * HUD's stick box just vacated, and pushing it forward -- to the right --
     * is still the direction that means more thrust.
     *
     * Dragged, not jumped to: an absolute track means a stray knuckle at the
     * left end of the lever is idle thrust on short final.
     *
     * The band is bounded at both ends by something real.  Below: an iPad with
     * no home button puts the home indicator across the bottom of the screen
     * and reserves an upward swipe from that edge for itself, so a control
     * hard against the bottom is a control that sometimes dismisses the game
     * instead -- nothing goes below y = -0.93.
     *
     * Above: the HUD's left column, not taste.  That
     * column grows downward as more of it becomes relevant and reaches its
     * lowest at RALT, which appears below 1500 ft -- so only on an approach,
     * which is the one time there is no attention spare for deciphering two
     * things drawn on top of each other.  Nothing here goes above y = -0.60.
     *
     * The bars stretch rather than slide: their left end follows the screen
     * edge and their RIGHT end is pinned, so the strip beyond them -- the
     * "THR 77" and "RUD" labels, then the trim keys -- stays put at every
     * aspect ratio.  Fixing the width instead and letting the right end move
     * is what put the throttle's own label on top of the trim keys on a 4:3
     * panel while looking perfectly fine on a 16:10 one.  A wider screen gets
     * a longer lever, which is finer control, which is the right way round. */
    const float bar_x0 = -A + 0.06f, bar_x1 = -0.60f;
    const float bar_cx = (bar_x0 + bar_x1) * 0.5f, bar_hw = (bar_x1 - bar_x0) * 0.5f;
    set(&t->throttle, bar_cx, -0.700f, bar_hw, 0.055f, "THR");
    set(&t->rudder,   bar_cx, -0.870f, bar_hw, 0.055f, "RUD");

    /* Trim in the gap between the rudder bar and the stick area.  It earns
     * the space: the FCS holds g, so a sustained turn without trim means
     * holding the stick off centre for the whole turn, and that is the one
     * thing a thumb cannot do accurately. */
    set(&t->btn[TB_TRIM_UP],   -0.300f, -0.700f, 0.078f, 0.055f, "TRM+");
    set(&t->btn[TB_TRIM_DN],   -0.300f, -0.870f, 0.078f, 0.055f, "TRM-");
    set(&t->btn[TB_TRIM_ZERO], -0.130f, -0.785f, 0.055f, 0.055f, "0");

    /* Whatever is left of the bottom right is the stick.  Deliberately a
     * large bare area with no button in it: the thumb lands there without
     * being aimed, and the ring is drawn wherever it lands. */
    set(&t->stick_zone, (0.15f + (A - 0.02f)) * 0.5f, -0.53f,
        ((A - 0.02f) - 0.15f) * 0.5f, 0.47f, "");
    t->stick_home_x = 0.62f;
    t->stick_home_y = -0.62f;
}

void touch_init(Touch *t, float throttle0)
{
    memset(t, 0, sizeof *t);
    t->throttle_val = clampf(throttle0, 0.0f, 1.0f);
    touch_set_aspect(t, 1.6f);
}

static int slot_of(Touch *t, long long id)
{
    for (int i = 0; i < TOUCH_MAX_FINGERS; ++i)
        if (t->f[i].active && t->f[i].id == id) return i;
    return -1;
}

/* `held` is derived, never edited in place: a finger sliding off a button and
 * a second finger arriving on it are the two cases where incremental bit
 * fiddling gets it wrong, and both happen constantly in a fight. */
static void recompute_held(Touch *t)
{
    unsigned h = 0;
    for (int i = 0; i < TOUCH_MAX_FINGERS; ++i)
        if (t->f[i].active && t->f[i].role == ROLE_BUTTON)
            h |= 1u << t->f[i].btn;
    t->held = h;
}

static void apply(Touch *t, int i)
{
    switch (t->f[i].role) {
    case ROLE_THROTTLE: {
        float d = (t->f[i].x - t->f[i].ax) / (2.0f * t->throttle.hw);
        t->throttle_val = clampf(t->f[i].grab + d, 0.0f, 1.0f);
        break;
    }
    case ROLE_RUDDER: {
        float v = clampf((t->f[i].x - t->rudder.cx) / t->rudder.hw, -1.0f, 1.0f);
        float a = v < 0 ? -v : v;
        if (a < RUDDER_DEADZONE) v = 0.0f;
        else {
            float n = (a - RUDDER_DEADZONE) / (1.0f - RUDDER_DEADZONE);
            v = v < 0 ? -n : n;
        }
        t->rudder_active = 1;
        t->rudder_val = v;
        break;
    }
    case ROLE_STICK: {
        /* Sliding anchor.  Clamping the anchor into the zone up front would
         * put the ring somewhere the thumb is not and command a deflection
         * nobody asked for; letting the anchor be dragged along instead means
         * the stops are reachable from wherever the thumb happened to land,
         * including hard against the bottom corner. */
        float dx = t->f[i].x - t->f[i].ax;
        float dy = t->f[i].y - t->f[i].ay;
        if (dx >  TOUCH_STICK_TRAVEL) { t->f[i].ax = t->f[i].x - TOUCH_STICK_TRAVEL; dx =  TOUCH_STICK_TRAVEL; }
        if (dx < -TOUCH_STICK_TRAVEL) { t->f[i].ax = t->f[i].x + TOUCH_STICK_TRAVEL; dx = -TOUCH_STICK_TRAVEL; }
        if (dy >  TOUCH_STICK_TRAVEL) { t->f[i].ay = t->f[i].y - TOUCH_STICK_TRAVEL; dy =  TOUCH_STICK_TRAVEL; }
        if (dy < -TOUCH_STICK_TRAVEL) { t->f[i].ay = t->f[i].y + TOUCH_STICK_TRAVEL; dy = -TOUCH_STICK_TRAVEL; }
        t->stick_active = 1;
        t->stick_ax = t->f[i].ax;
        t->stick_ay = t->f[i].ay;
        t->stick_x  = dx / TOUCH_STICK_TRAVEL;
        t->stick_y  = dy / TOUCH_STICK_TRAVEL * TOUCH_PITCH_SIGN;
        break;
    }
    default: break;
    }
}

void touch_down(Touch *t, long long id, float nx, float ny)
{
    if (slot_of(t, id) >= 0) return;
    int i = -1;
    for (int k = 0; k < TOUCH_MAX_FINGERS; ++k)
        if (!t->f[k].active) { i = k; break; }
    if (i < 0) return;

    float x =  (nx * 2.0f - 1.0f) * t->aspect;
    float y = -(ny * 2.0f - 1.0f);

    memset(&t->f[i], 0, sizeof t->f[i]);
    t->f[i].active = 1;
    t->f[i].id = id;
    t->f[i].x = t->f[i].ax = x;
    t->f[i].y = t->f[i].ay = y;
    t->f[i].role = ROLE_NONE;

    /* Buttons first, then the levers, then the bare stick area last.  The
     * order IS the disambiguation -- the stick zone deliberately overlaps the
     * trim buttons rather than being cut around them, because a layout made
     * of exactly abutting rectangles has to be re-solved every time one of
     * them moves. */
    for (int b = 0; b < TB_COUNT; ++b) {
        if (inside(&t->btn[b], x, y)) {
            t->f[i].role = ROLE_BUTTON;
            t->f[i].btn = b;
            t->pressed |= 1u << b;
            recompute_held(t);
            return;
        }
    }
    if (inside(&t->throttle, x, y)) {
        t->f[i].role = ROLE_THROTTLE;
        t->f[i].grab = t->throttle_val;
        t->throttle_active = 1;
        return;
    }
    if (inside(&t->rudder, x, y)) {
        t->f[i].role = ROLE_RUDDER;
        apply(t, i);
        return;
    }
    if (!t->stick_active && inside(&t->stick_zone, x, y)) {
        t->f[i].role = ROLE_STICK;
        t->stick_active = 1;
        t->stick_ax = x; t->stick_ay = y;
        t->stick_x = t->stick_y = 0.0f;
        return;
    }
}

void touch_move(Touch *t, long long id, float nx, float ny)
{
    int i = slot_of(t, id);
    if (i < 0) return;
    t->f[i].x =  (nx * 2.0f - 1.0f) * t->aspect;
    t->f[i].y = -(ny * 2.0f - 1.0f);

    /* A finger that slides off a button releases it.  Holding the gun by a
     * thumb that has wandered onto the sky is the sort of thing you only
     * notice when the ammunition runs out. */
    if (t->f[i].role == ROLE_BUTTON) {
        if (!inside(&t->btn[t->f[i].btn], t->f[i].x, t->f[i].y)) {
            t->f[i].role = ROLE_NONE;
            recompute_held(t);
        }
        return;
    }
    apply(t, i);
}

/* Release, split out because losing focus has to do it for every finger and
 * the per-role cleanup is the same. */
static void release(Touch *t, int i)
{
    switch (t->f[i].role) {
    case ROLE_STICK:
        t->stick_active = 0;
        /* Leave stick_x/stick_y at zero, not at the last deflection: the
         * ramp in stick.c takes the axes back to neutral from wherever they
         * were, so the command decays instead of snapping. */
        t->stick_x = t->stick_y = 0.0f;
        break;
    case ROLE_RUDDER:
        t->rudder_active = 0;
        t->rudder_val = 0.0f;
        break;
    case ROLE_THROTTLE:
        /* throttle_val stays where it was left -- a lever, not a spring. */
        t->throttle_active = 0;
        break;
    default: break;
    }
    t->f[i].active = 0;
    t->f[i].role = ROLE_NONE;
}

void touch_up(Touch *t, long long id)
{
    int i = slot_of(t, id);
    if (i < 0) return;
    release(t, i);
    recompute_held(t);
}

void touch_release_all(Touch *t)
{
    for (int i = 0; i < TOUCH_MAX_FINGERS; ++i)
        if (t->f[i].active) release(t, i);
    recompute_held(t);
}

void touch_end_frame(Touch *t) { t->pressed = 0; }
