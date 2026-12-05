/* On-screen control harness.
 *
 * touch.c is pure logic with no SDL and no GL, for the same reason stick.c is:
 * so that the thing shipped to the tablet can be exercised here rather than by
 * putting a thumb on glass and squinting.
 *
 * There are two kinds of question below.  The plumbing ones -- does a tap on a
 * button report that button, does dragging the lever move it by the distance
 * dragged, does a finger that slides off a button let go of it -- are ordinary.
 * The layout ones matter more, because a control that has quietly slid under
 * another control, off the bottom of the screen, or on top of the HUD is a
 * failure nothing reports: it draws, it hit-tests, it just cannot be used, and
 * the first time anyone finds out is in the air on an approach.
 */
#include "core/touch.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

static int g_pass = 0, g_fail = 0;
static void group(const char *n) { printf("\n== %s\n", n); }

static void ok(int c, const char *what)
{
    if (c) { g_pass++; printf("  ok   %s\n", what); }
    else   { g_fail++; printf("  FAIL %s\n", what); }
}
static void near(double got, double want, double tol, const char *what)
{
    int c = fabs(got - want) <= tol;
    if (c) { g_pass++; printf("  ok   %-44s %9.4f\n", what, got); }
    else   { g_fail++; printf("  FAIL %-44s %9.4f (want %.4f +- %.3f)\n",
                             what, got, want, tol); }
}

/* The aspect ratios that actually turn up: 4:3 is the older iPad, 1.43 the
 * 11 inch, 1.33 the 13 inch, and 1.60 is roughly a desktop window under
 * --touch.  A layout is only correct if it is correct at all of them. */
static const float ASPECTS[] = { 1.333f, 1.430f, 1.500f, 1.600f };
#define NASPECT ((int)(sizeof ASPECTS / sizeof ASPECTS[0]))

/* HUD-space point -> normalised finger coordinates (0..1, y down). */
static void to_finger(const Touch *t, float x, float y, float *nx, float *ny)
{
    *nx = (x / t->aspect + 1.0f) * 0.5f;
    *ny = (1.0f - y) * 0.5f;
}

static void tap_at(Touch *t, float x, float y, long long id)
{
    float nx, ny;
    to_finger(t, x, y, &nx, &ny);
    touch_down(t, id, nx, ny);
}
static void drag_to(Touch *t, float x, float y, long long id)
{
    float nx, ny;
    to_finger(t, x, y, &nx, &ny);
    touch_move(t, id, nx, ny);
}

static int overlap(const TouchRect *a, const TouchRect *b)
{
    return fabsf(a->cx - b->cx) < (a->hw + b->hw)
        && fabsf(a->cy - b->cy) < (a->hh + b->hh);
}

/* ------------------------------------------------------------------ layout */

static void test_layout(void)
{
    group("layout");
    for (int ai = 0; ai < NASPECT; ++ai) {
        Touch t;
        touch_init(&t, 0.0f);
        touch_set_aspect(&t, ASPECTS[ai]);
        const float A = ASPECTS[ai];
        char what[96];

        int clash = 0;
        for (int i = 0; i < TB_COUNT && !clash; ++i)
            for (int j = i + 1; j < TB_COUNT; ++j)
                if (overlap(&t.btn[i], &t.btn[j])) {
                    printf("       %s over %s\n", t.btn[i].label, t.btn[j].label);
                    clash = 1; break;
                }
        snprintf(what, sizeof what, "A=%.3f  no two buttons overlap", A);
        ok(!clash, what);

        int off = 0;
        for (int i = 0; i < TB_COUNT; ++i) {
            const TouchRect *r = &t.btn[i];
            if (r->cx - r->hw < -A || r->cx + r->hw > A ||
                r->cy - r->hh < -1.0f || r->cy + r->hh > 1.0f) {
                printf("       %s runs off the screen\n", r->label);
                off = 1;
            }
        }
        if (t.throttle.cx - t.throttle.hw < -A) off = 1;
        if (t.rudder.cx   - t.rudder.hw   < -A) off = 1;
        snprintf(what, sizeof what, "A=%.3f  every control is on screen", A);
        ok(!off, what);

        /* The home indicator on a button-less iPad owns the bottom edge, and
         * an upward swipe from it belongs to the system, not to us. */
        float lowest = 0.0f;
        for (int i = 0; i < TB_COUNT; ++i)
            if (t.btn[i].cy - t.btn[i].hh < lowest) lowest = t.btn[i].cy - t.btn[i].hh;
        if (t.rudder.cy - t.rudder.hh < lowest) lowest = t.rudder.cy - t.rudder.hh;
        snprintf(what, sizeof what, "A=%.3f  clear of the home indicator", A);
        ok(lowest >= -0.93f, what);

        /* The HUD's left data column reaches its lowest at RALT, which only
         * appears below 1500 ft -- so this collision only shows up on an
         * approach.  It has already happened once. */
        int into_hud = 0;
        const float HUD_COL_FLOOR = -0.60f;     /* RALT's baseline, with margin */
        const float HUD_COL_RIGHT = -A * 0.94f + 0.34f;
        if (t.throttle.cy + t.throttle.hh * 1.7f > HUD_COL_FLOOR &&
            t.throttle.cx - t.throttle.hw < HUD_COL_RIGHT) into_hud = 1;
        snprintf(what, sizeof what, "A=%.3f  throttle clear of the left column", A);
        ok(!into_hud, what);

        /* The lever bars are labelled outboard of their right end, and those
         * labels are drawn by hud.c so nothing in the layout reserves room for
         * them.  Keep the gap wide enough for the longest of them ("THR 100"
         * at 0.032 cap height) or the trim keys get written over. */
        const float LABEL_ROOM = 0.20f;
        float bar_end = t.throttle.cx + t.throttle.hw;
        float trim_left = t.btn[TB_TRIM_UP].cx - t.btn[TB_TRIM_UP].hw;
        snprintf(what, sizeof what, "A=%.3f  room for the lever labels", A);
        ok(trim_left - bar_end >= LABEL_ROOM, what);
        snprintf(what, sizeof what, "A=%.3f  rudder bar ends with the throttle", A);
        ok(fabsf((t.rudder.cx + t.rudder.hw) - bar_end) < 1e-5f, what);

        /* The heading tape owns the top centre. */
        int into_tape = 0;
        for (int i = 0; i < TB_COUNT; ++i) {
            const TouchRect *r = &t.btn[i];
            if (r->cy + r->hh > 0.78f &&
                r->cx - r->hw < 0.60f && r->cx + r->hw > -0.60f) {
                printf("       %s is under the heading tape\n", r->label);
                into_tape = 1;
            }
        }
        snprintf(what, sizeof what, "A=%.3f  top row clear of the heading tape", A);
        ok(!into_tape, what);
    }
}

/* ----------------------------------------------------------------- buttons */

static void test_buttons(void)
{
    group("buttons");
    Touch t;
    touch_init(&t, 0.0f);
    touch_set_aspect(&t, 1.43f);

    /* Every button reports itself, and only itself, when tapped where it is
     * drawn.  This is the property that makes the drawing code trustworthy:
     * the HUD renders these same rectangles. */
    int wrong = 0;
    for (int i = 0; i < TB_COUNT; ++i) {
        tap_at(&t, t.btn[i].cx, t.btn[i].cy, 100 + i);
        if (t.pressed != (1u << i) || t.held != (1u << i)) wrong = 1;
        touch_up(&t, 100 + i);
        touch_end_frame(&t);
    }
    ok(!wrong, "each button reports exactly itself");

    tap_at(&t, t.btn[TB_GUN].cx, t.btn[TB_GUN].cy, 1);
    ok(t.held & (1u << TB_GUN), "gun holds while the finger is down");
    touch_end_frame(&t);
    ok(t.pressed == 0, "the press edge lasts one frame");
    ok(t.held & (1u << TB_GUN), "the hold does not");

    /* Sliding off has to let go, or the gun stays firing after the thumb has
     * wandered onto the sky. */
    drag_to(&t, t.btn[TB_GUN].cx, t.btn[TB_GUN].cy - 0.40f, 1);
    ok(!(t.held & (1u << TB_GUN)), "sliding off a button releases it");
    touch_up(&t, 1);

    /* Losing focus mid-burst never delivers the finger-up. */
    tap_at(&t, t.btn[TB_GUN].cx, t.btn[TB_GUN].cy, 2);
    touch_release_all(&t);
    ok(t.held == 0, "release_all drops everything");
}

/* ------------------------------------------------------------------- stick */

static void test_stick(void)
{
    group("stick");
    Touch t;
    touch_init(&t, 0.0f);
    touch_set_aspect(&t, 1.43f);

    float hx = t.stick_home_x, hy = t.stick_home_y;
    tap_at(&t, hx, hy, 1);
    ok(t.stick_active, "a thumb in the bare area becomes the stick");
    near(t.stick_x, 0.0, 1e-6, "landing commands nothing");
    near(t.stick_y, 0.0, 1e-6, "landing commands nothing in pitch");

    drag_to(&t, hx + TOUCH_STICK_TRAVEL * 0.5f, hy, 1);
    near(t.stick_x, 0.5, 1e-5, "half travel right is half roll");

    drag_to(&t, hx, hy + TOUCH_STICK_TRAVEL, 1);
    near(t.stick_y, 1.0 * TOUCH_PITCH_SIGN, 1e-5, "full travel up is full pitch");

    /* Past the stop the anchor is dragged along rather than the command
     * running away -- which is what lets the stops be reached from wherever
     * the thumb happened to land, including hard in the corner. */
    drag_to(&t, hx, hy + TOUCH_STICK_TRAVEL * 3.0f, 1);
    near(t.stick_y, 1.0 * TOUCH_PITCH_SIGN, 1e-5, "beyond the stop stays at the stop");
    drag_to(&t, hx, hy + TOUCH_STICK_TRAVEL * 2.5f, 1);
    near(t.stick_y, 0.5 * TOUCH_PITCH_SIGN, 1e-5, "coming back off the stop is immediate");

    touch_up(&t, 1);
    ok(!t.stick_active, "lifting off releases the stick");
    near(t.stick_x, 0.0, 1e-6, "and commands nothing");

    /* A second thumb must not take the stick away from the first. */
    tap_at(&t, hx, hy, 1);
    tap_at(&t, hx + 0.10f, hy + 0.10f, 2);
    drag_to(&t, hx + TOUCH_STICK_TRAVEL, hy, 1);
    near(t.stick_x, 1.0, 1e-5, "a second thumb does not steal the stick");
    touch_up(&t, 1);
    touch_up(&t, 2);
}

/* ---------------------------------------------------------------- throttle */

static void test_throttle(void)
{
    group("throttle and rudder");
    Touch t;
    touch_init(&t, 0.40f);
    touch_set_aspect(&t, 1.43f);
    near(t.throttle_val, 0.40, 1e-6, "starts where it was put");

    /* Grabbing must not move it.  An absolute track would slam the throttle
     * to wherever the finger landed, which on short final is idle. */
    float x0 = t.throttle.cx - t.throttle.hw;
    tap_at(&t, x0 + 0.05f, t.throttle.cy, 1);
    ok(t.throttle_active, "the lever is grabbed");
    near(t.throttle_val, 0.40, 1e-6, "grabbing it does not move it");

    drag_to(&t, x0 + 0.05f + t.throttle.hw, t.throttle.cy, 1);
    near(t.throttle_val, 0.90, 1e-4, "half the track forward is +50 per cent");

    drag_to(&t, x0 + 0.05f + 2.0f * t.throttle.hw, t.throttle.cy, 1);
    near(t.throttle_val, 1.00, 1e-6, "it stops at full");

    touch_up(&t, 1);
    ok(!t.throttle_active, "released");
    near(t.throttle_val, 1.00, 1e-6, "a lever stays where it is left");

    /* Rudder is the opposite: sprung, and centred the moment it is let go. */
    tap_at(&t, t.rudder.cx + t.rudder.hw, t.rudder.cy, 2);
    ok(t.rudder_active, "the rudder bar is grabbed");
    near(t.rudder_val, 1.00, 1e-5, "full right at the right end");
    drag_to(&t, t.rudder.cx, t.rudder.cy, 2);
    near(t.rudder_val, 0.00, 1e-6, "centred in the middle");
    drag_to(&t, t.rudder.cx + t.rudder.hw * 0.05f, t.rudder.cy, 2);
    near(t.rudder_val, 0.00, 1e-6, "and has a dead zone around centre");
    touch_up(&t, 2);
    near(t.rudder_val, 0.00, 1e-6, "springs back on release");
}

int main(void)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    printf("AFTERBURNER on-screen controls\n");
    test_layout();
    test_buttons();
    test_stick();
    test_throttle();
    printf("\n---------------------------------------------\n");
    printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
